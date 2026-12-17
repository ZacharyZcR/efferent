//! Camera frames straight from Unitree's image server, teleimager, as on the real robot.
//!
//! teleimager publishes every camera as a ZeroMQ PUB socket: one single-frame message per image, the bytes of
//! one JPEG, no topic (the simulator: head stereo pair side by side 55555, left wrist 55556, right wrist 55557).
//! A REP socket on port 60000 answers any request with the camera configuration as JSON, which names each
//! camera's port. Only the part of ZMTP 3.0 these two need is implemented here (NULL security, a SUB that
//! subscribes to everything and takes one message, a REQ that asks once), over plain TCP.

use std::time::Duration;

use serde_json::Value;
use tokio::io::{AsyncRead, AsyncReadExt, AsyncWrite, AsyncWriteExt};
use tokio::net::TcpStream;

use crate::Error;
use crate::robot::Camera;

/// teleimager's configuration port (fixed in teleimager).
pub const CONFIG_PORT: u16 = 60000;
const TIMEOUT: Duration = Duration::from_secs(2);
/// Larger frames are refused rather than allocated.
const MAX_FRAME: u64 = 32 << 20;

const MORE: u8 = 1;
const LONG: u8 = 2;
const COMMAND: u8 = 4;

/// A teleimager server and the ports of the cameras it publishes.
#[derive(Debug)]
pub struct Teleimager {
    host: String,
    /// Head, left wrist, right wrist.
    ports: [Option<u16>; 3],
}

impl Teleimager {
    /// Ask the server at `host` for its camera configuration.
    pub async fn connect(host: &str) -> Result<Self, Error> {
        let config = request(&format!("{host}:{CONFIG_PORT}"), b"GET_DATA").await?;
        let config: Value = serde_json::from_slice(&config)
            .map_err(|_| Error::new("teleimager: the camera configuration is not JSON"))?;
        Ok(Self {
            host: host.to_string(),
            ports: ports(&config)?,
        })
    }

    /// The next JPEG frame of one camera.
    pub async fn frame(&self, camera: Camera) -> Result<Vec<u8>, Error> {
        let port = self.ports[camera as usize].ok_or_else(|| {
            Error::new(format!(
                "teleimager publishes no {} camera over ZMQ",
                camera.name()
            ))
        })?;
        let jpg = subscribe_one(&format!("{}:{port}", self.host)).await?;
        if !jpg.starts_with(b"\xff\xd8") {
            return Err(Error::new("teleimager: the frame is not a JPEG image"));
        }
        Ok(jpg)
    }
}

/// Ports of the head, left wrist and right wrist cameras in a teleimager configuration: the cameras under
/// `camera`, by topic name (`head…`, `…wrist…left…` / `…left…wrist…`, right alike), with ZMQ enabled.
/// TeleImager 2.1 names the fields `enable_color_zmq` / `color_zmq_port`, 2.0 `enable_zmq` / `zmq_port`.
fn ports(config: &Value) -> Result<[Option<u16>; 3], Error> {
    let cameras = config["camera"]
        .as_object()
        .ok_or_else(|| Error::new("teleimager: the configuration lists no cameras"))?;
    let mut ports = [None; 3];
    for (topic, cam) in cameras {
        let field = |new: &str, old: &str| cam.get(new).or_else(|| cam.get(old)).cloned();
        let enabled = field("enable_color_zmq", "enable_zmq") == Some(Value::Bool(true));
        let port = field("color_zmq_port", "zmq_port")
            .and_then(|p| p.as_u64())
            .and_then(|p| u16::try_from(p).ok());
        let slot = match (topic.contains("head"), topic.contains("wrist")) {
            (true, _) => 0,
            (_, true) if topic.contains("left") => 1,
            (_, true) if topic.contains("right") => 2,
            _ => continue,
        };
        if enabled && ports[slot].is_none() {
            ports[slot] = port;
        }
    }
    Ok(ports)
}

async fn connect(addr: &str) -> Result<TcpStream, Error> {
    let stream = TcpStream::connect(addr)
        .await
        .map_err(|_| Error::new(format!("teleimager: could not connect to {addr}")))?;
    stream.set_nodelay(true).ok();
    Ok(stream)
}

fn timed_out(addr: &str) -> Error {
    Error::new(format!("teleimager: no answer from {addr} within 2 s"))
}

fn broken(addr: &str, e: std::io::Error) -> Error {
    Error::new(format!("teleimager: {addr}: {e}"))
}

/// Subscribe to everything a PUB socket sends and return the first message.
async fn subscribe_one(addr: &str) -> Result<Vec<u8>, Error> {
    let mut s = connect(addr).await?;
    let exchange = async {
        handshake(&mut s, "SUB").await?;
        // ZMTP 3.0 subscription: a message of 0x01 followed by the (empty) prefix.
        write_frame(&mut s, 0, &[1]).await?;
        read_message(&mut s).await
    };
    let message = tokio::time::timeout(TIMEOUT, exchange)
        .await
        .map_err(|_| timed_out(addr))?
        .map_err(|e| broken(addr, e))?;
    single(message, addr)
}

/// One request to a REP socket; the single-frame reply.
async fn request(addr: &str, body: &[u8]) -> Result<Vec<u8>, Error> {
    let mut s = connect(addr).await?;
    let exchange = async {
        handshake(&mut s, "REQ").await?;
        // A REQ message starts with an empty delimiter frame; so does the reply.
        write_frame(&mut s, MORE, &[]).await?;
        write_frame(&mut s, 0, body).await?;
        read_message(&mut s).await
    };
    let mut message = tokio::time::timeout(TIMEOUT, exchange)
        .await
        .map_err(|_| timed_out(addr))?
        .map_err(|e| broken(addr, e))?;
    if message.first().is_some_and(Vec::is_empty) {
        message.remove(0);
    }
    single(message, addr)
}

fn single(mut message: Vec<Vec<u8>>, addr: &str) -> Result<Vec<u8>, Error> {
    match message.len() {
        1 => Ok(message.pop().unwrap_or_default()),
        n => Err(Error::new(format!(
            "teleimager: {addr} sent a message of {n} frames, expected one"
        ))),
    }
}

fn protocol(what: &str) -> std::io::Error {
    std::io::Error::new(std::io::ErrorKind::InvalidData, what.to_string())
}

/// Greeting (ZMTP 3.0, NULL mechanism, client side) and READY in both directions.
async fn handshake<S: AsyncRead + AsyncWrite + Unpin>(
    s: &mut S,
    socket_type: &str,
) -> std::io::Result<()> {
    let mut greeting = [0u8; 64];
    greeting[0] = 0xff;
    greeting[9] = 0x7f;
    greeting[10] = 3;
    greeting[12..16].copy_from_slice(b"NULL");
    s.write_all(&greeting).await?;
    let mut peer = [0u8; 64];
    s.read_exact(&mut peer).await?;
    if peer[0] != 0xff || peer[9] & 1 == 0 || peer[10] < 3 {
        return Err(protocol("not a ZMTP 3 peer"));
    }
    if &peer[12..32] != b"NULL\0\0\0\0\0\0\0\0\0\0\0\0\0\0\0\0" {
        return Err(protocol(
            "the peer wants a security mechanism other than NULL",
        ));
    }
    let mut ready = b"\x05READY\x0bSocket-Type".to_vec();
    ready.extend((socket_type.len() as u32).to_be_bytes());
    ready.extend(socket_type.as_bytes());
    write_frame(s, COMMAND, &ready).await?;
    let (flags, body) = read_frame(s).await?;
    if flags & COMMAND == 0 || !body.starts_with(b"\x05READY") {
        return Err(protocol("no READY from the peer"));
    }
    Ok(())
}

async fn write_frame<S: AsyncWrite + Unpin>(
    s: &mut S,
    flags: u8,
    body: &[u8],
) -> std::io::Result<()> {
    let mut head = Vec::with_capacity(9);
    match u8::try_from(body.len()) {
        Ok(n) => head.extend([flags, n]),
        Err(_) => {
            head.push(flags | LONG);
            head.extend((body.len() as u64).to_be_bytes());
        }
    }
    s.write_all(&head).await?;
    s.write_all(body).await
}

async fn read_frame<S: AsyncRead + Unpin>(s: &mut S) -> std::io::Result<(u8, Vec<u8>)> {
    let flags = s.read_u8().await?;
    let len = match flags & LONG {
        0 => u64::from(s.read_u8().await?),
        _ => s.read_u64().await?,
    };
    if len > MAX_FRAME {
        return Err(protocol("frame too large"));
    }
    let mut body = vec![0; len as usize];
    s.read_exact(&mut body).await?;
    Ok((flags, body))
}

/// The frames of the next message; commands in between (heartbeats) are skipped.
async fn read_message<S: AsyncRead + Unpin>(s: &mut S) -> std::io::Result<Vec<Vec<u8>>> {
    let mut frames = Vec::new();
    loop {
        let (flags, body) = read_frame(s).await?;
        if flags & COMMAND != 0 {
            continue;
        }
        frames.push(body);
        if flags & MORE == 0 {
            return Ok(frames);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;
    use tokio::net::TcpListener;

    // What teleimager (pyzmq / libzmq 4.3.5) sent to a pyzmq client in the simulator, recorded through a TCP
    // proxy: greeting, READY, the first message.
    const CONFIG: &[u8] = include_bytes!("testdata/teleimager_config.zmtp");
    const RIGHT_WRIST: &[u8] = include_bytes!("testdata/teleimager_right_wrist.zmtp");

    /// A server that sends `recorded` and returns everything the client sent until it closed.
    async fn replay(recorded: &'static [u8]) -> (String, tokio::task::JoinHandle<Vec<u8>>) {
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap().to_string();
        let server = tokio::spawn(async move {
            let (mut s, _) = listener.accept().await.unwrap();
            s.write_all(recorded).await.unwrap();
            let mut sent = Vec::new();
            s.read_to_end(&mut sent).await.ok();
            sent
        });
        (addr, server)
    }

    fn client_greeting(socket_type: &[u8]) -> Vec<u8> {
        let mut b = vec![0xff, 0, 0, 0, 0, 0, 0, 0, 0, 0x7f, 3, 0];
        b.extend(b"NULL");
        b.resize(64, 0);
        b.extend([COMMAND, 22 + socket_type.len() as u8]);
        b.extend(b"\x05READY\x0bSocket-Type\0\0\0");
        b.push(socket_type.len() as u8);
        b.extend(socket_type);
        b
    }

    #[tokio::test]
    async fn the_recorded_config_names_the_three_cameras() {
        let (addr, server) = replay(CONFIG).await;
        let reply = request(&addr, b"GET_DATA").await.unwrap();
        let config: Value = serde_json::from_slice(&reply).unwrap();
        assert_eq!(
            ports(&config).unwrap(),
            [Some(55555), Some(55556), Some(55557)]
        );
        let mut expected = client_greeting(b"REQ");
        expected.extend(b"\x01\x00\x00\x08GET_DATA");
        assert_eq!(server.await.unwrap(), expected);
    }

    #[tokio::test]
    async fn a_recorded_frame_is_one_jpeg() {
        let (addr, server) = replay(RIGHT_WRIST).await;
        let port = addr.rsplit_once(':').unwrap().1.parse().unwrap();
        let teleimager = Teleimager {
            host: "127.0.0.1".into(),
            ports: [None, None, Some(port)],
        };
        let jpg = teleimager.frame(Camera::RightWrist).await.unwrap();
        assert_eq!(jpg.len(), 76389);
        assert!(jpg.starts_with(b"\xff\xd8") && jpg.ends_with(b"\xff\xd9"));
        let mut expected = client_greeting(b"SUB");
        expected.extend([0, 1, 1]);
        assert_eq!(server.await.unwrap(), expected);

        let err = teleimager.frame(Camera::Head).await.unwrap_err();
        assert!(err.to_string().contains("no head camera"), "{err}");
    }

    #[tokio::test]
    async fn a_cut_stream_is_an_error() {
        let (addr, _server) = replay(&RIGHT_WRIST[..5000]).await;
        let err = subscribe_one(&addr).await.unwrap_err();
        assert!(err.to_string().contains("teleimager"), "{err}");
    }

    #[test]
    fn ports_take_old_field_names_and_skip_disabled_cameras() {
        let config = json!({"camera": {
            "head_camera": {"enable_zmq": true, "zmq_port": 5555},
            "wrist_left_camera": {"enable_color_zmq": false, "color_zmq_port": 5556},
            "right_wrist_camera": {"enable_zmq": true, "zmq_port": 5557},
            "chest_camera": {"enable_zmq": true, "zmq_port": 5558},
        }});
        assert_eq!(ports(&config).unwrap(), [Some(5555), None, Some(5557)]);
        assert!(ports(&json!({"head_camera": {}})).is_err());
    }
}
