use std::fs::OpenOptions;
use std::io::{self, Read};
use std::net::SocketAddr;
use std::os::fd::{AsFd, AsRawFd, OwnedFd};
use std::os::unix::fs::{MetadataExt, OpenOptionsExt};
use std::path::Path;

use futures_util::{SinkExt, StreamExt};
use tokio::io::{AsyncBufReadExt, AsyncRead, AsyncReadExt, AsyncWrite, AsyncWriteExt, BufReader};
use tokio::net::{TcpListener, TcpStream, unix::pipe};
use tokio::sync::mpsc;
use tokio::task::JoinSet;
use tokio::time::timeout;
use tokio_tungstenite::tungstenite::{
    Message,
    handshake::server::{Request, Response},
    protocol::WebSocketConfig,
};
use tokio_tungstenite::{WebSocketStream, accept_hdr_async_with_config};

use super::wire::{LIMIT, Reader, TIMEOUT, Wire};

pub(super) enum Transport {
    Pipes(pipe::Receiver, pipe::Sender),
    Socket(TcpListener, Box<WebSocketStream<TcpStream>>),
}

// Tokio's standard stdin owns an uninterruptible blocking thread. Register
// the launcher's pipes (including Unix socket pairs) with the reactor instead.
fn nonblocking(fd: impl AsFd) -> io::Result<OwnedFd> {
    let fd = fd.as_fd().try_clone_to_owned()?;
    let raw = fd.as_raw_fd();
    // SAFETY: the descriptor remains owned for both calls.
    unsafe {
        let flags = libc::fcntl(raw, libc::F_GETFL);
        if flags < 0 || libc::fcntl(raw, libc::F_SETFL, flags | libc::O_NONBLOCK) < 0 {
            return Err(io::Error::last_os_error());
        }
    }
    Ok(fd)
}

pub(super) fn address(url: &str) -> Result<SocketAddr, String> {
    url.strip_prefix("ws://")
        .and_then(|s| s.parse::<SocketAddr>().ok())
        .filter(|a| a.ip().is_loopback())
        .ok_or_else(|| "--listen requires ws://<numeric-loopback>:<port>".into())
}

fn bearer(path: &Path) -> io::Result<String> {
    let file = OpenOptions::new()
        .read(true)
        .custom_flags(libc::O_NOFOLLOW | libc::O_NONBLOCK)
        .open(path)?;
    let meta = file.metadata()?;
    // SAFETY: geteuid takes no arguments and has no preconditions.
    if !meta.is_file() || meta.mode() & 0o077 != 0 || meta.uid() != unsafe { libc::geteuid() } {
        return Err(io::Error::other(
            "expected a private token file owned by the current user",
        ));
    }
    let mut token = String::new();
    file.take(130).read_to_string(&mut token)?;
    let token = token.strip_suffix('\n').unwrap_or(&token);
    if !(32..=128).contains(&token.len()) || !token.bytes().all(|b| b.is_ascii_hexdigit()) {
        return Err(io::Error::other(
            "expected 32 to 128 random hex digits in token file",
        ));
    }
    Ok(format!("Bearer {token}"))
}

async fn handshake(
    stream: TcpStream,
    host: &str,
    auth: &str,
) -> Option<WebSocketStream<TcpStream>> {
    let config = WebSocketConfig::default()
        .max_message_size(Some(LIMIT))
        .max_frame_size(Some(LIMIT));
    let check = |req: &Request, resp: Response| {
        let headers = req.headers();
        let one = |name, expected: &str| {
            let mut values = headers.get_all(name).iter();
            values.next().is_some_and(|v| v == expected) && values.next().is_none()
        };
        if req.uri() == "/"
            && !headers.contains_key("origin")
            && one("host", host)
            && one("authorization", auth)
        {
            Ok(resp)
        } else {
            Err(tokio_tungstenite::tungstenite::http::Response::builder()
                .status(403)
                .body(None)
                .unwrap())
        }
    };
    timeout(
        TIMEOUT,
        accept_hdr_async_with_config(stream, check, Some(config)),
    )
    .await
    .ok()?
    .ok()
}

impl Transport {
    pub(super) async fn connect(
        listen: Option<SocketAddr>,
        path: Option<&Path>,
    ) -> io::Result<Self> {
        let Some(addr) = listen else {
            return Ok(Self::Pipes(
                pipe::Receiver::from_owned_fd_unchecked(nonblocking(io::stdin())?)?,
                pipe::Sender::from_owned_fd_unchecked(nonblocking(io::stdout())?)?,
            ));
        };
        let auth = bearer(path.ok_or_else(|| io::Error::other("missing --token-file"))?)?;
        let listener = TcpListener::bind(addr).await?;
        let host = listener.local_addr()?.to_string();
        eprintln!("listening on ws://{host}");
        loop {
            let (stream, _) = listener.accept().await?;
            stream.set_nodelay(true)?;
            if let Some(ws) = handshake(stream, &host, &auth).await {
                return Ok(Self::Socket(listener, Box::new(ws)));
            }
        }
    }

    pub(super) fn start(
        self,
        tasks: &mut JoinSet<()>,
        wire: Wire,
        reader: Reader,
        out: mpsc::Receiver<String>,
    ) {
        let read = wire.clone();
        match self {
            Self::Pipes(input, output) => {
                tasks.spawn(async move {
                    lines(input, reader).await;
                    read.disconnect();
                });
                tasks.spawn(async move {
                    write_lines(output, out).await;
                    wire.disconnect();
                });
            }
            Self::Socket(listener, ws) => {
                tasks.spawn(async move {
                    while let Ok((mut another, _)) = listener.accept().await {
                        let _ = timeout(TIMEOUT, another.write_all(b"HTTP/1.1 409 Conflict\r\nConnection: close\r\nContent-Length: 0\r\n\r\n")).await;
                        let _ = another.shutdown().await;
                    }
                });
                let (mut sink, mut stream) = (*ws).split();
                tasks.spawn(async move {
                    let mut reader = reader;
                    while let Some(Ok(Message::Text(s))) = stream.next().await {
                        if reader.receive(s.as_bytes()).is_none() {
                            break;
                        }
                    }
                    read.disconnect();
                });
                tasks.spawn(async move {
                    let mut out = out;
                    while let Some(line) = out.recv().await {
                        if !matches!(
                            timeout(TIMEOUT, sink.send(Message::Text(line.into()))).await,
                            Ok(Ok(()))
                        ) {
                            break;
                        }
                    }
                    wire.disconnect();
                });
            }
        }
    }
}

pub(super) async fn lines(input: impl AsyncRead + Unpin, mut reader: Reader) -> Option<()> {
    let mut input = BufReader::new(input);
    let mut line = Vec::new();
    loop {
        line.clear();
        (&mut input)
            .take((LIMIT + 1) as u64)
            .read_until(b'\n', &mut line)
            .await
            .ok()?;
        if line.pop() != Some(b'\n') {
            return None;
        }
        reader.receive(&line)?;
    }
}

pub(super) async fn write_lines(
    mut output: impl AsyncWrite + Unpin,
    mut out: mpsc::Receiver<String>,
) -> Option<()> {
    while let Some(mut line) = out.recv().await {
        line.push('\n');
        timeout(TIMEOUT, async {
            output.write_all(line.as_bytes()).await?;
            output.flush().await
        })
        .await
        .ok()?
        .ok()?;
    }
    Some(())
}
