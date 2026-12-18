//! Real CLI pipes and authenticated loopback WebSockets against the same
//! offline Chat response, including a denial and a stale interrupt.
use std::fs;
use std::io::Write;
use std::os::unix::fs::OpenOptionsExt;
use std::process::Stdio;
use std::time::Duration;

use futures_util::{SinkExt, StreamExt};
use serde_json::{Value, json};
use tokio::io::{AsyncBufReadExt, AsyncReadExt, AsyncWriteExt, BufReader, Lines};
use tokio::net::{TcpListener, TcpStream};
use tokio::process::{ChildStdin, ChildStdout, Command};
use tokio_tungstenite::{
    MaybeTlsStream, WebSocketStream, connect_async,
    tungstenite::{Message, client::IntoClientRequest},
};

fn cli() -> Command {
    let mut cmd = Command::new(env!("CARGO_BIN_EXE_efferent"));
    cmd.args([
        "serve",
        "--robot",
        "sim",
        "--provider",
        "openai",
        "--model",
        "private-model",
        "--key",
        "none",
    ])
    .kill_on_drop(true);
    cmd
}

#[tokio::test]
async fn no_bypass_for_terminal_or_loopback() {
    for args in [
        &["--hardware-ack", "--approval", "host"][..],
        &["--no-approval"],
        &["--listen", "ws://0.0.0.0:8080", "--token-file", "missing"],
        &["--listen", "ws://localhost:8080", "--token-file", "missing"],
    ] {
        let output = cli().args(args).output().await.unwrap();
        assert!(!output.status.success());
        assert!(output.stdout.is_empty());
        let err = String::from_utf8_lossy(&output.stderr);
        assert!(err.contains(args[0]), "{err}");
    }
}

async fn chat() -> String {
    let listen = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listen.local_addr().unwrap();
    tokio::spawn(async move {
        let (mut s, _) = listen.accept().await.unwrap();
        let mut input = BufReader::new(&mut s);
        let mut size = 0;
        loop {
            let mut line = String::new();
            input.read_line(&mut line).await.unwrap();
            if line.trim().is_empty() {
                break;
            }
            if let Some(n) = line.to_lowercase().strip_prefix("content-length:") {
                size = n.trim().parse().unwrap();
            }
        }
        input.read_exact(&mut vec![0; size]).await.unwrap();
        let body=json!({"choices":[{"finish_reason":"tool_calls","message":{"role":"assistant","content":null,
            "tool_calls":[{"type":"function","id":"call","function":{"name":"drive","arguments":r#"{"forward_m":0.5,"turn_deg":0}"#}}]}}]}).to_string();
        s.write_all(format!("HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{body}",body.len()).as_bytes()).await.unwrap();
    });
    format!("http://{addr}")
}

enum Client {
    Pipes(ChildStdin, Lines<BufReader<ChildStdout>>),
    Ws(Box<WebSocketStream<MaybeTlsStream<TcpStream>>>),
}

impl Client {
    async fn recv(&mut self) -> Value {
        let line = match self {
            Self::Pipes(_, lines) => lines.next_line().await.unwrap().unwrap(),
            Self::Ws(ws) => ws
                .next()
                .await
                .unwrap()
                .unwrap()
                .into_text()
                .unwrap()
                .to_string(),
        };
        assert!(!line.contains("private-model"));
        serde_json::from_str(&line).unwrap()
    }

    async fn send(&mut self, frame: Value) {
        let text = frame.to_string();
        match self {
            Self::Pipes(input, _) => input
                .write_all(format!("{text}\n").as_bytes())
                .await
                .unwrap(),
            Self::Ws(ws) => (**ws).send(Message::Text(text.into())).await.unwrap(),
        }
    }
}

async fn replay(ws: bool, decision: Option<bool>) -> Vec<Value> {
    let dir = std::env::temp_dir().join(format!("serve-cli-{}-{ws}", std::process::id()));
    fs::create_dir_all(&dir).unwrap();
    let mut cmd = cli();
    cmd.current_dir(&dir)
        .args(["--approval", "host", "--base-url", &chat().await])
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped());
    let token = "0123456789abcdef".repeat(4);
    if ws {
        let mut file = fs::OpenOptions::new()
            .write(true)
            .create_new(true)
            .mode(0o600)
            .open(dir.join("key"))
            .unwrap();
        writeln!(file, "{token}").unwrap();
        cmd.args(["--listen", "ws://127.0.0.1:0", "--token-file", "key"]);
    }
    let mut child = cmd.spawn().unwrap();
    let mut err = BufReader::new(child.stderr.take().unwrap()).lines();
    let mut client = if ws {
        let banner = err.next_line().await.unwrap().unwrap();
        let addr = banner.strip_prefix("listening on ").unwrap();
        let request = || {
            let mut req = addr.into_client_request().unwrap();
            req.headers_mut()
                .insert("authorization", format!("Bearer {token}").parse().unwrap());
            req
        };
        for (name, value) in [
            ("origin", "null"),
            ("host", "localhost"),
            ("authorization", "Bearer invalid"),
        ] {
            let mut bad = request();
            bad.headers_mut().insert(name, value.parse().unwrap());
            assert!(connect_async(bad).await.is_err());
        }
        let (socket, _) = connect_async(request()).await.unwrap();
        assert!(connect_async(request()).await.is_err());
        Client::Ws(Box::new(socket))
    } else {
        Client::Pipes(
            child.stdin.take().unwrap(),
            BufReader::new(child.stdout.take().unwrap()).lines(),
        )
    };
    let mut frames = Vec::new();
    let mut sid = Value::Null;
    let mut seq = 0;
    let mut down = 0;
    loop {
        let mut v = client.recv().await;
        down += 1;
        assert_eq!(v["seq"], down);
        if down == 1 {
            sid = v["sid"].clone();
            assert_eq!(sid.as_str().unwrap().len(), 32);
        }
        assert_eq!(v["sid"], sid);
        let reply = match v["type"].as_str().unwrap() {
            "hello" => Some(json!({"type":"open","version":1})),
            "ping" => Some(json!({"type":"pong","reply_to":down})),
            "state" if v["phase"] == "idle" && frames.len() == 2 => {
                Some(json!({"type":"interrupt","turn_id":1}))
            }
            "state" if v["phase"] == "idle" && v["epoch"] == 0 => {
                Some(json!({"type":"input","epoch":0,"turn_id":null,"text":"drive"}))
            }
            "approval.request" if decision.is_none() => break,
            "event" if v["record"]["kind"] == "start" => break,
            "approval.request" => Some(
                json!({"type":"approve","epoch":v["epoch"],"turn_id":v["turn_id"],"request_id":v["request_id"],"allow":decision}),
            ),
            "state" if v["phase"] == "idle" => break,
            _ => None,
        };
        if let Some(mut cmd) = reply {
            seq += 1;
            cmd["sid"] = sid.clone();
            cmd["seq"] = json!(seq);
            client.send(cmd).await;
        }
        if v["type"] == "ping" {
            continue;
        }
        for key in ["sid", "seq", "request_id", "ttl_ms", "reply_to"] {
            v.as_object_mut().unwrap().remove(key);
        }
        if let Some(record) = v["record"].as_object_mut() {
            record.remove("t");
            record.remove("s");
        }
        frames.push(v);
    }
    assert!(
        frames
            .windows(2)
            .any(|w| w[0]["code"] == "stale_turn" && w[1]["type"] == "state")
    );
    if let Client::Ws(s) = &mut client {
        s.close(None).await.unwrap();
    }
    drop(client);
    assert!(child.wait().await.unwrap().success());
    if let Some(mut output) = child.stdout.take() {
        assert_eq!(output.read_to_end(&mut vec![]).await.unwrap(), 0);
    }
    let log = fs::read_dir(dir.join("runs"))
        .unwrap()
        .next()
        .unwrap()
        .unwrap()
        .path();
    let log = fs::read_to_string(log).unwrap();
    assert!(!log.contains("request_id") && !log.contains(&token));
    let records: Vec<Value> = log
        .lines()
        .map(|s| serde_json::from_str(s).unwrap())
        .collect();
    let started = records.iter().filter(|v| v["kind"] == "start").count();
    if decision == Some(true) {
        assert_eq!(started, 1);
        assert!(
            records
                .iter()
                .any(|v| v["kind"] == "hold" && v["stopped"]["confirmed"] == true)
        );
    } else {
        assert_eq!(started, 0);
        let status = if decision.is_none() {
            "withdrawn"
        } else {
            "denied"
        };
        assert!(
            records
                .iter()
                .any(|v| v["kind"] == "approval_end" && v["status"] == status)
        );
    }
    fs::remove_dir_all(dir).unwrap();
    frames
}

#[tokio::test]
async fn pipes_and_websocket_have_the_same_frames() {
    tokio::time::timeout(Duration::from_secs(10), async {
        for decision in [Some(false), None, Some(true)] {
            assert_eq!(replay(false, decision).await, replay(true, decision).await);
        }
    })
    .await
    .unwrap();
}
