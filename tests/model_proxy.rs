//! A model endpoint on loopback is reached directly even when the environment
//! names a proxy. This sets process-wide proxy variables, so it is the only
//! test in this binary.

use std::sync::Arc;
use std::sync::atomic::{AtomicUsize, Ordering};

use efferent::model::{Endpoint, Key, Messages, Model};
use serde_json::json;
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::net::TcpListener;

/// Counts connections and closes them at once.
async fn trap() -> (String, Arc<AtomicUsize>) {
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let url = format!("http://{}", listener.local_addr().unwrap());
    let hits = Arc::new(AtomicUsize::new(0));
    let counted = hits.clone();
    tokio::spawn(async move {
        while let Ok((socket, _)) = listener.accept().await {
            counted.fetch_add(1, Ordering::SeqCst);
            drop(socket);
        }
    });
    (url, hits)
}

/// Answers one request with a finished Messages reply.
async fn messages_api() -> String {
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let base = format!("http://{}", listener.local_addr().unwrap());
    tokio::spawn(async move {
        let (mut socket, _) = listener.accept().await.unwrap();
        let mut buf = Vec::new();
        let mut chunk = [0u8; 4096];
        while !complete(&buf) {
            let n = socket.read(&mut chunk).await.unwrap_or(0);
            if n == 0 {
                return;
            }
            buf.extend_from_slice(&chunk[..n]);
        }
        let body = json!({"type": "message", "role": "assistant", "stop_reason": "end_turn",
            "content": [{"type": "text", "text": "direct"}]})
        .to_string();
        let head = format!(
            "HTTP/1.1 200 OK\r\ncontent-type: application/json\r\ncontent-length: {}\r\nconnection: close\r\n\r\n",
            body.len()
        );
        let _ = socket.write_all(head.as_bytes()).await;
        let _ = socket.write_all(body.as_bytes()).await;
    });
    base
}

/// Whether `buf` holds a whole request: its head and `content-length` bytes of body.
fn complete(buf: &[u8]) -> bool {
    let text = String::from_utf8_lossy(buf);
    let Some(end) = text.find("\r\n\r\n") else {
        return false;
    };
    let length: usize = text[..end]
        .lines()
        .find_map(|l| {
            l.to_ascii_lowercase()
                .strip_prefix("content-length:")
                .map(|v| v.trim().parse().unwrap_or(0))
        })
        .unwrap_or(0);
    buf.len() >= end + 4 + length
}

#[tokio::test]
async fn a_loopback_model_ignores_proxy_variables() {
    let (proxy, hits) = trap().await;
    // SAFETY: the only test in this binary, and no other thread reads the environment.
    unsafe {
        for var in [
            "HTTP_PROXY",
            "http_proxy",
            "HTTPS_PROXY",
            "https_proxy",
            "ALL_PROXY",
            "all_proxy",
        ] {
            std::env::set_var(var, &proxy);
        }
        std::env::remove_var("NO_PROXY");
        std::env::remove_var("no_proxy");
        std::env::set_var("EFFERENT_TEST_ANTHROPIC_KEY", "sk-ant-test");
    }
    let base = messages_api().await;

    // A default client goes through the proxy: the trap works.
    let through = reqwest::Client::new().get(&base).send().await;
    assert!(through.is_err());
    assert_eq!(
        hits.load(Ordering::SeqCst),
        1,
        "the default client used the proxy"
    );

    let mut endpoint =
        Endpoint::anthropic(Some(Key::from_env("EFFERENT_TEST_ANTHROPIC_KEY").unwrap()));
    endpoint.base_url = base;
    let model = Messages::new(endpoint).unwrap();
    let reply = model
        .complete(&[json!({"role": "user", "content": "hi"})], &json!([]))
        .await
        .unwrap();
    assert_eq!(reply["content"], "direct");
    assert_eq!(
        hits.load(Ordering::SeqCst),
        1,
        "the key never went to the proxy"
    );
}
