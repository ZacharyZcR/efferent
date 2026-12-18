//! Model side. A model driver takes the conversation and the tool list and
//! returns one assistant message; the session drops the future to abandon a
//! turn. `Chat` is the driver for any OpenAI-compatible chat completions API;
//! DeepSeek is one configuration of it. `Messages` is the driver for the
//! Anthropic Messages API; it converts to and from the OpenAI format at the
//! wire, so the session sees one conversation format.

use std::fmt;
use std::future::Future;
use std::path::Path;
use std::sync::Arc;
use std::time::Duration;

use serde_json::{Value, json};

use crate::Error;
use crate::robot::clip;

/// The AI side of the runtime. Messages and the reply use the OpenAI chat
/// format (`role`, `content`, `tool_calls`, `tool_call_id`).
pub trait Model: Send + Sync + 'static {
    /// For the session log.
    fn name(&self) -> &str;
    /// One completion. Must be cancel-safe: dropping the future abandons it.
    fn complete(
        &self,
        messages: &[Value],
        tools: &Value,
    ) -> impl Future<Output = Result<Value, Error>> + Send;
}

/// An API key. It is never printed: `Debug` shows a placeholder and errors
/// never include it.
pub struct Key(pub(crate) String);

impl fmt::Debug for Key {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("Key(<redacted>)")
    }
}

impl Key {
    /// Read `provider.key` from a pi-style auth.json once, at startup.
    pub fn from_auth_file(path: &Path, provider: &str) -> Result<Key, Error> {
        let missing = || Error::new(format!("no {provider} key in {}", path.display()));
        let text = std::fs::read_to_string(path).map_err(|_| missing())?;
        let auth: Value = serde_json::from_str(&text).map_err(|_| missing())?;
        let key = auth[provider]["key"]
            .as_str()
            .filter(|k| !k.is_empty())
            .ok_or_else(missing)?;
        Ok(Key(key.to_string()))
    }

    /// Read a key from an environment variable.
    pub fn from_env(var: &str) -> Result<Key, Error> {
        std::env::var(var)
            .ok()
            .filter(|k| !k.is_empty())
            .map(Key)
            .ok_or_else(|| Error::new(format!("{var} is not set")))
    }
}

/// Where and how to reach a model API.
#[derive(Debug)]
pub struct Endpoint {
    /// Base URL; the driver's path (`/chat/completions`, `/v1/messages`) is appended.
    pub base_url: String,
    pub model: String,
    /// `None` for servers without auth (a local vLLM).
    pub key: Option<Key>,
    /// Extra request headers. Never logged.
    pub headers: Vec<(String, String)>,
    /// Merged into every request body (e.g. `reasoning_effort`).
    pub extra: serde_json::Map<String, Value>,
    /// Reply fields besides `content` and `tool_calls` that go back into the
    /// conversation.
    pub keep: Vec<String>,
}

impl Endpoint {
    pub fn openai(base_url: &str, model: &str, key: Option<Key>) -> Endpoint {
        Endpoint {
            base_url: base_url.into(),
            model: model.into(),
            key,
            headers: Vec::new(),
            extra: serde_json::Map::new(),
            keep: Vec::new(),
        }
    }

    /// DeepSeek V4.1 Flash, thinking at low effort. Its reasoning has to go
    /// back with the tool calls it led to.
    pub fn deepseek(key: Key) -> Endpoint {
        let mut endpoint =
            Endpoint::openai("https://api.deepseek.com", "deepseek-flash", Some(key));
        endpoint
            .extra
            .insert("reasoning_effort".into(), json!("low"));
        endpoint.keep.push("reasoning_content".into());
        endpoint
    }

    /// The Anthropic Messages API.
    pub fn anthropic(key: Option<Key>) -> Endpoint {
        Endpoint::openai("https://api.anthropic.com", "claude-opus-5-5", key)
    }
}

/// What an API fixes: where requests go, which header carries the key, and
/// the body fields the driver owns (`extra` may not set them).
struct Wire {
    path: &'static str,
    key_header: &'static str,
    reserved: &'static [&'static str],
}

const CHAT: Wire = Wire {
    path: "/chat/completions",
    key_header: "authorization",
    reserved: &["model", "messages", "tools", "stream"],
};

const MESSAGES: Wire = Wire {
    path: "/v1/messages",
    key_header: "x-api-key",
    reserved: &["model", "messages", "tools", "stream", "system"],
};

/// Check the endpoint and build its HTTP client and request URL.
fn connect(endpoint: &Endpoint, wire: &Wire) -> Result<(reqwest::Client, String), Error> {
    let loopback = check(endpoint, wire)?;
    let mut builder = reqwest::Client::builder()
        .redirect(reqwest::redirect::Policy::none())
        .connect_timeout(Duration::from_secs(10))
        .timeout(Duration::from_secs(90));
    if loopback {
        builder = builder.no_proxy();
    }
    let http = builder
        .build()
        .map_err(|_| Error::new("cannot build the HTTP client"))?;
    let url = format!("{}{}", endpoint.base_url.trim_end_matches('/'), wire.path);
    Ok((http, url))
}

/// Send one request with the endpoint's extra headers; the reply body as JSON.
async fn send(mut request: reqwest::RequestBuilder, endpoint: &Endpoint) -> Result<Value, Error> {
    for (name, value) in &endpoint.headers {
        request = request.header(name, value);
    }
    let response = request
        .send()
        .await
        .map_err(|e| Error::network("model", &e))?;
    let status = response.status();
    if !status.is_success() {
        return Err(Error::new(format!("model: HTTP {}", status.as_u16())));
    }
    response
        .json()
        .await
        .map_err(|_| Error::new("model: reply is not JSON"))
}

#[derive(Clone)]
pub struct Chat {
    http: reqwest::Client,
    url: String,
    endpoint: Arc<Endpoint>,
}

impl Chat {
    pub fn new(endpoint: Endpoint) -> Result<Chat, Error> {
        let (http, url) = connect(&endpoint, &CHAT)?;
        Ok(Chat {
            http,
            url,
            endpoint: Arc::new(endpoint),
        })
    }
}

impl Model for Chat {
    fn name(&self) -> &str {
        &self.endpoint.model
    }

    async fn complete(&self, messages: &[Value], tools: &Value) -> Result<Value, Error> {
        let mut body = json!({
            "model": self.endpoint.model,
            "messages": messages,
            "tools": tools,
            "max_tokens": 4000,
        });
        body.as_object_mut()
            .unwrap()
            .extend(self.endpoint.extra.clone());
        let mut request = self.http.post(&self.url).json(&body);
        if let Some(key) = &self.endpoint.key {
            request = request.bearer_auth(&key.0);
        }
        let reply = send(request, &self.endpoint).await?;
        message(&reply, &self.endpoint.keep)
    }
}

/// The Messages API version this driver speaks.
const ANTHROPIC_VERSION: &str = "2026-10-21";

/// The field of an assistant message that keeps its Anthropic content blocks
/// as they came, so thinking blocks and tool inputs go back unchanged.
const BLOCKS: &str = "anthropic_content";

#[derive(Clone)]
pub struct Messages {
    http: reqwest::Client,
    url: String,
    endpoint: Arc<Endpoint>,
}

impl Messages {
    pub fn new(endpoint: Endpoint) -> Result<Messages, Error> {
        let (http, url) = connect(&endpoint, &MESSAGES)?;
        Ok(Messages {
            http,
            url,
            endpoint: Arc::new(endpoint),
        })
    }
}

impl Model for Messages {
    fn name(&self) -> &str {
        &self.endpoint.model
    }

    async fn complete(&self, messages: &[Value], tools: &Value) -> Result<Value, Error> {
        let (system, turns) = anthropic_turns(messages);
        let mut body = json!({
            "model": self.endpoint.model,
            "messages": turns,
            "tools": anthropic_tools(tools),
            "max_tokens": 16000,
        });
        if !system.is_empty() {
            body["system"] = system.into();
        }
        body.as_object_mut()
            .unwrap()
            .extend(self.endpoint.extra.clone());
        let mut request = self
            .http
            .post(&self.url)
            .header("anthropic-version", ANTHROPIC_VERSION)
            .json(&body);
        if let Some(key) = &self.endpoint.key {
            let mut value = reqwest::header::HeaderValue::from_str(&key.0)
                .map_err(|_| Error::new("model: the key is not a valid header value"))?;
            value.set_sensitive(true);
            request = request.header("x-api-key", value);
        }
        let reply = send(request, &self.endpoint).await?;
        from_anthropic(&reply)
    }
}

/// The driver picked on the command line.
#[derive(Clone)]
pub enum Api {
    Chat(Chat),
    Messages(Messages),
}

impl Model for Api {
    fn name(&self) -> &str {
        match self {
            Api::Chat(m) => m.name(),
            Api::Messages(m) => m.name(),
        }
    }

    async fn complete(&self, messages: &[Value], tools: &Value) -> Result<Value, Error> {
        match self {
            Api::Chat(m) => m.complete(messages, tools).await,
            Api::Messages(m) => m.complete(messages, tools).await,
        }
    }
}

/// The conversation as Anthropic `system` text and turns. Tool results become
/// `tool_result` blocks, and consecutive messages of one role merge into one
/// turn, so the results lead the user turn after the calls.
fn anthropic_turns(messages: &[Value]) -> (String, Vec<Value>) {
    let mut system = Vec::new();
    let mut turns: Vec<Value> = Vec::new();
    for m in messages {
        let (role, blocks) = match m["role"].as_str() {
            Some("system") => {
                system.push(m["content"].as_str().unwrap_or(""));
                continue;
            }
            Some("assistant") => ("assistant", assistant_blocks(m)),
            Some("tool") => (
                "user",
                vec![
                    json!({"type": "tool_result", "tool_use_id": m["tool_call_id"], "content": m["content"]}),
                ],
            ),
            _ => ("user", user_blocks(&m["content"])),
        };
        match turns.last_mut() {
            Some(last) if last["role"] == role => {
                last["content"].as_array_mut().unwrap().extend(blocks);
            }
            _ if blocks.is_empty() => {}
            _ => turns.push(json!({"role": role, "content": blocks})),
        }
    }
    (system.join("\n\n"), turns)
}

/// An assistant message as content blocks: the kept blocks of a Messages
/// reply, or else its text and tool calls.
fn assistant_blocks(message: &Value) -> Vec<Value> {
    if let Some(blocks) = message[BLOCKS].as_array() {
        return blocks.clone();
    }
    let text = message["content"]
        .as_str()
        .filter(|t| !t.is_empty())
        .map(|t| json!({"type": "text", "text": t}));
    let calls = message["tool_calls"].as_array().into_iter().flatten().map(|c| {
        let input = serde_json::from_str::<Value>(c["function"]["arguments"].as_str().unwrap_or(""))
            .unwrap_or_else(|_| json!({}));
        json!({"type": "tool_use", "id": c["id"], "name": c["function"]["name"], "input": input})
    });
    text.into_iter().chain(calls).collect()
}

fn user_blocks(content: &Value) -> Vec<Value> {
    match content {
        Value::String(text) => vec![json!({"type": "text", "text": text})],
        Value::Array(parts) => parts.iter().map(user_part).collect(),
        _ => Vec::new(),
    }
}

/// A content part as a block; an `image_url` data URL becomes a base64 image.
/// Text parts have the same shape in both formats.
fn user_part(part: &Value) -> Value {
    if part["type"] != "image_url" {
        return part.clone();
    }
    let url = part["image_url"]["url"].as_str().unwrap_or("");
    match url
        .strip_prefix("data:")
        .and_then(|u| u.split_once(";base64,"))
    {
        Some((media_type, data)) => json!({"type": "image",
            "source": {"type": "base64", "media_type": media_type, "data": data}}),
        None => json!({"type": "image", "source": {"type": "url", "url": url}}),
    }
}

fn anthropic_tools(tools: &Value) -> Vec<Value> {
    tools
        .as_array()
        .into_iter()
        .flatten()
        .map(|t| {
            let f = &t["function"];
            json!({"name": f["name"], "description": f["description"], "input_schema": f["parameters"]})
        })
        .collect()
}

/// A Messages reply that finished normally, as an assistant message in the
/// OpenAI format with its blocks kept. A truncated, refused or malformed reply
/// is refused as a whole, so none of its tool calls can run.
fn from_anthropic(reply: &Value) -> Result<Value, Error> {
    if reply["type"] != "message" {
        return Err(Error::new("model: the provider reported an error"));
    }
    match reply["stop_reason"].as_str() {
        Some("end_turn" | "tool_use" | "stop_sequence") => {}
        other => {
            return Err(Error::new(format!(
                "model: reply incomplete (stop_reason {}); nothing in it ran",
                clip(other.unwrap_or("missing"), 40)
            )));
        }
    }
    let blocks = reply["content"]
        .as_array()
        .ok_or_else(|| Error::new("model: reply has no content"))?;
    let mut text = String::new();
    let mut calls = Vec::new();
    for block in blocks {
        match block["type"].as_str() {
            Some("text") => text.push_str(block["text"].as_str().unwrap_or("")),
            Some("tool_use") => calls.push(tool_call(block)?),
            _ => {}
        }
    }
    let mut message = json!({"role": "assistant", "content": Some(text).filter(|t| !t.is_empty())});
    message[BLOCKS] = blocks.clone().into();
    if !calls.is_empty() {
        message["tool_calls"] = calls.into();
    }
    Ok(message)
}

fn tool_call(block: &Value) -> Result<Value, Error> {
    match (block["id"].as_str(), block["name"].as_str()) {
        (Some(id), Some(name)) if block["input"].is_object() => {
            Ok(json!({"id": id, "type": "function",
            "function": {"name": name, "arguments": block["input"].to_string()}}))
        }
        _ => Err(Error::new(
            "model: malformed tool_use; nothing in the reply ran",
        )),
    }
}

pub(crate) fn is_auth_header(name: &str) -> bool {
    let lower = name.to_ascii_lowercase();
    matches!(
        lower.as_str(),
        "authorization" | "proxy-authorization" | "x-api-key" | "api-key" | "cookie"
    ) || lower.ends_with("-api-key")
        || lower.ends_with("-token")
}

/// Whether `url` points at this machine.
pub(crate) fn loopback(url: &reqwest::Url) -> bool {
    let host = url.host_str().unwrap_or("");
    let ip = host.trim_start_matches('[').trim_end_matches(']');
    host == "localhost"
        || ip
            .parse::<std::net::IpAddr>()
            .is_ok_and(|ip| ip.is_loopback())
}

/// Keys and credential headers only go over https, or plain http to this machine.
/// `extra` cannot replace what the driver sends. Returns whether the endpoint is loopback.
fn check(endpoint: &Endpoint, wire: &Wire) -> Result<bool, Error> {
    let url = reqwest::Url::parse(&endpoint.base_url)
        .map_err(|_| Error::new("model: base URL is not a URL"))?;
    let loopback = loopback(&url);
    let plain = match url.scheme() {
        "https" => false,
        "http" => true,
        _ => return Err(Error::new("model: base URL must be http or https")),
    };
    let has_secret =
        endpoint.key.is_some() || endpoint.headers.iter().any(|(n, _)| is_auth_header(n));
    if plain && !loopback && has_secret {
        return Err(Error::new(
            "model: a key or credential header is only sent over https, or over http to localhost",
        ));
    }
    if endpoint.key.is_some()
        && endpoint
            .headers
            .iter()
            .any(|(n, _)| n.eq_ignore_ascii_case(wire.key_header))
    {
        return Err(Error::new(format!(
            "model: cannot set both a key and a {} header",
            wire.key_header
        )));
    }
    if let Some(field) = wire
        .reserved
        .iter()
        .find(|f| endpoint.extra.contains_key(**f))
    {
        return Err(Error::new(format!("model: extra cannot set `{field}`")));
    }
    Ok(loopback)
}

/// The assistant message of a reply that finished normally. A truncated,
/// filtered or failed reply is refused as a whole, so none of its tool calls
/// can run.
fn message(reply: &Value, keep: &[String]) -> Result<Value, Error> {
    let choice = &reply["choices"][0];
    if !reply["error"].is_null() || !choice["error"].is_null() {
        return Err(Error::new("model: the provider reported an error"));
    }
    match choice["finish_reason"].as_str() {
        Some("stop" | "tool_calls") => kept(&choice["message"], keep),
        other => Err(Error::new(format!(
            "model: reply incomplete (finish_reason {}); nothing in it ran",
            clip(other.unwrap_or("missing"), 40)
        ))),
    }
}

/// Keep only what goes back into the conversation.
fn kept(message: &Value, keep: &[String]) -> Result<Value, Error> {
    if !message.is_object() {
        return Err(Error::new("model: reply has no message"));
    }
    let mut kept = json!({"role": "assistant", "content": message["content"]});
    for field in keep.iter().map(String::as_str).chain(["tool_calls"]) {
        if !message[field].is_null() {
            kept[field] = message[field].clone();
        }
    }
    Ok(kept)
}

/// An abandoned turn can leave tool calls without results, which the API
/// rejects. Answer each one with a placeholder right after its own results.
pub fn repair(messages: &mut Vec<Value>) {
    let mut i = 0;
    while i < messages.len() {
        let calls: Vec<String> = messages[i]["tool_calls"]
            .as_array()
            .map(|cs| {
                cs.iter()
                    .filter_map(|c| c["id"].as_str().map(String::from))
                    .collect()
            })
            .unwrap_or_default();
        let mut end = i + 1;
        while end < messages.len() && messages[end]["role"] == "tool" {
            end += 1;
        }
        let answered: Vec<&str> = messages[i + 1..end]
            .iter()
            .filter_map(|m| m["tool_call_id"].as_str())
            .collect();
        let missing: Vec<Value> = calls
            .iter()
            .filter(|id| !answered.contains(&id.as_str()))
            .map(|id| json!({"role": "tool", "tool_call_id": id, "content": "abandoned: a newer event arrived before this ran"}))
            .collect();
        let added = missing.len();
        messages.splice(end..end, missing);
        i = end + added;
    }
}

/// A model API server on loopback for tests: each request gets the next
/// reply.
#[cfg(test)]
pub(crate) mod fake_api {
    use std::sync::{Arc, Mutex};

    use serde_json::Value;
    use tokio::io::{AsyncReadExt, AsyncWriteExt};
    use tokio::net::{TcpListener, TcpStream};

    pub async fn serve(replies: Vec<Value>) -> String {
        record(replies.into_iter().map(|r| (200, r.to_string())).collect())
            .await
            .0
    }

    /// Like `serve`, each reply with its status and raw body; also returns
    /// the requests as they arrive (head and body as text).
    pub async fn record(replies: Vec<(u16, String)>) -> (String, Arc<Mutex<Vec<String>>>) {
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let base = format!("http://{}", listener.local_addr().unwrap());
        let requests = Arc::new(Mutex::new(Vec::new()));
        let seen = requests.clone();
        tokio::spawn(async move {
            for (status, body) in replies {
                let Ok((mut socket, _)) = listener.accept().await else {
                    return;
                };
                let request = read_request(&mut socket).await;
                seen.lock().unwrap().push(request);
                let head = format!(
                    "HTTP/1.1 {status} X\r\ncontent-type: application/json\r\ncontent-length: {}\r\nconnection: close\r\n\r\n",
                    body.len()
                );
                let _ = socket.write_all(head.as_bytes()).await;
                let _ = socket.write_all(body.as_bytes()).await;
            }
        });
        (base, requests)
    }

    pub async fn read_request(socket: &mut TcpStream) -> String {
        let mut buf = Vec::new();
        let mut chunk = [0u8; 4096];
        while let Ok(n) = socket.read(&mut chunk).await {
            if n == 0 {
                break;
            }
            buf.extend_from_slice(&chunk[..n]);
            let text = String::from_utf8_lossy(&buf);
            if let Some(end) = text.find("\r\n\r\n") {
                let length = text[..end]
                    .lines()
                    .find_map(|l| {
                        l.to_ascii_lowercase()
                            .strip_prefix("content-length:")
                            .map(|v| v.trim().parse::<usize>().unwrap_or(0))
                    })
                    .unwrap_or(0);
                if buf.len() >= end + 4 + length {
                    break;
                }
            }
        }
        String::from_utf8_lossy(&buf).into_owned()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_key_never_shows_in_debug_output() {
        let key = Key("sk-secret".into());
        assert!(!format!("{key:?}").contains("sk-secret"));
    }

    #[test]
    fn a_missing_key_error_does_not_echo_the_file() {
        let path = std::env::temp_dir().join(format!("efferent-auth-{}", std::process::id()));
        std::fs::write(&path, r#"{"other": {"key": "sk-other-secret"}}"#).unwrap();
        let err = Key::from_auth_file(&path, "deepseek").unwrap_err();
        assert!(!err.to_string().contains("sk-other-secret"));
        std::fs::remove_file(path).unwrap();
    }

    #[test]
    fn only_listed_fields_go_back_into_the_conversation() {
        let message = json!({"role": "assistant", "content": "ok", "reasoning": "r",
            "reasoning_content": "rc", "refusal": null, "tool_calls": [{"id": "a"}]});
        let generic = kept(&message, &[]).unwrap();
        assert_eq!(
            generic,
            json!({"role": "assistant", "content": "ok", "tool_calls": [{"id": "a"}]})
        );
        let deepseek = kept(&message, &Endpoint::deepseek(Key("k".into())).keep).unwrap();
        assert_eq!(deepseek["reasoning_content"], "rc");
        assert!(deepseek.get("reasoning").is_none());
        assert!(kept(&Value::Null, &[]).is_err());
    }

    #[test]
    fn a_key_is_only_sent_over_https_or_to_this_machine() {
        let key = || Some(Key("k".into()));
        let ok = |url: &str, key| check(&Endpoint::openai(url, "m", key), &CHAT).is_ok();
        assert!(ok("https://api.deepseek.com", key()));
        for local in [
            "http://127.0.0.1:8000/v1",
            "http://localhost:8000",
            "http://[::1]:8000",
        ] {
            assert!(ok(local, key()), "{local}");
        }
        assert!(!ok("http://api.deepseek.com", key()));
        assert!(!ok("http://10.1.1.5:8000/v1", key()));
        assert!(!ok("http://localhost.example.com", key()));
        assert!(!ok("ftp://127.0.0.1", key()));
        assert!(
            ok("http://10.1.1.5:8000/v1", None),
            "no key, nothing to leak"
        );
        let mut deepseek = Endpoint::deepseek(Key("k".into()));
        deepseek.base_url = "http://example.com".into();
        assert!(check(&deepseek, &CHAT).is_err());
    }

    #[test]
    fn auth_headers_require_https_or_loopback_and_cannot_duplicate_key() {
        for name in ["Authorization", "x-api-key", "api-key", "X-Auth-Token"] {
            let mut plain_remote = Endpoint::openai("http://10.1.1.5:8000/v1", "m", None);
            plain_remote.headers.push((name.into(), "secret".into()));
            assert!(
                check(&plain_remote, &CHAT).is_err(),
                "{name} must be refused over plain non-loopback HTTP"
            );

            let mut https = Endpoint::openai("https://api.example.com/v1", "m", None);
            https.headers.push((name.into(), "secret".into()));
            assert!(check(&https, &CHAT).is_ok(), "{name} over https");

            let mut local = Endpoint::openai("http://127.0.0.1:8000/v1", "m", None);
            local.headers.push((name.into(), "secret".into()));
            assert!(check(&local, &CHAT).is_ok(), "{name} over loopback");
        }
        // Non-credential headers remain allowed over plain HTTP.
        let mut benign = Endpoint::openai("http://10.1.1.5:8000/v1", "m", None);
        benign.headers.push(("X-Request-Id".into(), "123".into()));
        assert!(check(&benign, &CHAT).is_ok());

        // Cannot send both a bearer key and an Authorization header.
        let mut dup = Endpoint::openai("https://api.example.com/v1", "m", Some(Key("k".into())));
        dup.headers
            .push(("Authorization".into(), "Bearer other".into()));
        assert!(check(&dup, &CHAT).is_err());
    }

    #[test]
    fn extra_cannot_replace_what_the_driver_sends() {
        for field in ["model", "messages", "tools", "stream"] {
            let mut endpoint = Endpoint::openai("https://example.com", "m", None);
            endpoint.extra.insert(field.into(), json!(true));
            assert!(
                check(&endpoint, &CHAT)
                    .unwrap_err()
                    .to_string()
                    .contains(field)
            );
        }
        let mut endpoint = Endpoint::openai("https://example.com", "m", None);
        endpoint.extra.insert("temperature".into(), json!(0.2));
        assert!(check(&endpoint, &CHAT).is_ok());
    }

    fn pick_reply(finish: Value) -> Value {
        json!({"choices": [{"finish_reason": finish, "message": {"role": "assistant", "content": null,
            "tool_calls": [{"id": "c1", "type": "function", "function": {"name": "pick", "arguments": "{\"object\":\"apple\"}"}}]}}]})
    }

    #[test]
    fn only_a_finished_reply_reaches_the_session() {
        assert!(message(&pick_reply(json!("tool_calls")), &[]).is_ok());
        assert!(message(&pick_reply(json!("stop")), &[]).is_ok());
        for finish in [
            json!("length"),
            json!("content_filter"),
            json!("function_call"),
            Value::Null,
        ] {
            let err = message(&pick_reply(finish.clone()), &[]).unwrap_err();
            assert!(err.to_string().contains("incomplete"), "{finish}: {err}");
        }
        let mut with_error = pick_reply(json!("tool_calls"));
        with_error["error"] = json!({"message": "overloaded"});
        assert!(message(&with_error, &[]).is_err());
        let mut choice_error = pick_reply(json!("tool_calls"));
        choice_error["choices"][0]["error"] = json!({"message": "upstream failed"});
        assert!(message(&choice_error, &[]).is_err());
        assert!(message(&json!({"error": {"message": "overloaded"}}), &[]).is_err());
    }

    #[tokio::test]
    async fn chat_refuses_a_truncated_or_failed_reply() {
        let replies = vec![
            pick_reply(json!("length")),
            pick_reply(json!("content_filter")),
            json!({"error": {"message": "overloaded", "code": 529}}),
            pick_reply(json!("tool_calls")),
        ];
        let base = fake_api::serve(replies).await;
        let chat = Chat::new(Endpoint::openai(&base, "m", None)).unwrap();
        for _ in 0..3 {
            assert!(chat.complete(&[], &json!([])).await.is_err());
        }
        let ok = chat.complete(&[], &json!([])).await.unwrap();
        assert_eq!(ok["tool_calls"][0]["id"], "c1");
    }

    #[test]
    fn repair_answers_dangling_calls_in_place() {
        let call = |id: &str| json!({"id": id, "type": "function", "function": {"name": "find", "arguments": "{}"}});
        let mut messages = vec![
            json!({"role": "system", "content": "s"}),
            json!({"role": "assistant", "content": null, "tool_calls": [call("a"), call("b")]}),
            json!({"role": "tool", "tool_call_id": "a", "content": "ok"}),
            json!({"role": "user", "content": "the person spoke"}),
        ];
        repair(&mut messages);
        let roles: Vec<&str> = messages
            .iter()
            .map(|m| m["role"].as_str().unwrap())
            .collect();
        assert_eq!(roles, ["system", "assistant", "tool", "tool", "user"]);
        assert_eq!(messages[3]["tool_call_id"], "b");
        let before = messages.clone();
        repair(&mut messages);
        assert_eq!(messages, before, "repair is idempotent");
    }

    // --- Messages (Anthropic) ---

    /// Split a recorded request into its lower-cased head and JSON body.
    fn parts(request: &str) -> (String, Value) {
        let (head, body) = request.split_once("\r\n\r\n").unwrap();
        (
            head.to_ascii_lowercase(),
            serde_json::from_str(body).unwrap(),
        )
    }

    fn anthropic_at(base_url: &str, key: Option<Key>) -> Endpoint {
        let mut endpoint = Endpoint::anthropic(key);
        endpoint.base_url = base_url.into();
        endpoint
    }

    fn anthropic_reply(stop: Value, content: Value) -> Value {
        json!({"id": "msg_1", "type": "message", "role": "assistant", "stop_reason": stop, "content": content})
    }

    #[test]
    fn the_conversation_converts_to_anthropic_turns() {
        let kept = json!([
            {"type": "thinking", "thinking": "", "signature": "sig"},
            {"type": "text", "text": "Looking."},
            {"type": "tool_use", "id": "t1", "name": "look", "input": {"camera": "head"}},
            {"type": "tool_use", "id": "t2", "name": "state", "input": {}},
        ]);
        let messages = vec![
            json!({"role": "system", "content": "be careful"}),
            json!({"role": "user", "content": "what do you see"}),
            json!({"role": "assistant", "content": "Looking.", "tool_calls": [], "anthropic_content": kept}),
            json!({"role": "tool", "tool_call_id": "t1", "content": "image attached below"}),
            json!({"role": "tool", "tool_call_id": "t2", "content": "{}"}),
            json!({"role": "user", "content": [
                {"type": "text", "text": "head"},
                {"type": "image_url", "image_url": {"url": "data:image/jpeg;base64,AAAA"}},
            ]}),
            json!({"role": "user", "content": "[person] stop"}),
            json!({"role": "assistant", "content": "ok", "tool_calls": [
                {"id": "c3", "type": "function", "function": {"name": "hold", "arguments": ""}}]}),
            json!({"role": "tool", "tool_call_id": "c3", "content": "held"}),
        ];
        let (system, turns) = anthropic_turns(&messages);
        assert_eq!(system, "be careful");
        assert_eq!(
            turns,
            vec![
                json!({"role": "user", "content": [{"type": "text", "text": "what do you see"}]}),
                json!({"role": "assistant", "content": kept}),
                json!({"role": "user", "content": [
                    {"type": "tool_result", "tool_use_id": "t1", "content": "image attached below"},
                    {"type": "tool_result", "tool_use_id": "t2", "content": "{}"},
                    {"type": "text", "text": "head"},
                    {"type": "image", "source": {"type": "base64", "media_type": "image/jpeg", "data": "AAAA"}},
                    {"type": "text", "text": "[person] stop"},
                ]}),
                json!({"role": "assistant", "content": [
                    {"type": "text", "text": "ok"},
                    {"type": "tool_use", "id": "c3", "name": "hold", "input": {}},
                ]}),
                json!({"role": "user", "content": [
                    {"type": "tool_result", "tool_use_id": "c3", "content": "held"}]}),
            ]
        );
        let tools = anthropic_tools(&crate::pack::g1d_supermarket::tools::tools());
        let look = tools.iter().find(|t| t["name"] == "look").unwrap();
        assert_eq!(look["input_schema"]["required"], json!(["camera"]));
        assert!(look["description"].as_str().unwrap().contains("picture"));
    }

    #[test]
    fn a_messages_reply_keeps_its_batch_in_order_or_is_refused_whole() {
        let content = json!([
            {"type": "thinking", "thinking": "", "signature": "sig"},
            {"type": "text", "text": "On it. "},
            {"type": "tool_use", "id": "t1", "name": "say", "input": {"text": "ok"}},
            {"type": "text", "text": "Going."},
            {"type": "tool_use", "id": "t2", "name": "pick", "input": {"object": "apple"}},
        ]);
        let message = from_anthropic(&anthropic_reply(json!("tool_use"), content.clone())).unwrap();
        assert_eq!(message["role"], "assistant");
        assert_eq!(message["content"], "On it. Going.");
        assert_eq!(message["anthropic_content"], content);
        let calls = message["tool_calls"].as_array().unwrap();
        assert_eq!(calls.len(), 2);
        assert_eq!(calls[0]["id"], "t1");
        assert_eq!(calls[1]["function"]["name"], "pick");
        let args: Value =
            serde_json::from_str(calls[1]["function"]["arguments"].as_str().unwrap()).unwrap();
        assert_eq!(args, json!({"object": "apple"}));

        let text = from_anthropic(&anthropic_reply(
            json!("end_turn"),
            json!([{"type": "text", "text": "done"}]),
        ))
        .unwrap();
        assert_eq!(text["content"], "done");
        assert!(text["tool_calls"].is_null());

        for stop in [
            json!("max_tokens"),
            json!("refusal"),
            json!("pause_turn"),
            json!("model_context_window_exceeded"),
            Value::Null,
        ] {
            let err = from_anthropic(&anthropic_reply(stop.clone(), content.clone())).unwrap_err();
            assert!(err.to_string().contains("incomplete"), "{stop}: {err}");
        }
        let error = json!({"type": "error", "error": {"type": "overloaded_error", "message": "x"}});
        assert!(from_anthropic(&error).is_err());
        for bad in [
            json!({"type": "tool_use", "name": "pick", "input": {}}),
            json!({"type": "tool_use", "id": "t", "input": {}}),
            json!({"type": "tool_use", "id": "t", "name": "pick", "input": "{}"}),
        ] {
            let content =
                json!([{"type": "tool_use", "id": "ok", "name": "say", "input": {}}, bad]);
            let err = from_anthropic(&anthropic_reply(json!("tool_use"), content)).unwrap_err();
            assert!(err.to_string().contains("malformed"), "{err}");
        }
        assert!(
            from_anthropic(&json!({"type": "message", "stop_reason": "end_turn"})).is_err(),
            "no content"
        );
    }

    #[tokio::test]
    async fn messages_speaks_the_wire_format_and_refuses_failed_replies() {
        let ok = anthropic_reply(
            json!("tool_use"),
            json!([{"type": "tool_use", "id": "t1", "name": "hold", "input": {}}]),
        );
        let (base, requests) = fake_api::record(vec![
            (200, ok.to_string()),
            (
                529,
                r#"{"type":"error","error":{"type":"overloaded_error","message":"busy"}}"#.into(),
            ),
            (200, r#"{"type":"message","content":[{"type":"te"#.into()),
            (
                200,
                anthropic_reply(json!("max_tokens"), ok["content"].clone()).to_string(),
            ),
        ])
        .await;
        let mut endpoint = Endpoint::anthropic(Some(Key("sk-ant-test".into())));
        endpoint.base_url = format!("{base}/");
        endpoint.model = "claude-test".into();
        endpoint
            .headers
            .push(("anthropic-beta".into(), "some-beta".into()));
        endpoint.extra.insert("max_tokens".into(), json!(512));
        let model = Messages::new(endpoint).unwrap();
        let tools = crate::pack::g1d_supermarket::tools::tools();
        let conversation = [
            json!({"role": "system", "content": "sys"}),
            json!({"role": "user", "content": "hi"}),
        ];
        let reply = model.complete(&conversation, &tools).await.unwrap();
        assert_eq!(reply["tool_calls"][0]["id"], "t1");

        let (head, body) = parts(&requests.lock().unwrap()[0]);
        assert!(head.starts_with("post /v1/messages http/1.1"), "{head}");
        assert!(head.contains("\r\nx-api-key: sk-ant-test"), "{head}");
        assert!(head.contains(&format!("\r\nanthropic-version: {ANTHROPIC_VERSION}")));
        assert!(head.contains("\r\nanthropic-beta: some-beta"));
        assert!(!head.contains("authorization"), "no bearer header");
        assert_eq!(body["model"], "claude-test");
        assert_eq!(body["system"], "sys");
        assert_eq!(body["max_tokens"], 512, "extra may set max_tokens");
        assert_eq!(
            body["messages"],
            json!([{"role": "user", "content": [{"type": "text", "text": "hi"}]}])
        );
        assert_eq!(
            body["tools"].as_array().unwrap().len(),
            tools.as_array().unwrap().len()
        );
        assert!(body["tools"][0]["input_schema"]["type"] == "object");

        for expected in ["HTTP 529", "not JSON", "incomplete"] {
            let err = model.complete(&conversation, &tools).await.unwrap_err();
            assert!(err.to_string().contains(expected), "{expected}: {err}");
            assert!(!err.to_string().contains("sk-ant-test"));
        }
    }

    #[tokio::test]
    async fn dropping_a_messages_request_closes_the_connection() {
        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let base = format!("http://{}", listener.local_addr().unwrap());
        let (got, request_in) = tokio::sync::oneshot::channel();
        let server = tokio::spawn(async move {
            let (mut socket, _) = listener.accept().await.unwrap();
            fake_api::read_request(&mut socket).await;
            got.send(()).unwrap();
            // never answer; wait for the client to hang up
            let mut byte = [0u8; 1];
            let closed = tokio::time::timeout(
                Duration::from_secs(2),
                tokio::io::AsyncReadExt::read(&mut socket, &mut byte),
            )
            .await;
            let again = tokio::time::timeout(Duration::from_millis(300), listener.accept()).await;
            (closed.is_ok(), again.is_err())
        });
        let model = Messages::new(anthropic_at(&base, None)).unwrap();
        let conversation = [json!({"role": "user", "content": "hi"})];
        let tools = json!([]);
        let turn = model.complete(&conversation, &tools);
        tokio::select! {
            _ = turn => panic!("the server never answers"),
            _ = request_in => {}
        }
        // `turn` is dropped here, as the session drops an abandoned turn.
        let (closed, no_retry) = tokio::time::timeout(Duration::from_secs(5), server)
            .await
            .unwrap()
            .unwrap();
        assert!(closed, "the connection closes when the turn is dropped");
        assert!(no_retry, "nothing retries after the drop");
    }

    #[test]
    fn messages_keys_only_go_over_https_or_to_this_machine() {
        let key = || Some(Key("k".into()));
        let ok = |url: &str, key| check(&anthropic_at(url, key), &MESSAGES).is_ok();
        assert!(ok("https://api.anthropic.com", key()));
        for local in [
            "http://127.0.0.1:8080",
            "http://localhost:8080",
            "http://[::1]:8080",
        ] {
            assert!(ok(local, key()), "{local}");
        }
        assert!(!ok("http://api.anthropic.com", key()));
        assert!(!ok("http://10.1.1.5:8080", key()));
        assert!(ok("http://10.1.1.5:8080", None), "no key, nothing to leak");
        for name in ["x-api-key", "Authorization", "X-Auth-Token"] {
            let mut remote = anthropic_at("http://10.1.1.5:8080", None);
            remote.headers.push((name.into(), "secret".into()));
            assert!(check(&remote, &MESSAGES).is_err(), "{name} over plain http");
        }
        let mut dup = Endpoint::anthropic(key());
        dup.headers.push(("X-Api-Key".into(), "other".into()));
        assert!(
            check(&dup, &MESSAGES)
                .unwrap_err()
                .to_string()
                .contains("x-api-key")
        );
        for field in ["model", "messages", "tools", "stream", "system"] {
            let mut endpoint = Endpoint::anthropic(None);
            endpoint.extra.insert(field.into(), json!(true));
            assert!(
                check(&endpoint, &MESSAGES)
                    .unwrap_err()
                    .to_string()
                    .contains(field)
            );
        }
        let mut endpoint = Endpoint::anthropic(None);
        endpoint.extra.insert("max_tokens".into(), json!(1024));
        assert!(check(&endpoint, &MESSAGES).is_ok());
    }

    /// The whole loop on the built-in simulator: the model drives the base,
    /// the person says stop, the base brakes and the model hears about it.
    #[tokio::test]
    async fn a_messages_model_drives_the_sim_and_is_interrupted() {
        use crate::approval::Approver;
        use crate::runner::Runner;
        use crate::session::{Ctx, Heard, Session};
        use crate::sim::SimRobot;

        let first = json!([
            {"type": "thinking", "thinking": "", "signature": "sig-1"},
            {"type": "text", "text": "Driving."},
            {"type": "tool_use", "id": "toolu_say", "name": "say", "input": {"text": "on my way"}},
            {"type": "tool_use", "id": "toolu_drive", "name": "drive", "input": {"forward_m": 0.5, "turn_deg": 0}},
        ]);
        let (base, requests) = fake_api::record(vec![
            (
                200,
                anthropic_reply(json!("tool_use"), first.clone()).to_string(),
            ),
            (
                200,
                anthropic_reply(
                    json!("end_turn"),
                    json!([{"type": "text", "text": "Stopped."}]),
                )
                .to_string(),
            ),
        ])
        .await;
        let model = Messages::new(anthropic_at(&base, Some(Key("k".into())))).unwrap();

        let sim = Arc::new(SimRobot::supermarket());
        let (events_tx, events_rx) = tokio::sync::mpsc::unbounded_channel();
        let runner = Arc::new(Runner::new(sim.clone(), events_tx));
        let log =
            std::env::temp_dir().join(format!("efferent-messages-{}.jsonl", std::process::id()));
        let ctx = Arc::new(Ctx::new(
            sim.clone(),
            runner,
            Approver::Off,
            crate::log::Log::create(&log).unwrap(),
        ));
        let (said, said_rx) = tokio::sync::mpsc::channel(4);
        let session =
            tokio::spawn(Session::new(ctx.clone(), Arc::new(model)).run(said_rx, events_rx));

        let until = async |what: &str| {
            for _ in 0..400 {
                if sim.commands().iter().any(|c| c.starts_with(what)) {
                    return;
                }
                tokio::time::sleep(Duration::from_millis(5)).await;
            }
            panic!("never saw {what:?} in {:?}", sim.commands());
        };
        said.send(Heard::typed("drive forward half a metre"))
            .await
            .unwrap();
        until("drive").await;
        said.send(Heard::typed("stop")).await.unwrap();
        until("cancel_goal").await;
        for _ in 0..400 {
            let last = ctx.messages.lock().unwrap().last().cloned().unwrap();
            if last["content"] == "Stopped." {
                break;
            }
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
        drop(said);
        tokio::time::timeout(Duration::from_secs(5), session)
            .await
            .unwrap()
            .unwrap();
        std::fs::remove_file(&log).unwrap();

        let commands = sim.commands();
        assert_eq!(commands.len(), 2, "{commands:?}");
        assert!(commands[0].starts_with("drive") && commands[1].starts_with("cancel_goal"));

        let requests = requests.lock().unwrap();
        assert_eq!(requests.len(), 2);
        let (_, replan) = parts(&requests[1]);
        assert!(
            replan["system"].as_str().unwrap().len() > 100,
            "the pack's prompt"
        );
        let turns = replan["messages"].as_array().unwrap();
        assert_eq!(turns.len(), 3, "{turns:?}");
        assert_eq!(
            turns[1],
            json!({"role": "assistant", "content": first}),
            "blocks go back unchanged"
        );
        let results = turns[2]["content"].as_array().unwrap();
        assert_eq!(results[0]["type"], "tool_result");
        assert_eq!(results[0]["tool_use_id"], "toolu_say");
        assert_eq!(results[1]["tool_use_id"], "toolu_drive");
        assert_eq!(results[2]["type"], "text");
        let note = results[2]["text"].as_str().unwrap();
        assert!(
            note.contains("stop") && note.contains("[runtime]"),
            "{note}"
        );
        let last = ctx.messages.lock().unwrap().last().cloned().unwrap();
        assert_eq!(last["content"], "Stopped.");
    }
}
