//! Model side. A model driver takes the conversation and the tool list and
//! returns one assistant message; the session drops the future to abandon a
//! turn. `Chat` is the driver for any OpenAI-compatible chat completions API;
//! DeepSeek is one configuration of it.

use std::fmt;
use std::future::Future;
use std::path::Path;
use std::time::Duration;

use serde_json::{Value, json};

use crate::Error;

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
pub struct Key(String);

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

/// Where and how to reach an OpenAI-compatible chat completions API.
#[derive(Debug)]
pub struct Endpoint {
    /// Base URL; `/chat/completions` is appended.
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
}

pub struct Chat {
    http: reqwest::Client,
    url: String,
    endpoint: Endpoint,
}

/// Request body fields the driver owns; `extra` may not set them.
const RESERVED: &[&str] = &["model", "messages", "tools", "stream"];

impl Chat {
    pub fn new(endpoint: Endpoint) -> Result<Chat, Error> {
        check(&endpoint)?;
        let http = reqwest::Client::builder()
            .redirect(reqwest::redirect::Policy::none())
            .connect_timeout(Duration::from_secs(10))
            .timeout(Duration::from_secs(90))
            .build()
            .map_err(|_| Error::new("cannot build the HTTP client"))?;
        Ok(Chat {
            http,
            url: format!(
                "{}/chat/completions",
                endpoint.base_url.trim_end_matches('/')
            ),
            endpoint,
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
        for (name, value) in &self.endpoint.headers {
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
        let reply: Value = response
            .json()
            .await
            .map_err(|_| Error::new("model: reply is not JSON"))?;
        kept(&reply["choices"][0]["message"], &self.endpoint.keep)
    }
}

/// A key only goes over https, or plain http to this machine. `extra` cannot
/// replace what the driver sends.
fn check(endpoint: &Endpoint) -> Result<(), Error> {
    let url = reqwest::Url::parse(&endpoint.base_url)
        .map_err(|_| Error::new("model: base URL is not a URL"))?;
    let host = url.host_str().unwrap_or("");
    let ip = host.trim_start_matches('[').trim_end_matches(']');
    let loopback = host == "localhost"
        || ip
            .parse::<std::net::IpAddr>()
            .is_ok_and(|ip| ip.is_loopback());
    let plain = match url.scheme() {
        "https" => false,
        "http" => true,
        _ => return Err(Error::new("model: base URL must be http or https")),
    };
    if plain && !loopback && endpoint.key.is_some() {
        return Err(Error::new(
            "model: a key is only sent over https, or over http to localhost",
        ));
    }
    if let Some(field) = RESERVED.iter().find(|f| endpoint.extra.contains_key(**f)) {
        return Err(Error::new(format!("model: extra cannot set `{field}`")));
    }
    Ok(())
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
        let ok = |url: &str, key| check(&Endpoint::openai(url, "m", key)).is_ok();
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
        assert!(check(&deepseek).is_err());
    }

    #[test]
    fn extra_cannot_replace_what_the_driver_sends() {
        for field in ["model", "messages", "tools", "stream"] {
            let mut endpoint = Endpoint::openai("https://example.com", "m", None);
            endpoint.extra.insert(field.into(), json!(true));
            assert!(check(&endpoint).unwrap_err().to_string().contains(field));
        }
        let mut endpoint = Endpoint::openai("https://example.com", "m", None);
        endpoint.extra.insert("temperature".into(), json!(0.2));
        assert!(check(&endpoint).is_ok());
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
}
