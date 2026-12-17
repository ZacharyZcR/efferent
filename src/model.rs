//! Model side: an OpenAI-compatible chat completions client with tools.

use std::fmt;
use std::path::Path;
use std::time::Duration;

use serde_json::{Value, json};

use crate::Error;

pub const DEEPSEEK_URL: &str = "https://api.deepseek.com/chat/completions";
/// DeepSeek V4.1 Flash.
pub const DEEPSEEK_MODEL: &str = "deepseek-flash";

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
}

pub struct Chat {
    http: reqwest::Client,
    url: String,
    model: String,
    key: Key,
}

impl Chat {
    pub fn new(url: &str, model: &str, key: Key) -> Result<Chat, Error> {
        let http = reqwest::Client::builder()
            .redirect(reqwest::redirect::Policy::none())
            .connect_timeout(Duration::from_secs(10))
            .timeout(Duration::from_secs(90))
            .build()
            .map_err(|_| Error::new("cannot build the HTTP client"))?;
        Ok(Chat {
            http,
            url: url.into(),
            model: model.into(),
            key,
        })
    }

    /// One completion. Returns the assistant message.
    pub async fn complete(&self, messages: &[Value], tools: &Value) -> Result<Value, Error> {
        let body = json!({
            "model": self.model,
            "messages": messages,
            "tools": tools,
            "reasoning_effort": "low",
            "max_tokens": 4000,
        });
        let response = self
            .http
            .post(&self.url)
            .bearer_auth(&self.key.0)
            .json(&body)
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
        let message = &reply["choices"][0]["message"];
        if !message.is_object() {
            return Err(Error::new("model: reply has no message"));
        }
        // Keep only what goes back into the conversation.
        let mut kept = json!({"role": "assistant", "content": message["content"]});
        for field in ["tool_calls", "reasoning_content"] {
            if !message[field].is_null() {
                kept[field] = message[field].clone();
            }
        }
        Ok(kept)
    }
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
