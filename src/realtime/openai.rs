//! The OpenAI Realtime API. Its server voice activity detection interrupts a
//! response but never creates one (`create_response: false`); the loop asks
//! with `response.create`, tagged with the epoch in `response.metadata`,
//! which the server echoes in `response.created`.

use serde_json::{Map, Value, json};
use tokio_tungstenite::tungstenite::Message;

use super::{Dialect, Down, RATE, Up, Wire, unbase64};
use crate::model::Endpoint;
use crate::session;

pub const URL: &str = "wss://api.openai.com/v1/realtime";
pub const MODEL: &str = "gpt-realtime";

pub struct OpenAiWire {
    /// Merged into the session.
    extra: Map<String, Value>,
}

impl OpenAiWire {
    pub fn new(endpoint: &Endpoint) -> OpenAiWire {
        OpenAiWire {
            extra: endpoint.extra.clone(),
        }
    }
}

impl Wire for OpenAiWire {
    const DIALECT: Dialect = Dialect {
        key_header: "authorization",
        key_prefix: "Bearer ",
        model_in_url: true,
        reserved: &[
            "type",
            "model",
            "instructions",
            "tools",
            "tool_choice",
            "audio",
            "output_modalities",
        ],
        server_vad: true,
    };

    /// One `session.update`: the prompt and tool table, PCM audio both ways,
    /// and server voice activity detection that interrupts the model but
    /// leaves asking it again to the loop.
    fn configure(&mut self, prompt: &str, tools: &[Value]) -> Vec<Message> {
        let tools: Vec<Value> = tools
            .iter()
            .map(|f| json!({"type": "function", "name": f["name"], "description": f["description"], "parameters": f["parameters"]}))
            .collect();
        let format = json!({"type": "audio/pcm", "rate": RATE});
        let mut session = json!({
            "type": "realtime",
            "instructions": prompt,
            "output_modalities": ["audio"],
            "audio": {
                "input": {
                    "format": format,
                    "turn_detection": {"type": "server_vad", "create_response": false, "interrupt_response": true},
                },
                "output": {"format": format},
            },
            "tools": tools,
            "tool_choice": "auto",
        });
        session.as_object_mut().unwrap().extend(self.extra.clone());
        vec![message(
            json!({"type": "session.update", "session": session}),
        )]
    }

    fn encode(&mut self, up: Up) -> Vec<Message> {
        let event = match up {
            Up::Audio(pcm) => {
                json!({"type": "input_audio_buffer.append", "audio": session::base64(&pcm)})
            }
            Up::Ask { epoch } => {
                json!({"type": "response.create", "response": {"metadata": {"epoch": epoch.to_string()}}})
            }
            Up::Cancel(None) => json!({"type": "response.cancel"}),
            Up::Cancel(Some(id)) => json!({"type": "response.cancel", "response_id": id}),
            Up::Note(note) => user(vec![input_text(&note)]),
            Up::Output { call, said } => {
                json!({"type": "conversation.item.create", "item": {"type": "function_call_output", "call_id": call, "output": said}})
            }
            Up::Images(parts) => user(parts.iter().map(input_part).collect()),
        };
        vec![message(event)]
    }

    fn decode(&mut self, message: &Message) -> Vec<Down> {
        let Message::Text(text) = message else {
            return Vec::new();
        };
        match serde_json::from_str(text.as_str()) {
            Ok(event) => down(&event).into_iter().collect(),
            Err(_) => vec![Down::Error("an event is not JSON".into())],
        }
    }
}

fn down(event: &Value) -> Option<Down> {
    let string = |v: &Value| v.as_str().map(String::from);
    let response = &event["response"];
    Some(match event["type"].as_str()? {
        "input_audio_buffer.speech_started" => Down::SpeechStarted {
            audio_start_ms: event["audio_start_ms"].as_u64(),
        },
        "input_audio_buffer.committed" => Down::Committed {
            item: string(&event["item_id"]),
        },
        "response.created" => Down::Created {
            id: string(&response["id"])?,
            epoch: response["metadata"]["epoch"]
                .as_str()
                .and_then(|e| e.parse().ok()),
        },
        "response.output_audio.delta" | "response.audio.delta" => Down::Audio {
            id: string(&event["response_id"])?,
            pcm: event["delta"].as_str().and_then(unbase64)?,
        },
        "response.done" => done(response),
        "error" => Down::Error(
            event["error"]["message"]
                .as_str()
                .unwrap_or("unknown")
                .into(),
        ),
        _ => return None,
    })
}

/// A finished response: its function calls in chat format, and its transcript.
fn done(response: &Value) -> Down {
    let output = response["output"].as_array().map_or(&[][..], Vec::as_slice);
    let calls = output
        .iter()
        .filter(|o| o["type"] == "function_call")
        .map(|o| json!({"id": o["call_id"], "type": "function", "function": {"name": o["name"], "arguments": o["arguments"]}}))
        .collect();
    let said: Vec<&str> = output
        .iter()
        .flat_map(|o| o["content"].as_array().into_iter().flatten())
        .filter_map(|c| c["transcript"].as_str().or(c["text"].as_str()))
        .collect();
    Down::Done {
        id: response["id"].as_str().unwrap_or("").into(),
        status: response["status"].as_str().unwrap_or("missing").into(),
        said: said.join(" "),
        calls,
    }
}

fn message(event: Value) -> Message {
    Message::text(event.to_string())
}

fn user(content: Vec<Value>) -> Value {
    json!({"type": "conversation.item.create", "item": {"type": "message", "role": "user", "content": content}})
}

fn input_text(said: &str) -> Value {
    json!({"type": "input_text", "text": said})
}

/// A chat content part (text, or an image as a data URL) as realtime input.
fn input_part(part: &Value) -> Value {
    match part["type"].as_str() {
        Some("image_url") => json!({"type": "input_image", "image_url": part["image_url"]["url"]}),
        _ => input_text(part["text"].as_str().unwrap_or("")),
    }
}
