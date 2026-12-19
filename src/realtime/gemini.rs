//! Gemini Live (`BidiGenerateContent`). Gemini's automatic activity detection
//! answers by itself when the person stops, before the loop could add a stop
//! note, so it is disabled, no activity signals are sent, and the loop's
//! loudness gate hears the person. The person's audio streams as
//! `realtimeInput` and belongs to the next turn (`TURN_INCLUDES_ALL_INPUT`);
//! notes go as `clientContent` without `turnComplete`, and an ask is a
//! `clientContent` with `turnComplete: true`, the only thing that starts a
//! turn. Tool results go back `SILENT`, so they do not start one either; the
//! tools are `NON_BLOCKING`, so a turn with tool calls still ends with
//! `turnComplete` and its calls run as one batch.
//!
//! Gemini echoes nothing of an ask, so the wire keeps the epochs of the asks
//! no turn has answered yet, oldest first, and gives each new turn the
//! oldest. An ask that never gets a turn makes later turns look older than
//! they are, never newer: they are dropped as stale, nothing stale runs.
//!
//! In steer mode the person's words come from `inputAudioTranscription`, for
//! stop words and the log: the text so far, until the turn it was input to
//! ends.

use std::collections::{HashMap, VecDeque};

use serde_json::{Map, Value, json};
use tokio_tungstenite::tungstenite::Message;

use super::{Dialect, Down, RATE, Up, Wire, unbase64};
use crate::model::Endpoint;
use crate::session;

pub const URL: &str = "wss://generativelanguage.googleapis.com/ws/google.ai.generativelanguage.v1beta.GenerativeService.BidiGenerateContent";
pub const MODEL: &str = "gemini-live-1";

pub struct GeminiWire {
    model: String,
    /// Merged into the setup.
    extra: Map<String, Value>,
    /// The server sent `setupComplete`.
    ready: bool,
    /// The epochs of the asks no turn has answered yet, oldest first.
    asked: VecDeque<u64>,
    /// The turn being received.
    turn: Option<Turn>,
    /// The last turn ended `interrupted`: a bare `turnComplete` next still
    /// belongs to it.
    interrupted: bool,
    /// Turns so far, for their ids.
    turns: u64,
    /// The name of each tool call, which its response repeats.
    names: HashMap<String, String>,
    /// What the person said since the last turn ended.
    heard: String,
}

struct Turn {
    id: String,
    said: String,
    calls: Vec<Value>,
    /// The server withdrew some of its calls.
    cancelled: bool,
}

impl GeminiWire {
    pub fn new(endpoint: &Endpoint) -> GeminiWire {
        GeminiWire {
            model: endpoint.model.clone(),
            extra: endpoint.extra.clone(),
            ready: false,
            asked: VecDeque::new(),
            turn: None,
            interrupted: false,
            turns: 0,
            names: HashMap::new(),
            heard: String::new(),
        }
    }

    /// The turn being received; a new one takes the oldest unanswered ask.
    /// A turn nobody asked for is never created, so the loop drops all of it.
    fn open(&mut self, downs: &mut Vec<Down>) -> &mut Turn {
        if self.turn.is_none() {
            self.turns += 1;
            let id = format!("turn-{}", self.turns);
            if let Some(epoch) = self.asked.pop_front() {
                let epoch = Some(epoch);
                downs.push(Down::Created {
                    id: id.clone(),
                    epoch,
                });
            }
            self.interrupted = false;
            self.turn = Some(Turn {
                id,
                said: String::new(),
                calls: Vec::new(),
                cancelled: false,
            });
        }
        self.turn.as_mut().expect("just opened")
    }

    /// End the turn being received, or an empty one, and the person's words
    /// it was the answer to.
    fn close(&mut self, status: &str, downs: &mut Vec<Down>) {
        if !self.heard.is_empty() {
            let text = std::mem::take(&mut self.heard);
            downs.push(Down::Transcript {
                text,
                is_final: true,
            });
        }
        self.open(downs);
        let turn = self.turn.take().expect("just opened");
        let status = if turn.cancelled { "cancelled" } else { status };
        downs.push(Down::Done {
            id: turn.id,
            status: status.into(),
            said: turn.said,
            calls: turn.calls,
        });
    }

    fn content(&mut self, content: &Value, downs: &mut Vec<Down>) {
        if let Some(text) = content["inputTranscription"]["text"].as_str() {
            self.heard.push_str(text);
            let text = self.heard.clone();
            downs.push(Down::Transcript {
                text,
                is_final: false,
            });
        }
        let parts = content["modelTurn"]["parts"]
            .as_array()
            .map_or(&[][..], Vec::as_slice);
        let heard = content["outputTranscription"]["text"].as_str();
        if !parts.is_empty() || heard.is_some() {
            let turn = self.open(downs);
            for part in parts.iter().filter(|p| p["thought"] != true) {
                let data = &part["inlineData"];
                let audio = data["mimeType"]
                    .as_str()
                    .is_some_and(|m| m.starts_with("audio/pcm"));
                if let Some(pcm) = data["data"].as_str().filter(|_| audio).and_then(unbase64) {
                    let id = turn.id.clone();
                    downs.push(Down::Audio { id, pcm });
                }
                turn.said.push_str(part["text"].as_str().unwrap_or(""));
            }
            turn.said.push_str(heard.unwrap_or(""));
        }
        if content["interrupted"] == true {
            self.close("interrupted", downs);
            self.interrupted = true;
        }
        if content["turnComplete"] == true {
            let tail = self.turn.is_none() && std::mem::take(&mut self.interrupted);
            if !tail {
                self.close("completed", downs);
            }
        }
    }

    fn tool_call(&mut self, call: &Value, downs: &mut Vec<Down>) {
        let calls = call["functionCalls"]
            .as_array()
            .map_or(&[][..], Vec::as_slice);
        for f in calls {
            let (id, name) = (f["id"].as_str().unwrap_or(""), f["name"].as_str());
            self.names.insert(id.into(), name.unwrap_or("").into());
        }
        let turn = self.open(downs);
        turn.calls.extend(calls.iter().map(|f| {
            let args = f.get("args").cloned().unwrap_or_else(|| json!({}));
            json!({"id": f["id"], "type": "function", "function": {"name": f["name"], "arguments": args.to_string()}})
        }));
    }

    /// The server withdrew calls of the turn being received: the turn ends
    /// `cancelled`, so none of its calls run.
    fn cancel(&mut self, ids: &Value) {
        let ids = ids.as_array().map_or(&[][..], Vec::as_slice);
        if let Some(turn) = &mut self.turn {
            let before = turn.calls.len();
            turn.calls.retain(|c| !ids.contains(&c["id"]));
            turn.cancelled |= turn.calls.len() < before;
        }
    }
}

impl Wire for GeminiWire {
    const DIALECT: Dialect = Dialect {
        key_header: "x-goog-api-key",
        key_prefix: "",
        model_in_url: false,
        reserved: &[
            "model",
            "generationConfig",
            "systemInstruction",
            "tools",
            "realtimeInputConfig",
        ],
        server_vad: false,
    };

    /// One `setup`: the prompt and tools, audio out, the model's transcript
    /// (and with `transcribe` the person's), and no automatic activity
    /// detection, so that only the loop's asks start a turn.
    fn configure(&mut self, prompt: &str, tools: &[Value], transcribe: bool) -> Vec<Message> {
        let declarations: Vec<Value> = tools.iter().map(declaration).collect();
        let mut setup = json!({
            "model": format!("models/{}", self.model),
            "generationConfig": {"responseModalities": ["AUDIO"]},
            "systemInstruction": {"parts": [{"text": prompt}]},
            "tools": [{"functionDeclarations": declarations}],
            "realtimeInputConfig": {
                "automaticActivityDetection": {"disabled": true},
                "turnCoverage": "TURN_INCLUDES_ALL_INPUT",
            },
            "outputAudioTranscription": {},
        });
        if transcribe {
            setup["inputAudioTranscription"] = json!({});
        }
        setup.as_object_mut().unwrap().extend(self.extra.clone());
        vec![message(json!({"setup": setup}))]
    }

    fn ready(&self) -> bool {
        self.ready
    }

    fn encode(&mut self, up: Up) -> Vec<Message> {
        let event = match up {
            Up::Audio(pcm) => {
                let audio = json!({"data": session::base64(&pcm), "mimeType": format!("audio/pcm;rate={RATE}")});
                json!({"realtimeInput": {"audio": audio}})
            }
            Up::Ask { epoch } => {
                self.asked.push_back(epoch);
                json!({"clientContent": {"turnComplete": true}})
            }
            // Gemini has no cancel. The loop drops what is left of the turn,
            // and the next `clientContent` interrupts it.
            Up::Cancel(_) => return Vec::new(),
            Up::Note(note) => user(vec![json!({"text": note})]),
            Up::Output { call, said } => {
                let name = self.names.remove(&call).unwrap_or_default();
                let response = json!({"result": said, "scheduling": "SILENT"});
                json!({"toolResponse": {"functionResponses": [{"id": call, "name": name, "response": response}]}})
            }
            Up::Images(parts) => user(parts.iter().map(part).collect()),
        };
        vec![message(event)]
    }

    fn decode(&mut self, message: &Message) -> Vec<Down> {
        let text = match message {
            Message::Text(text) => Some(text.as_str()),
            Message::Binary(bytes) => std::str::from_utf8(bytes).ok(),
            Message::Close(Some(frame)) => {
                let why = format!(
                    "closed: {} {}",
                    u16::from(frame.code),
                    frame.reason.as_str()
                );
                return vec![Down::Error(why)];
            }
            _ => return Vec::new(),
        };
        let Some(event) = text.and_then(|t| serde_json::from_str::<Value>(t).ok()) else {
            return vec![Down::Error("an event is not JSON".into())];
        };
        let mut downs = Vec::new();
        self.ready |= event.get("setupComplete").is_some();
        if let Some(content) = event.get("serverContent") {
            self.content(content, &mut downs);
        }
        if let Some(call) = event.get("toolCall") {
            self.tool_call(call, &mut downs);
        }
        if let Some(cancel) = event.get("toolCallCancellation") {
            self.cancel(&cancel["ids"]);
        }
        if let Some(away) = event.get("goAway") {
            let left = away["timeLeft"].as_str().unwrap_or("unknown");
            downs.push(Down::Error(format!("the server closes in {left}")));
        }
        downs
    }
}

/// A plain function as a Gemini function declaration. Gemini refuses an
/// object schema without properties, so a function without arguments has no
/// `parameters`.
fn declaration(f: &Value) -> Value {
    let mut d =
        json!({"name": f["name"], "description": f["description"], "behavior": "NON_BLOCKING"});
    let parameters = &f["parameters"];
    if parameters["properties"]
        .as_object()
        .is_some_and(|p| !p.is_empty())
    {
        d["parameters"] = parameters.clone();
    }
    d
}

fn message(event: Value) -> Message {
    Message::text(event.to_string())
}

/// Text or images into the context, without starting a turn.
fn user(parts: Vec<Value>) -> Value {
    json!({"clientContent": {"turns": [{"role": "user", "parts": parts}], "turnComplete": false}})
}

/// A chat content part (text, or an image as a data URL) as a Gemini part.
fn part(part: &Value) -> Value {
    let url = part["image_url"]["url"].as_str().unwrap_or("");
    match url
        .strip_prefix("data:")
        .and_then(|u| u.split_once(";base64,"))
    {
        Some((mime, data)) => json!({"inlineData": {"mimeType": mime, "data": data}}),
        None => json!({"text": part["text"].as_str().unwrap_or("")}),
    }
}
