//! The mouth: speaks what the model says, and stops the moment it is told to.

use std::collections::VecDeque;
use std::path::{Path, PathBuf};
use std::process::Stdio;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use serde_json::json;
use sherpa_onnx::{
    GenerationConfig, OfflineTts, OfflineTtsConfig, OfflineTtsModelConfig,
    OfflineTtsVitsModelConfig,
};
use tokio::process::Command;
use tokio::sync::mpsc;

use super::model;
use crate::log::Log;
use crate::session::Voice;

pub const TTS_DIR: &str = "vits-melo-tts-zh_en";
/// How long the robot's voice may still reach the microphone after playback
/// ends (device buffers, room echo).
const ECHO_TAIL: Duration = Duration::from_millis(500);
const REMEMBERED: usize = 8;

/// What the robot said and when, shared between the mouth and the ear.
#[derive(Clone, Default)]
pub struct Spoken(Arc<Mutex<VecDeque<Speech>>>);

struct Speech {
    text: String,
    start: Instant,
    end: Option<Instant>,
}

/// Marks the speech as ended when dropped (finished or hushed).
pub struct Speaking(Spoken);

impl Drop for Speaking {
    fn drop(&mut self) {
        if let Some(last) = self.0.0.lock().unwrap().back_mut() {
            last.end.get_or_insert_with(Instant::now);
        }
    }
}

impl Spoken {
    pub fn begin(&self, text: &str, at: Instant) -> Speaking {
        let mut all = self.0.lock().unwrap();
        if all.len() == REMEMBERED {
            all.pop_front();
        }
        all.push_back(Speech {
            text: text.to_string(),
            start: at,
            end: None,
        });
        Speaking(self.clone())
    }

    /// Whether the robot's voice may be reaching the microphone at `at`.
    pub fn busy(&self, at: Instant) -> bool {
        self.0
            .lock()
            .unwrap()
            .iter()
            .any(|s| s.start <= at && s.end.is_none_or(|end| at <= end + ECHO_TAIL))
    }

    /// What the robot said during [`from`, `to`].
    pub fn during(&self, from: Instant, to: Instant) -> Vec<String> {
        self.0
            .lock()
            .unwrap()
            .iter()
            .filter(|s| s.start <= to && s.end.is_none_or(|end| from <= end + ECHO_TAIL))
            .map(|s| s.text.clone())
            .collect()
    }
}

pub struct Mouth {
    tts: Arc<OfflineTts>,
    /// Shell command that plays a wav file (its path is appended).
    player: Option<String>,
    /// Where each utterance is written as `say-N.wav`.
    dir: PathBuf,
    spoken: Spoken,
    log: Arc<Log>,
}

impl Mouth {
    pub fn new(
        models: &Path,
        player: Option<String>,
        dir: PathBuf,
        spoken: Spoken,
        log: Arc<Log>,
    ) -> Result<Mouth, String> {
        let m = |f: &str| model(models, &format!("{TTS_DIR}/{f}"));
        let config = OfflineTtsConfig {
            model: OfflineTtsModelConfig {
                vits: OfflineTtsVitsModelConfig {
                    model: Some(m("model.onnx")?),
                    lexicon: Some(m("lexicon.txt")?),
                    tokens: Some(m("tokens.txt")?),
                    dict_dir: Some(m("dict")?),
                    ..OfflineTtsVitsModelConfig::default()
                },
                num_threads: 2,
                ..OfflineTtsModelConfig::default()
            },
            rule_fsts: Some(
                ["date.fst", "number.fst", "phone.fst", "new_heteronym.fst"]
                    .iter()
                    .map(|f| m(f))
                    .collect::<Result<Vec<_>, _>>()?
                    .join(","),
            ),
            ..OfflineTtsConfig::default()
        };
        let tts = OfflineTts::create(&config).ok_or("cannot load the speech model")?;
        std::fs::create_dir_all(&dir).map_err(|e| format!("{}: {e}", dir.display()))?;
        Ok(Mouth {
            tts: Arc::new(tts),
            player,
            dir,
            spoken,
            log,
        })
    }

    /// Speak each `Say` in turn. `Hush` cuts the current one off and drops
    /// the queue.
    pub async fn run(self, mut voices: mpsc::UnboundedReceiver<Voice>) {
        let mut queue = VecDeque::new();
        let mut n = 0;
        loop {
            let text = match queue.pop_front() {
                Some(text) => text,
                None => match voices.recv().await {
                    Some(Voice::Say(text)) => text,
                    Some(Voice::Hush) => continue,
                    None => return,
                },
            };
            n += 1;
            let speaking = self.speak(text, n);
            tokio::pin!(speaking);
            loop {
                tokio::select! {
                    () = &mut speaking => break,
                    voice = voices.recv() => match voice {
                        Some(Voice::Say(text)) => queue.push_back(text),
                        Some(Voice::Hush) => {
                            queue.clear();
                            self.log.event("hushed", json!({"n": n}));
                            break;
                        }
                        None => return,
                    },
                }
            }
        }
    }

    /// Synthesise, save, then play (or, without a player, take as long as
    /// playing would). Dropping the future stops the player.
    async fn speak(&self, text: String, n: usize) {
        let asked = Instant::now();
        let tts = self.tts.clone();
        let line = text.clone();
        let audio = tokio::task::spawn_blocking(move || {
            tts.generate_with_config(
                &line,
                &GenerationConfig::default(),
                None::<fn(&[f32], f32) -> bool>,
            )
            .map(|a| (a.samples().to_vec(), a.sample_rate()))
        })
        .await;
        let Ok(Some((samples, rate))) = audio else {
            return self
                .log
                .event("error", json!({"error": "speech synthesis failed"}));
        };
        let wav = self.dir.join(format!("say-{n}.wav"));
        let saved = wav
            .to_str()
            .is_some_and(|p| sherpa_onnx::write(p, &samples, rate));
        let seconds = samples.len() as f64 / f64::from(rate);
        self.log.event(
            "speak",
            json!({
                "n": n, "text": text, "synth_ms": asked.elapsed().as_millis() as u64,
                "audio_s": (seconds * 100.0).round() / 100.0,
                "wav": saved.then(|| wav.display().to_string()),
            }),
        );
        let _speaking = self.spoken.begin(&text, Instant::now());
        match (&self.player, saved) {
            (Some(player), true) => {
                let child = Command::new("sh")
                    .arg("-c")
                    .arg(format!("exec {player} \"$1\""))
                    .arg("sh")
                    .arg(&wav)
                    .stdin(Stdio::null())
                    .stdout(Stdio::null())
                    .kill_on_drop(true)
                    .spawn();
                match child {
                    Ok(mut child) => {
                        let _ = child.wait().await;
                    }
                    Err(e) => self
                        .log
                        .event("error", json!({"error": format!("player: {e}")})),
                }
            }
            _ => tokio::time::sleep(Duration::from_secs_f64(seconds)).await,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn spoken_covers_the_echo_tail() {
        let spoken = Spoken::default();
        let t0 = Instant::now();
        let speaking = spoken.begin("好的", t0);
        assert!(spoken.busy(t0 + Duration::from_secs(5)), "still speaking");
        drop(speaking);
        let end = spoken.0.lock().unwrap()[0].end.unwrap();
        assert!(spoken.busy(end + ECHO_TAIL / 2));
        assert!(!spoken.busy(end + ECHO_TAIL * 2));
        assert_eq!(spoken.during(t0, end), vec!["好的".to_string()]);
        assert!(
            spoken
                .during(end + ECHO_TAIL * 2, end + ECHO_TAIL * 3)
                .is_empty()
        );
    }
}
