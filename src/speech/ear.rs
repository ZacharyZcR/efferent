//! The ear: voice activity detection and recognition, one utterance at a time.

use std::collections::HashSet;
use std::path::Path;
use std::str::FromStr;
use std::sync::Arc;
use std::sync::mpsc::Receiver;
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use serde_json::json;
use sherpa_onnx::{
    OfflineModelConfig, OfflineParaformerModelConfig, OfflineRecognizer, OfflineRecognizerConfig,
    SileroVadModelConfig, SpeechSegment, VadModelConfig, VoiceActivityDetector,
};
use tokio::sync::mpsc;

use super::audio::{CHUNK, RATE};
use super::{Spoken, model};
use crate::log::Log;
use crate::session::{Heard, Utterance};

pub const VAD_MODEL: &str = "silero_vad_v5.onnx";
pub const ASR_DIR: &str = "sherpa-onnx-paraformer-zh-2023-09-14";

/// What the ear does with speech that overlaps the robot's own voice.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum BargeIn {
    /// Drop an utterance that reads like what the robot was saying.
    Filter,
    /// Drop everything heard while the robot speaks.
    Off,
    /// Keep everything (headset or directional microphone).
    On,
}

impl FromStr for BargeIn {
    type Err = String;
    fn from_str(s: &str) -> Result<Self, String> {
        match s {
            "filter" => Ok(BargeIn::Filter),
            "off" => Ok(BargeIn::Off),
            "on" => Ok(BargeIn::On),
            _ => Err("expected filter, off or on".into()),
        }
    }
}

#[derive(Debug, Clone)]
pub struct EarConfig {
    /// Seconds of silence that end an utterance.
    pub silence: f32,
    /// Send `Heard::Onset` as soon as voice starts.
    pub hold_on_onset: bool,
    pub barge_in: BargeIn,
}

impl Default for EarConfig {
    fn default() -> Self {
        EarConfig {
            silence: 0.4,
            hold_on_onset: false,
            barge_in: BargeIn::Filter,
        }
    }
}

pub struct Ear {
    vad: VoiceActivityDetector,
    asr: OfflineRecognizer,
    config: EarConfig,
    spoken: Spoken,
    log: Arc<Log>,
    /// Samples heard so far, and when the latest one arrived.
    total: i64,
    last: Instant,
    in_voice: bool,
    onset_sent: bool,
}

impl Ear {
    pub fn new(
        models: &Path,
        config: EarConfig,
        spoken: Spoken,
        log: Arc<Log>,
    ) -> Result<Ear, String> {
        let vad = VadModelConfig {
            silero_vad: SileroVadModelConfig {
                model: Some(model(models, VAD_MODEL)?),
                // 0.5 clipped the first syllable of a second utterance
                // ("不对…" heard as "对…") in a continuous stream.
                threshold: 0.4,
                min_silence_duration: config.silence,
                min_speech_duration: 0.15,
                window_size: CHUNK as i32,
                max_speech_duration: 10.0,
            },
            sample_rate: RATE,
            num_threads: 1,
            ..VadModelConfig::default()
        };
        let vad = VoiceActivityDetector::create(&vad, 30.0).ok_or("cannot load the VAD model")?;
        let asr = OfflineRecognizerConfig {
            model_config: OfflineModelConfig {
                paraformer: OfflineParaformerModelConfig {
                    model: Some(model(models, &format!("{ASR_DIR}/model.int8.onnx"))?),
                },
                tokens: Some(model(models, &format!("{ASR_DIR}/tokens.txt"))?),
                num_threads: 2,
                ..OfflineModelConfig::default()
            },
            ..OfflineRecognizerConfig::default()
        };
        let asr = OfflineRecognizer::create(&asr).ok_or("cannot load the recognition model")?;
        Ok(Ear {
            vad,
            asr,
            config,
            spoken,
            log,
            total: 0,
            last: Instant::now(),
            in_voice: false,
            onset_sent: false,
        })
    }

    /// Hear 16 kHz mono samples whose last sample arrived at `at`.
    pub fn hear(&mut self, samples: &[f32], at: Instant) -> Vec<Heard> {
        self.total += samples.len() as i64;
        self.last = at;
        self.vad.accept_waveform(samples);
        let mut heard = Vec::new();
        if self.vad.detected() && !self.in_voice {
            self.in_voice = true;
            let robot_quiet = self.config.barge_in == BargeIn::On || !self.spoken.busy(at);
            if self.config.hold_on_onset && robot_quiet {
                self.onset_sent = true;
                heard.push(Heard::Onset { detected: at });
            }
        }
        self.drain(&mut heard);
        heard
    }

    /// The audio ended: close an utterance still open.
    pub fn finish(&mut self, at: Instant) -> Vec<Heard> {
        self.last = at;
        self.vad.flush();
        let mut heard = Vec::new();
        self.drain(&mut heard);
        if self.onset_sent {
            // The flush found nothing to close; the onset still needs its end.
            self.onset_sent = false;
            heard.push(Heard::Said(Utterance::default()));
        }
        heard
    }

    fn drain(&mut self, heard: &mut Vec<Heard>) {
        while let Some(segment) = self.vad.front() {
            self.vad.pop();
            heard.extend(self.recognise(&segment));
            self.in_voice = false;
            self.onset_sent = false;
        }
    }

    fn recognise(&self, segment: &SpeechSegment) -> Option<Heard> {
        let started = self.time(segment.start());
        let ended = self.time(segment.start() + i64::from(segment.n()));
        let asked = Instant::now();
        let stream = self.asr.create_stream();
        stream.accept_waveform(RATE, segment.samples());
        self.asr.decode(&stream);
        let text = stream
            .get_result()
            .map(|r| r.text.trim().to_string())
            .unwrap_or_default();
        let dropped = if self.onset_sent {
            None // an onset was sent for this utterance; it must be closed
        } else {
            self.drop_reason(&text, started, ended)
        };
        let log = &self.log;
        log.event(
            "heard",
            json!({
                "text": text,
                "speech_start": log.at(started),
                "speech_end": log.at(ended),
                "endpoint": log.at(self.last),
                "asr_ms": asked.elapsed().as_millis() as u64,
                "dropped": dropped,
            }),
        );
        if dropped.is_some() {
            return None;
        }
        Some(Heard::Said(Utterance {
            text,
            started: Some(started),
            ended: Some(ended),
        }))
    }

    fn drop_reason(&self, text: &str, started: Instant, ended: Instant) -> Option<&'static str> {
        if text.is_empty() {
            return Some("no words");
        }
        let robot = self.spoken.during(started, ended);
        if robot.is_empty() {
            return None;
        }
        match self.config.barge_in {
            BargeIn::On => None,
            BargeIn::Off => Some("robot speaking"),
            BargeIn::Filter => robot
                .iter()
                .any(|said| echo_like(text, said))
                .then_some("echo"),
        }
    }

    /// When sample `n` arrived.
    fn time(&self, n: i64) -> Instant {
        let behind = Duration::from_secs_f64((self.total - n).max(0) as f64 / f64::from(RATE));
        self.last.checked_sub(behind).unwrap_or(self.last)
    }
}

/// Whether `heard` reads like the robot's own `said`: most of its letters and
/// characters occur in what the robot said.
pub fn echo_like(heard: &str, said: &str) -> bool {
    let said: HashSet<char> = said
        .chars()
        .filter(|c| c.is_alphanumeric())
        .flat_map(char::to_lowercase)
        .collect();
    let heard: Vec<char> = heard
        .chars()
        .filter(|c| c.is_alphanumeric())
        .flat_map(char::to_lowercase)
        .collect();
    let common = heard.iter().filter(|c| said.contains(c)).count();
    !heard.is_empty() && common * 10 >= heard.len() * 6
}

/// Run the ear on its own thread until the audio ends or the session stops
/// listening.
pub fn spawn(mut ear: Ear, audio: Receiver<Vec<f32>>, said: mpsc::Sender<Heard>) -> JoinHandle<()> {
    thread::spawn(move || {
        while let Ok(chunk) = audio.recv() {
            for heard in ear.hear(&chunk, Instant::now()) {
                if said.blocking_send(heard).is_err() {
                    return;
                }
            }
        }
        for heard in ear.finish(Instant::now()) {
            let _ = said.blocking_send(heard);
        }
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn echo_is_judged_by_shared_characters() {
        assert!(echo_like("好的我去拿苹果", "好的，我去拿苹果。"));
        assert!(echo_like("我去那苹果", "好的，我去拿苹果。")); // one misheard character
        assert!(!echo_like("不对拿橘子", "好的，我去拿苹果。"));
        assert!(!echo_like("停下", "好的，我去拿苹果。"));
        assert!(!echo_like("", "好的"));
        assert!(echo_like("OK", "ok."));
    }

    #[test]
    fn barge_in_parses() {
        assert_eq!("filter".parse::<BargeIn>(), Ok(BargeIn::Filter));
        assert!("maybe".parse::<BargeIn>().is_err());
    }
}
