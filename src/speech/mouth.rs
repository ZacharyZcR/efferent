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

use super::audio::{self, RATE};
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
    pcm: Vec<f32>,
}

/// Marks the speech as ended when dropped (finished or hushed).
pub struct Speaking(Spoken);

impl Speaking {
    /// A prerecorded speaker has a known end on the recording clock.
    pub(super) fn until(self, end: Instant) {
        self.0.0.lock().unwrap().back_mut().unwrap().end = Some(end);
    }
}

impl Drop for Speaking {
    fn drop(&mut self) {
        if let Some(last) = self.0.0.lock().unwrap().back_mut() {
            let end = *last.end.get_or_insert_with(Instant::now);
            let played = end.duration_since(last.start).as_secs_f64() * f64::from(RATE);
            last.pcm.truncate(played.round() as usize);
        }
    }
}

impl Spoken {
    pub fn begin(&self, text: &str, at: Instant) -> Speaking {
        self.playback(text, at, Vec::new())
    }

    pub(super) fn playback(&self, text: &str, at: Instant, pcm: Vec<f32>) -> Speaking {
        let mut all = self.0.lock().unwrap();
        if all.len() == REMEMBERED {
            all.pop_front();
        }
        all.push_back(Speech {
            text: text.to_string(),
            start: at,
            end: None,
            pcm,
        });
        Speaking(self.clone())
    }

    /// Read only the samples due by this capture timestamp. A hush drops
    /// the playback guard and truncates the future part of the reference.
    pub(super) fn reference(&self, at: Instant, frame: &mut [f32]) {
        for line in self.0.lock().unwrap().iter() {
            let Some(elapsed) = at.checked_duration_since(line.start) else {
                continue;
            };
            let end = (elapsed.as_secs_f64() * f64::from(RATE)).round() as usize;
            let start = end.saturating_sub(frame.len());
            if start < line.pcm.len() {
                let src = &line.pcm[start..end.min(line.pcm.len())];
                let offset = frame.len().saturating_sub(end);
                frame[offset..offset + src.len()].copy_from_slice(src);
            }
        }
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
                num_threads: 4,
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
    pub async fn run(self, voices: mpsc::UnboundedReceiver<Voice>) {
        speak_each(voices, &self.log, |text, n| self.speak(text, n)).await;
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

        match (&self.player, saved) {
            (Some(player), true) => {
                let pcm = audio::resample(&samples, rate).unwrap_or_default();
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
                        let _speaking = self.spoken.playback(&text, Instant::now(), pcm);
                        let _ = child.wait().await;
                    }
                    Err(e) => self
                        .log
                        .event("error", json!({"error": format!("player: {e}")})),
                }
            }
            _ => {
                let _speaking = self.spoken.begin(&text, Instant::now());
                tokio::time::sleep(Duration::from_secs_f64(seconds)).await;
            }
        }
    }
}

/// Run `speak(text, n)` for each `Say` in turn. `Hush` drops the one in
/// progress (wherever it is: synthesising or playing) and the queue. A `Hush`
/// that arrives as speech ends still wins, so nothing queued before it starts.
async fn speak_each<F: Future<Output = ()>>(
    mut voices: mpsc::UnboundedReceiver<Voice>,
    log: &Log,
    speak: impl Fn(String, usize) -> F,
) {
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
        let speaking = speak(text, n);
        tokio::pin!(speaking);
        loop {
            tokio::select! {
                biased;
                voice = voices.recv() => match voice {
                    Some(Voice::Say(text)) => queue.push_back(text),
                    Some(Voice::Hush) => {
                        queue.clear();
                        log.event("hushed", json!({"n": n}));
                        break;
                    }
                    None => return,
                },
                () = &mut speaking => break,
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::{AtomicUsize, Ordering};
    use tokio::sync::Semaphore;

    /// Stands in for synthesis (a blocking thread that waits for a release)
    /// and playback (waits on `playing`), noting each step on a timeline.
    #[derive(Clone)]
    struct FakeTts {
        timeline: Arc<Mutex<Vec<String>>>,
        release: std::sync::mpsc::SyncSender<()>,
        released: Arc<Mutex<std::sync::mpsc::Receiver<()>>>,
        playing: Arc<Semaphore>,
        spoken: Spoken,
    }

    impl FakeTts {
        fn new() -> FakeTts {
            let (release, released) = std::sync::mpsc::sync_channel(16);
            FakeTts {
                timeline: Arc::default(),
                release,
                released: Arc::new(Mutex::new(released)),
                playing: Arc::new(Semaphore::new(0)),
                spoken: Spoken::default(),
            }
        }

        fn note(&self, line: String) {
            self.timeline.lock().unwrap().push(line);
        }

        fn timeline(&self) -> Vec<String> {
            self.timeline.lock().unwrap().clone()
        }

        async fn speak(self, text: String, n: usize) {
            self.note(format!("synth {n} {text}"));
            let tts = self.clone();
            let _ = tokio::task::spawn_blocking(move || {
                let _ = tts.released.lock().unwrap().recv();
                tts.note(format!("synth {n} done"));
            })
            .await;
            let _speaking = self
                .spoken
                .playback(&text, Instant::now(), vec![0.5; RATE as usize]);
            self.note(format!("play {n}"));
            self.playing.acquire().await.unwrap().forget();
            self.note(format!("done {n}"));
        }

        /// The mouth's loop over this fake, fed by the returned sender.
        fn mouth(&self) -> (mpsc::UnboundedSender<Voice>, tokio::task::JoinHandle<()>) {
            static N: AtomicUsize = AtomicUsize::new(0);
            let path = std::env::temp_dir().join(format!(
                "efferent-mouth-{}-{}.jsonl",
                std::process::id(),
                N.fetch_add(1, Ordering::Relaxed)
            ));
            let log = Log::create(&path).unwrap();
            let _ = std::fs::remove_file(&path);
            let (tx, rx) = mpsc::unbounded_channel();
            let tts = self.clone();
            let task = tokio::spawn(async move {
                speak_each(rx, &log, |text, n| tts.clone().speak(text, n)).await;
            });
            (tx, task)
        }

        async fn until(&self, line: &str) {
            while !self.timeline().iter().any(|l| l == line) {
                tokio::time::sleep(Duration::from_millis(1)).await;
            }
        }
    }

    async fn settle() {
        for _ in 0..50 {
            tokio::task::yield_now().await;
        }
    }

    #[tokio::test(flavor = "current_thread")]
    async fn a_hush_during_synthesis_drops_it_and_the_queue() {
        let tts = FakeTts::new();
        let (tx, mouth) = tts.mouth();
        let run = async {
            tx.send(Voice::Say("old".into())).unwrap();
            tx.send(Voice::Say("queued".into())).unwrap();
            tts.until("synth 1 old").await;
            tx.send(Voice::Hush).unwrap();
            settle().await;
            // The old synthesis finishes only after the hush.
            tts.release.send(()).unwrap();
            tts.until("synth 1 done").await;
            settle().await;
            tx.send(Voice::Say("new".into())).unwrap();
            tts.release.send(()).unwrap();
            tts.playing.add_permits(1);
            tts.until("done 2").await;
            drop(tx);
            mouth.await.unwrap();
        };
        tokio::time::timeout(Duration::from_secs(5), run)
            .await
            .expect("the mouth moved on");
        assert_eq!(
            tts.timeline(),
            [
                "synth 1 old",
                "synth 1 done",
                "synth 2 new",
                "synth 2 done",
                "play 2",
                "done 2"
            ]
        );
    }

    #[tokio::test(flavor = "current_thread")]
    async fn a_hush_during_playback_stops_it_and_drops_the_queue() {
        let tts = FakeTts::new();
        let (tx, mouth) = tts.mouth();
        let run = async {
            tts.release.send(()).unwrap();
            tx.send(Voice::Say("old".into())).unwrap();
            tts.until("play 1").await;
            let at = tts.spoken.0.lock().unwrap()[0].start + Duration::from_millis(900);
            let mut before = [0.0; 16];
            tts.spoken.reference(at, &mut before);
            assert_eq!(before, [0.5; 16]);
            tx.send(Voice::Say("queued".into())).unwrap();
            tx.send(Voice::Hush).unwrap();
            settle().await;
            let mut after = [0.0; 16];
            tts.spoken.reference(at, &mut after);
            assert_eq!(after, [0.0; 16]);
            tts.playing.add_permits(1);
            settle().await;
            drop(tx);
            mouth.await.unwrap();
        };
        tokio::time::timeout(Duration::from_secs(5), run)
            .await
            .expect("the mouth moved on");
        assert_eq!(tts.timeline(), ["synth 1 old", "synth 1 done", "play 1"]);
    }

    /// Playback ends and a hush arrives before the mouth runs again: the hush
    /// wins, so what was queued behind the line never starts.
    #[tokio::test(flavor = "current_thread")]
    async fn a_hush_as_speech_ends_still_drops_the_queue() {
        for _ in 0..32 {
            let tts = FakeTts::new();
            let (tx, mouth) = tts.mouth();
            let run = async {
                tts.release.send(()).unwrap();
                tts.release.send(()).unwrap();
                tx.send(Voice::Say("old".into())).unwrap();
                tts.until("play 1").await;
                tx.send(Voice::Say("queued".into())).unwrap();
                settle().await;
                tts.playing.add_permits(1);
                tx.send(Voice::Hush).unwrap();
                settle().await;
                drop(tx);
                mouth.await.unwrap();
            };
            tokio::time::timeout(Duration::from_secs(5), run)
                .await
                .expect("the mouth moved on");
            assert_eq!(tts.timeline(), ["synth 1 old", "synth 1 done", "play 1"]);
        }
    }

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
