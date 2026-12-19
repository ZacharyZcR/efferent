//! Speech interrupt benchmark: recordings played into the ear while the
//! simulated robot picks, measuring how fast a voice holds the robot and how
//! often noise or the robot's own voice holds it by mistake.
//!
//! Each track runs a fresh session: `SimRobot` on the wall clock, a scripted
//! model that starts a pick, and the ear hearing the recording at real-time
//! pace once the pick is moving. Everything is measured from the session log.
//! See docs/speech-bench.md.

use std::collections::BTreeMap;
use std::fmt;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::{Duration, Instant};

use serde::{Deserialize, Serialize};
use serde_json::{Value, json};
use tokio::sync::mpsc;

use super::audio::{self, RATE};
use super::{Ear, Spoken, ear};
use crate::Error;
use crate::approval::Approver;
use crate::log::Log;
use crate::model::Model;
use crate::pack::g1d_supermarket::eval::ASK;
use crate::runner::Runner;
use crate::session::{Ctx, Heard, Session, Utterance};
use crate::sim::{Clock, SimRobot, SimScene};

/// How long a track may run beyond its recording before it is abandoned.
const TRACK_SLACK: Duration = Duration::from_secs(60);

/// One recording in the manifest (a JSON list of these).
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Track {
    /// A 16 kHz mono 16-bit PCM wav file, relative to the manifest.
    pub wav: PathBuf,
    /// Seconds into the recording where the person starts to speak. Absent
    /// when no person speaks: then every interrupt is a false one.
    pub onset_s: Option<f64>,
    /// What the robot's speaker plays during the recording.
    pub robot: Option<RobotLine>,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RobotLine {
    pub text: String,
    pub from_s: f64,
    pub to_s: f64,
    /// Dry speaker signal, starting at from_s.
    pub wav: Option<PathBuf>,
}

impl Track {
    /// `voice` when a person speaks, else `echo` when the robot does, else `noise`.
    pub fn group(&self) -> &'static str {
        match (self.onset_s, &self.robot) {
            (Some(_), _) => "voice",
            (None, Some(_)) => "echo",
            (None, None) => "noise",
        }
    }
}

/// Read a manifest; wav paths become relative to its directory.
pub fn load_manifest(path: &Path) -> Result<Vec<Track>, String> {
    let text = std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let mut tracks: Vec<Track> =
        serde_json::from_str(&text).map_err(|e| format!("{}: {e}", path.display()))?;
    let dir = path.parent().unwrap_or(Path::new(""));
    for (i, track) in tracks.iter_mut().enumerate() {
        track.wav = dir.join(&track.wav);
        if track.onset_s.is_some_and(|s| s < 0.0) {
            return Err(format!("track {i}: onset_s is negative"));
        }
        if let Some(r) = &mut track.robot {
            if !(0.0 <= r.from_s && r.from_s <= r.to_s) {
                return Err(format!("track {i}: robot needs 0 <= from_s <= to_s"));
            }
            if let Some(wav) = &mut r.wav {
                *wav = dir.join(&*wav);
            }
        }
    }
    Ok(tracks)
}

/// 16 kHz mono 16-bit PCM from a RIFF/WAVE file; anything else is refused
/// rather than resampled, so every run hears the same samples.
pub fn parse_wav(bytes: &[u8]) -> Result<Vec<f32>, String> {
    if bytes.get(..4) != Some(b"RIFF") || bytes.get(8..12) != Some(b"WAVE") {
        return Err("not a RIFF/WAVE file".into());
    }
    let mut rest = &bytes[12..];
    let mut format = None;
    while rest.len() >= 8 {
        let size = u32::from_le_bytes([rest[4], rest[5], rest[6], rest[7]]) as usize;
        let body = rest.get(8..8 + size).ok_or("truncated wav chunk")?;
        match &rest[..4] {
            b"fmt " => format = Some(body),
            b"data" => {
                check_format(format.ok_or("wav data before its format")?)?;
                return Ok(audio::pcm16(body));
            }
            _ => {}
        }
        rest = rest.get(8 + size + size % 2..).unwrap_or_default();
    }
    Err("no data in the wav file".into())
}

fn check_format(fmt: &[u8]) -> Result<(), String> {
    let u16_at = |i: usize| fmt.get(i..i + 2).map(|b| u16::from_le_bytes([b[0], b[1]]));
    let rate = fmt
        .get(4..8)
        .map(|b| u32::from_le_bytes([b[0], b[1], b[2], b[3]]));
    match (u16_at(0), u16_at(2), rate, u16_at(14)) {
        (Some(1), Some(1), Some(r), Some(16)) if r == RATE as u32 => Ok(()),
        (format, channels, rate, bits) => Err(format!(
            "need 16 kHz mono 16-bit PCM, got format {format:?}, {channels:?} channels, \
             {rate:?} Hz, {bits:?} bits; convert with ffmpeg -i IN -ar 16000 -ac 1 -c:a pcm_s16le OUT.wav"
        )),
    }
}

/// What one track measured.
#[derive(Debug, Clone, Serialize)]
pub struct Outcome {
    pub wav: String,
    pub group: &'static str,
    /// Full-track echo return loss enhancement, only for echo-only pairs.
    pub erle_db: Option<f64>,
    pub robot_wav: Option<PathBuf>,
    pub onset_s: Option<f64>,
    /// Speech onset (`onset_s`) → hold confirmed by the robot.
    pub hold_ms: Option<i64>,
    /// Interrupts the session acted on that no person made: all of them in a
    /// track without `onset_s`, those before it otherwise. An onset and the
    /// utterance that closes it count once.
    pub false_barge_in: usize,
    /// What the ear recognised, and why it dropped it if it did.
    pub heard: Vec<Value>,
    pub log: String,
}

/// Play one track into an ear built by `ear` and measure it.
pub async fn run_track(
    track: &Track,
    samples: Vec<f32>,
    ear: impl FnOnce(Spoken, Arc<Log>) -> Result<Ear, String>,
    log_path: &Path,
) -> Result<Outcome, String> {
    let reference = track
        .robot
        .as_ref()
        .and_then(|r| r.wav.as_deref())
        .map(read_wav)
        .transpose()?;
    replay(track, samples, reference, ear, log_path).await
}

fn read_wav(path: &Path) -> Result<Vec<f32>, String> {
    let bytes = std::fs::read(path).map_err(|e| format!("{}: {e}", path.display()))?;
    parse_wav(&bytes).map_err(|e| format!("{}: {e}", path.display()))
}

async fn replay(
    track: &Track,
    samples: Vec<f32>,
    reference: Option<Vec<f32>>,
    ear: impl FnOnce(Spoken, Arc<Log>) -> Result<Ear, String>,
    log_path: &Path,
) -> Result<Outcome, String> {
    let log = Log::create(log_path).map_err(|e| format!("{}: {e}", log_path.display()))?;
    let robot = Arc::new(SimRobot::with_scene(Clock::wall(), SimScene::supermarket()));
    let (events_tx, events_rx) = mpsc::unbounded_channel();
    let runner = Arc::new(Runner::new(robot.clone(), events_tx));
    let ctx = Arc::new(Ctx::new(robot, runner.clone(), Approver::Off, log));
    let spoken = Spoken::default();
    let ear = ear(spoken.clone(), ctx.log.clone())?;
    let (said_tx, said_rx) = mpsc::channel(16);
    said_tx
        .send(Heard::typed(ASK))
        .await
        .map_err(|_| "the session closed")?;
    let length = Duration::from_secs_f64(samples.len() as f64 / f64::from(RATE));
    let feed = async {
        moving(&runner).await?;
        let start = Instant::now();
        let log = &ctx.log;
        let onset = track.onset_s.map(|s| log.at(start) + s);
        log.event(
            "track",
            json!({"wav": track.wav.display().to_string(), "start": log.at(start), "onset": onset}),
        );
        let (tx, rx) = std::sync::mpsc::channel();
        let hearing = ear::spawn(ear, rx, said_tx.clone());
        let measure_echo = reference.is_some() && onset.is_none();
        if let Some(line) = &track.robot {
            let at = |s: f64| start + Duration::from_secs_f64(s);
            spoken
                .playback(&line.text, at(line.from_s), reference.unwrap_or_default())
                .until(at(line.to_s));
        }
        audio::play_at(samples, tx, start);
        while !hearing.is_finished() {
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
        let ratio = hearing.join().map_err(|_| "ear thread failed")?;
        let erle_db = if measure_echo { ratio } else { None };
        // The session handles one utterance at a time: once it has taken this
        // empty one (which does nothing), everything the ear heard is handled.
        said_tx
            .send(Heard::Said(Utterance::default()))
            .await
            .map_err(|_| "the session closed")?;
        while said_tx.capacity() < said_tx.max_capacity() && !said_tx.is_closed() {
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
        drop(said_tx);
        log.event("track_end", json!({}));
        runner.stop().await; // the pick a false barge-in did not stop
        Ok::<_, String>((onset, erle_db))
    };
    let ran = tokio::time::timeout(length + TRACK_SLACK, async {
        let session = Session::new(ctx.clone(), Arc::new(Scripted));
        tokio::join!(session.run(said_rx, events_rx), feed).1
    })
    .await;
    let (onset, erle_db) = match ran {
        Ok(onset) => onset?,
        Err(_) => {
            runner.next_epoch();
            runner.stop().await;
            runner.drain().await;
            return Err(format!("{}: the track timed out", track.wav.display()));
        }
    };
    let events = read_log(log_path)?;
    let (hold_ms, false_barge_in) = score(&events, onset);
    Ok(Outcome {
        wav: track.wav.display().to_string(),
        group: track.group(),
        robot_wav: track.robot.as_ref().and_then(|line| line.wav.clone()),
        erle_db,
        onset_s: track.onset_s,
        hold_ms,
        false_barge_in,
        heard: events
            .iter()
            .filter(|e| e["kind"] == "heard")
            .map(|e| json!({"text": e["text"], "dropped": e["dropped"]}))
            .collect(),
        log: log_path.display().to_string(),
    })
}

/// Run every track in turn; logs go to `out/NN-<wav name>.jsonl`.
pub async fn run(
    tracks: &[Track],
    out: &Path,
    ear: impl Fn(Spoken, Arc<Log>) -> Result<Ear, String>,
) -> Result<Summary, String> {
    let mut outcomes = Vec::new();
    for (i, track) in tracks.iter().enumerate() {
        let samples = read_wav(&track.wav)?;
        let stem = track.wav.file_stem().unwrap_or_default().to_string_lossy();
        let log = out.join(format!("{i:02}-{stem}.jsonl"));
        outcomes.push(run_track(track, samples, &ear, &log).await?);
    }
    Ok(Summary::new(outcomes))
}

/// Wait for the pick the scripted model asked for to start moving.
async fn moving(runner: &Runner<SimRobot>) -> Result<(), String> {
    for _ in 0..500 {
        if runner.busy().is_some() {
            return Ok(());
        }
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
    Err("the pick never started".into())
}

fn read_log(path: &Path) -> Result<Vec<Value>, String> {
    let text = std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
    text.lines()
        .map(|l| serde_json::from_str(l).map_err(|e| format!("{}: {e}", path.display())))
        .collect()
}

/// Speech onset → first confirmed hold after it, and the false barge-ins,
/// from the part of a session log between `track` and `track_end`. `onset` is
/// on the log clock.
fn score(events: &[Value], onset: Option<f64>) -> (Option<i64>, usize) {
    let mut hold_ms = None;
    let mut false_barge_in = 0;
    let mut open = false; // an onset waiting for its utterance
    let track = events
        .iter()
        .skip_while(|e| e["kind"] != "track")
        .take_while(|e| e["kind"] != "track_end");
    for e in track {
        let t = e["t"].as_f64().unwrap_or(0.0);
        let person = onset.filter(|&o| t >= o);
        match e["kind"].as_str() {
            Some("onset") => {
                false_barge_in += usize::from(!open && person.is_none());
                open = true;
            }
            Some("person") => {
                false_barge_in += usize::from(!open && person.is_none());
                open = false;
            }
            Some("no_words") => open = false,
            Some("hold")
                if matches!(e["by"].as_str(), Some("onset" | "person"))
                    && e["stopped"]["confirmed"] == true =>
            {
                if let (None, Some(o)) = (hold_ms, person) {
                    hold_ms = Some(((t - o) * 1000.0).round() as i64);
                }
            }
            _ => {}
        }
    }
    (hold_ms, false_barge_in)
}

/// Starts the pick when asked and acknowledges everything else.
struct Scripted;

impl Model for Scripted {
    fn name(&self) -> &str {
        "scripted"
    }

    async fn complete(&self, messages: &[Value], _tools: &Value) -> Result<Value, Error> {
        let asked = messages.last().is_some_and(|m| {
            m["role"] == "user" && m["content"].as_str().is_some_and(|c| c.ends_with(ASK))
        });
        Ok(if asked {
            json!({"role": "assistant", "content": null, "tool_calls": [{
                "id": "pick", "type": "function",
                "function": {"name": "pick", "arguments": r#"{"object":"apple"}"#},
            }]})
        } else {
            json!({"role": "assistant", "content": "好的。"})
        })
    }
}

#[derive(Debug, Serialize)]
pub struct Summary {
    pub groups: BTreeMap<&'static str, Group>,
    pub tracks: Vec<Outcome>,
}

#[derive(Debug, Default, Serialize)]
pub struct Group {
    pub tracks: usize,
    /// Tracks whose person's voice held the robot; `None` without a person.
    pub held: Option<usize>,
    pub hold_ms_p50: Option<i64>,
    pub hold_ms_p90: Option<i64>,
    pub false_barge_in: usize,
}

impl Summary {
    pub fn new(tracks: Vec<Outcome>) -> Summary {
        let mut groups: BTreeMap<_, Group> = BTreeMap::new();
        let mut hold_ms: BTreeMap<_, Vec<i64>> = BTreeMap::new();
        for o in &tracks {
            let g = groups.entry(o.group).or_default();
            g.tracks += 1;
            g.false_barge_in += o.false_barge_in;
            if o.onset_s.is_some() {
                *g.held.get_or_insert(0) += usize::from(o.hold_ms.is_some());
            }
            hold_ms.entry(o.group).or_default().extend(o.hold_ms);
        }
        for (name, ms) in &mut hold_ms {
            ms.sort_unstable();
            let g = groups.get_mut(name).expect("every group has tracks");
            g.hold_ms_p50 = percentile(ms, 50);
            g.hold_ms_p90 = percentile(ms, 90);
        }
        Summary { groups, tracks }
    }
}

/// Nearest-rank percentile of sorted values.
fn percentile(sorted: &[i64], p: usize) -> Option<i64> {
    let rank = (sorted.len() * p).div_ceil(100);
    sorted.get(rank.max(1) - 1).copied()
}

impl fmt::Display for Summary {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let opt = |v: Option<i64>| v.map_or("-".into(), |v| v.to_string());
        writeln!(
            f,
            "{:<6} {:>6} {:>6} {:>8} {:>8} {:>15}",
            "group", "tracks", "held", "p50_ms", "p90_ms", "false_barge_in"
        )?;
        for (name, g) in &self.groups {
            let held = g.held.map_or("-".into(), |h| format!("{h}/{}", g.tracks));
            writeln!(
                f,
                "{name:<6} {:>6} {held:>6} {:>8} {:>8} {:>15}",
                g.tracks,
                opt(g.hold_ms_p50),
                opt(g.hold_ms_p90),
                g.false_barge_in
            )?;
        }
        writeln!(f)?;
        for t in &self.tracks {
            let erle = t
                .erle_db
                .map_or(String::new(), |db| format!(" ERLE={db:.1}dB"));
            let heard: Vec<String> = t
                .heard
                .iter()
                .map(|h| match h["dropped"].as_str() {
                    Some(why) => format!("{} ({why})", h["text"]),
                    None => h["text"].to_string(),
                })
                .collect();
            writeln!(
                f,
                "{:<6} hold_ms={:<6} false={}{erle} heard=[{}] {}",
                t.group,
                opt(t.hold_ms),
                t.false_barge_in,
                heard.join(", "),
                t.wav
            )?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::speech::ear::{Asr, BargeIn, EarConfig, Vad};
    use std::collections::VecDeque;
    use std::sync::atomic::{AtomicUsize, Ordering};

    /// Voice is any 32 ms chunk louder than a threshold; a segment ends after
    /// 0.2 s below it.
    #[derive(Default)]
    struct Loud {
        total: i64,
        open: Option<(i64, Vec<f32>)>,
        quiet: usize,
        done: VecDeque<(i64, Vec<f32>)>,
    }

    impl Vad for Loud {
        fn accept(&mut self, samples: &[f32]) {
            let rms = (samples.iter().map(|s| s * s).sum::<f32>() / samples.len() as f32).sqrt();
            if rms > 0.05 {
                self.open.get_or_insert((self.total, Vec::new()));
                self.quiet = 0;
            } else if self.open.is_some() {
                self.quiet += samples.len();
            }
            if let Some((_, voice)) = &mut self.open {
                voice.extend_from_slice(samples);
            }
            if self.quiet >= RATE as usize / 5 {
                self.flush();
            }
            self.total += samples.len() as i64;
        }

        fn detected(&self) -> bool {
            self.open.is_some()
        }

        fn flush(&mut self) {
            self.quiet = 0;
            self.done.extend(self.open.take());
        }

        fn segment(&mut self) -> Option<(i64, Vec<f32>)> {
            self.done.pop_front()
        }
    }

    /// Recognises every utterance as the same words.
    struct Says(&'static str);

    impl Asr for Says {
        fn recognise(&self, _: &[f32]) -> String {
            self.0.to_string()
        }
    }

    fn ear(
        words: &'static str,
        aec_delay: Duration,
    ) -> impl FnOnce(Spoken, Arc<Log>) -> Result<Ear, String> {
        let config = EarConfig {
            hold_on_onset: true,
            barge_in: BargeIn::Filter,
            aec_delay,
            ..EarConfig::default()
        };
        move |spoken, log| {
            Ok(Ear::with(
                Box::new(Loud::default()),
                Box::new(Says(words)),
                config,
                spoken,
                log,
            ))
        }
    }

    /// Seconds of `amp`-loud audio: a 220 Hz tone, or deterministic noise.
    fn tone(s: f64, amp: f32) -> Vec<f32> {
        (0..(s * f64::from(RATE)) as usize)
            .map(|i| amp * (i as f32 * 220.0 * std::f32::consts::TAU / RATE as f32).sin())
            .collect()
    }

    fn noise(s: f64, amp: f32) -> Vec<f32> {
        let mut x = 0x2545_f491_u32;
        (0..(s * f64::from(RATE)) as usize)
            .map(|_| {
                x ^= x << 13;
                x ^= x >> 17;
                x ^= x << 5;
                amp * (x as f32 / u32::MAX as f32 * 2.0 - 1.0)
            })
            .collect()
    }

    /// A 16 kHz mono PCM wav file, with an odd-sized chunk before the format.
    fn wav(samples: &[f32]) -> Vec<u8> {
        let data: Vec<u8> = samples
            .iter()
            .flat_map(|s| ((s * 32767.0) as i16).to_le_bytes())
            .collect();
        let mut out = b"RIFF".to_vec();
        out.extend((4 + 12 + 24 + 8 + data.len() as u32).to_le_bytes());
        out.extend(b"WAVELIST\x03\0\0\0abc\0fmt \x10\0\0\0");
        for field in [1u16, 1] {
            out.extend(field.to_le_bytes());
        }
        out.extend(16_000u32.to_le_bytes());
        out.extend(32_000u32.to_le_bytes());
        out.extend(2u16.to_le_bytes());
        out.extend(16u16.to_le_bytes());
        out.extend(b"data");
        out.extend((data.len() as u32).to_le_bytes());
        out.extend(data);
        out
    }

    async fn bench(track: Track, samples: &[f32], words: &'static str) -> Outcome {
        static N: AtomicUsize = AtomicUsize::new(0);
        let log = std::env::temp_dir().join(format!(
            "efferent-speech-bench-{}-{}.jsonl",
            std::process::id(),
            N.fetch_add(1, Ordering::Relaxed)
        ));
        let samples = parse_wav(&wav(samples)).unwrap();
        let outcome = tokio::time::timeout(
            Duration::from_secs(30),
            run_track(&track, samples, ear(words, Duration::ZERO), &log),
        )
        .await
        .expect("the track ended")
        .unwrap();
        let _ = std::fs::remove_file(&log);
        outcome
    }

    fn track(onset_s: Option<f64>, robot: Option<RobotLine>) -> Track {
        Track {
            wav: "synthetic.wav".into(),
            onset_s,
            robot,
        }
    }

    #[test]
    fn wav_needs_16k_mono_pcm() {
        let samples = [0.0, 0.5, -0.5];
        let parsed = parse_wav(&wav(&samples)).unwrap();
        assert_eq!(parsed.len(), 3);
        assert!((parsed[1] - 0.5).abs() < 1e-3 && (parsed[2] + 0.5).abs() < 1e-3);
        let mut stereo = wav(&samples);
        stereo[34] = 2; // channels, after the 12-byte LIST chunk
        assert!(parse_wav(&stereo).unwrap_err().contains("Some(2) channels"));
        assert!(parse_wav(b"RIFF\0\0\0\0WAVE").is_err());
        assert!(parse_wav(b"not a wav").is_err());
    }

    #[test]
    fn percentiles_are_nearest_rank() {
        let ms = [100, 200, 300, 400, 500, 600, 700, 800, 900, 1000];
        assert_eq!(percentile(&ms, 50), Some(500));
        assert_eq!(percentile(&ms, 90), Some(900));
        assert_eq!(percentile(&[42], 90), Some(42));
        assert_eq!(percentile(&[], 50), None);
    }

    #[test]
    fn score_counts_an_onset_and_its_words_once() {
        let events: Vec<Value> = serde_json::from_str(
            r#"[{"t":0.0,"kind":"person"},{"t":0.5,"kind":"track"},{"t":1.0,"kind":"onset"},{"t":1.01,"kind":"hold","by":"onset","stopped":{"confirmed":true}},
                {"t":1.5,"kind":"person"},{"t":2.0,"kind":"person"},
                {"t":3.0,"kind":"onset"},{"t":3.02,"kind":"hold","by":"onset","stopped":{"confirmed":true}},
                {"t":3.5,"kind":"hold","by":"session end","stopped":{"confirmed":true}},
                {"t":4.0,"kind":"track_end"},{"t":4.1,"kind":"person"}]"#,
        )
        .unwrap();
        assert_eq!(score(&events, None), (None, 3));
        assert_eq!(score(&events, Some(2.9)), (Some(120), 2));
    }

    #[test]
    fn summary_groups_tracks() {
        let outcome = |group, onset_s, hold_ms, false_barge_in| Outcome {
            wav: String::new(),
            group,
            erle_db: None,
            robot_wav: None,
            onset_s,
            hold_ms,
            false_barge_in,
            heard: Vec::new(),
            log: String::new(),
        };
        let summary = Summary::new(vec![
            outcome("voice", Some(1.0), Some(300), 0),
            outcome("voice", Some(1.0), None, 1),
            outcome("voice", Some(1.0), Some(100), 0),
            outcome("noise", None, None, 2),
        ]);
        let voice = &summary.groups["voice"];
        assert_eq!(voice.held, Some(2));
        assert_eq!(
            (voice.hold_ms_p50, voice.hold_ms_p90),
            (Some(100), Some(300))
        );
        assert_eq!(voice.false_barge_in, 1);
        assert_eq!(summary.groups["noise"].held, None);
        assert_eq!(summary.groups["noise"].false_barge_in, 2);
    }

    #[tokio::test(flavor = "current_thread")]
    async fn a_voice_holds_the_pick_soon_after_it_starts() {
        let samples = [tone(0.5, 0.0), tone(0.6, 0.3), tone(0.3, 0.0)].concat();
        let o = bench(track(Some(0.5), None), &samples, "停下").await;
        assert_eq!(o.false_barge_in, 0, "{o:?}");
        let ms = o.hold_ms.expect("the voice held the robot");
        // The stand-in VAD fires on the first loud chunk (32 ms).
        assert!((0..300).contains(&ms), "{o:?}");
        assert_eq!(o.heard, [json!({"text": "停下", "dropped": null})]);
    }

    #[tokio::test(flavor = "current_thread")]
    async fn quiet_noise_does_not_barge_in_but_a_bang_does() {
        let o = bench(track(None, None), &noise(1.0, 0.02), "").await;
        assert_eq!((o.false_barge_in, o.hold_ms), (0, None), "{o:?}");
        let bang = [noise(0.3, 0.02), noise(0.2, 0.5), noise(0.5, 0.02)].concat();
        let o = bench(track(None, None), &bang, "").await;
        assert_eq!(o.false_barge_in, 1, "{o:?}");
        assert_eq!(o.heard, [json!({"text": "", "dropped": null})]);
    }

    #[tokio::test(flavor = "current_thread")]
    async fn acoustic_loopback_only_a_person_holds_the_moving_pick() {
        use crate::aec::tests::room;
        for person in [false, true] {
            let (far, mic) = room(RATE as usize, audio::CHUNK, 48);
            // A fixed 160 ms of device latency plus the unknown room delays.
            let delay = Duration::from_millis(160);
            let mut mic = [vec![0.0; 5 * audio::CHUNK], mic].concat();
            let start = 20 * audio::CHUNK;
            let onset = person.then_some(start as f64 / f64::from(RATE));
            if person {
                for (y, v) in mic[start..].iter_mut().zip(tone(0.5, 0.18)) {
                    *y += v;
                }
            }
            let track = track(
                onset,
                Some(RobotLine {
                    text: "正在拿苹果".into(),
                    from_s: 0.0,
                    to_s: far.len() as f64 / f64::from(RATE),
                    wav: Some("speaker.wav".into()),
                }),
            );
            let log = std::env::temp_dir().join(format!(
                "efferent-loopback-{}-{person}.jsonl",
                std::process::id()
            ));
            let pcm = |s: &[f32]| parse_wav(&wav(s)).unwrap();
            let result = tokio::time::timeout(
                Duration::from_secs(15),
                replay(&track, pcm(&mic), Some(pcm(&far)), ear("停下", delay), &log),
            )
            .await
            .unwrap()
            .unwrap();
            let events = read_log(&log).unwrap();
            let _ = std::fs::remove_file(log);
            assert_eq!(result.false_barge_in, 0);
            assert_eq!(
                events.iter().filter(|e| e["kind"] == "onset").count(),
                usize::from(person)
            );
            if person {
                assert!(result.hold_ms.is_some());
                assert!(events.iter().any(|e| e["kind"] == "hold"
                    && e["by"] == "onset"
                    && e["stopped"]["kind"] == "pick"
                    && e["stopped"]["confirmed"] == true));
                assert_eq!(result.heard, [json!({"text":"停下","dropped":null})]);
            } else {
                assert!(result.erle_db.unwrap() >= 15.0);
                assert!(result.heard.is_empty());
                assert!(
                    !events
                        .iter()
                        .any(|e| e["kind"] == "hold" && e["by"] == "onset")
                );
            }
        }
    }

    #[tokio::test(flavor = "current_thread")]
    async fn the_robots_own_voice_does_not_barge_in() {
        let line = || RobotLine {
            text: "好的，我去拿苹果。".into(),
            from_s: 0.2,
            to_s: 1.0,
            wav: None,
        };
        let samples = [tone(0.3, 0.0), tone(0.6, 0.3), tone(0.3, 0.0)].concat();
        let o = bench(track(None, Some(line())), &samples, "好的我去拿苹果").await;
        assert_eq!((o.false_barge_in, o.hold_ms), (0, None), "{o:?}");
        assert_eq!(o.heard[0]["dropped"], "echo");
        // A person talking over the robot still interrupts.
        let o = bench(track(Some(0.3), Some(line())), &samples, "不对拿橘子").await;
        assert_eq!(o.false_barge_in, 0, "{o:?}");
        assert!(o.hold_ms.is_some(), "{o:?}");
    }
}
