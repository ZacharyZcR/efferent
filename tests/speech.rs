//! The ear and the mouth on recorded Chinese speech (synthesised with
//! MeloTTS). Needs the models: `scripts/fetch-speech-models.sh`.
#![cfg(feature = "speech")]

use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::time::{Duration, Instant};

use efferent::log::Log;
use efferent::session::{Heard, Voice};
use efferent::speech::audio::{CHUNK, RATE, load_wav};
use efferent::speech::{self, BargeIn, Ear, EarConfig, Mouth, Spoken};

fn models() -> PathBuf {
    let dir = speech::default_models().expect("HOME is set");
    assert!(
        dir.join("silero_vad_v5.onnx").exists(),
        "no models in {}; run scripts/fetch-speech-models.sh",
        dir.display()
    );
    dir
}

fn temp(name: &str) -> PathBuf {
    static N: AtomicUsize = AtomicUsize::new(0);
    let dir = std::env::temp_dir().join(format!(
        "efferent-speech-{}-{}-{name}",
        std::process::id(),
        N.fetch_add(1, Ordering::Relaxed)
    ));
    std::fs::create_dir_all(&dir).unwrap();
    dir
}

fn log() -> Arc<Log> {
    Arc::new(Log::create(&temp("log").join("log.jsonl")).unwrap())
}

fn ear(config: EarConfig, spoken: Spoken) -> Ear {
    Ear::new(&models(), config, spoken, log()).unwrap()
}

fn data(name: &str) -> Vec<f32> {
    load_wav(
        &Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("tests/data")
            .join(name),
    )
    .unwrap()
}

/// First and last sample louder than -40 dBFS, in seconds.
fn voiced(samples: &[f32]) -> (f64, f64) {
    let loud = |x: &&f32| x.abs() > 0.01;
    let first = samples.iter().position(|x| loud(&x)).unwrap();
    let last = samples.iter().rposition(|x| loud(&x)).unwrap();
    (
        first as f64 / f64::from(RATE),
        last as f64 / f64::from(RATE),
    )
}

/// Feed a recording plus a second of silence as fast as possible, on a clock
/// that runs at audio speed. Returns what was heard, each with the audio time
/// (seconds) at which the ear produced it.
fn feed(ear: &mut Ear, samples: &[f32], t0: Instant) -> Vec<(f64, Heard)> {
    let silence = vec![0.0; RATE as usize];
    let mut heard = Vec::new();
    let mut total = 0;
    for chunk in samples.chunks(CHUNK).chain(silence.chunks(CHUNK)) {
        total += chunk.len();
        let t = total as f64 / f64::from(RATE);
        let at = t0 + Duration::from_secs_f64(t);
        heard.extend(ear.hear(chunk, at).into_iter().map(|h| (t, h)));
    }
    let t = total as f64 / f64::from(RATE);
    heard.extend(
        ear.finish(t0 + Duration::from_secs_f64(t))
            .into_iter()
            .map(|h| (t, h)),
    );
    heard
}

fn texts(heard: &[(f64, Heard)]) -> Vec<String> {
    heard
        .iter()
        .filter_map(|(_, h)| match h {
            Heard::Said(u) => Some(u.text.clone()),
            Heard::Onset { .. } | Heard::Reflex { .. } => None,
        })
        .collect()
}

#[test]
fn the_ear_hears_each_demo_line_once_soon_after_it_ends() {
    let mut ear = ear(EarConfig::default(), Spoken::default());
    for (file, word) in [
        ("apple.wav", "苹果"),
        ("tangerine.wav", "橘子"),
        ("stop.wav", "停"),
    ] {
        let samples = data(file);
        let t0 = Instant::now();
        let heard = feed(&mut ear, &samples, t0);
        let said = texts(&heard);
        assert_eq!(said.len(), 1, "{file}: {said:?}");
        assert!(said[0].contains(word), "{file}: {said:?}");
        let (start, end) = voiced(&samples);
        let (t, Heard::Said(u)) = &heard[0] else {
            panic!("{file}: no utterance")
        };
        let after_end = t - end;
        eprintln!(
            "{file}: '{}' ready {:.0} ms after the end of speech (audio time)",
            u.text,
            after_end * 1000.0
        );
        assert!(
            after_end < 0.8,
            "{file}: endpoint {after_end:.2} s after the end"
        );
        // The utterance's own timestamps are close to the voiced span.
        let s = u.started.unwrap().duration_since(t0).as_secs_f64();
        let e = u.ended.unwrap().duration_since(t0).as_secs_f64();
        assert!(
            (s - start).abs() < 0.3 && (e - end).abs() < 0.3,
            "{file}: {s:.2}-{e:.2} vs {start:.2}-{end:.2}"
        );
    }
}

#[test]
fn an_onset_comes_first_and_is_closed_by_the_words() {
    let config = EarConfig {
        hold_on_onset: true,
        ..EarConfig::default()
    };
    let mut ear = ear(config, Spoken::default());
    let samples = data("stop.wav");
    let heard = feed(&mut ear, &samples, Instant::now());
    let (t, Heard::Onset { .. }) = &heard[0] else {
        panic!("{heard:?}")
    };
    let after_start = t - voiced(&samples).0;
    eprintln!(
        "onset detected {:.0} ms after the voice began (audio time)",
        after_start * 1000.0
    );
    assert!(after_start < 0.5, "onset {after_start:.2} s late");
    assert!(
        matches!(&heard[1].1, Heard::Said(u) if u.text.contains('停')),
        "{heard:?}"
    );
    assert_eq!(heard.len(), 2);
}

#[test]
fn the_robots_own_voice_is_dropped_but_a_person_still_gets_through() {
    let robot_says = "不对，拿橘子，不要苹果了。";
    for (mode, file, kept) in [
        (BargeIn::Filter, "tangerine.wav", false), // its own words: echo
        (BargeIn::Filter, "stop.wav", true),       // a person over it
        (BargeIn::Off, "stop.wav", false),
        (BargeIn::On, "tangerine.wav", true),
    ] {
        let spoken = Spoken::default();
        let t0 = Instant::now();
        let _speaking = spoken.begin(robot_says, t0);
        let config = EarConfig {
            barge_in: mode,
            ..EarConfig::default()
        };
        let heard = feed(&mut ear(config, spoken), &data(file), t0);
        assert_eq!(
            texts(&heard).len(),
            usize::from(kept),
            "{mode:?} {file}: {heard:?}"
        );
    }
}

#[tokio::test]
async fn the_mouth_speaks_and_stops_when_hushed() {
    let dir = temp("say");
    let log_dir = temp("mouthlog");
    let log = Arc::new(Log::create(&log_dir.join("log.jsonl")).unwrap());
    let spoken = Spoken::default();
    let mouth = Mouth::new(&models(), None, dir.clone(), spoken.clone(), log).unwrap();
    let (tx, rx) = tokio::sync::mpsc::unbounded_channel();
    let running = tokio::spawn(mouth.run(rx));
    tx.send(Voice::Say("好的，我去拿橘子，请稍等一下。".into()))
        .unwrap();
    tx.send(Voice::Say("这一句会被丢掉。".into())).unwrap();
    let wav = dir.join("say-1.wav");
    for _ in 0..200 {
        if spoken.busy(Instant::now()) {
            break;
        }
        tokio::time::sleep(Duration::from_millis(20)).await;
    }
    assert!(spoken.busy(Instant::now()), "speaking");
    assert!(wav.exists());
    let hushed = Instant::now();
    tx.send(Voice::Hush).unwrap();
    tokio::time::sleep(Duration::from_millis(100)).await;
    assert!(
        !spoken.busy(hushed + Duration::from_secs(1)),
        "stopped at once"
    );
    drop(tx);
    running.await.unwrap();
    assert!(
        !dir.join("say-2.wav").exists(),
        "the queued line was dropped"
    );
    let log = std::fs::read_to_string(log_dir.join("log.jsonl")).unwrap();
    assert!(
        log.contains("\"kind\":\"speak\"") && log.contains("\"kind\":\"hushed\""),
        "{log}"
    );
}
