//! Command-line wiring for the ear and the mouth (feature `speech`).

use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::Instant;

use serde_json::json;
use tokio::sync::mpsc;

use efferent::driver::Driver;
use efferent::log::Log;
use efferent::pack::Pack;
use efferent::session::{Ctx, Heard, Play, ScriptStep};
use efferent::speech::{self, BargeIn, Ear, EarConfig, Mouth, Spoken, audio, bench, ear};

#[derive(clap::Args)]
pub struct Args {
    /// Hear a recording, as if it were spoken into a microphone now.
    #[arg(long, conflicts_with = "ear_cmd")]
    pub ear_wav: Option<PathBuf>,
    /// Hear a microphone: a shell command writing 16 kHz mono s16le PCM to stdout.
    #[arg(long)]
    pub ear_cmd: Option<String>,
    /// Speak what the model says: synthesise each line to a wav file.
    #[arg(long)]
    pub mouth: bool,
    /// Play each spoken line with this shell command (the wav path is appended). Implies --mouth.
    #[arg(long)]
    pub mouth_cmd: Option<String>,
    #[command(flatten)]
    pub ear: EarArgs,
}

/// How the ear listens, and where its models are.
#[derive(clap::Args)]
pub struct EarArgs {
    /// Seconds of silence that end an utterance.
    #[arg(long, default_value_t = 0.4)]
    pub vad_silence: f64,
    /// Speech heard while the robot talks: filter (drop its own echo), off (ignore all), on (keep all).
    #[arg(long, default_value = "filter")]
    pub barge_in: BargeIn,
    /// Hold the robot as soon as a voice starts, before the words are recognised.
    #[arg(long)]
    pub hold_on_onset: bool,
    /// Shift the 128 ms echo search window by this known playback/capture delay.
    #[arg(long, default_value_t = 0, value_parser = clap::value_parser!(u64).range(0..=500))]
    pub aec_delay_ms: u64,
    /// Model directory [default: $EFFERENT_MODELS or ~/.cache/efferent/models].
    #[arg(long)]
    pub models: Option<PathBuf>,
}

/// Replay recordings into the ear while the simulated robot picks.
#[derive(clap::Args)]
pub struct BenchArgs {
    /// JSON list of tracks; see docs/speech-bench.md.
    #[arg(long)]
    pub manifest: PathBuf,
    /// Where the session logs and summary.json go [default: runs/speech-bench-<time>].
    #[arg(long)]
    pub out: Option<PathBuf>,
    #[command(flatten)]
    pub ear: EarArgs,
}

impl EarArgs {
    fn models(&self) -> Result<PathBuf, String> {
        self.models
            .clone()
            .or_else(speech::default_models)
            .ok_or_else(|| "no model directory; pass --models".into())
    }

    fn ear(&self) -> EarConfig {
        EarConfig {
            silence: self.vad_silence as f32,
            hold_on_onset: self.hold_on_onset,
            barge_in: self.barge_in,
            aec_delay: std::time::Duration::from_millis(self.aec_delay_ms),
        }
    }
}

impl Args {
    fn has_source(&self) -> bool {
        self.ear_wav.is_some() || self.ear_cmd.is_some()
    }

    /// Start the configured audio source feeding `tx`.
    fn start_source(&self, tx: &audio::AudioTx) -> Result<(), String> {
        if let Some(wav) = &self.ear_wav {
            audio::play(audio::load_wav(wav)?, tx.clone());
        }
        if let Some(cmd) = &self.ear_cmd {
            audio::capture(cmd, tx.clone())?;
        }
        Ok(())
    }
}

/// The context with its mouth, the player for wav steps, and whether the ear
/// replaces stdin.
type Wired<R, P> = (Ctx<R, P>, Option<Play>, bool);

/// Attach the mouth and the ear to a session. Returns the context, the player
/// for wav script steps, and whether the ear replaces stdin.
pub fn wire<D: Driver, P: Pack>(
    args: &Args,
    mut ctx: Ctx<D, P>,
    stamp: &str,
    steps: Option<&[ScriptStep]>,
    said: &mpsc::Sender<Heard>,
) -> Result<Wired<D, P>, String> {
    let spoken = Spoken::default();
    let script_wavs = steps.is_some_and(|s| s.iter().any(|s| s.wav.is_some()));
    let wants_mouth = args.mouth || args.mouth_cmd.is_some();
    if !wants_mouth && !args.has_source() && !script_wavs {
        return Ok((ctx, None, false));
    }
    let models = args.ear.models()?;
    if wants_mouth {
        let dir = PathBuf::from("runs").join(format!("{stamp}-say"));
        let mouth = Mouth::new(
            &models,
            args.mouth_cmd.clone(),
            dir,
            spoken.clone(),
            ctx.log.clone(),
        )?;
        let (tx, rx) = mpsc::unbounded_channel();
        tokio::spawn(mouth.run(rx));
        ctx = ctx.with_mouth(tx);
    }
    if !args.has_source() && !script_wavs {
        return Ok((ctx, None, false));
    }
    let ear = Ear::new(&models, args.ear.ear(), spoken, ctx.log.clone())?;
    let (tx, rx) = std::sync::mpsc::channel();
    ear::spawn(ear, rx, said.clone());
    args.start_source(&tx)?;
    let play: Option<Play> = script_wavs.then(|| {
        let log = ctx.log.clone();
        Box::new(move |path: &Path| match audio::load_wav(path) {
            Ok(samples) => {
                log.event("play", json!({"wav": path.display().to_string()}));
                audio::play(samples, tx.clone());
            }
            Err(e) => log.event("error", json!({"error": e})),
        }) as Play
    });
    Ok((ctx, play, args.has_source()))
}

/// Only the ear: log what it hears and how long after the end of speech the
/// text was ready.
pub async fn listen(args: Args, stamp: &str) -> Result<(), String> {
    if !args.has_source() {
        return Err("give --ear-wav or --ear-cmd".into());
    }
    let path = PathBuf::from("runs").join(format!("listen-{stamp}.jsonl"));
    let log = Arc::new(Log::create(&path).map_err(|e| format!("{}: {e}", path.display()))?);
    log.event(
        "listen",
        json!({"vad_silence": args.ear.vad_silence, "hold_on_onset": args.ear.hold_on_onset}),
    );
    let ear = Ear::new(
        &args.ear.models()?,
        args.ear.ear(),
        Spoken::default(),
        log.clone(),
    )?;
    let (tx, rx) = std::sync::mpsc::channel();
    let (said_tx, mut said) = mpsc::channel(16);
    ear::spawn(ear, rx, said_tx);
    args.start_source(&tx)?;
    drop(tx);
    while let Some(heard) = said.recv().await {
        match heard {
            Heard::Onset { detected } => log.event("onset", json!({"detected": log.at(detected)})),
            Heard::Reflex { reason, detected } => log.event("reflex", json!({"reason": reason, "detected": log.at(detected)})),
            Heard::Said(u) => log.event(
                "said",
                json!({
                    "text": u.text,
                    "after_end_ms": u.ended.map(|e| Instant::now().duration_since(e).as_millis() as u64),
                }),
            ),
        }
    }
    println!("log: {}", path.display());
    Ok(())
}

/// Replay the manifest's recordings through Silero VAD and Paraformer into a
/// session driving the simulator; write summary.json and print a table.
pub async fn bench(args: BenchArgs, stamp: &str) -> Result<(), String> {
    let tracks = bench::load_manifest(&args.manifest)?;
    let out = args
        .out
        .unwrap_or_else(|| PathBuf::from("runs").join(format!("speech-bench-{stamp}")));
    let models = args.ear.models()?;
    let config = args.ear.ear();
    let summary = bench::run(&tracks, &out, |spoken, log| {
        Ear::new(&models, config.clone(), spoken, log)
    })
    .await?;
    let report = json!({
        "vad_silence": args.ear.vad_silence,
        "barge_in": format!("{:?}", args.ear.barge_in).to_lowercase(),
        "hold_on_onset": args.ear.hold_on_onset,
        "aec_delay_ms": args.ear.aec_delay_ms,
        "groups": summary.groups,
        "tracks": summary.tracks,
    });
    let path = out.join("summary.json");
    std::fs::write(&path, format!("{report:#}\n"))
        .map_err(|e| format!("{}: {e}", path.display()))?;
    println!("\n{summary}\nsummary: {}", path.display());
    Ok(())
}
