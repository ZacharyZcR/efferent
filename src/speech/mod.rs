//! Speech in and out, offline, through sherpa-onnx (feature `speech`).
//!
//! The ear turns 16 kHz audio into utterances for the session: Silero VAD
//! finds where speech starts and ends, Paraformer recognises each utterance.
//! The mouth speaks what the model says with MeloTTS. Audio comes from a wav
//! file, from a command that writes PCM to stdout, or from a script.

mod aec;
pub mod audio;
pub mod bench;
pub mod ear;
pub mod mouth;

use std::path::{Path, PathBuf};

pub use ear::{BargeIn, Ear, EarConfig};
pub use mouth::{Mouth, Spoken};

/// Where `scripts/fetch-speech-models.sh` puts the models by default.
pub fn default_models() -> Option<PathBuf> {
    if let Some(dir) = std::env::var_os("EFFERENT_MODELS") {
        return Some(dir.into());
    }
    std::env::var_os("HOME").map(|home| PathBuf::from(home).join(".cache/efferent/models"))
}

/// A model file, or an error that says how to get it.
fn model(models: &Path, file: &str) -> Result<String, String> {
    let path = models.join(file);
    if !path.exists() {
        return Err(format!(
            "missing {}; run scripts/fetch-speech-models.sh {}",
            path.display(),
            models.display()
        ));
    }
    path.to_str()
        .map(str::to_string)
        .ok_or_else(|| format!("not a UTF-8 path: {}", path.display()))
}
