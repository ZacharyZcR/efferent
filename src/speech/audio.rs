//! Audio sources for the ear. Every source sends 16 kHz mono chunks, each
//! when its last sample would have arrived from a microphone.

use std::io::Read;
use std::path::Path;
use std::process::{Command, Stdio};
use std::sync::mpsc::Sender;
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use sherpa_onnx::{LinearResampler, Wave};

pub const RATE: i32 = 16_000;
/// 32 ms, one Silero VAD window.
pub const CHUNK: usize = 512;

pub type AudioTx = Sender<Vec<f32>>;

/// A wav file as 16 kHz mono samples.
pub fn load_wav(path: &Path) -> Result<Vec<f32>, String> {
    let name = path.to_str().ok_or("not a UTF-8 path")?;
    let wave = Wave::read(name).ok_or_else(|| format!("cannot read {}", path.display()))?;
    if wave.sample_rate() == RATE {
        return Ok(wave.samples().to_vec());
    }
    let resampler = LinearResampler::create(wave.sample_rate(), RATE)
        .ok_or_else(|| format!("cannot resample {}", path.display()))?;
    Ok(resampler.resample(wave.samples(), true))
}

/// Send a recording at real-time pace, then one second of silence so the
/// VAD can close the last utterance.
pub fn play(samples: Vec<f32>, tx: AudioTx) -> JoinHandle<()> {
    thread::spawn(move || {
        let start = Instant::now();
        let silence = vec![0.0; RATE as usize];
        for (i, chunk) in samples
            .chunks(CHUNK)
            .chain(silence.chunks(CHUNK))
            .enumerate()
        {
            let due = start + Duration::from_secs_f64(((i + 1) * CHUNK) as f64 / RATE as f64);
            thread::sleep(due.saturating_duration_since(Instant::now()));
            if tx.send(chunk.to_vec()).is_err() {
                return;
            }
        }
    })
}

/// Read 16 kHz mono s16le PCM from a shell command's stdout, e.g.
/// `parecord --raw --format=s16le --rate=16000 --channels=1`.
pub fn capture(cmd: &str, tx: AudioTx) -> Result<JoinHandle<()>, String> {
    let mut child = Command::new("sh")
        .arg("-c")
        .arg(format!("exec {cmd}"))
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .spawn()
        .map_err(|e| format!("cannot start the ear command: {e}"))?;
    let mut out = child
        .stdout
        .take()
        .ok_or("no stdout from the ear command")?;
    Ok(thread::spawn(move || {
        let mut buf = vec![0u8; CHUNK * 2];
        while out.read_exact(&mut buf).is_ok() {
            if tx.send(pcm16(&buf)).is_err() {
                break;
            }
        }
        let _ = child.kill();
        let _ = child.wait();
    }))
}

/// Little-endian signed 16-bit PCM to samples in [-1, 1).
pub fn pcm16(bytes: &[u8]) -> Vec<f32> {
    bytes
        .as_chunks::<2>()
        .0
        .iter()
        .map(|b| f32::from(i16::from_le_bytes(*b)) / 32768.0)
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pcm16_is_little_endian_and_scaled() {
        let samples = pcm16(&[0x00, 0x40, 0x00, 0x80, 0xff, 0x7f, 0x01]);
        assert_eq!(samples.len(), 3);
        assert_eq!(samples[0], 0.5);
        assert_eq!(samples[1], -1.0);
        assert!(samples[2] > 0.999);
    }
}
