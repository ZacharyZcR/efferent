//! Audio sources for the ear. Every source sends 16 kHz mono chunks, each
//! when its last sample would have arrived from a microphone.

use std::io::{self, Read};
use std::path::Path;
use std::process::{Command, Stdio};
use std::sync::mpsc::Sender;
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use sherpa_onnx::{LinearResampler, Wave};

pub const RATE: i32 = 16_000;
/// 32 ms, one Silero VAD window.
pub const CHUNK: usize = 512;

/// Timestamp at the source, before any queuing behind recognition.
pub type AudioTx = Sender<(Vec<f32>, Instant)>;

/// A wav file as 16 kHz mono samples.
pub fn load_wav(path: &Path) -> Result<Vec<f32>, String> {
    let name = path.to_str().ok_or("not a UTF-8 path")?;
    let wave = Wave::read(name).ok_or_else(|| format!("cannot read {}", path.display()))?;
    resample(wave.samples(), wave.sample_rate())
        .ok_or_else(|| format!("cannot resample {}", path.display()))
}

pub(super) fn resample(samples: &[f32], rate: i32) -> Option<Vec<f32>> {
    if rate == RATE {
        return Some(samples.to_vec());
    }
    Some(LinearResampler::create(rate, RATE)?.resample(samples, true))
}

/// Send a recording at real-time pace, then one second of silence so the
/// VAD can close the last utterance.
pub fn play(samples: Vec<f32>, tx: AudioTx) -> JoinHandle<()> {
    play_at(samples, tx, Instant::now())
}

pub(super) fn play_at(mut samples: Vec<f32>, tx: AudioTx, start: Instant) -> JoinHandle<()> {
    thread::spawn(move || {
        samples.resize(samples.len() + RATE as usize, 0.0);
        let mut total = 0;
        for chunk in samples.chunks(CHUNK) {
            total += chunk.len();
            let due = start + Duration::from_secs_f64(total as f64 / f64::from(RATE));
            thread::sleep(due.saturating_duration_since(Instant::now()));
            if tx.send((chunk.to_vec(), due)).is_err() {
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
        if let Err(e) = read_pcm(&mut out, tx) {
            if e.kind() != io::ErrorKind::BrokenPipe {
                eprintln!("microphone read: {e}");
            }
            let _ = child.kill();
        }
        if let Ok(status) = child.wait()
            && !status.success()
            && status.code().is_some()
        {
            eprintln!("ear command exited with {status}");
        }
    }))
}

/// Pipe reads may split samples or batch several windows. Anchor the stream
/// by sample count. Re-anchor after a stall or if a burst would place a
/// captured frame in the future.
fn read_pcm(mut input: impl Read, tx: AudioTx) -> io::Result<()> {
    let mut buf = Vec::with_capacity(CHUNK * 2);
    let mut last: Option<Instant> = None;
    loop {
        buf.clear();
        let n = input
            .by_ref()
            .take((CHUNK * 2) as u64)
            .read_to_end(&mut buf)?;
        if n < 2 {
            return Ok(());
        }
        let samples = pcm16(&buf);
        let span = Duration::from_secs_f64(samples.len() as f64 / f64::from(RATE));
        let now = Instant::now();
        let at = last
            .map(|t| t + span)
            .filter(|&t| t <= now && now - t < Duration::from_millis(128))
            .unwrap_or(now);
        tx.send((samples, at))
            .map_err(|_| io::ErrorKind::BrokenPipe)?;
        last = Some(at);
    }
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
    fn capture_reassembles_split_samples_and_keeps_a_short_final_frame() {
        let (tx, rx) = std::sync::mpsc::channel();
        let bytes = [0, 64].repeat(CHUNK + 16);
        read_pcm(bytes[..3].chain(&bytes[3..]), tx).unwrap();
        let eof = Instant::now();
        let frames: Vec<_> = rx.into_iter().collect();
        assert_eq!(frames.len(), 2);
        assert_eq!(frames[0].0, vec![0.5; CHUNK]);
        assert_eq!(frames[1].0, vec![0.5; 16]);
        assert!(frames[0].1 <= frames[1].1 && frames[1].1 <= eof);
    }

    #[test]
    fn pcm16_is_little_endian_and_scaled() {
        let samples = pcm16(&[0x00, 0x40, 0x00, 0x80, 0xff, 0x7f, 0x01]);
        assert_eq!(samples.len(), 3);
        assert_eq!(samples[0], 0.5);
        assert_eq!(samples[1], -1.0);
        assert!(samples[2] > 0.999);
    }
}
