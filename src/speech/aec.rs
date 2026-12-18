//! Sparse block NLMS for a direct sound path and early reflections.
//! The playback clock supplies the coarse alignment. Each tap learns its
//! own sample delay in the last 128 ms, including device latency.

use std::collections::VecDeque;

use super::audio::{CHUNK, RATE};

const HISTORY: usize = RATE as usize * 128 / 1000;
const MAX_TAPS: usize = 16;

#[derive(Default)]
pub(super) struct Aec {
    far: VecDeque<f32>,
    taps: Vec<(usize, f32)>,
    input: f64,
    output: f64,
}

fn energy(x: &[f32]) -> f32 {
    x.iter().map(|v| v * v).sum()
}

impl Aec {
    /// Subtract the predicted echo in place. Return whether the residual
    /// looks like independent sound over a learned echo path.
    pub fn process(&mut self, mic: &mut [f32], reference: &[f32]) -> bool {
        assert_eq!(mic.len(), reference.len());
        let mut near = false;
        for (block, playback) in mic.chunks_mut(CHUNK).zip(reference.chunks(CHUNK)) {
            self.far.resize(HISTORY, 0.0);
            self.far.extend(playback);
            let far = self.far.make_contiguous();
            let power = energy(block);
            if far.iter().any(|x| *x != 0.0) {
                near |= cancel(&mut self.taps, far, block, power);
            } else {
                // A new player process can have a different startup delay.
                self.taps.clear();
            }
            self.input += f64::from(power);
            self.output += f64::from(energy(block));
            self.far.drain(..block.len());
        }
        near
    }

    /// Meaningful only when the microphone contains echo and background noise.
    pub fn erle_db(&self) -> Option<f64> {
        (self.input > 0.0 && self.output > 0.0).then(|| 10.0 * (self.input / self.output).log10())
    }
}

fn cancel(taps: &mut Vec<(usize, f32)>, far: &[f32], mic: &mut [f32], power: f32) -> bool {
    let mut buffer = [0.0; CHUNK];
    let error = &mut buffer[..mic.len()];
    error.copy_from_slice(mic);
    for &(delay, gain) in taps.iter() {
        subtract(error, &far[HISTORY - delay..], gain);
    }

    // Pre-emphasis makes neighboring delays distinguishable on voiced
    // speech. Apply the resulting gains to the original, full-band PCM.
    let mut white = [0.0; HISTORY + CHUNK];
    emphasize(far, &mut white);
    let mut residual = [0.0; CHUNK];
    let mut near = false;
    // Update one coordinate at a time, recomputing the residual after each
    // projection. Several steps let a cold filter fit the first voiced block.
    let floor = 1e-7 * mic.len() as f32;
    for _ in 0..4 {
        let remaining = energy(error);
        if remaining < floor || error.len() < 128 {
            break;
        }
        emphasize(error, &mut residual);
        let e = &residual[..error.len() - 1];
        let delay = best_delay(&white, e);
        let x = &white[HISTORY - delay..][..e.len()];
        let norm = energy(x) + 1e-7;
        let dot: f32 = x.iter().zip(e).map(|(x, y)| x * y).sum();
        // Double-talk detector: freeze when even the best path explains
        // less than 35% of the residual. Do not train on the local talker.
        if dot * dot <= 0.35 * norm * energy(e) || dot.abs() > 2.0 * norm {
            near = !taps.is_empty() && remaining > 0.05 * power;
            break;
        }
        let step = dot / norm;
        if let Some((_, gain)) = taps.iter_mut().find(|(d, _)| *d == delay) {
            if (*gain + step).abs() > 2.0 {
                break;
            }
            *gain += step;
        } else if taps.len() < MAX_TAPS {
            taps.push((delay, step));
        } else {
            break;
        }
        subtract(error, &far[HISTORY - delay..], step);
    }
    // Discard a stale path if subtraction makes the signal appreciably louder.
    if energy(error) > 1.2 * power {
        taps.clear();
        return false;
    }
    mic.copy_from_slice(error);
    near
}

fn emphasize(input: &[f32], output: &mut [f32]) {
    for (pair, y) in input.windows(2).zip(output) {
        *y = pair[1] - 0.98 * pair[0];
    }
}

fn subtract(error: &mut [f32], reference: &[f32], gain: f32) {
    for (e, x) in error.iter_mut().zip(reference) {
        *e -= gain * x;
    }
}

/// Shortlist a delay by normalized cross-correlation at every other mic
/// sample. Check the winning lag at full rate before updating the filter.
fn best_delay(far: &[f32], error: &[f32]) -> usize {
    let mut best = 0.0;
    let mut delay = 0;
    for start in 0..=HISTORY {
        let mut dot = 0.0;
        let mut norm = 1e-5;
        let mut i = 0;
        while i < error.len() {
            let x = far[start + i];
            dot += x * error[i];
            norm += x * x;
            i += 2;
        }
        let score = dot * dot / norm;
        if score > best {
            best = score;
            delay = HISTORY - start;
        }
    }
    delay
}

#[cfg(test)]
pub(super) mod tests {
    use super::*;

    /// Continuous voiced harmonics plus broadband excitation, reflected by
    /// four paths with non-frame-aligned delays. Add independent mic noise.
    pub fn room(frames: usize) -> (Vec<f32>, Vec<f32>) {
        let mut seed = 0x1324_5768u32;
        let mut noise = || {
            seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
            seed as f32 / u32::MAX as f32 - 0.5
        };
        let far: Vec<_> = (0..frames * CHUNK)
            .map(|i| {
                let t = i as f32 * std::f32::consts::TAU / RATE as f32;
                0.16 * (153.0 * t).sin() + 0.08 * (306.0 * t).sin() + 0.3 * noise()
            })
            .collect();
        let mut mic: Vec<_> = (0..far.len()).map(|_| noise() * 0.0004).collect();
        for (delay, gain) in [(257, 0.6), (391, -0.22), (757, 0.13), (1089, 0.09)] {
            for (y, x) in mic[delay..].iter_mut().zip(&far) {
                *y += gain * x;
            }
        }
        (far, mic)
    }

    #[test]
    fn suppresses_continuous_echo_from_cold_start() {
        let (far, mut mic) = room(64);
        let mut aec = Aec::default();
        let original = energy(&mic[8 * CHUNK..]);
        for (y, x) in mic.chunks_mut(CHUNK).zip(far.chunks(CHUNK)) {
            assert!(!aec.process(y, x));
            assert!(energy(y) < 0.05 * 0.05 * CHUNK as f32);
        }
        let erle = 10.0 * (original / energy(&mic[8 * CHUNK..])).log10();
        eprintln!(
            "ERLE after 8 frames: {erle:.1} dB, full: {:.1} dB",
            aec.erle_db().unwrap()
        );
        assert!(erle >= 15.0);
    }

    #[test]
    fn double_talk_freezes_the_filter_and_preserves_the_near_waveform() {
        let (far, mut mic) = room(48);
        let start = 16 * CHUNK;
        let mut aec = Aec::default();
        aec.process(&mut mic[..start], &far[..start]);
        let learned = aec.taps.clone();
        assert!(!learned.is_empty());
        let near: Vec<_> = (start..mic.len())
            .map(|i| {
                let t = i as f32 * std::f32::consts::TAU / RATE as f32;
                0.18 * (231.0 * t).sin() + 0.06 * (462.0 * t).sin()
            })
            .collect();
        for (y, voice) in mic[start..].iter_mut().zip(&near) {
            *y += voice;
        }
        for (y, x) in mic[start..]
            .chunks_mut(CHUNK)
            .zip(far[start..].chunks(CHUNK))
        {
            assert!(aec.process(y, x));
            assert_eq!(aec.taps, learned);
        }
        let error: f32 = mic[start..]
            .iter()
            .zip(&near)
            .map(|(y, v)| (y - v).powi(2))
            .sum();
        assert!(error < energy(&near) * 0.001, "near-end SNR below 30 dB");
    }

    #[test]
    fn silence_and_tiny_references_are_stable_and_no_reference_is_bit_exact() {
        let mut aec = Aec::default();
        let mut mic = [0.0; CHUNK];
        for amp in [0.0, 1e-30, 1e-9, 1.0, 0.0] {
            aec.process(&mut mic, &[amp; CHUNK]);
            assert!(mic.iter().all(|x| *x == 0.0));
            assert!(aec.taps.iter().all(|(_, gain)| gain.is_finite()));
        }
        let (far, mut mic) = room(8);
        aec.process(&mut mic, &far);
        aec.process(&mut [0.0; HISTORY], &[0.0; HISTORY]);
        let mut voice = far.clone();
        assert!(!aec.process(&mut voice, &vec![0.0; far.len()]));
        assert_eq!(voice, far);
    }
}
