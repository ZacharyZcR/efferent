//! Sparse block NLMS for a direct sound path and early reflections, at any
//! sample rate: the offline ear runs it at 16 kHz, the realtime loop at
//! 24 kHz. The playback clock supplies the coarse alignment. Each tap learns
//! its own sample delay in the last 128 ms, including device latency.

use std::collections::VecDeque;

const MAX_TAPS: usize = 16;

pub struct Aec {
    /// Samples per block, and samples of echo path (128 ms).
    block: usize,
    history: usize,
    far: VecDeque<f32>,
    taps: Vec<(usize, f32)>,
    input: f64,
    output: f64,
}

fn energy(x: &[f32]) -> f32 {
    x.iter().map(|v| v * v).sum()
}

impl Aec {
    /// An echo canceller for `rate` Hz audio, adapting once per `block`
    /// samples.
    pub fn new(rate: usize, block: usize) -> Aec {
        Aec {
            block,
            history: rate * 128 / 1000,
            far: VecDeque::new(),
            taps: Vec::new(),
            input: 0.0,
            output: 0.0,
        }
    }

    /// Subtract the predicted echo in place. Return whether the residual
    /// looks like independent sound over a learned echo path.
    pub fn process(&mut self, mic: &mut [f32], reference: &[f32]) -> bool {
        assert_eq!(mic.len(), reference.len());
        let mut near = false;
        for (block, playback) in mic.chunks_mut(self.block).zip(reference.chunks(self.block)) {
            self.far.resize(self.history, 0.0);
            self.far.extend(playback);
            let far = self.far.make_contiguous();
            let power = energy(block);
            if far.iter().any(|x| *x != 0.0) {
                near |= cancel(&mut self.taps, self.history, far, block, power);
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

fn cancel(
    taps: &mut Vec<(usize, f32)>,
    history: usize,
    far: &[f32],
    mic: &mut [f32],
    power: f32,
) -> bool {
    let mut error = mic.to_vec();
    for &(delay, gain) in taps.iter() {
        subtract(&mut error, &far[history - delay..], gain);
    }

    // Pre-emphasis makes neighboring delays distinguishable on voiced
    // speech. Apply the resulting gains to the original, full-band PCM.
    let mut white = vec![0.0; far.len()];
    emphasize(far, &mut white);
    let mut residual = vec![0.0; error.len()];
    let mut near = false;
    // Update one coordinate at a time, recomputing the residual after each
    // projection. Several steps let a cold filter fit the first voiced block.
    let floor = 1e-7 * mic.len() as f32;
    for _ in 0..4 {
        let remaining = energy(&error);
        if remaining < floor || error.len() < 128 {
            break;
        }
        emphasize(&error, &mut residual);
        let e = &residual[..error.len() - 1];
        let delay = best_delay(history, &white, e);
        let x = &white[history - delay..][..e.len()];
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
        subtract(&mut error, &far[history - delay..], step);
    }
    // Discard a stale path if subtraction makes the signal appreciably louder.
    if energy(&error) > 1.2 * power {
        taps.clear();
        return false;
    }
    mic.copy_from_slice(&error);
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
fn best_delay(history: usize, far: &[f32], error: &[f32]) -> usize {
    let mut best = 0.0;
    let mut delay = 0;
    for start in 0..=history {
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
            delay = history - start;
        }
    }
    delay
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    /// The offline ear (16 kHz, 32 ms blocks) and the realtime loop (24 kHz,
    /// 20 ms blocks).
    const RATES: [(usize, usize); 2] = [(16_000, 512), (24_000, 480)];

    /// Continuous voiced harmonics plus broadband excitation, reflected by
    /// four paths with non-frame-aligned delays. Add independent mic noise.
    pub fn room(rate: usize, block: usize, frames: usize) -> (Vec<f32>, Vec<f32>) {
        let mut seed = 0x1324_5768u32;
        let mut noise = || {
            seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
            seed as f32 / u32::MAX as f32 - 0.5
        };
        let far: Vec<_> = (0..frames * block)
            .map(|i| {
                let t = i as f32 * std::f32::consts::TAU / rate as f32;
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
        for (rate, block) in RATES {
            let (far, mut mic) = room(rate, block, 64);
            let mut aec = Aec::new(rate, block);
            let original = energy(&mic[8 * block..]);
            for (y, x) in mic.chunks_mut(block).zip(far.chunks(block)) {
                assert!(!aec.process(y, x), "{rate} Hz");
                assert!(energy(y) < 0.05 * 0.05 * block as f32, "{rate} Hz");
            }
            let erle = 10.0 * (original / energy(&mic[8 * block..])).log10();
            eprintln!(
                "{rate} Hz: ERLE after 8 frames: {erle:.1} dB, full: {:.1} dB",
                aec.erle_db().unwrap()
            );
            assert!(erle >= 15.0, "{rate} Hz");
        }
    }

    #[test]
    fn double_talk_freezes_the_filter_and_preserves_the_near_waveform() {
        for (rate, block) in RATES {
            let (far, mut mic) = room(rate, block, 48);
            let start = 16 * block;
            let mut aec = Aec::new(rate, block);
            aec.process(&mut mic[..start], &far[..start]);
            let learned = aec.taps.clone();
            assert!(!learned.is_empty(), "{rate} Hz");
            let near: Vec<_> = (start..mic.len())
                .map(|i| {
                    let t = i as f32 * std::f32::consts::TAU / rate as f32;
                    0.18 * (231.0 * t).sin() + 0.06 * (462.0 * t).sin()
                })
                .collect();
            for (y, voice) in mic[start..].iter_mut().zip(&near) {
                *y += voice;
            }
            for (y, x) in mic[start..]
                .chunks_mut(block)
                .zip(far[start..].chunks(block))
            {
                assert!(aec.process(y, x), "{rate} Hz");
                assert_eq!(aec.taps, learned, "{rate} Hz");
            }
            let error: f32 = mic[start..]
                .iter()
                .zip(&near)
                .map(|(y, v)| (y - v).powi(2))
                .sum();
            assert!(
                error < energy(&near) * 0.001,
                "{rate} Hz: near-end SNR below 30 dB"
            );
        }
    }

    #[test]
    fn silence_and_tiny_references_are_stable_and_no_reference_is_bit_exact() {
        for (rate, block) in RATES {
            let mut aec = Aec::new(rate, block);
            let mut mic = vec![0.0; block];
            for amp in [0.0, 1e-30, 1e-9, 1.0, 0.0] {
                aec.process(&mut mic, &vec![amp; block]);
                assert!(mic.iter().all(|x| *x == 0.0));
                assert!(aec.taps.iter().all(|(_, gain)| gain.is_finite()));
            }
            let (far, mut mic) = room(rate, block, 8);
            aec.process(&mut mic, &far);
            let silence = vec![0.0; aec.history];
            aec.process(&mut silence.clone(), &silence);
            let mut voice = far.clone();
            assert!(!aec.process(&mut voice, &vec![0.0; far.len()]));
            assert_eq!(voice, far);
        }
    }
}
