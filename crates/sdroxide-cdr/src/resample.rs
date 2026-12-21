// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//
// Ported from OnAir SDR v5.3 (core/src/dsp/exact_resampler.cpp) to Rust for
// sdroxide, 2026-12-21. See ../ADDITIONAL-TERMS.md.

//! A windowed-sinc resampler for pairs of samples: channel I/Q down to the
//! 816 kS/s the standard counts in, and stereo sound up to 48 kHz.
//!
//! `sdroxide_dsp`'s own complex resampler is a polynomial interpolator and
//! filters nothing. A channel that arrives at a megasample a second or more
//! holds the neighbours in a crowded FM band, and without a filter they fold
//! onto the digital carriers.

use num_complex::Complex32;

/// Zero crossings of the sinc either side of its middle.
const LOBES: f64 = 16.0;
/// Positions between two samples the filter is worked out for.
const PHASES: usize = 2048;
/// The passband ends at this part of the lower of the two Nyquist frequencies.
const CUTOFF: f64 = 0.97;
/// Shape of the Kaiser window.
const BETA: f64 = 8.0;
/// Partial sums of the filter loop, which is what lets the compiler use its
/// vectors. The filter length is a multiple of it.
const LANES: usize = 8;

/// Converts a stream of complex samples from one rate to another.
pub struct Resampler {
    /// `None` where the rates are the same and samples pass through.
    filter: Option<Filter>,
    /// Input still needed, as separate rows so the filter loop can use vectors.
    re: Vec<f32>,
    im: Vec<f32>,
    /// Where the next output falls, in input samples from the start of `re`.
    at: f64,
}

struct Filter {
    /// Input samples from one output to the next.
    step: f64,
    /// Taps before the output's position; the filter is twice as long.
    half: usize,
    /// The filter length, rounded up to whole vectors with zeros.
    stride: usize,
    /// `PHASES + 1` filters of `stride` taps, one for every position between
    /// two samples.
    bank: Vec<f32>,
}

impl Resampler {
    /// From `in_rate` to `out_rate`, both in samples per second.
    pub fn new(in_rate: f64, out_rate: f64) -> Self {
        let filter =
            ((in_rate - out_rate).abs() > 1e-6 * out_rate).then(|| Filter::new(in_rate / out_rate));
        // Silence ahead of the first sample, so that the first output falls on
        // the first input.
        let lead = filter.as_ref().map_or(0, |f| f.half + 2);
        Resampler { filter, re: vec![0.0; lead], im: vec![0.0; lead], at: lead as f64 }
    }

    /// Convert `input`, appending what comes out to `out`.
    pub fn process(&mut self, input: &[Complex32], out: &mut Vec<Complex32>) {
        let Some(f) = &self.filter else {
            out.extend_from_slice(input);
            return;
        };
        self.re.extend(input.iter().map(|z| z.re));
        self.im.extend(input.iter().map(|z| z.im));
        loop {
            let whole = self.at as usize;
            let first = whole - (f.half - 1);
            let Some(re) = self.re.get(first..first + f.stride) else { break };
            let im = &self.im[first..first + f.stride];
            let phase = ((self.at - whole as f64) * PHASES as f64 + 0.5) as usize;
            out.push(convolve(re, im, &f.bank[phase * f.stride..(phase + 1) * f.stride]));
            self.at += f.step;
        }
        // Drop what no later output needs, in one go now and then.
        let done = self.at as usize - (f.half - 1);
        if done > 4096 {
            let done = done.min(self.re.len());
            self.re.drain(..done);
            self.im.drain(..done);
            self.at -= done as f64;
        }
    }
}

/// One output: the real and the imaginary row against the same taps.
fn convolve(re: &[f32], im: &[f32], taps: &[f32]) -> Complex32 {
    let mut a = [0f32; LANES];
    let mut b = [0f32; LANES];
    let (re, im) = (re.as_chunks::<LANES>().0, im.as_chunks::<LANES>().0);
    for ((re, im), h) in re.iter().zip(im).zip(taps.as_chunks::<LANES>().0) {
        for j in 0..LANES {
            a[j] += re[j] * h[j];
            b[j] += im[j] * h[j];
        }
    }
    Complex32::new(a.iter().sum(), b.iter().sum())
}

impl Filter {
    fn new(step: f64) -> Filter {
        // Going down, the filter has to end below the output's Nyquist.
        let down = (1.0 / step).min(1.0);
        let half = (LOBES / down).ceil() as usize;
        let taps = 2 * half;
        let stride = taps.next_multiple_of(LANES);
        let cutoff = 0.5 * down * CUTOFF;
        let scale = 1.0 / bessel_i0(BETA);

        let mut bank = vec![0f32; (PHASES + 1) * stride];
        let mut row = vec![0f64; taps];
        for (phase, filter) in bank.chunks_exact_mut(stride).enumerate() {
            let tau = phase as f64 / PHASES as f64;
            for (k, t) in row.iter_mut().enumerate() {
                let x = k as f64 - (half - 1) as f64 - tau;
                let u = x / half as f64;
                let window = if u.abs() < 1.0 {
                    bessel_i0(BETA * (1.0 - u * u).sqrt()) * scale
                } else {
                    0.0
                };
                let angle = std::f64::consts::TAU * cutoff * x;
                let sinc = if x == 0.0 { 1.0 } else { angle.sin() / angle };
                *t = 2.0 * cutoff * sinc * window;
            }
            // The same gain at every position, or a carrier would come out with
            // sidebands.
            let sum: f64 = row.iter().sum();
            for (out, t) in filter.iter_mut().zip(&row) {
                *out = (t / sum) as f32;
            }
        }
        Filter { step, half, stride, bank }
    }
}

/// The modified Bessel function of order zero, by its series.
fn bessel_i0(z: f64) -> f64 {
    let mut term = 1.0;
    let mut sum = 1.0;
    for k in 1..40 {
        term *= (z / (2.0 * f64::from(k))).powi(2);
        sum += term;
    }
    sum
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tone(hz: f64, rate: f64, n: usize) -> Vec<Complex32> {
        (0..n)
            .map(|i| {
                let turn = (hz * i as f64 / rate).fract() * std::f64::consts::TAU;
                Complex32::new(turn.cos() as f32, turn.sin() as f32)
            })
            .collect()
    }

    /// Power of a tone after conversion, in dB, once the filter has filled.
    fn gain_db(hz: f64, in_rate: f64, out_rate: f64) -> f64 {
        let mut out = Vec::new();
        Resampler::new(in_rate, out_rate).process(&tone(hz, in_rate, 60_000), &mut out);
        let tail = &out[out.len() / 4..];
        let p = tail.iter().map(|z| f64::from(z.norm_sqr())).sum::<f64>() / tail.len() as f64;
        10.0 * p.log10()
    }

    /// The outermost digital carrier comes through whole; a station that would
    /// fold onto the digital carriers does not come through at all.
    #[test]
    fn the_channel_passes_and_the_neighbours_do_not() {
        for rate in [1_000_000.0, 1_536_000.0, 2_000_000.0] {
            for hz in [0.0, 100_000.0, -248_500.0, 248_500.0] {
                let g = gain_db(hz, rate, 816_000.0);
                assert!(g.abs() < 0.01, "{rate}: {hz} Hz comes out at {g:.3} dB");
            }
            // 816 kS/s folds 566 kHz onto -250 kHz; from half the output rate
            // on, everything has to be gone by then.
            for hz in [480_000.0, -480_000.0] {
                let g = gain_db(hz, rate, 816_000.0);
                assert!(g < -70.0, "{rate}: {hz} Hz only {g:.1} dB down");
            }
        }
    }

    /// Sound at the rates CDR uses, brought to 48 kHz, stays the tone it was:
    /// no mirror image beside it.
    #[test]
    fn sound_goes_up_without_a_mirror_image() {
        for rate in [16_000.0, 24_000.0, 32_000.0, 44_100.0] {
            let mut out = Vec::new();
            Resampler::new(rate, 48_000.0).process(&tone(5000.0, rate, 20_000), &mut out);
            let expect = tone(5000.0, 48_000.0, out.len());
            let skip = 200;
            let error = out[skip..]
                .iter()
                .zip(&expect[skip..])
                .map(|(a, b)| f64::from((a - b).norm_sqr()))
                .sum::<f64>()
                / (out.len() - skip) as f64;
            assert!(error < 1e-6, "{rate}: the error is {:.1} dB", 10.0 * error.log10());
        }
    }

    /// How the input is split across calls changes nothing.
    #[test]
    fn the_block_size_does_not_matter() {
        let input = tone(12_345.0, 1_000_000.0, 40_000);
        let mut once = Vec::new();
        Resampler::new(1_000_000.0, 816_000.0).process(&input, &mut once);
        let mut split = Resampler::new(1_000_000.0, 816_000.0);
        let mut pieces = Vec::new();
        for block in input.chunks(333) {
            split.process(block, &mut pieces);
        }
        assert_eq!(once.len(), pieces.len());
        for (i, (a, b)) in once.iter().zip(&pieces).enumerate() {
            assert!((a - b).norm() < 1e-4, "sample {i}: {a} against {b}");
        }
        assert!(once.len().abs_diff(32_640) < 40, "{}", once.len());
    }

    #[test]
    fn equal_rates_pass_through() {
        let input = tone(1000.0, 816_000.0, 100);
        let mut out = Vec::new();
        Resampler::new(816_000.0, 816_000.0).process(&input, &mut out);
        assert_eq!(out, input);
    }
}
