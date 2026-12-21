// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//
// Ported from OnAir SDR v5.3 (tests/common/impair.h) to Rust for sdroxide,
// 2026-12-21. See ../../ADDITIONAL-TERMS.md.

//! What a real radio does to a signal, applied to a clean one.
//!
//! Written without anything of the receiver, so that a test cannot pass just
//! because both ends make the same assumption.

use std::f64::consts::{PI, TAU};

use num_complex::Complex32;

/// Turn the whole signal by `hz`: a tuning error.
pub fn shift(x: &mut [Complex32], hz: f64, rate: f64) {
    for (n, z) in x.iter_mut().enumerate() {
        let turn = (hz * n as f64 / rate).fract() * TAU;
        *z *= Complex32::new(turn.cos() as f32, turn.sin() as f32);
    }
}

/// A sample clock `ppm` parts per million too fast: that many samples more for
/// the same signal. Interpolated with a windowed sinc of 32 taps.
pub fn clock(x: &[Complex32], ppm: f64) -> Vec<Complex32> {
    const HALF: usize = 16;
    let step = 1.0 / (1.0 + ppm * 1e-6);
    let mut out = Vec::with_capacity((x.len() as f64 / step) as usize);
    let mut at = HALF as f64;
    while at < (x.len() - HALF - 1) as f64 {
        let i = at as usize;
        let part = at - i as f64;
        // The sine of every tap is the same but for its sign.
        let sine = (PI * part).sin() / PI;
        let window = &x[i + 1 - HALF..=i + HALF];
        let mut sum = [0f64; 2];
        for (j, z) in window.iter().enumerate() {
            let from_here = j as f64 - (HALF - 1) as f64 - part;
            let sinc = if from_here.abs() < 1e-9 {
                1.0
            } else {
                let sign = if (j + HALF) % 2 == 1 { -1.0 } else { 1.0 };
                sign * sine / from_here
            };
            let h = sinc * (0.5 + 0.5 * (PI * from_here / HALF as f64).cos());
            sum[0] += h * f64::from(z.re);
            sum[1] += h * f64::from(z.im);
        }
        out.push(Complex32::new(sum[0] as f32, sum[1] as f32));
        at += step;
    }
    out
}

/// I and Q the other way round, which mirrors the spectrum.
pub fn swap_iq(x: &mut [Complex32]) {
    for z in x {
        *z = Complex32::new(z.im, z.re);
    }
}

/// An echo `delay` samples late and `db` against the direct path.
pub fn echo(x: &mut [Complex32], delay: usize, db: f64, phase: f64) {
    let gain = Complex32::from_polar(10f64.powf(db / 20.0) as f32, phase as f32);
    for n in (delay..x.len()).rev() {
        let late = x[n - delay];
        x[n] += gain * late;
    }
}

/// An overdriven 8-bit radio: clipped at full scale and rounded.
pub fn clip_to_8_bits(x: &mut [Complex32], gain: f32) {
    let q = |v: f32| ((v * gain).clamp(-1.0, 1.0) * 127.0).round() / 127.0;
    for z in x {
        *z = Complex32::new(q(z.re), q(z.im));
    }
}

/// `n` samples lost on the way, from sample `at` on.
pub fn lose(x: &mut Vec<Complex32>, at: usize, n: usize) {
    x.drain(at..at + n);
}

/// The mean power of a signal.
pub fn power(x: &[Complex32]) -> f64 {
    x.iter().map(|z| f64::from(z.norm_sqr())).sum::<f64>() / x.len() as f64
}

/// Another FM station `offset_hz` away, `db` stronger than the whole signal.
pub fn add_station(x: &mut [Complex32], offset_hz: f64, db: f64, rate: f64) {
    let amplitude = (power(x) * 10f64.powf(db / 10.0)).sqrt() as f32;
    let mut phase = 0f64;
    for (n, z) in x.iter_mut().enumerate() {
        let t = n as f64 / rate;
        let programme = 0.6 * (TAU * 1000.0 * t).sin() + 0.4 * (TAU * 2300.0 * t).sin();
        phase = (phase + TAU * (75_000.0 * programme + offset_hz) / rate) % TAU;
        *z += Complex32::from_polar(amplitude, phase as f32);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tone(hz: f64, rate: f64, n: usize) -> Vec<Complex32> {
        let mut x = vec![Complex32::new(1.0, 0.0); n];
        shift(&mut x, hz, rate);
        x
    }

    /// A tone through a fast clock comes out lower by just that much.
    #[test]
    fn a_fast_clock_slows_the_signal_down() {
        let rate = 1e6;
        let y = clock(&tone(100_000.0, rate, 40_000), 100.0);
        let expect = tone(100_000.0 / (1.0 + 100e-6), rate, 40_000);
        let turn = y[0] * expect[0].conj();
        for (n, (a, b)) in y.iter().zip(&expect).enumerate() {
            assert!((a - b * turn).norm() < 2e-3, "sample {n}: {a} {b}");
        }
        assert_eq!(y.len(), 39_971, "33 samples of edge, 4 gained");
    }
}
