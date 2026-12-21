// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//
// Ported from OnAir SDR v5.3 (core/src/cdr/cdr_rx.cpp) to Rust for sdroxide,
// 2026-12-21. See ../ADDITIONAL-TERMS.md.

//! Finding the beacon a CDR sub-frame starts with.
//!
//! The beacon is one sync signal sent twice, so the signal looks like itself a
//! fixed number of samples later for as long as its cyclic prefix lasts. The
//! two lengths a sync signal can have are looked for side by side, and in two
//! bands: within ±100 kHz for the all-digital modes, and between 100 and
//! 250 kHz for the modes beside an analogue FM programme, whose carrier would
//! swamp a correlation over the whole channel.

use std::f64::consts::{PI, TAU};
use std::sync::Arc;

use num_complex::{Complex32, Complex64};
use rustfft::{Fft, FftPlanner};

use crate::layout::Layout;
use crate::params::FS;

/// Samples the search takes at a time.
pub(crate) const HOP: usize = 1024;
/// How far the filtered bands lag behind what goes in.
pub(crate) const DELAY: usize = 512;
/// Transform size of the band filters: the block before and the new one.
const SIZE: usize = 2 * HOP;

/// The two lengths of a sync signal, in samples.
pub(crate) const LAGS: [usize; 2] = [512, 1024];

pub(crate) fn widen(z: Complex32) -> Complex64 {
    Complex64::new(z.re.into(), z.im.into())
}

/// Forward transforms of the sizes the transmission modes use.
pub(crate) struct Transforms {
    plans: [Arc<dyn Fft<f32>>; 3],
    scratch: Vec<Complex32>,
}

impl Transforms {
    pub fn new() -> Self {
        let mut planner = FftPlanner::new();
        let plans = [512, 1024, 2048].map(|n| planner.plan_fft_forward(n));
        let scratch = plans.iter().map(|p| p.get_inplace_scratch_len()).max().unwrap_or(0);
        Transforms { plans, scratch: vec![Complex32::default(); scratch] }
    }

    /// Transform `x` in place. Its length has to be one a mode uses.
    pub fn forward(&mut self, x: &mut [Complex32]) {
        let plan = self.plans.iter().find(|p| p.len() == x.len()).expect("a size a mode uses");
        plan.process_with_scratch(x, &mut self.scratch);
    }
}

/// Splits the channel into the two bands, without shifting either in phase.
pub(crate) struct Bands {
    forward: Arc<dyn Fft<f32>>,
    inverse: Arc<dyn Fft<f32>>,
    scratch: Vec<Complex32>,
    inner_gain: Vec<f32>,
    outer_gain: Vec<f32>,
    before: Vec<Complex32>,
    inner: Vec<Complex32>,
    outer: Vec<Complex32>,
}

impl Bands {
    pub fn new() -> Self {
        let mut planner = FftPlanner::new();
        let forward = planner.plan_fft_forward(SIZE);
        let inverse = planner.plan_fft_inverse(SIZE);
        let scratch = forward.get_inplace_scratch_len().max(inverse.get_inplace_scratch_len());
        // One below the edge and zero above it, over 8 kHz.
        let below = |hz: f64, edge: f64| {
            const WIDTH: f64 = 8_000.0;
            let t = ((hz - edge) / WIDTH + 0.5).clamp(0.0, 1.0);
            0.5 + 0.5 * (PI * t).cos()
        };
        let gain = |f: &dyn Fn(f64) -> f64| -> Vec<f32> {
            (0..SIZE)
                .map(|k| f(k.min(SIZE - k) as f64 * FS / SIZE as f64) as f32 / SIZE as f32)
                .collect()
        };
        let zeros = |n| vec![Complex32::default(); n];
        Bands {
            forward,
            inverse,
            scratch: zeros(scratch),
            inner_gain: gain(&|hz| below(hz, 104e3)),
            outer_gain: gain(&|hz| (1.0 - below(hz, 96e3)) * below(hz, 254e3)),
            before: zeros(HOP),
            inner: zeros(SIZE),
            outer: zeros(SIZE),
        }
    }

    /// Take the next [`HOP`] samples, and return as many of the inner and of
    /// the outer band, [`DELAY`] samples behind them.
    pub fn split(&mut self, x: &[Complex32]) -> (&[Complex32], &[Complex32]) {
        self.inner[..HOP].copy_from_slice(&self.before);
        self.inner[HOP..].copy_from_slice(x);
        self.before.copy_from_slice(x);
        self.forward.process_with_scratch(&mut self.inner, &mut self.scratch);
        for (k, (a, b)) in self.inner.iter_mut().zip(&mut self.outer).enumerate() {
            *b = *a * self.outer_gain[k];
            *a *= self.inner_gain[k];
        }
        self.inverse.process_with_scratch(&mut self.inner, &mut self.scratch);
        self.inverse.process_with_scratch(&mut self.outer, &mut self.scratch);
        (&self.inner[DELAY..DELAY + HOP], &self.outer[DELAY..DELAY + HOP])
    }
}

/// A stretch of signal that repeats as a beacon does.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Candidate {
    /// It was seen in the outer band.
    pub outer: bool,
    /// The distance it repeats at.
    pub lag: usize,
    /// First and last sample the repetition can start from.
    pub start: i64,
    pub end: i64,
    /// Sum of the correlation over them; its angle is the carrier offset, up to
    /// whole sync carriers.
    pub sum: Complex64,
}

/// Normalised correlation of the signal with itself `lag` samples later, over a
/// window of `lag`. The two equal halves of a beacon give a plateau as long as
/// its cyclic prefix.
pub(crate) struct AutoCorr {
    pub outer: bool,
    lag: usize,
    /// The last `2 lag` samples; the length is a power of two.
    ring: Vec<Complex32>,
    /// The correlation over the window, and the energy of its two halves.
    sum: Complex64,
    early: f64,
    late: f64,
    taken: usize,
    since_exact: usize,
    /// The stretch above the threshold that is still going on.
    run: Option<Run>,
    metrics: Vec<f32>,
    sums: Vec<Complex64>,
}

#[derive(Debug, Clone, Copy)]
struct Run {
    start: i64,
    last_above: i64,
    /// It has gone on for longer than any beacon: a carrier or a steady tone.
    too_long: bool,
}

/// The metric a run starts and ends at, and the peak it has to reach.
const RUN_ABOVE: f64 = 0.04;
const PEAK_ABOVE: f32 = 0.08;

impl AutoCorr {
    pub fn new(outer: bool, lag: usize) -> Self {
        debug_assert!(lag.is_power_of_two());
        AutoCorr {
            outer,
            lag,
            ring: vec![Complex32::default(); 2 * lag],
            sum: Complex64::default(),
            early: 0.0,
            late: 0.0,
            taken: 0,
            since_exact: 0,
            run: None,
            metrics: Vec::new(),
            sums: Vec::new(),
        }
    }

    /// Take sample number `index`, which has to follow the one before. Returns
    /// a candidate when one has just ended.
    pub fn push(&mut self, index: i64, x: Complex32) -> Option<Candidate> {
        let mask = 2 * self.lag - 1;
        let now = index as usize & mask;
        let old = self.ring[now];
        let mid = self.ring[(now + self.lag) & mask];
        self.sum += widen(mid * x.conj()) - widen(old * mid.conj());
        self.early += f64::from(mid.norm_sqr()) - f64::from(old.norm_sqr());
        self.late += f64::from(x.norm_sqr()) - f64::from(mid.norm_sqr());
        self.ring[now] = x;
        self.taken += 1;
        if self.taken < 2 * self.lag + 8 {
            return None;
        }
        self.since_exact += 1;
        if self.since_exact > 200_000 {
            self.sum_exactly(now);
        }

        let d = index - 2 * self.lag as i64 + 1;
        let metric = self.sum.norm_sqr() / (self.early * self.late + 1e-30);
        let above = metric >= RUN_ABOVE && self.early > 0.0 && self.late > 0.0;
        let mut run = match self.run {
            Some(run) => run,
            None if above => {
                self.metrics.clear();
                self.sums.clear();
                Run { start: d, last_above: d, too_long: false }
            }
            None => return None,
        };
        if above {
            run.last_above = d;
        }
        if !run.too_long {
            self.metrics.push(metric as f32);
            self.sums.push(self.sum);
            run.too_long = self.metrics.len() > 4 * self.lag + 1500;
        }
        if d - run.last_above <= 32 {
            self.run = Some(run);
            return None;
        }
        self.run = None;
        if run.too_long { None } else { self.plateau(run) }
    }

    /// The running sums drift by rounding; now and then they are added up anew.
    fn sum_exactly(&mut self, now: usize) {
        self.since_exact = 0;
        self.sum = Complex64::default();
        self.early = 0.0;
        self.late = 0.0;
        let mask = 2 * self.lag - 1;
        for k in 1..=self.lag {
            let a = self.ring[(now + k) & mask];
            let b = self.ring[(now + k + self.lag) & mask];
            self.sum += widen(a * b.conj());
            self.early += f64::from(a.norm_sqr());
            self.late += f64::from(b.norm_sqr());
        }
    }

    /// Where the smoothed metric of a run stays within a tenth of its peak: the
    /// part of the cyclic prefix, if it is as long as one can be.
    fn plateau(&self, run: Run) -> Option<Candidate> {
        const SMOOTH: usize = 16;
        let n = (run.last_above - run.start + 1) as usize;
        if n < 40 {
            return None;
        }
        let mut total = vec![0f64; n + 1];
        for i in 0..n {
            total[i + 1] = total[i] + f64::from(self.metrics[i]);
        }
        let smooth: Vec<f32> = (0..n)
            .map(|c| {
                let (a, b) = (c.saturating_sub(SMOOTH), (c + SMOOTH + 1).min(n));
                ((total[b] - total[a]) / (b - a) as f64) as f32
            })
            .collect();
        let peak = (0..n).fold(0, |best, i| if smooth[i] > smooth[best] { i } else { best });
        if smooth[peak] < PEAK_ABOVE {
            return None;
        }
        let near_peak = |i: usize| smooth[i] >= 0.9 * smooth[peak];
        let (mut a, mut b) = (peak, peak);
        while a > 0 && near_peak(a - 1) {
            a -= 1;
        }
        while b + 1 < n && near_peak(b + 1) {
            b += 1;
        }
        if !(100..=1200).contains(&(b - a + 1)) {
            return None;
        }
        Some(Candidate {
            outer: self.outer,
            lag: self.lag,
            start: run.start + a as i64,
            end: run.start + b as i64,
            sum: self.sums[a..=b].iter().sum(),
        })
    }
}

/// How well received sync carriers fit the sequence a beacon sends.
#[derive(Debug, Clone, Copy, Default)]
pub(crate) struct SyncFit {
    /// 0 to 1: how much of the energy on the carriers follows the sequence.
    pub metric: f64,
    /// That energy itself.
    pub coherent: f64,
    /// Turn from one carrier to the next, which is the timing error.
    pub phase: f64,
}

/// Compare the transformed copies of a sync signal with the beacon of `layout`,
/// `shift` sync carriers up from where they should be.
pub(crate) fn sync_fit(copies: &[Vec<Complex32>], layout: &Layout, shift: i32) -> SyncFit {
    let mut sum = Complex64::default();
    let mut energy = 0.0f64;
    for y in copies {
        for pair in &layout.sync_pairs {
            let a = y[bin(pair.carrier + shift, y.len())];
            let b = y[bin(pair.carrier + shift + 1, y.len())];
            sum += widen(b * a.conj() * pair.expect);
            energy += f64::from((a.norm_sqr() * b.norm_sqr()).sqrt());
        }
    }
    let coherent = sum.norm();
    SyncFit {
        metric: if energy > 0.0 { coherent / energy } else { 0.0 },
        coherent,
        phase: sum.arg(),
    }
}

/// Where carrier `k`, counted from the centre, is in a transform of `n`.
pub(crate) fn bin(k: i32, n: usize) -> usize {
    k.rem_euclid(n as i32) as usize
}

/// The timing error a [`SyncFit`] shows, in samples, for a sync signal of `nb`.
pub(crate) fn timing(fit: &SyncFit, nb: usize) -> f64 {
    -fit.phase * nb as f64 / TAU
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::testsig::Rng;

    /// A carrier inside the channel appears in the band it belongs to, in step
    /// with what went in, and hardly at all in the other.
    #[test]
    fn the_bands_split_the_channel_without_shifting_it() {
        for (hz, in_outer) in [(20_000.0, false), (-60_000.0, false), (180_000.0, true)] {
            let tone: Vec<Complex32> = (0..8 * HOP)
                .map(|i| {
                    let turn = (hz * i as f64 / FS).fract() * TAU;
                    Complex32::new(turn.cos() as f32, turn.sin() as f32)
                })
                .collect();
            let mut bands = Bands::new();
            for (n, block) in tone.as_chunks::<HOP>().0.iter().enumerate() {
                let (inner, outer) = bands.split(block);
                if n < 2 {
                    continue;
                }
                let (its, other) = if in_outer { (outer, inner) } else { (inner, outer) };
                let expect = &tone[n * HOP - DELAY..];
                let error = its.iter().zip(expect).map(|(a, b)| (a - b).norm()).fold(0.0, f32::max);
                assert!(error < 1e-2, "{hz} Hz: {error}");
                let leak = other.iter().map(|z| z.norm()).fold(0.0, f32::max);
                assert!(leak < 1e-2, "{hz} Hz leaks at {leak}");
            }
        }
    }

    fn candidates(lag: usize, x: &[Complex32]) -> Vec<Candidate> {
        let mut corr = AutoCorr::new(false, lag);
        x.iter().enumerate().filter_map(|(i, &z)| corr.push(i as i64, z)).collect()
    }

    /// A made-up beacon in noise: a prefix and two copies of one signal. It is
    /// found where it is, with its carrier offset; noise and a steady carrier
    /// are not beacons.
    #[test]
    fn a_repeated_signal_is_found_and_nothing_else_is() {
        let mut rng = Rng::new(3);
        let (lag, prefix, at) = (512, 332, 5000);
        let hz = 300.0;
        let body: Vec<Complex32> =
            (0..lag).map(|_| Complex32::new(rng.gauss(), rng.gauss())).collect();
        let mut x: Vec<Complex32> =
            (0..20_000).map(|_| 0.3 * Complex32::new(rng.gauss(), rng.gauss())).collect();
        assert!(candidates(lag, &x).is_empty(), "noise repeats nothing");
        for i in 0..prefix + 2 * lag {
            // The prefix is the end of the body.
            let z = body[(i + 2 * lag - prefix) % lag];
            let turn = TAU * hz * i as f64 / FS;
            x[at + i] += z * Complex32::new(turn.cos() as f32, turn.sin() as f32);
        }
        let found = candidates(lag, &x);
        assert_eq!(found.len(), 1, "{found:?}");
        let c = found[0];
        let (from, to) = (at as i64, (at + prefix) as i64);
        assert!((c.start - from).abs() < 60 && (c.end - to).abs() < 60, "{c:?}");
        let offset = -c.sum.arg() * FS / (TAU * lag as f64);
        assert!((offset - hz).abs() < 30.0, "{offset} Hz");

        let carrier = vec![Complex32::new(1.0, 0.0); 20_000];
        assert!(candidates(lag, &carrier).is_empty());
    }
}
