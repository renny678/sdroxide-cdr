// SPDX-License-Identifier: GPL-3.0-or-later

//! The analogue FM programme in the middle of a CDR channel.
//!
//! Most CDR stations send their digital signal in two sidebands beside the FM
//! programme they always had. The channel the decoder gets holds both, so the
//! programme is taken out of it here, with the demodulator of the WFM mode and
//! a filter of its own that leaves the sidebands out. It runs all the time:
//! going from the analogue programme to a digital one and back is a matter of
//! which of the two is played.

use std::collections::VecDeque;

use num_complex::Complex32;
use sdroxide_dsp::{Ddc, Demodulator, channel_target, make_demod};
use sdroxide_types::Mode;

use crate::audio::AUDIO_RATE;
use crate::resample::Resampler;

/// Silence ahead of the first sound, in frames of the output: more than the
/// filters on the way hold back, so that a block always finds its sound there.
const LEAD: usize = (0.01 * AUDIO_RATE) as usize;

/// How much of the way from one programme to the other a frame of the output
/// makes: 10 ms for all of it, which is too slow to click.
const FADE: f32 = (1.0 / (0.01 * AUDIO_RATE)) as f32;

/// The analogue programme of a channel, as sound at [`AUDIO_RATE`].
pub(crate) struct Analogue {
    ddc: Ddc,
    demod: Box<dyn Demodulator>,
    /// Sum and difference up or down to [`AUDIO_RATE`], as one pair.
    resampler: Resampler,
    carrier: Carrier,
    channel: Vec<Complex32>,
    sum: Vec<f32>,
    side: Vec<f32>,
    pairs: Vec<Complex32>,
    resampled: Vec<Complex32>,
    /// Sound waiting to be played, the sum in the real part.
    queue: VecDeque<Complex32>,
    /// How much of what is heard is the analogue programme, 0 to 1.
    heard: f32,
}

impl Analogue {
    /// For a channel of `channel_rate` samples per second.
    pub fn new(channel_rate: f64) -> Self {
        let ddc = Ddc::new(channel_rate, channel_target(Mode::Wfm));
        let demod = make_demod(Mode::Wfm, ddc.out_rate()).expect("WFM has a demodulator");
        Analogue {
            resampler: Resampler::new(demod.audio_rate(), AUDIO_RATE),
            ddc,
            demod,
            carrier: Carrier::default(),
            channel: Vec::new(),
            sum: Vec::new(),
            side: Vec::new(),
            pairs: Vec::new(),
            resampled: Vec::new(),
            queue: VecDeque::from(vec![Complex32::default(); LEAD]),
            heard: 0.0,
        }
    }

    /// Demodulate a block of the channel.
    pub fn process(&mut self, iq: &[Complex32]) {
        self.channel.clear();
        self.ddc.process(iq, &mut self.channel);
        self.carrier.update(&self.channel);

        self.sum.clear();
        self.side.clear();
        self.demod.process(&self.channel, &mut self.sum);
        if !self.demod.take_side(&mut self.side) {
            self.side.resize(self.sum.len(), 0.0);
        }
        self.pairs.clear();
        self.pairs.extend(self.sum.iter().zip(&self.side).map(|(&m, &s)| Complex32::new(m, s)));
        self.resampled.clear();
        self.resampler.process(&self.pairs, &mut self.resampled);
        self.queue.extend(&self.resampled);
    }

    /// Lay the analogue programme over a block of the digital one, `sum` and
    /// `side`, as far as it is the one to be `on`. The block's worth of it is
    /// used up either way.
    pub fn mix_into(&mut self, on: bool, sum: &mut [f32], side: &mut [f32]) {
        let step = if on { FADE } else { -FADE };
        for (m, s) in sum.iter_mut().zip(side) {
            let z = self.queue.pop_front().unwrap_or_default();
            self.heard = (self.heard + step).clamp(0.0, 1.0);
            *m += (z.re - *m) * self.heard;
            *s += (z.im - *s) * self.heard;
        }
    }

    /// There is an FM carrier in the middle of the channel.
    pub fn on_the_air(&self) -> bool {
        self.carrier.there
    }

    /// Another station: what was measured is not of this one.
    pub fn restart(&mut self) {
        self.carrier = Carrier::default();
    }

    /// Whether the programme is in stereo.
    pub fn stereo(&self) -> bool {
        self.demod.stereo_locked()
    }

    /// `false` for mono, whatever the station sends.
    pub fn set_stereo_enabled(&mut self, on: bool) {
        self.demod.set_stereo_enabled(on);
    }

    /// Power of the programme alone, in dBFS.
    pub fn power_dbfs(&self) -> f32 {
        self.demod.power_dbfs()
    }
}

/// Tells an FM carrier from noise and from a digital signal.
///
/// FM keeps its amplitude, whatever it carries; the other two are made of so
/// many parts that theirs is random. The mean of the squared power over the
/// square of its mean is 1 for the one and 2 for the others.
#[derive(Default)]
struct Carrier {
    n: usize,
    power: f64,
    squared: f64,
    /// The measure, averaged, and how many stretches are in it.
    ratio: f64,
    stretches: u32,
    there: bool,
}

impl Carrier {
    /// Samples measured in one go, some 4 ms: short enough that a step of the
    /// gain or a fade does not look like a change of the amplitude for long.
    const STRETCH: usize = 1024;
    /// Stretches averaged, about 100 ms.
    const AVERAGE: u32 = 25;
    /// Below the first there is a carrier, which is one at least 4 dB above the
    /// noise, and above the second there is none.
    const THERE: f64 = 1.5;
    const GONE: f64 = 1.75;

    fn update(&mut self, channel: &[Complex32]) {
        for z in channel {
            let power = f64::from(z.norm_sqr());
            self.power += power;
            self.squared += power * power;
            self.n += 1;
            if self.n < Self::STRETCH {
                continue;
            }
            let (n, power, squared) = (self.n as f64, self.power, self.squared);
            (self.n, self.power, self.squared) = (0, 0.0, 0.0);
            // Nothing at all is no carrier either.
            let ratio = n * squared / (power * power);
            let ratio = if ratio.is_finite() { ratio.min(4.0) } else { 2.0 };
            self.stretches = (self.stretches + 1).min(Self::AVERAGE);
            self.ratio += (ratio - self.ratio) / f64::from(self.stretches);
            if self.stretches == Self::AVERAGE {
                let limit = if self.there { Self::GONE } else { Self::THERE };
                self.there = self.ratio < limit;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::testsig::Rng;

    /// An FM carrier is told from noise and from silence, and is not lost over
    /// some noise on it.
    #[test]
    fn a_carrier_is_told_from_noise() {
        let mut rng = Rng::new(17);
        let mut there = |carrier: f32, noise: f32| {
            let mut measured = Carrier::default();
            let x: Vec<Complex32> = (0..60 * Carrier::STRETCH)
                .map(|i| {
                    let phase = 9.0 * (i as f32 * 0.02).sin();
                    Complex32::from_polar(carrier, phase)
                        + noise * Complex32::new(rng.gauss(), rng.gauss())
                })
                .collect();
            measured.update(&x);
            measured.there
        };
        assert!(there(0.3, 0.0));
        assert!(there(0.3, 0.05), "12 dB above the noise");
        assert!(!there(0.0, 0.1), "noise alone");
        assert!(!there(0.0, 0.0), "silence");
    }

    /// The sound keeps time with the channel at any rate the decoder takes, and
    /// going over to it and back fades.
    #[test]
    fn the_sound_keeps_time_and_fades() {
        for rate in [512_000.0, 816_000.0, 1e6, 1.536e6, 1.9e6] {
            let mut analogue = Analogue::new(rate);
            // A steady deviation of 30 kHz up and down again, 500 times a second.
            let mut phase = 0f64;
            let iq: Vec<Complex32> = (0..(0.5 * rate) as usize)
                .map(|n| {
                    let tone = (std::f64::consts::TAU * 500.0 * n as f64 / rate).sin();
                    phase += std::f64::consts::TAU * 30_000.0 * tone / rate;
                    Complex32::from_polar(0.2, phase as f32)
                })
                .collect();
            let mut heard = Vec::new();
            for block in iq.chunks((rate / 100.0) as usize) {
                analogue.process(block);
                let (mut sum, mut side) = (vec![0.0; 480], vec![0.0; 480]);
                analogue.mix_into(true, &mut sum, &mut side);
                heard.extend(sum);
            }
            assert!(analogue.on_the_air(), "{rate}");
            // As much waits as was put there at the start, less the filters.
            assert!((1..=LEAD).contains(&analogue.queue.len()), "{}", analogue.queue.len());
            let late = &heard[heard.len() / 2..];
            let peak = late.iter().fold(0f32, |a, v| a.max(v.abs()));
            assert!((0.2..0.35).contains(&peak), "{rate}: {peak}");

            let (mut sum, mut side) = (vec![0.0; 960], vec![0.0; 960]);
            analogue.queue.resize(960, Complex32::new(1.0, 0.5));
            analogue.mix_into(false, &mut sum, &mut side);
            assert!(sum[700..].iter().chain(&side[700..]).all(|&v| v == 0.0));
        }
    }
}
