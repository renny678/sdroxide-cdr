// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//
// Ported from OnAir SDR v5.3 (core/src/cdr/cdr_gen.cpp) to Rust for sdroxide,
// 2026-12-21. See ../../ADDITIONAL-TERMS.md.

//! A CDR station to test the receiver with, since there is none to be had on a
//! test bench: the multiplex, the channel coding and the OFDM of the standard,
//! with an analogue FM programme beside it, noise, and what a real radio does to
//! a signal.
//!
//! Nothing of the program uses this. It is public for the tests and the example
//! of this crate.

use std::f64::consts::{PI, TAU};
use std::sync::Arc;

use num_complex::Complex32;
use rustfft::{Fft, FftPlanner};
use sdroxide_types::{CdrCodeRate, CdrModulation};

use crate::layout::{Elem, Layout};
use crate::ldpc;
use crate::mux::{AudioUnit, DATA_BROADCAST, DataUnit, Nit, Smct, SmctEntry};
use crate::params::{FS, SUBFRAME_LEN};
use crate::phy::{
    SysInfo, conv_encode, interleaver, map_bits, physical_to_logical, scramble, unpack,
};
use crate::resample::Resampler;

mod encoder;
pub mod impair;
pub mod write;

pub use encoder::Encoder;

/// A small random number generator that gives the same numbers everywhere.
pub struct Rng {
    state: u64,
    /// The second of the two normal numbers one draw makes.
    spare: Option<f32>,
}

impl Rng {
    /// The sequence of `seed`.
    pub fn new(seed: u32) -> Self {
        Rng { state: seed.into(), spare: None }
    }

    /// The next 64 random bits (SplitMix64).
    fn draw(&mut self) -> u64 {
        self.state = self.state.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let z = (self.state ^ (self.state >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        let z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }

    /// 0 or 1.
    pub fn bit(&mut self) -> u8 {
        (self.draw() >> 63) as u8
    }

    /// A random byte.
    pub fn byte(&mut self) -> u8 {
        (self.draw() >> 56) as u8
    }

    /// Evenly spread, above 0 and up to 1.
    pub fn uniform(&mut self) -> f64 {
        ((self.draw() >> 11) + 1) as f64 / (1u64 << 53) as f64
    }

    /// Normally distributed, with a variance of 1.
    pub fn gauss(&mut self) -> f32 {
        if let Some(v) = self.spare.take() {
            return v;
        }
        let r = (-2.0 * self.uniform().ln()).sqrt();
        let (sin, cos) = (TAU * self.uniform()).sin_cos();
        self.spare = Some((r * sin) as f32);
        (r * cos) as f32
    }
}

/// The services of the test station: the main programme, a second one, and one
/// that only sends text.
pub const SERVICES: [u16; 3] = [0x1001, 0x1002, 0x1003];

/// Real coded sound for the main programme.
#[derive(Debug, Clone)]
pub struct Sound {
    /// The units, sent over and over.
    pub units: Vec<Vec<u8>>,
    /// How many of them last one logical frame.
    pub per_frame: usize,
    /// What the header says of the sample rate (Table 9).
    pub sample_rate_code: u8,
}

/// What the test station sends.
#[derive(Debug, Clone)]
pub struct Config {
    /// Transmission mode.
    pub tm: u8,
    /// Spectrum mode.
    pub sm: u8,
    /// Constellation of the service data.
    pub msd: CdrModulation,
    /// Code rate of the service data.
    pub rate: CdrCodeRate,
    /// Constellation of the service description.
    pub sdi: CdrModulation,
    /// Sub-frame allocation, 1 to 3.
    pub alloc: u8,
    /// An analogue FM programme in the middle, in the modes that leave room for
    /// one.
    pub analogue: bool,
    /// The network's name, as bytes.
    pub network: Vec<u8>,
    /// The text of the third service, or `None` to do without that service.
    pub text: Option<Vec<u8>>,
    /// The sound of the first service. Without one its units are random bytes,
    /// which no decoder takes for sound.
    pub sound: Option<Sound>,
}

impl Default for Config {
    fn default() -> Self {
        Config {
            tm: 1,
            sm: 1,
            msd: CdrModulation::Qpsk,
            rate: CdrCodeRate::ThreeQuarters,
            sdi: CdrModulation::Qpsk,
            alloc: 1,
            analogue: true,
            network: "CDR 测试".as_bytes().to_vec(),
            text: Some("CDR test signal. 测试信号。".as_bytes().to_vec()),
            sound: None,
        }
    }
}

/// How the test station divides up its multiplex.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Plan {
    /// Bytes in a service multiplex frame.
    pub capacity: usize,
    /// Bytes of sound each of the two programmes sends in a logical frame, at
    /// most.
    pub sound: [usize; 2],
}

impl Plan {
    /// The bit rate programme `i` announces, in units of 100 bit/s: 64 bits in
    /// the 640 ms of a logical frame.
    pub fn rate_100(&self, i: usize) -> u16 {
        (self.sound[i] / 8) as u16
    }
}

/// Makes the signal, one sub-frame after the other, at 816 kS/s.
pub struct Transmitter {
    config: Config,
    layout: &'static Layout,
    plan: Plan,
    symbol: Arc<dyn Fft<f32>>,
    beacon: Arc<dyn Fft<f32>>,
    /// The data elements of the four logical frames of this super frame.
    logical: Vec<Vec<Complex32>>,
    /// The sub-frame of the super frame that comes next.
    slot: usize,
    start_time: u32,
    next_unit: usize,
    /// The end of the last symbol's edge, which reaches into the next
    /// sub-frame.
    tail: Vec<Complex32>,
    /// Makes the mean power 1.
    scale: f32,
    rng: Rng,
}

impl Transmitter {
    /// A transmitter for `config`, or `None` for a mode the standard does not
    /// define.
    pub fn new(config: Config) -> Option<Self> {
        let layout = Layout::get(config.tm, config.sm)?;
        let tp = layout.tp;
        // Data elements have a mean power of 1, pilots and system information
        // one of 2.
        let energy: f64 =
            layout.kind.iter().map(|k| if *k == Elem::Data { 1.0 } else { 2.0 }).sum();
        let mut planner = FftPlanner::new();
        Some(Transmitter {
            plan: plan(&config, layout),
            layout,
            symbol: planner.plan_fft_inverse(tp.ns),
            beacon: planner.plan_fft_inverse(tp.nb),
            logical: Vec::new(),
            slot: 16,
            start_time: 0,
            next_unit: 0,
            tail: vec![Complex32::default(); tp.tg],
            scale: ((tp.sn * tp.ns) as f64 / energy).sqrt() as f32,
            rng: Rng::new(1),
            config,
        })
    }

    /// How the multiplex is divided up.
    pub fn plan(&self) -> Plan {
        self.plan
    }

    /// Append the next sub-frame to `out`: `SUBFRAME_LEN` samples with a mean
    /// power of about 1.
    pub fn next_subframe(&mut self, out: &mut Vec<Complex32>) {
        if self.slot == 16 {
            self.logical = (0..4).map(|_| self.logical_frame()).collect();
            self.slot = 0;
        }
        self.sub_frame(self.slot / 4, self.slot % 4, out);
        self.slot += 1;
    }

    /// The data elements of one logical frame.
    fn logical_frame(&mut self) -> Vec<Complex32> {
        let l = self.layout;
        let mut elements = vec![Complex32::default(); 4 * l.sub_len()];
        let mut place = |positions: &[u32], bits: &[u8], modulation: CdrModulation| {
            for (&p, bits) in positions.iter().zip(bits.chunks_exact(modulation.bits())) {
                elements[p as usize] = map_bits(bits, modulation, 1.0);
            }
        };

        let mut bits = unpack(&self.control_frame(), l.sdi_bits(self.config.sdi));
        scramble(&mut bits);
        let code = conv_encode(&bits);
        let sent: Vec<u8> = interleaver(code.len()).iter().map(|&i| code[i as usize]).collect();
        place(&l.sdis_pos, &sent, self.config.sdi);

        let mut bits = unpack(&self.service_frame(), 8 * self.plan.capacity);
        scramble(&mut bits);
        let encoder = Encoder::get(self.config.rate);
        let mut words = Vec::with_capacity(l.code_words(self.config.msd) * ldpc::BITS);
        for info in bits.chunks_exact(ldpc::info_bits(self.config.rate)) {
            encoder.encode(info, &mut words);
        }
        place(&l.msds_pos, &words, self.config.msd);
        elements
    }

    fn control_frame(&self) -> Vec<u8> {
        let count = if self.config.text.is_some() { 3 } else { 2 };
        let smct = Smct {
            segment: 0,
            segments: 1,
            update: 0,
            frames: vec![SmctEntry {
                smf_id: 1,
                hier: false,
                tx_mode: 0xF,
                services: SERVICES[..count].to_vec(),
            }],
        };
        let nit = Nit {
            segment: 0,
            update: 0,
            country: *b"CHN",
            network_id: 0x100,
            freqs_10hz: vec![10_610_000],
            name: self.config.network.clone(),
        };
        write::control_frame(&[write::smct(&smct), write::nit(&nit)])
    }

    fn service_frame(&mut self) -> Vec<u8> {
        let (first, sample_rate_code) = match &self.config.sound {
            Some(sound) => {
                let units = (0..sound.per_frame)
                    .map(|i| sound.units[(self.next_unit + i) % sound.units.len()].clone())
                    .collect();
                self.next_unit += sound.per_frame;
                (units, sound.sample_rate_code)
            }
            None => (self.noise_units(self.plan.sound[0], 30), 7),
        };
        let second = self.noise_units(self.plan.sound[1], 20);
        let programme =
            |i: usize, units: Vec<Vec<u8>>, sample_rate_code, channels_code| write::Sub {
                start_time: Some(self.start_time),
                streams: vec![write::Stream {
                    rate_100: self.plan.rate_100(i),
                    sample_rate_code,
                    channels_code,
                    language: *b"chi",
                }],
                audio: units
                    .into_iter()
                    .map(|data| AudioUnit { data, ..AudioUnit::default() })
                    .collect(),
                data: Vec::new(),
            };
        let mut subs = vec![
            programme(0, first, sample_rate_code, 2).bytes(),
            programme(1, second, 5, 1).bytes(),
        ];
        if let Some(text) = &self.config.text {
            let text = write::Sub {
                start_time: Some(self.start_time),
                data: vec![DataUnit { kind: DATA_BROADCAST, data: text.clone() }],
                ..write::Sub::default()
            };
            subs.push(text.bytes());
        }
        self.start_time += 14_400;
        write::service_frame(1, &subs, self.plan.capacity)
    }

    /// `total` random bytes in `count` units. None of them starts like a frame
    /// of sound.
    fn noise_units(&mut self, total: usize, count: usize) -> Vec<Vec<u8>> {
        (0..count)
            .map(|i| {
                let len = total / count + usize::from(i < total % count);
                (0..len).map(|k| if k == 0 { 0 } else { self.rng.byte() }).collect()
            })
            .collect()
    }

    /// Append physical sub-frame `sub` of physical frame `frame` to `out`.
    fn sub_frame(&mut self, frame: usize, sub: usize, out: &mut Vec<Complex32>) {
        let l = self.layout;
        let tp = l.tp;
        let (p, q) = physical_to_logical(self.config.alloc, frame, sub);
        let si = SysInfo {
            // Table 3 counts from 0 in steps of 50 kHz.
            nominal: (l.spec.nominal_khz / 50) as u8,
            spectrum: self.config.sm,
            frame: frame as u8,
            subframe: sub as u8,
            alloc: self.config.alloc,
            sdi_mod: self.config.sdi.code(),
            msd_mod: self.config.msd.code(),
            rate: self.config.rate.code(),
            ..SysInfo::default()
        }
        .symbols();

        let mut signal = vec![Complex32::default(); SUBFRAME_LEN + tp.tg];
        signal[..tp.tg].copy_from_slice(&self.tail);

        // The beacon: a prefix and the sync signal twice.
        let mut x = vec![Complex32::default(); tp.nb];
        for (&k, &z) in l.sync_carrier.iter().zip(&l.beacon_seq) {
            x[k.rem_euclid(tp.nb as i32) as usize] = z;
        }
        self.beacon.process(&mut x);
        let gain = self.scale / (tp.nb as f32).sqrt();
        x.iter_mut().for_each(|z| *z *= gain);
        window_in(&mut signal, &x.repeat(2), tp.tbcp, tp.tg);

        let gain = self.scale / (tp.ns as f32).sqrt();
        for a in 0..tp.sn {
            let mut x = vec![Complex32::default(); tp.ns];
            for (c, &k) in l.carrier.iter().enumerate() {
                let e = a * l.cols + c;
                x[k.rem_euclid(tp.ns as i32) as usize] = gain
                    * match l.kind[e] {
                        Elem::Si(symbol) => si[usize::from(symbol)],
                        Elem::Pilot => l.pilot[e],
                        Elem::Data => self.logical[p][q * l.sub_len() + e],
                    };
            }
            self.symbol.process(&mut x);
            window_in(&mut signal[tp.tb + a * tp.ts..], &x, tp.tcp, tp.tg);
        }
        out.extend_from_slice(&signal[..SUBFRAME_LEN]);
        self.tail.copy_from_slice(&signal[SUBFRAME_LEN..]);
    }
}

/// Add `body` with a cyclic prefix of `prefix` samples to `signal`, its edges
/// `edge` samples wide and rounded (5.9.2): the falling one overlaps the rising
/// one of the next.
fn window_in(signal: &mut [Complex32], body: &[Complex32], prefix: usize, edge: usize) {
    let end = prefix + body.len();
    for (t, y) in signal.iter_mut().take(end + edge).enumerate() {
        let gain = if t < edge {
            0.5 - 0.5 * (PI * (t as f64 + 0.5) / edge as f64).cos()
        } else if t >= end {
            0.5 + 0.5 * (PI * ((t - end) as f64 + 0.5) / edge as f64).cos()
        } else {
            1.0
        };
        *y += body[(t + body.len() - prefix) % body.len()] * gain as f32;
    }
}

/// Fill most of the multiplex with the two programmes.
fn plan(config: &Config, layout: &Layout) -> Plan {
    /// What the headers of a full frame take.
    const HEADERS: usize = 470;
    let capacity = layout.msd_bits(config.msd, config.rate) / 8;
    let text = config.text.as_ref().map_or(0, |t| t.len() + 20);
    let room = capacity.saturating_sub(HEADERS + text).max(100);
    // In whole units of 100 bit/s, 8 bytes a logical frame.
    let whole = |bytes: usize| bytes / 8 * 8;
    let first = match &config.sound {
        Some(sound) => {
            let units = &sound.units;
            let sum = |from: usize| -> usize {
                (0..sound.per_frame).map(|i| units[(from + i) % units.len()].len()).sum()
            };
            (0..units.len()).map(sum).max().unwrap_or(0).next_multiple_of(8)
        }
        None => whole(room * 55 / 100),
    };
    Plan { capacity, sound: [first, whole((room * 35 / 100).min(room.saturating_sub(first)))] }
}

/// The test station as a radio would deliver it: beside its FM programme, off
/// centre and in noise, at any rate.
pub struct Source {
    transmitter: Transmitter,
    resampler: Resampler,
    rate: f64,
    sub_frame: Vec<Complex32>,
    /// Digital signal waiting to go out.
    queue: Vec<Complex32>,
    /// Amplitude of the digital signal.
    level: f32,
    /// The peak deviation of the FM programme, if there is one.
    deviation: Option<f64>,
    /// Phases of its two tones, of its carrier, and of the offset.
    tones: [f64; 2],
    carrier: f64,
    offset: f64,
    offset_hz: f64,
    /// Standard deviation of the noise on either axis.
    noise: f32,
    rng: Rng,
}

impl Source {
    /// `config` at `rate` samples per second, `offset_hz` off centre, with noise
    /// `snr_db` below the digital signal in the bandwidth of its carriers. 100
    /// dB or more is no noise at all. `None` for a mode the standard does not
    /// define.
    pub fn new(config: Config, rate: f64, snr_db: f64, offset_hz: f64) -> Option<Self> {
        let layout = Layout::get(config.tm, config.sm)?;
        let deviation = match layout.spec.inner_khz {
            _ if !config.analogue => None,
            0 => None,
            // A stereo programme keeps the middle 300 kHz, a mono one 200 kHz.
            150.. => Some(50_000.0),
            _ => Some(30_000.0),
        };
        let level = if deviation.is_some() { 0.08f32 } else { 0.2 };
        let bandwidth = layout.cols as f64 * layout.tp.carrier_hz();
        let noise = if snr_db >= 100.0 {
            0.0
        } else {
            let power = f64::from(level).powi(2) / 10f64.powf(snr_db / 10.0);
            (power * rate / bandwidth / 2.0).sqrt() as f32
        };
        Some(Source {
            transmitter: Transmitter::new(config)?,
            resampler: Resampler::new(FS, rate),
            rate,
            sub_frame: Vec::with_capacity(SUBFRAME_LEN),
            queue: Vec::new(),
            level,
            deviation,
            tones: [0.0; 2],
            carrier: 0.0,
            offset: 0.0,
            offset_hz,
            noise,
            rng: Rng::new(7),
        })
    }

    /// The next `seconds` of the signal.
    pub fn take(&mut self, seconds: f64) -> Vec<Complex32> {
        let n = (seconds * self.rate) as usize;
        while self.queue.len() < n {
            self.sub_frame.clear();
            self.transmitter.next_subframe(&mut self.sub_frame);
            self.resampler.process(&self.sub_frame, &mut self.queue);
        }
        let rest = self.queue.split_off(n);
        let mut out = std::mem::replace(&mut self.queue, rest);
        for z in &mut out {
            *z *= self.level;
        }
        if let Some(deviation) = self.deviation {
            // Ten times the power of the digital signal.
            let amplitude = self.level * 10f32.sqrt();
            for z in &mut out {
                let [one, two] = self.tones;
                let programme = 0.6 * one.sin() + 0.4 * two.sin();
                self.tones = [
                    (one + TAU * 1000.0 / self.rate) % TAU,
                    (two + TAU * 2300.0 / self.rate) % TAU,
                ];
                self.carrier = (self.carrier + TAU * deviation * programme / self.rate) % TAU;
                *z += Complex32::from_polar(amplitude, self.carrier as f32);
            }
        }
        if self.offset_hz != 0.0 {
            for z in &mut out {
                *z *= Complex32::from_polar(1.0, self.offset as f32);
                self.offset = (self.offset + TAU * self.offset_hz / self.rate) % TAU;
            }
        }
        if self.noise > 0.0 {
            for z in &mut out {
                *z += self.noise * Complex32::new(self.rng.gauss(), self.rng.gauss());
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The mean power is 1, the beacon repeats, and one sub-frame runs into the
    /// next without a click.
    #[test]
    fn the_transmitter_keeps_its_level_and_repeats_its_beacon() {
        for (tm, sm) in [(1, 1), (2, 10), (3, 23)] {
            let mut tx = Transmitter::new(Config { tm, sm, ..Config::default() }).unwrap();
            let mut x = Vec::new();
            tx.next_subframe(&mut x);
            tx.next_subframe(&mut x);
            assert_eq!(x.len(), 2 * SUBFRAME_LEN);
            let power = x.iter().map(|z| z.norm_sqr()).sum::<f32>() / x.len() as f32;
            assert!((power - 1.0).abs() < 0.05, "{tm}/{sm}: {power}");
            let tp = Layout::get(tm, sm).unwrap().tp;
            let first = &x[SUBFRAME_LEN + tp.tbcp..];
            for i in 0..tp.nb {
                assert!((first[i] - first[i + tp.nb]).norm() < 1e-3, "{tm}/{sm} sample {i}");
            }
        }
        assert!(Transmitter::new(Config { tm: 4, ..Config::default() }).is_none());
    }

    #[test]
    fn the_random_numbers_are_normal() {
        let mut rng = Rng::new(3);
        let v: Vec<f64> = (0..200_000).map(|_| rng.gauss().into()).collect();
        let mean = v.iter().sum::<f64>() / v.len() as f64;
        let variance = v.iter().map(|x| x * x).sum::<f64>() / v.len() as f64;
        assert!(mean.abs() < 0.01 && (variance - 1.0).abs() < 0.02, "{mean} {variance}");
    }
}
