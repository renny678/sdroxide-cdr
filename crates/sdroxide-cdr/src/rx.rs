// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//
// Ported from OnAir SDR v5.3 (core/src/cdr/cdr_rx.cpp) to Rust for sdroxide,
// 2026-12-21. See ../ADDITIONAL-TERMS.md.

//! The CDR receiver: channel I/Q in, services out.
//!
//! The channel is resampled to the 816 kS/s the standard counts in. A beacon is
//! searched for by its repetition (`search.rs`); its sync sequence then tells
//! the spectrum mode, the timing and the whole carrier offset. From there on
//! every sub-frame is followed by its own beacon, equalised on its scattered
//! pilots, and read: the system information of each one, and the service
//! description and the service data of every four that make a logical frame.
//!
//! What a mode pair cannot be told from alone, the receiver does not guess at:
//! an analogue FM programme puts strong lines on the beacon's carriers, and a
//! lock that never reads system information is dropped and not tried again for
//! a while.

use std::collections::BTreeMap;
use std::f32::consts::SQRT_2;
use std::f64::consts::TAU;

use num_complex::{Complex32, Complex64};
use sdroxide_types::{CdrCodeRate, CdrModulation, CdrService};
use tracing::{debug, info};

use crate::layout::{Elem, Layout};
use crate::ldpc::{self, Ldpc};
use crate::mux::{AudioUnit, ControlFrame, DATA_BROADCAST, ServiceFrame, Smct, SmctEntry};
use crate::params::{FS, LOGICAL_FRAME_S, SI_BITS, SI_CODED, SUBFRAME_LEN, TxParams};
use crate::phy::{SysInfo, conv_decode, demap, interleaver, pack, physical_to_logical, scramble};
use crate::resample::Resampler;
use crate::search::{
    AutoCorr, Bands, Candidate, DELAY, HOP, LAGS, SyncFit, Transforms, bin, sync_fit, timing, widen,
};
use crate::text;

/// Whole sync carriers of offset tried at a beacon, either way: about 19 kHz,
/// far more than any tuning error.
const MAX_SHIFT: i32 = 24;
/// The furthest a station is taken for the one tuned in. The short beacon's sync
/// carriers are twice as far apart, and its shifts reach 38 kHz, where a radio
/// never is: what fits there is a chance likeness in the programme of an FM
/// station.
const MAX_OFFSET_HZ: f64 = 15_000.0;

/// How well the scattered pilots have to fit before a lock is believed. A real
/// signal shows 0.9; the lines of an analogue FM programme 0.2 to 0.4.
const SURE_PILOTS: f64 = 0.8;
/// The same once the search has been fruitless for [`RELAX_AFTER_S`], for a weak
/// signal. Such a lock is on probation.
const DOUBTFUL_PILOTS: f64 = 0.15;
const RELAX_AFTER_S: f64 = 8.0;

/// Sub-frames in a row without system information before a lock is dropped:
/// one that has read some, a sure one that has not yet, and one on probation.
const STALL_SI: u32 = 8;
const FIRST_SI: u32 = 12;
const PROBATION_SI: u32 = 6;
/// Logical frames in a row, about 5 s, with system information but no data: the
/// timing or the carrier is slightly off for good.
const STALL_DATA: u32 = 8;

/// How long a lock that read nothing is not tried again, and how close another
/// one has to be to count as the same.
const REJECT_FOR_S: f64 = 25.0;
const REJECT_WITHIN_HZ: f64 = 3000.0;

/// Samples past the end of a sub-frame that have to be there before it is
/// processed, for a timing step.
const MARGIN: i64 = 2048;

const SUBFRAME: i64 = SUBFRAME_LEN as i64;

/// What a steady line in the middle of the channel is followed with, per
/// sample: a time constant of 10 ms.
const LINE_GAIN: f32 = (1.0 / (0.010 * FS)) as f32;

/// What a [`Receiver`] hands over besides its [`Telemetry`].
#[derive(Debug, Clone, PartialEq)]
pub enum Event {
    /// The signal was locked onto or lost: what a sound decoder still holds is
    /// from before.
    LockChanged,
    /// The sound the wanted service sent in one logical frame.
    Audio {
        /// The service.
        service: u16,
        /// Its coded frames, in order. The damaged ones are marked, and still
        /// there to keep time.
        units: Vec<AudioUnit>,
    },
    /// A logical frame that should have held sound of the wanted service was
    /// lost whole.
    Gap,
}

/// What a signal carries that this does not decode.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Undecoded {
    /// Hierarchical modulation of the service data.
    pub hierarchical: bool,
    /// Several code rates in the service data.
    pub unequal_protection: bool,
    /// A constellation code the standard reserves.
    pub reserved_modulation: bool,
}

/// What the receiver knows, and what it has counted since it started.
#[derive(Debug, Clone, Default)]
pub struct Telemetry {
    /// Following a signal.
    pub locked: bool,
    /// On weak evidence, and it has not said anything yet that would settle it.
    pub doubtful: bool,
    /// Transmission mode of the last lock.
    pub tm: u8,
    /// Spectrum mode of the last lock.
    pub sm: u8,
    /// Signal to noise ratio on the data carriers, in dB.
    pub snr_db: f32,
    /// Where the signal is, in Hz from the middle of the channel.
    pub offset_hz: f64,
    /// How fast our sample clock runs against the station's, in parts per
    /// million.
    pub clock_ppm: f64,
    /// The system information, once read since the lock.
    pub sys_info: Option<SysInfo>,
    /// The control tables have been read since the lock.
    pub multiplex: bool,
    /// What of the signal cannot be decoded.
    pub undecoded: Undecoded,
    /// Code words of the last logical frame, and how many did not decode.
    pub words: u32,
    pub words_bad: u32,
    /// The network's name, and its country code.
    pub network: String,
    pub country: String,
    /// The services, in the order the configuration table lists them.
    pub services: Vec<CdrService>,
    /// The service whose sound is handed over.
    pub service: Option<u16>,

    pub locks: u64,
    pub unlocks: u64,
    pub si_ok: u64,
    pub si_bad: u64,
    pub control_ok: u64,
    pub control_bad: u64,
    pub tables_bad: u64,
    pub mux_ok: u64,
    pub mux_bad: u64,
    pub words_ok_total: u64,
    pub words_bad_total: u64,
}

/// The signal at 816 kS/s, by absolute sample number.
#[derive(Default)]
struct Samples {
    buf: Vec<Complex32>,
    /// Number of the sample `buf` starts with.
    first: i64,
    /// Read it conjugated: the radio delivers the spectrum mirrored.
    mirror: bool,
}

impl Samples {
    /// Number of the sample after the last one.
    fn end(&self) -> i64 {
        self.first + self.buf.len() as i64
    }

    /// Sample number `i`, zero where there is none.
    fn at(&self, i: i64) -> Complex32 {
        let z = usize::try_from(i - self.first).ok().and_then(|i| self.buf.get(i)).copied();
        match z {
            Some(z) if self.mirror => z.conj(),
            Some(z) => z,
            None => Complex32::default(),
        }
    }

    /// The samples from number `start` on, with a carrier offset of `hz` taken
    /// out. The phase refers to sample 0, so pieces taken apart fit together.
    fn grab(&self, start: i64, hz: f64, out: &mut [Complex32]) {
        let w = -TAU * hz / FS;
        let mut turn = Complex64::from_polar(1.0, (w * start as f64) % TAU);
        let step = Complex64::from_polar(1.0, w);
        for (i, z) in out.iter_mut().enumerate() {
            *z = self.at(start + i as i64) * Complex32::new(turn.re as f32, turn.im as f32);
            turn *= step;
            if i % 256 == 255 {
                turn /= turn.norm();
            }
        }
    }

    /// Forget what is before sample `keep`, now and then in one go.
    fn drop_before(&mut self, keep: i64) {
        let n = (keep - self.first).min(self.buf.len() as i64);
        if n > 65_536 {
            self.buf.drain(..n as usize);
            self.first += n;
        }
    }
}

/// The search for a beacon.
struct Search {
    bands: Bands,
    corr: Vec<AutoCorr>,
    /// Samples waiting for a full block.
    block: Vec<Complex32>,
    /// Number of the next sample to take.
    next: i64,
    /// What looked like a beacon and has not been judged yet.
    pending: Vec<Candidate>,
}

impl Search {
    fn new(from: i64) -> Self {
        let corr = [false, true]
            .into_iter()
            .flat_map(|outer| LAGS.map(|lag| AutoCorr::new(outer, lag)))
            .collect();
        Search {
            bands: Bands::new(),
            corr,
            block: Vec::with_capacity(HOP),
            next: from,
            pending: Vec::new(),
        }
    }

    /// Run over all the samples there are.
    fn advance(&mut self, samples: &Samples) {
        while self.next < samples.end() {
            let n = (samples.end() - self.next).min((HOP - self.block.len()) as i64);
            self.block.extend((self.next..self.next + n).map(|i| samples.at(i)));
            self.next += n;
            if self.block.len() < HOP {
                return;
            }
            let first = self.next - (HOP + DELAY) as i64;
            let (inner, outer) = self.bands.split(&self.block);
            for corr in &mut self.corr {
                let band = if corr.outer { outer } else { inner };
                for (i, &z) in (first..).zip(band) {
                    if i >= 0 {
                        self.pending.extend(corr.push(i, z));
                    }
                }
            }
            self.block.clear();
        }
    }
}

/// A beacon whose sequence and pilots fit.
struct Acquired {
    layout: &'static Layout,
    /// Start of the first OFDM symbol after the beacon.
    first_symbol: f64,
    offset_hz: f64,
    /// How well the pilots fit.
    pilots: f64,
    /// How well the sync sequence fits.
    metric: f64,
    /// Last sample the beacon's repetition starts from.
    end: i64,
}

/// A lock that never read anything.
struct Rejected {
    tm: u8,
    sm: u8,
    offset_hz: f64,
    at_s: f64,
}

/// A signal being followed.
struct Lock {
    layout: &'static Layout,
    /// Start of the next beacon, in samples.
    beacon: f64,
    beacon_at_lock: f64,
    /// Sub-frames processed.
    subs: i64,
    offset_hz: f64,
    /// Where the offset settled; it may not wander far from there.
    offset_settled_hz: f64,
    /// Locked on weak evidence.
    probation: bool,
    snr_db: f32,

    /// Beacons missed, going down again with every good one.
    bad_beacons: u32,
    /// Beacons missed in a row.
    beacons_missed: u32,
    /// Sub-frames whose system information failed, going down with good ones.
    bad_si: u32,
    /// Sub-frames in a row without system information.
    si_missed: u32,
    si_seen: bool,
    /// Logical frames in a row without one good code word.
    data_missed: u32,
    data_seen: bool,
    /// Sub-frames in a row that show the same large timing step.
    step_seen: u32,
    step: f64,
}

impl Lock {
    /// Why the lock is not worth keeping, if it is not.
    fn fault(&self) -> Option<&'static str> {
        let (si_patience, bad_si_most) = match (self.si_seen, self.probation) {
            (true, _) => (STALL_SI, 24),
            (false, true) => (PROBATION_SI, 12),
            (false, false) => (FIRST_SI, 12),
        };
        if !self.offset_hz.is_finite() || !self.beacon.is_finite() {
            Some("numeric error")
        } else if self.bad_beacons >= 12 || self.beacons_missed >= 4 {
            Some("no beacon")
        } else if self.data_missed >= STALL_DATA {
            Some("no data")
        } else if self.bad_si >= bad_si_most || self.si_missed >= si_patience {
            Some("no system information")
        } else {
            None
        }
    }
}

/// One sub-frame, equalised.
struct SubData {
    /// Number of the sub-frame its super frame started with.
    super_frame: i64,
    si: SysInfo,
    cells: Cells,
}

/// Equalised matrix elements, with the noise variance of each.
struct Cells {
    z: Vec<Complex32>,
    noise: Vec<f32>,
}

/// The configuration table, segment by segment as it arrives.
#[derive(Default)]
struct Configuration {
    /// Update counter and segment count of the table being held.
    version: Option<(u8, u8)>,
    segments: BTreeMap<u8, Vec<SmctEntry>>,
}

impl Configuration {
    fn frames(&self) -> impl Iterator<Item = &SmctEntry> {
        self.segments.values().flatten()
    }
}

/// The receiver of one CDR signal.
pub struct Receiver {
    in_rate: f64,
    resampler: Resampler,
    /// The steady line in the middle of the channel.
    line: Complex32,
    samples: Samples,
    transforms: Transforms,
    /// Input samples taken so far, which is the receiver's clock.
    taken: u64,
    search: Search,
    /// The search does not go back before this: the last beacon locked onto.
    search_floor: i64,
    /// When system information was last read, in seconds of signal.
    good_at_s: f64,
    rejected: Vec<Rejected>,
    lock: Option<Lock>,
    /// The four sub-frames of each of the super frame's logical frames.
    store: [[Option<SubData>; 4]; 4],
    configuration: Configuration,
    /// The service to hand the sound of over, if it is not the first.
    wanted: Option<u16>,
    /// The last service frame held sound of the wanted service.
    sounding: bool,
    si_order: Vec<u32>,
    ldpc: ldpc::Work,
    telemetry: Telemetry,
}

impl Receiver {
    /// A receiver for a channel of `in_rate` samples per second.
    pub fn new(in_rate: f64) -> Self {
        Receiver {
            in_rate,
            resampler: Resampler::new(in_rate, FS),
            line: Complex32::default(),
            samples: Samples::default(),
            transforms: Transforms::new(),
            taken: 0,
            search: Search::new(0),
            search_floor: 0,
            good_at_s: 0.0,
            rejected: Vec::new(),
            lock: None,
            store: Default::default(),
            configuration: Configuration::default(),
            wanted: None,
            sounding: false,
            si_order: interleaver(SI_CODED),
            ldpc: ldpc::Work::default(),
            telemetry: Telemetry::default(),
        }
    }

    /// What the receiver knows by now.
    pub fn telemetry(&self) -> &Telemetry {
        &self.telemetry
    }

    /// Hand over the sound of service `id`; of the first one that has any with
    /// `None`, or while there is no such service.
    pub fn listen_to(&mut self, id: Option<u16>) {
        self.wanted = id;
        self.telemetry.service = self.service();
    }

    /// The service whose sound is handed over.
    fn service(&self) -> Option<u16> {
        let audio = || self.telemetry.services.iter().filter(|s| s.audio).map(|s| s.id);
        audio().find(|&id| Some(id) == self.wanted).or_else(|| audio().next())
    }

    /// Seconds of signal so far.
    fn now_s(&self) -> f64 {
        self.taken as f64 / self.in_rate
    }

    /// Take channel I/Q. What it leads to is appended to `events`.
    pub fn feed(&mut self, iq: &[Complex32], events: &mut Vec<Event>) {
        self.taken += iq.len() as u64;
        let from = self.samples.buf.len();
        self.resampler.process(iq, &mut self.samples.buf);
        for z in &mut self.samples.buf[from..] {
            // One sample that is not a number would spoil every sum it enters.
            if !(z.re.is_finite() && z.im.is_finite()) {
                *z = Complex32::default();
            }
            // A direct-conversion radio leaves a line of its own oscillator
            // right in the middle. No mode uses that carrier, but a line looks
            // like itself at any distance, and one half as strong as the signal
            // already hides the beacon from the search.
            self.line += (*z - self.line) * LINE_GAIN;
            *z -= self.line;
        }
        self.work(events);
    }

    fn work(&mut self, events: &mut Vec<Event>) {
        if self.lock.is_none() {
            self.run_search(events);
        }
        while let Some(mut lock) = self.lock.take() {
            if self.samples.end() < lock.beacon.round() as i64 + SUBFRAME + MARGIN {
                self.lock = Some(lock);
                break;
            }
            if read_from(lock.layout, lock.beacon) < self.samples.first {
                // Only after a stall: take the next beacon there is.
                lock.beacon += SUBFRAME as f64;
                lock.subs += 1;
                self.lock = Some(lock);
                continue;
            }
            self.process_subframe(&mut lock, events);
            if let Some(why) = lock.fault() {
                self.unlock(&lock, why, events);
                break;
            }
            self.lock = Some(lock);
        }
        let keep = match &self.lock {
            Some(lock) => lock.beacon as i64,
            None => {
                let next = self.search.next - HOP as i64;
                self.search.pending.iter().map(|c| c.start).fold(next, i64::min)
            }
        };
        self.samples.drop_before(keep - 4096);
    }

    // ------------------------------------------------------------ acquisition

    fn run_search(&mut self, events: &mut Vec<Event>) {
        /// Candidates this close together are of one beacon.
        const GROUP: i64 = 8192;
        self.search.advance(&self.samples);
        // Both bands, both lengths and stray plateaus see something of the same
        // beacon. They are judged together, once all their samples are here, and
        // the most coherent fit wins.
        while let Some(first) = self.search.pending.iter().map(|c| c.start).min() {
            let (group, rest): (Vec<Candidate>, Vec<Candidate>) =
                self.search.pending.iter().copied().partition(|c| c.start - first < GROUP);
            let need = group
                .iter()
                .map(|c| c.end + 2 * c.lag as i64 + 8 * 2288 + 4096)
                .fold(first, i64::max);
            if self.samples.end() < need || self.search.next < first + GROUP + 4096 {
                return;
            }
            self.search.pending = rest;
            let mut best = self.best_fit(&group);
            if best.is_none() {
                // A beacon that fits nothing may be seen in a mirror: I and Q
                // swapped by the radio or by a file format.
                self.samples.mirror = !self.samples.mirror;
                let mirrored: Vec<Candidate> =
                    group.iter().map(|c| Candidate { sum: c.sum.conj(), ..*c }).collect();
                best = self.best_fit(&mirrored);
                if best.is_none() {
                    self.samples.mirror = !self.samples.mirror;
                }
            }
            if let Some(found) = best {
                self.lock_onto(&found, events);
                return;
            }
        }
    }

    fn best_fit(&mut self, group: &[Candidate]) -> Option<Acquired> {
        let mut best: Option<Acquired> = None;
        for c in group {
            if let Some(a) = self.evaluate(c)
                && !self.was_rejected(&a)
                && best.as_ref().is_none_or(|b| a.metric > b.metric)
            {
                best = Some(a);
            }
        }
        best
    }

    fn was_rejected(&self, a: &Acquired) -> bool {
        self.rejected.iter().any(|r| {
            (r.tm, r.sm) == (a.layout.tp.tm, a.layout.spec.index)
                && (r.offset_hz - a.offset_hz).abs() < REJECT_WITHIN_HZ
                && self.now_s() - r.at_s < REJECT_FOR_S
        })
    }

    /// Try a candidate against the beacon of every mode it could be.
    fn evaluate(&mut self, c: &Candidate) -> Option<Acquired> {
        let nb = c.lag;
        let fraction_hz = -c.sum.arg() * FS / (TAU * nb as f64);
        let mid = (c.start + c.end) / 2;
        let copies = self.transform_sync(mid, fraction_hz, nb);

        // The mode and the whole-carrier shift that gather the most energy. A
        // mode whose carriers only catch the edge of the signal can look
        // coherent on a few of them, so coherence alone does not choose; and an
        // analogue programme puts strong lines on the carriers, so only a
        // coherent fit may compete on energy.
        let probe = if nb == 512 { 2 } else { 1 };
        let modes: &[u8] = if c.outer { &[2, 9, 10, 22, 23] } else { &[1, 2] };
        let mut best: Option<(SyncFit, u8, i32)> = None;
        for &sm in modes {
            let layout = Layout::get(probe, sm)?;
            for shift in -MAX_SHIFT..=MAX_SHIFT {
                let fit = sync_fit(&copies, layout, shift);
                if fit.metric >= 0.55
                    && best.as_ref().is_none_or(|(b, ..)| fit.coherent > b.coherent)
                {
                    best = Some((fit, sm, shift));
                }
            }
        }
        let (fit, sm, shift) = best?;

        // The sync signal's period starts this much after `mid`, give or take
        // whole periods; the end of the plateau says how many.
        let nominal = mid as f64 + timing(&fit, nb);
        let about = (c.end + 2 * nb as i64) as f64;
        let first_symbol = nominal + nb as f64 * ((about - nominal) / nb as f64).round();
        let offset_hz = fraction_hz + f64::from(shift) * TxParams::get(probe)?.sync_carrier_hz();

        if offset_hz.abs() > MAX_OFFSET_HZ {
            return None;
        }

        // Modes 1 and 3 share their beacon; the pilots tell them apart, and
        // tell a signal from the lines of an analogue programme.
        let (layout, pilots) = if nb == 512 {
            let l = Layout::get(2, sm)?;
            (l, self.pilot_fit(l, first_symbol, offset_hz))
        } else {
            let (one, three) = (Layout::get(1, sm)?, Layout::get(3, sm)?);
            let a = self.pilot_fit(one, first_symbol, offset_hz);
            let b = self.pilot_fit(three, first_symbol, offset_hz);
            if b > a { (three, b) } else { (one, a) }
        };
        let fruitless = self.now_s() - self.good_at_s > RELAX_AFTER_S;
        let enough = if fruitless { DOUBTFUL_PILOTS } else { SURE_PILOTS };
        if pilots < enough {
            return None;
        }
        Some(Acquired { layout, first_symbol, offset_hz, pilots, metric: fit.metric, end: c.end })
    }

    /// The two copies of a sync signal of `nb` samples, transformed, the first
    /// of them starting at sample `start`.
    fn transform_sync(&mut self, start: i64, offset_hz: f64, nb: usize) -> [Vec<Complex32>; 2] {
        [0, 1].map(|copy| {
            let mut y = vec![Complex32::default(); nb];
            self.samples.grab(start + copy * nb as i64, offset_hz, &mut y);
            self.transforms.forward(&mut y);
            y
        })
    }

    /// How well the scattered pilots of the first symbols after a beacon follow
    /// what was sent, 0 to 1. Only the turn between neighbours counts, which a
    /// small timing error does not change.
    fn pilot_fit(&mut self, l: &Layout, first_symbol: f64, offset_hz: f64) -> f64 {
        let tp = l.tp;
        let early = early_start(tp);
        let mut sum = Complex64::default();
        let mut energy = 0.0f64;
        let mut x = vec![Complex32::default(); tp.ns];
        for a in 1..=6 {
            let start = first_symbol.round() as i64 + (a * tp.ts + tp.tcp - early) as i64;
            self.samples.grab(start, offset_hz, &mut x);
            self.transforms.forward(&mut x);
            let mut before: Option<usize> = None;
            for c in 0..l.cols {
                let e = a * l.cols + c;
                if l.kind[e] != Elem::Pilot {
                    continue;
                }
                if let Some(b) = before.replace(c)
                    && c - b == 12
                    && l.carrier[c] - l.carrier[b] == 12
                {
                    let low = x[bin(l.carrier[b], tp.ns)] * l.pilot[e - 12].conj();
                    let high = x[bin(l.carrier[c], tp.ns)] * l.pilot[e].conj();
                    sum += widen(high * low.conj());
                    energy += f64::from((high.norm_sqr() * low.norm_sqr()).sqrt());
                }
            }
        }
        if energy > 0.0 { sum.norm() / energy } else { 0.0 }
    }

    fn lock_onto(&mut self, a: &Acquired, events: &mut Vec<Event>) {
        let (tm, sm) = (a.layout.tp.tm, a.layout.spec.index);
        let mut beacon = a.first_symbol - a.layout.tp.tb as f64;
        while read_from(a.layout, beacon) < self.samples.first {
            beacon += SUBFRAME as f64;
        }
        info!(
            transmission_mode = tm,
            spectrum_mode = sm,
            offset_hz = a.offset_hz.round(),
            mirrored = self.samples.mirror,
            "CDR signal found"
        );
        self.search.pending.clear();
        self.search_floor = a.end + 1;
        self.lock = Some(Lock {
            layout: a.layout,
            beacon,
            beacon_at_lock: beacon,
            subs: 0,
            offset_hz: a.offset_hz,
            offset_settled_hz: a.offset_hz,
            probation: a.pilots < SURE_PILOTS,
            snr_db: 0.0,
            bad_beacons: 0,
            beacons_missed: 0,
            bad_si: 0,
            si_missed: 0,
            si_seen: false,
            data_missed: 0,
            data_seen: false,
            step_seen: 0,
            step: 0.0,
        });
        let t = &mut self.telemetry;
        t.locks += 1;
        t.locked = true;
        t.doubtful = a.pilots < SURE_PILOTS;
        t.tm = tm;
        t.sm = sm;
        t.offset_hz = a.offset_hz;
        t.clock_ppm = 0.0;
        events.push(Event::LockChanged);
    }

    fn unlock(&mut self, lock: &Lock, why: &str, events: &mut Vec<Event>) {
        info!(why, "CDR signal lost");
        if !(lock.si_seen && lock.data_seen) {
            self.rejected.push(Rejected {
                tm: lock.layout.tp.tm,
                sm: lock.layout.spec.index,
                offset_hz: lock.offset_hz,
                at_s: self.now_s(),
            });
            if self.rejected.len() > 12 {
                self.rejected.remove(0);
            }
        }
        self.store = Default::default();
        self.sounding = false;
        // Never the same beacon again.
        let from = (lock.beacon as i64 - 4096).max(self.samples.first).max(self.search_floor);
        self.search = Search::new(from);
        let t = &mut self.telemetry;
        t.unlocks += 1;
        t.locked = false;
        t.doubtful = false;
        t.sys_info = None;
        t.multiplex = false;
        t.words = 0;
        t.words_bad = 0;
        t.undecoded = Undecoded::default();
        events.push(Event::LockChanged);
    }

    // ------------------------------------------------------------ one sub-frame

    fn process_subframe(&mut self, lock: &mut Lock, events: &mut Vec<Event>) {
        let l = lock.layout;
        let (start, metric) = self.follow_beacon(lock);
        let grid = self.demodulate(l, start.round() as i64, lock.offset_hz);
        let cells = equalise(l, &grid);

        let snr = snr_db(l, &cells);
        lock.snr_db = if lock.subs == 0 { snr } else { 0.8 * lock.snr_db + 0.2 * snr };

        let si = self
            .system_information(l, &cells)
            .filter(|si| si.spectrum == l.spec.index && (1..=3).contains(&si.alloc));
        match si {
            Some(si) => {
                self.telemetry.si_ok += 1;
                self.telemetry.sys_info = Some(si);
                self.telemetry.doubtful = false;
                self.good_at_s = self.now_s();
                lock.bad_si = 0;
                lock.si_missed = 0;
                lock.si_seen = true;
                self.collect(lock, si, cells, events);
            }
            None => {
                self.telemetry.si_bad += 1;
                lock.si_missed += 1;
                // Beside a loud analogue programme the system information can
                // fail while the beacon and the data still track.
                if metric > 0.5 {
                    lock.bad_si = lock.bad_si.saturating_sub(1);
                } else {
                    lock.bad_si += 1;
                }
            }
        }

        lock.beacon = start + SUBFRAME as f64;
        lock.subs += 1;
        let t = &mut self.telemetry;
        t.snr_db = lock.snr_db;
        t.offset_hz = lock.offset_hz;
        if lock.subs > 4 {
            let measured = (lock.beacon - lock.beacon_at_lock) / (lock.subs * SUBFRAME) as f64;
            t.clock_ppm = (measured - 1.0) * 1e6;
        }
    }

    /// Correct timing and carrier on the sub-frame's own beacon. Returns where
    /// the sub-frame starts, and how well the beacon fitted.
    fn follow_beacon(&mut self, lock: &mut Lock) -> (f64, f64) {
        let l = lock.layout;
        let nb = l.tp.nb;
        let nominal = lock.beacon.round();
        let window = read_from(l, nominal);
        let copies = self.transform_sync(window, lock.offset_hz, nb);
        let fit = sync_fit(&copies, l, 0);
        if fit.metric <= 0.12 {
            lock.bad_beacons = (lock.bad_beacons + 1).min(12);
            lock.beacons_missed += 1;
            return (nominal, fit.metric);
        }
        lock.bad_beacons = lock.bad_beacons.saturating_sub(1);
        lock.beacons_missed = 0;

        // The beacon repeats every `nb` samples, so the error is only known to
        // that.
        let period = nb as f64;
        let raw = window as f64 + timing(&fit, nb) - (nominal + l.tp.tbcp as f64);
        let raw = raw - period * (raw / period).round();
        let mut error = 0.0;
        if raw.abs() < 64.0 {
            error = raw;
            lock.step_seen = 0;
        } else if fit.metric > 0.5 {
            error = self.follow_step(lock, nominal, raw);
            // Samples that were lost say nothing of the clock.
            lock.beacon_at_lock += error;
        } else {
            lock.step_seen = 0;
        }

        // Only a beacon that can be trusted steers the carrier: in a deep fade
        // its phase is noise, and the estimate would wander off for good.
        let turn: Complex64 = l
            .sync_carrier
            .iter()
            .map(|&k| widen(copies[1][bin(k, nb)] * copies[0][bin(k, nb)].conj()))
            .sum();
        let off = turn.arg() * FS / (TAU * period);
        if fit.metric > 0.3 && off.is_finite() {
            lock.offset_hz += 0.5 * off.clamp(-500.0, 500.0);
            if lock.subs < 24 {
                lock.offset_settled_hz = lock.offset_hz;
            } else {
                let settled = lock.offset_settled_hz;
                lock.offset_hz = lock.offset_hz.clamp(settled - 3000.0, settled + 3000.0);
            }
        }
        (nominal + error, fit.metric)
    }

    /// The beacon is clearly there, but at another place: samples were lost on
    /// the way from the radio. Returns the step to take, zero to wait for
    /// another sub-frame to show the same.
    fn follow_step(&mut self, lock: &mut Lock, nominal: f64, raw: f64) -> f64 {
        if lock.step_seen > 0 && (raw - lock.step).abs() < 24.0 {
            lock.step_seen += 1;
        } else {
            lock.step_seen = 1;
        }
        lock.step = raw;
        // Of the steps the beacon cannot tell apart, the pilots pick the one.
        let l = lock.layout;
        let period = l.tp.nb as f64;
        let mut best = (raw, -1.0);
        for step in [raw - period, raw, raw + period] {
            if step.abs() > 1.2 * period {
                continue;
            }
            let fit = self.pilot_fit(l, nominal + step + l.tp.tb as f64, lock.offset_hz);
            if fit > best.1 {
                best = (step, fit);
            }
        }
        if best.1 >= 0.5 || (lock.step_seen >= 2 && best.1 >= DOUBTFUL_PILOTS) {
            debug!(samples = best.0.round(), "CDR timing step followed");
            lock.step_seen = 0;
            return best.0;
        }
        if lock.step_seen >= 2 {
            // Nothing fits: search again.
            lock.step_seen = 0;
            lock.beacons_missed = 4;
        }
        0.0
    }

    /// The matrix elements of the sub-frame starting at sample `start`, as
    /// received.
    fn demodulate(&mut self, l: &Layout, start: i64, offset_hz: f64) -> Vec<Complex32> {
        let tp = l.tp;
        let early = early_start(tp);
        // Starting a little inside the cyclic prefix turns every carrier by a
        // known angle.
        let undo: Vec<Complex32> = l
            .carrier
            .iter()
            .map(|&k| {
                let turn = TAU * f64::from(k) * early as f64 / tp.ns as f64;
                Complex32::new(turn.cos() as f32, turn.sin() as f32)
            })
            .collect();
        let mut x = vec![Complex32::default(); tp.ns];
        let mut grid = Vec::with_capacity(l.sub_len());
        for a in 0..tp.sn {
            let symbol = start + (tp.tb + a * tp.ts + tp.tcp - early) as i64;
            self.samples.grab(symbol, offset_hz, &mut x);
            self.transforms.forward(&mut x);
            grid.extend(l.carrier.iter().zip(&undo).map(|(&k, turn)| x[bin(k, tp.ns)] * turn));
        }
        grid
    }

    /// Read the system information: every copy in the sub-frame added up.
    fn system_information(&self, l: &Layout, cells: &Cells) -> Option<SysInfo> {
        let mut sent = [0f32; SI_CODED];
        for (e, kind) in l.kind.iter().enumerate() {
            if let Elem::Si(symbol) = *kind {
                let mut soft = [0f32; 2];
                demap(cells.z[e], cells.noise[e], CdrModulation::Qpsk, SQRT_2, &mut soft);
                let at = 2 * usize::from(symbol);
                sent[at] += soft[0];
                sent[at + 1] += soft[1];
            }
        }
        let bits: [u8; SI_BITS] =
            conv_decode(&deinterleave(&sent, &self.si_order)).try_into().ok()?;
        SysInfo::from_bits(&bits)
    }

    /// Put a sub-frame where it belongs, and decode the logical frame it
    /// completes.
    fn collect(&mut self, lock: &mut Lock, si: SysInfo, cells: Cells, events: &mut Vec<Event>) {
        let (frame, sub) = (usize::from(si.frame), usize::from(si.subframe));
        let (p, q) = physical_to_logical(si.alloc, frame, sub);
        let super_frame = lock.subs - (4 * frame + sub) as i64;
        self.store[p][q] = Some(SubData { super_frame, si, cells });
        let whole =
            self.store[p].iter().all(|s| s.as_ref().is_some_and(|s| s.super_frame == super_frame));
        if !whole {
            return;
        }
        let subs: Vec<SubData> = std::mem::take(&mut self.store[p]).into_iter().flatten().collect();
        self.decode_logical(lock, &subs, events);
    }

    // ------------------------------------------------------------ one logical frame

    fn decode_logical(&mut self, lock: &mut Lock, subs: &[SubData], events: &mut Vec<Event>) {
        let l = lock.layout;
        let si = subs[3].si;
        let sdi = CdrModulation::from_code(si.sdi_mod);
        let msd = CdrModulation::from_code(si.msd_mod);
        self.telemetry.undecoded = Undecoded {
            hierarchical: si.hier != 0,
            unequal_protection: !si.uniform,
            reserved_modulation: sdi.is_none() || msd.is_none(),
        };

        if let Some(modulation) = sdi {
            let sent = soft_bits(l, subs, &l.sdis_pos, modulation);
            let order = interleaver(sent.len());
            let mut bits = conv_decode(&deinterleave(&sent, &order));
            scramble(&mut bits);
            match ControlFrame::parse(&pack(&bits)) {
                Some(frame) => {
                    self.telemetry.control_ok += 1;
                    self.telemetry.multiplex = true;
                    lock.data_seen = true;
                    self.apply_control(frame);
                }
                None => self.telemetry.control_bad += 1,
            }
        }

        let (Some(modulation), Some(rate)) = (msd, CdrCodeRate::from_code(si.rate)) else {
            return;
        };
        if si.hier != 0 || !si.uniform {
            return;
        }
        let mut sent = soft_bits(l, subs, &l.msds_pos, modulation);
        for v in &mut sent {
            *v = v.clamp(-60.0, 60.0);
        }
        let code = Ldpc::get(rate);
        let words = l.code_words(modulation);
        let bytes = code.k() / 8;
        let mut bits = Vec::with_capacity(words * code.k());
        // The bytes of the service frame that are in a word that did not decode.
        let mut lost = Vec::new();
        for (i, word) in sent.as_chunks::<{ ldpc::BITS }>().0.iter().enumerate() {
            if !code.decode(word, &mut self.ldpc, &mut bits).ok {
                lost.push(i * bytes..(i + 1) * bytes);
            }
        }
        let bad = lost.len() as u32;
        let good = words as u32 - bad;
        if good > 0 {
            lock.bad_si = lock.bad_si.saturating_sub(1);
            lock.data_missed = 0;
            lock.data_seen = true;
        } else {
            lock.data_missed += 1;
        }
        let t = &mut self.telemetry;
        t.words = words as u32;
        t.words_bad = bad;
        t.words_ok_total += u64::from(good);
        t.words_bad_total += u64::from(bad);

        scramble(&mut bits);
        match ServiceFrame::parse(&pack(&bits), &lost) {
            Some(frame) => {
                self.telemetry.mux_ok += 1;
                self.apply_service_frame(frame, events);
            }
            None => {
                self.telemetry.mux_bad += 1;
                // Every logical frame holds every service where there is only
                // one kind of service frame, so this one held sound too.
                if self.sounding && self.configuration.frames().count() == 1 {
                    events.push(Event::Gap);
                }
            }
        }
    }

    fn apply_control(&mut self, frame: ControlFrame) {
        self.telemetry.tables_bad += u64::from(frame.bad_tables);
        if let Some(nit) = frame.nit.filter(|n| n.segment == 0) {
            let name = text::name(&nit.name);
            if name != self.telemetry.network {
                info!(network = %name, id = nit.network_id, "CDR network");
            }
            self.telemetry.network = name;
            self.telemetry.country = nit
                .country
                .iter()
                .filter(|c| c.is_ascii_alphabetic())
                .map(|&c| char::from(c))
                .collect();
        }
        if let Some(smct) = frame.smct {
            self.apply_smct(smct);
        }
    }

    fn apply_smct(&mut self, smct: Smct) {
        let version = Some((smct.update, smct.segments));
        if self.configuration.version != version {
            self.configuration.version = version;
            self.configuration.segments.clear();
        }
        self.configuration.segments.insert(smct.segment, smct.frames);
        let whole = self.configuration.segments.len() >= usize::from(smct.segments.max(1));
        let listed: Vec<u16> =
            self.configuration.frames().flat_map(|f| &f.services).copied().collect();
        let services = &mut self.telemetry.services;
        for &id in &listed {
            if !services.iter().any(|s| s.id == id) {
                debug!(id = %format_args!("{id:04X}"), "CDR service");
                services.push(CdrService { id, ..CdrService::default() });
            }
        }
        // A table that is there whole also says which services are gone.
        if whole {
            services.retain(|s| listed.contains(&s.id));
        }
        self.telemetry.service = self.service();
    }

    fn apply_service_frame(&mut self, frame: ServiceFrame, events: &mut Vec<Event>) {
        // The configuration table says which service each sub-frame is.
        let Some(entry) = self.configuration.frames().find(|f| f.smf_id == frame.smf_id) else {
            return;
        };
        let mut audio = Vec::new();
        for (&id, sub) in entry.services.iter().zip(frame.subs) {
            let Some(sub) = sub else { continue };
            let Some(s) = self.telemetry.services.iter_mut().find(|s| s.id == id) else { continue };
            s.seen = true;
            s.audio = sub.has_audio;
            s.data = sub.has_data;
            s.kbps = (sub.len as f64 * 8.0 / LOGICAL_FRAME_S / 1000.0) as f32;
            if let Some(stream) = sub.streams.into_iter().next() {
                s.sample_rate = stream.sample_rate;
                s.channels = stream.channels_code;
                s.language = stream.language;
            }
            let texts = sub.data.iter().filter(|u| u.kind == DATA_BROADCAST);
            if let Some(text) = texts.filter_map(|u| text::broadcast(&u.data)).next_back()
                && text != s.text
            {
                info!(service = %format_args!("{id:04X}"), %text, "CDR text");
                s.text = text;
            }
            audio.push((id, sub.audio));
        }
        let service = self.service();
        self.telemetry.service = service;
        for (id, units) in audio {
            if Some(id) == service {
                self.sounding = !units.is_empty();
                if self.sounding {
                    events.push(Event::Audio { service: id, units });
                }
            }
        }
    }
}

/// Number of the first sample read of the sub-frame starting at `beacon`. It is
/// half way into the beacon's cyclic prefix, so the beacon of a signal that has
/// only just begun may start a little before the samples do.
fn read_from(l: &Layout, beacon: f64) -> i64 {
    beacon.round() as i64 + (l.tp.tbcp / 2) as i64
}

/// How far inside its cyclic prefix a symbol is taken, in samples, so that an
/// echo from before the main path does not reach into it.
fn early_start(tp: &TxParams) -> usize {
    (tp.tcp / 4).max(2)
}

/// Soft bits back in the order they were in before the interleaver.
fn deinterleave(sent: &[f32], order: &[u32]) -> Vec<f32> {
    let mut out = vec![0f32; sent.len()];
    for (&to, &v) in order.iter().zip(sent) {
        out[to as usize] = v;
    }
    out
}

/// Soft bits of the symbols at `positions` of a logical frame, in order.
fn soft_bits(
    l: &Layout,
    subs: &[SubData],
    positions: &[u32],
    modulation: CdrModulation,
) -> Vec<f32> {
    let bits = modulation.bits();
    let mut out = vec![0f32; positions.len() * bits];
    for (&p, llr) in positions.iter().zip(out.chunks_exact_mut(bits)) {
        let (q, e) = (p as usize / l.sub_len(), p as usize % l.sub_len());
        let cells = &subs[q].cells;
        demap(cells.z[e], cells.noise[e], modulation, 1.0, llr);
    }
    out
}

/// Take the channel out of a sub-frame: measured on the scattered pilots, and
/// drawn straight between them, first in time and then in frequency.
fn equalise(l: &Layout, grid: &[Complex32]) -> Cells {
    let (cols, sn) = (l.cols, l.tp.sn);
    let mut h = vec![Complex32::default(); grid.len()];
    let mut has_pilots = vec![false; cols];
    // The noise shows in how far three pilots of a column are from a line.
    let (mut spread, mut triples) = (0f64, 0u32);
    for (c, has_pilots) in has_pilots.iter_mut().enumerate() {
        let at = |row: usize| row * cols + c;
        let mut before: Option<usize> = None;
        for a in 0..sn {
            if l.kind[at(a)] != Elem::Pilot {
                continue;
            }
            let here = grid[at(a)] / l.pilot[at(a)];
            h[at(a)] = here;
            match before {
                None => (0..a).for_each(|r| h[at(r)] = here),
                Some(b) => {
                    let from = h[at(b)];
                    for r in b + 1..a {
                        h[at(r)] = between(from, here, r - b, a - b);
                    }
                    if a - b == 3 && b >= 3 && l.kind[at(b - 3)] == Elem::Pilot {
                        let bend = from - (h[at(b - 3)] + here) * 0.5;
                        spread += f64::from(bend.norm_sqr() * l.pilot[at(b)].norm_sqr());
                        triples += 1;
                    }
                }
            }
            before = Some(a);
        }
        if let Some(b) = before {
            *has_pilots = true;
            let last = h[at(b)];
            (b + 1..sn).for_each(|r| h[at(r)] = last);
        }
    }
    // Between the pilot columns, each half sub-band on its own: the halves need
    // not be neighbours on the air.
    let half = l.tp.nv / 2;
    for row in h.chunks_exact_mut(cols) {
        for (row, has_pilots) in row.chunks_exact_mut(half).zip(has_pilots.chunks_exact(half)) {
            let mut before: Option<usize> = None;
            for c in (0..half).filter(|&c| has_pilots[c]) {
                let here = row[c];
                match before {
                    None => row[..c].fill(here),
                    Some(b) => {
                        let from = row[b];
                        for (n, h) in row[b..c].iter_mut().enumerate().skip(1) {
                            *h = between(from, here, n, c - b);
                        }
                    }
                }
                before = Some(c);
            }
            if let Some(b) = before {
                let last = row[b];
                row[b + 1..].fill(last);
            }
        }
    }

    let power = h.iter().map(|h| f64::from(h.norm_sqr())).sum::<f64>() / h.len() as f64;
    // The line between two pilots carries half of their noise again.
    let noise = if triples > 0 { spread / f64::from(triples) / 1.5 } else { power * 0.01 };
    let noise = noise.max(power * 1e-6) as f32;
    let mut z = Vec::with_capacity(grid.len());
    let mut each = Vec::with_capacity(grid.len());
    for (y, h) in grid.iter().zip(&h) {
        let gain = h.norm_sqr() + 1e-30;
        z.push(y * h.conj() / gain);
        each.push(noise / gain);
    }
    Cells { z, noise: each }
}

/// The point `n` of `of` steps along the line from `a` to `b`.
fn between(a: Complex32, b: Complex32, n: usize, of: usize) -> Complex32 {
    let t = n as f32 / of as f32;
    a * (1.0 - t) + b * t
}

/// Signal to noise ratio on the data carriers, in dB.
fn snr_db(l: &Layout, cells: &Cells) -> f32 {
    let (mut signal, mut noise) = (0f64, 0f64);
    for (kind, (z, n)) in l.kind.iter().zip(cells.z.iter().zip(&cells.noise)) {
        if *kind == Elem::Data {
            signal += f64::from(z.norm_sqr());
            noise += f64::from(*n);
        }
    }
    let db = 10.0 * (signal / noise.max(1e-12)).max(1e-12).log10();
    if db.is_finite() { db as f32 } else { -30.0 }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Pieces of the signal taken apart fit together, whatever the offset, and
    /// a mirrored signal is read conjugated.
    #[test]
    fn grabbed_pieces_share_one_phase() {
        let hz = 1234.5;
        let samples = Samples {
            buf: (0..4000)
                .map(|i| {
                    let turn = (hz * (i + 100) as f64 / FS).fract() * TAU;
                    Complex32::new(turn.cos() as f32, turn.sin() as f32)
                })
                .collect(),
            first: 100,
            mirror: false,
        };
        for start in [100, 777, 3000] {
            let mut x = [Complex32::default(); 512];
            samples.grab(start, hz, &mut x);
            assert!(x.iter().all(|z| (z - Complex32::new(1.0, 0.0)).norm() < 1e-3), "{start}");
        }
        assert_eq!(samples.at(99), Complex32::default());
        assert_eq!(samples.at(4100), Complex32::default());
        let mirrored = Samples { mirror: true, ..samples };
        assert_eq!(mirrored.at(500).conj(), mirrored.buf[400]);
    }

    /// An echo inside the cyclic prefix is taken out again, and the noise is
    /// measured as what it is.
    #[test]
    fn the_equaliser_undoes_a_channel_and_measures_its_noise() {
        use crate::testsig::Rng;
        let l = Layout::get(1, 1).unwrap();
        let mut rng = Rng::new(11);
        let sent: Vec<Complex32> = l
            .kind
            .iter()
            .zip(&l.pilot)
            .map(|(k, p)| if *k == Elem::Pilot { *p } else { Complex32::new(1.0, 0.0) })
            .collect();
        let sigma = 0.02f32;
        let grid: Vec<Complex32> = sent
            .iter()
            .enumerate()
            .map(|(e, s)| {
                // An echo 20 samples late, 6 dB down.
                let turn = -TAU * f64::from(l.carrier[e % l.cols]) * 20.0 / 2048.0;
                let h = 1.0 + 0.5 * Complex32::new(turn.cos() as f32, turn.sin() as f32);
                s * h + sigma * Complex32::new(rng.gauss(), rng.gauss())
            })
            .collect();
        let cells = equalise(l, &grid);
        let error = cells.z.iter().zip(&sent).map(|(z, s)| (z - s).norm()).fold(0.0, f32::max);
        assert!(error < 0.35, "{error}");
        // The variance of the complex noise is twice that of one axis, and what
        // an echo of half the amplitude makes of it is 1 / 0.75 on average.
        let snr = snr_db(l, &cells);
        let expect = 10.0 * (0.75 / (2.0 * sigma * sigma)).log10();
        assert!((snr - expect).abs() < 1.0, "{snr:.1} dB, expected about {expect:.1}");
    }
}
