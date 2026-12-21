// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//
// Ported from OnAir SDR v5.3 (tests/cdr/test_cdr_recover.cpp) to Rust for
// sdroxide, 2026-12-21. See ../../ADDITIONAL-TERMS.md.

//! Getting over what happens on the way from a real station: the sound has to
//! come back by itself, and stay.
//!
//! The hybrid station of these cases sends its logical frames four at a time,
//! every 2.56 s, with 30 units of sound in each.

use std::f64::consts::TAU;

use num_complex::Complex32;
use sdroxide_cdr::rx::{Event, Receiver, Telemetry};
use sdroxide_cdr::testsig::{Config, Rng, SERVICES, Sound, Source, impair};

use crate::{RATE, hybrid, signal};

/// What had arrived by some moment.
#[derive(Debug, Clone, Copy, Default)]
struct Mark {
    at_s: f64,
    /// Service frames.
    frames: u64,
    /// Units of sound of the first programme.
    units: usize,
}

/// A recording played through a receiver.
struct Played {
    marks: Vec<Mark>,
    telemetry: Telemetry,
}

fn play(iq: &[Complex32]) -> Played {
    let mut receiver = Receiver::new(RATE);
    receiver.listen_to(Some(SERVICES[0]));
    let mut events = Vec::new();
    let mut marks = vec![Mark::default()];
    let (mut fed, mut units) = (0, 0);
    for block in iq.chunks(25_000) {
        receiver.feed(block, &mut events);
        fed += block.len();
        for event in events.drain(..) {
            if let Event::Audio { service, units: arrived } = event {
                assert_eq!(service, SERVICES[0]);
                units += arrived.len();
            }
        }
        let frames = receiver.telemetry().mux_ok;
        marks.push(Mark { at_s: fed as f64 / RATE, frames, units });
    }
    Played { marks, telemetry: receiver.telemetry().clone() }
}

impl Played {
    fn at(&self, s: f64) -> Mark {
        *self.marks.iter().find(|m| m.at_s >= s).or(self.marks.last()).expect("a mark")
    }

    /// At least so many frames and units arrived between two moments.
    fn assert_between(&self, from_s: f64, to_s: f64, frames: u64, units: usize) {
        let (a, b) = (self.at(from_s), self.at(to_s));
        let got = (b.frames - a.frames, b.units - a.units);
        println!("{from_s} to {to_s} s: {got:?} frames and units, at least {frames} and {units}");
        assert!(got.0 >= frames && got.1 >= units, "{from_s} to {to_s} s: {got:?}");
    }
}

/// The samples of a moment.
fn sample(s: f64) -> usize {
    (s * RATE) as usize
}

/// 735 samples at 2 MS/s are 300 at the receiver's own rate, which is what the
/// logs of OnAir's users showed every two seconds.
#[test]
fn samples_lost_again_and_again() {
    let mut iq = signal(hybrid(), 20.0, RATE);
    for s in [10.0, 8.0, 6.0, 4.0] {
        impair::lose(&mut iq, sample(s), 735);
    }
    let played = play(&iq);
    played.assert_between(13.0, 19.5, 6, 90);
    played.assert_between(3.0, 19.5, 14, 200);
    let ppm = played.telemetry.clock_ppm;
    assert!(ppm.abs() < 3.0, "the clock is right, not {ppm} ppm off");
}

/// More than half a beacon, which repeats itself, so the pilots have to say how
/// far it was; and more than there is to be made up for.
#[test]
fn many_samples_lost_at_once() {
    let mut iq = signal(hybrid(), 22.0, RATE);
    impair::lose(&mut iq, sample(4.0), 1500);
    impair::lose(&mut iq, sample(7.0), 6000);
    impair::lose(&mut iq, sample(10.0), 40_000);
    play(&iq).assert_between(16.0, 21.5, 5, 70);
}

#[test]
fn fades_and_steps_of_the_gain() {
    let mut iq = signal(hybrid(), 20.0, RATE);
    for (from_s, to_s, db) in [
        (3.0, 3.05, -40.0),
        (5.0, 5.5, -30.0),
        (7.0, 9.0, -20.0),
        (10.0, 10.2, 20.0),
        (12.0, 12.3, -35.0),
    ] {
        let gain = 10f32.powf(db / 20.0);
        iq[sample(from_s)..sample(to_s)].iter_mut().for_each(|z| *z *= gain);
    }
    play(&iq).assert_between(15.0, 19.5, 5, 70);
}

/// The tuner's oscillator loses its lock and finds it again.
#[test]
fn a_carrier_that_jumps_and_comes_back() {
    let mut iq = signal(hybrid(), 20.0, RATE);
    impair::shift(&mut iq[sample(5.0)..sample(9.0)], 4000.0, RATE);
    play(&iq).assert_between(14.0, 19.5, 5, 70);
}

/// Ignition, or a transmitter next door.
#[test]
fn bursts_of_noise_far_above_the_signal() {
    let mut iq = signal(hybrid(), 20.0, RATE);
    let mut rng = Rng::new(5);
    for s in [4.0, 7.0, 10.0] {
        for z in &mut iq[sample(s)..sample(s + 0.15)] {
            *z += 6.0 * Complex32::new(rng.gauss(), rng.gauss());
        }
    }
    play(&iq).assert_between(14.0, 19.5, 5, 70);
}

/// Eight seconds of a stereo programme and nothing else, whose lines a receiver
/// could take for a weak signal, and then the station switches CDR on.
#[test]
fn an_fm_station_that_switches_cdr_on() {
    const ALONE_S: f64 = 8.0;
    let mut rng = Rng::new(9);
    let (mut middle, mut side, mut phase) = (0f64, 0f64, 0f64);
    let mut iq: Vec<Complex32> = (0..sample(ALONE_S))
        .map(|n| {
            let t = n as f64 / RATE;
            middle = 0.995 * middle + 0.005 * f64::from(rng.gauss());
            side = 0.995 * side + 0.005 * f64::from(rng.gauss());
            let programme = 5.4 * middle
                + 5.4 * side * (TAU * 38_000.0 * t).sin()
                + 0.09 * (TAU * 19_000.0 * t).sin();
            phase = (phase + TAU * 75_000.0 * programme / RATE) % TAU;
            Complex32::from_polar(0.3, phase as f32)
        })
        .collect();
    iq.extend(signal(hybrid(), 14.0, RATE));
    play(&iq).assert_between(ALONE_S + 7.0, ALONE_S + 13.5, 6, 80);
}

/// A signal held where its code words only just decode, or do not. What sound a
/// receiver hands over is what was sent, or marked as damaged.
#[test]
fn damaged_sound_is_marked() {
    const RATE: f64 = 1e6;
    const PER_FRAME: usize = 15;
    let mut rng = Rng::new(21);
    let mut unit = || -> Vec<u8> { (0..340).map(|_| rng.byte()).collect() };
    let units: Vec<Vec<u8>> = (0..4 * PER_FRAME).map(|_| unit()).collect();
    let sound = Sound { units: units.clone(), per_frame: PER_FRAME, sample_rate_code: 4 };
    let config = Config { sound: Some(sound), ..Config::default() };
    let mut station = Source::new(config, RATE, 100.0, 0.0).expect("a mode of the standard");
    let mut receiver = Receiver::new(RATE);
    let mut events = Vec::new();
    let (mut intact, mut marked, mut wrong) = (0, 0, 0);
    let mut snr_db = 7.5;
    for _ in 0..120 {
        let mut iq = station.take(0.2);
        // In the 100 kHz the signal has.
        let noise = impair::power(&iq) * RATE / 100e3 / 10f64.powf(snr_db / 10.0);
        let sigma = (noise / 2.0).sqrt() as f32;
        iq.iter_mut().for_each(|z| *z += sigma * Complex32::new(rng.gauss(), rng.gauss()));
        receiver.feed(&iq, &mut events);
        let t = receiver.telemetry();
        snr_db += if t.words > 0 && t.words_bad * 3 <= t.words { -0.05 } else { 0.1 };
        for event in events.drain(..) {
            let Event::Audio { units: arrived, .. } = event else { continue };
            for (i, unit) in arrived.iter().enumerate() {
                // The station sends the same four frames over and over.
                let right = units.iter().skip(i).step_by(PER_FRAME).any(|sent| *sent == unit.data);
                assert!(right || unit.damaged, "unit {i} is wrong, and nothing says so");
                intact += usize::from(!unit.damaged);
                marked += usize::from(unit.damaged);
                wrong += usize::from(!right);
            }
        }
    }
    println!("{intact} units intact, {marked} marked, {wrong} of these wrong; {snr_db:.1} dB");
    assert!(intact > 100 && wrong > 0, "{intact} intact, {wrong} wrong");
}

#[test]
fn six_seconds_of_nothing() {
    let mut iq = signal(hybrid(), 22.0, RATE);
    iq[sample(4.0)..sample(10.0)].fill(Complex32::default());
    let played = play(&iq);
    played.assert_between(2.0, 4.0, 4, 50);
    played.assert_between(14.0, 19.5, 5, 70);
    let t = played.telemetry;
    assert!(t.unlocks >= 1 && t.locks >= 2, "{} unlocks, {} locks", t.unlocks, t.locks);
}
