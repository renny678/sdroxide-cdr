// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//
// Ported from OnAir SDR v5.3 (tests/cdr/test_cdr_realworld.cpp) to Rust for
// sdroxide, 2026-12-21. See ../../ADDITIONAL-TERMS.md.

//! What a real radio does to a signal, one thing at a time and then together.

use num_complex::Complex32;
use sdroxide_cdr::testsig::{Config, impair};

use crate::{RATE, assert_received, hybrid, receive, signal};

/// `iq` is received, and found `offset_hz` off the middle.
fn check_at(what: &str, iq: &[Complex32], offset_hz: f64) {
    let t = receive(iq, RATE);
    assert_received(what, &t);
    assert!((t.offset_hz - offset_hz).abs() < 20.0, "{what}: {} Hz", t.offset_hz);
}

/// 50 parts per million at 108 MHz, either way.
#[test]
fn a_radio_off_frequency() {
    for hz in [5400.0, -5400.0] {
        let mut iq = signal(Config::default(), 4.0, RATE);
        impair::shift(&mut iq, hz, RATE);
        check_at("tuned wrong", &iq, hz);
    }
}

#[test]
fn a_radio_off_frequency_beside_an_fm_programme() {
    for hz in [-5400.0, -12_000.0] {
        let mut iq = signal(hybrid(), 6.5, RATE);
        impair::shift(&mut iq, hz, RATE);
        check_at("tuned wrong beside FM", &iq, hz);
    }
}

/// No radio is that far off. What fits there is not the station tuned in.
#[test]
fn a_signal_far_off_the_dial_is_another_one() {
    let mut iq = signal(Config { tm: 2, ..Config::default() }, 4.0, RATE);
    impair::shift(&mut iq, 25_000.0, RATE);
    let t = receive(&iq, RATE);
    assert!(!t.locked && t.locks == 0, "{t:?}");
}

#[test]
fn a_sample_clock_off_by_100_ppm() {
    for ppm in [-100.0, 100.0] {
        let mut iq = impair::clock(&signal(Config::default(), 4.0, RATE), ppm);
        impair::shift(&mut iq, 1000.0, RATE);
        let t = receive(&iq, RATE);
        assert_received("clock", &t);
        // A clock that runs fast makes the station's sub-frames longer.
        assert!((t.clock_ppm - ppm).abs() < 5.0, "{} of {ppm} ppm", t.clock_ppm);
    }
}

#[test]
fn i_and_q_the_wrong_way_round() {
    let mut iq = signal(Config::default(), 4.0, RATE);
    impair::shift(&mut iq, 1700.0, RATE);
    impair::swap_iq(&mut iq);
    assert_received("swapped", &receive(&iq, RATE));
}

#[test]
fn samples_that_are_no_numbers() {
    let mut iq = signal(Config::default(), 5.0, RATE);
    let at = (1.5 * RATE) as usize;
    iq[at..at + 4000].fill(Complex32::new(f32::NAN, f32::INFINITY));
    assert_received("no numbers", &receive(&iq, RATE));
}

#[test]
fn a_start_in_the_middle_and_samples_lost() {
    let mut iq = signal(Config::default(), 5.0, RATE);
    impair::lose(&mut iq, 0, 123_457);
    impair::lose(&mut iq, (1.7 * RATE) as usize, 31_415);
    assert_received("lost samples", &receive(&iq, RATE));
}

/// Off frequency, a fast clock, an echo, and a radio of 8 bits overdriven.
#[test]
fn all_of_it_at_once() {
    let mut iq = impair::clock(&signal(Config::default(), 4.0, RATE), 80.0);
    impair::shift(&mut iq, 5400.0, RATE);
    impair::echo(&mut iq, 20, -6.0, 2.0);
    impair::clip_to_8_bits(&mut iq, 2.0);
    check_at("all at once", &iq, 5400.0);
}

/// The oscillator of a direct-conversion radio leaves a line in the middle of
/// what it hands over. The digital modes with no FM programme leave their middle
/// carrier empty, so the dial can sit right on it. Here it is as strong as the
/// whole signal, with the station up to 1 kHz off the dial.
#[test]
fn a_spike_in_the_middle_does_no_harm() {
    for (tm, sm) in [(1, 1), (2, 1), (1, 2), (3, 2)] {
        for hz in [0.0, 400.0, -1000.0] {
            let what = format!("a spike in {tm}/{sm} at {hz} Hz");
            let mut iq = signal(Config { tm, sm, ..Config::default() }, 3.0, RATE);
            impair::shift(&mut iq, hz, RATE);
            let spike = Complex32::from_polar(impair::power(&iq).sqrt() as f32, 0.7);
            iq.iter_mut().for_each(|z| *z += spike);
            check_at(&what, &iq, hz);
        }
    }
}
