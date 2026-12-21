// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//
// Ported from OnAir SDR v5.3 (tests/cdr/test_cdr_loudfm.cpp) to Rust for
// sdroxide, 2026-12-21. See ../../ADDITIONAL-TERMS.md.

//! Beside a loud analogue programme: the station's own, or a neighbour in a full
//! FM band.

use sdroxide_cdr::testsig::impair;

use crate::{assert_received, hybrid, receive, signal};

/// Another FM station `offset_hz` away and `db` stronger than the digital
/// signal, whose own programme is 10 dB stronger. The CDR station comes on the
/// air after `late_s`.
fn check(offset_hz: f64, db: f64, late_s: f64) {
    const RATE: f64 = 2.4e6;
    let mut iq = signal(hybrid(), 14.0, RATE);
    iq[..(late_s * RATE) as usize].fill_with(Default::default);
    impair::add_station(&mut iq, offset_hz, db - 10.0, RATE);
    let what = format!("FM {db} dB up at {offset_hz:+} Hz, {late_s} s late");
    assert_received(&what, &receive(&iq, RATE));
}

#[test]
fn a_louder_programme_of_its_own() {
    check(0.0, 20.0, 0.0);
}

#[test]
fn a_neighbour_400_khz_up() {
    check(400_000.0, 20.0, 0.0);
}

#[test]
fn a_neighbour_400_khz_down() {
    check(-400_000.0, 20.0, 0.0);
}

#[test]
fn a_loud_neighbour_600_khz_up() {
    check(600_000.0, 40.0, 0.0);
}

#[test]
fn a_loud_neighbour_600_khz_down() {
    check(-600_000.0, 40.0, 0.0);
}

#[test]
fn a_loud_neighbour_800_khz_up() {
    check(800_000.0, 40.0, 0.0);
}

/// For the first seconds the neighbour is all there is.
#[test]
fn a_station_that_comes_on_beside_a_loud_neighbour() {
    check(600_000.0, 40.0, 2.5);
    check(-800_000.0, 40.0, 2.5);
}
