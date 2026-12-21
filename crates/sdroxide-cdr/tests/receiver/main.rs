// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//
// Ported from OnAir SDR v5.3 (tests/cdr) to Rust for sdroxide, 2026-12-21. See
// ../../ADDITIONAL-TERMS.md.

//! The receiver against the test station of `sdroxide_cdr::testsig`: every mode
//! of the standard, and what a radio, a cable and the band do to a signal.
//!
//! One binary for all of it, so that the cases run side by side.

mod chain;
mod loud_fm;
mod modes;
mod real_world;
mod recovery;

use num_complex::Complex32;
use sdroxide_cdr::rx::{Receiver, Telemetry};
use sdroxide_cdr::testsig::{Config, Source};
use sdroxide_types::{CdrCodeRate, CdrModulation};

/// Samples per second of the radio most cases have.
const RATE: f64 = 2e6;

/// 64QAM and a code rate of 3/4 in two sidebands beside an analogue programme:
/// the most a station with an FM programme can carry, and the easiest to upset.
fn hybrid() -> Config {
    Config {
        tm: 3,
        sm: 9,
        msd: CdrModulation::Qam64,
        rate: CdrCodeRate::ThreeQuarters,
        sdi: CdrModulation::Qam16,
        alloc: 3,
        ..Config::default()
    }
}

/// `seconds` of a station at `rate`, 30 dB above its noise.
fn signal(config: Config, seconds: f64, rate: f64) -> Vec<Complex32> {
    Source::new(config, rate, 30.0, 0.0).expect("a mode of the standard").take(seconds)
}

/// What a receiver makes of a whole recording.
fn receive(iq: &[Complex32], rate: f64) -> Telemetry {
    let mut receiver = Receiver::new(rate);
    let mut events = Vec::new();
    for block in iq.chunks(50_000) {
        receiver.feed(block, &mut events);
        events.clear();
    }
    receiver.telemetry().clone()
}

/// The multiplex has been read, and nearly all of the data.
fn assert_received(what: &str, t: &Telemetry) {
    println!(
        "{what}: locked {}, {:+.1} Hz, {:.1} dB, tables {} of {}, words {}/{}, {} services",
        t.locked,
        t.offset_hz,
        t.snr_db,
        t.control_ok,
        t.control_ok + t.control_bad,
        t.words_ok_total,
        t.words_bad_total,
        t.services.len()
    );
    assert!(t.locked && t.control_ok >= 1, "{what}: {t:?}");
    assert!(t.words_ok_total >= 10 && t.words_bad_total * 10 <= t.words_ok_total, "{what}: {t:?}");
    assert!(t.services.len() >= 2, "{what}: {t:?}");
}
