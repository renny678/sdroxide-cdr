// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//
// Ported from OnAir SDR v5.3 (tests/cdr/test_cdr_loop.cpp) to Rust for sdroxide,
// 2026-12-21. See ../../ADDITIONAL-TERMS.md.

//! Every transmission mode, spectrum mode, constellation, code rate and
//! sub-frame allocation: what the station says has to come out exactly.

use num_complex::Complex32;
use sdroxide_cdr::testsig::{Config, Rng, SERVICES, Source, Transmitter};
use sdroxide_types::CdrCodeRate::{self, Half, Quarter, Third, ThreeQuarters};
use sdroxide_types::CdrModulation::{self, Qam16, Qam64, Qpsk};

use crate::{RATE, hybrid, receive};

/// `config` in noise `snr_db` down and `offset_hz` off the dial for `seconds`.
fn check(config: Config, snr_db: f64, offset_hz: f64, seconds: f64) {
    let what = format!("{}/{} {:?} {:?}", config.tm, config.sm, config.msd, config.rate);
    let plan = Transmitter::new(config.clone()).expect("a mode of the standard").plan();
    let iq = Source::new(config.clone(), RATE, snr_db, offset_hz).unwrap().take(seconds);
    let t = receive(&iq, RATE);
    println!(
        "{what}: {:.1} dB, {:+.1} Hz, SI {}/{}, tables {}/{}, frames {}/{}, words {}/{}",
        t.snr_db,
        t.offset_hz,
        t.si_ok,
        t.si_bad,
        t.control_ok,
        t.control_bad,
        t.mux_ok,
        t.mux_bad,
        t.words_ok_total,
        t.words_bad_total
    );
    assert!(t.locked, "{what}: no lock");
    assert_eq!((t.tm, t.sm), (config.tm, config.sm), "{what}: mode");
    assert!((t.offset_hz - offset_hz).abs() < 5.0, "{what}: {} Hz", t.offset_hz);

    let si = t.sys_info.unwrap_or_else(|| panic!("{what}: no system information"));
    assert_eq!(si.alloc, config.alloc, "{what}");
    assert_eq!(
        (si.sdi_mod, si.msd_mod, si.rate),
        (config.sdi.code(), config.msd.code(), config.rate.code()),
        "{what}"
    );
    assert!(si.hier == 0 && si.uniform && !si.multi_freq, "{what}: {si:?}");
    assert!(t.si_bad <= 1, "{what}: {} bad SI", t.si_bad);
    assert!(t.control_ok >= 2 && t.control_bad == 0 && t.tables_bad == 0, "{what}: tables");
    assert!(t.mux_ok >= 2 && t.mux_bad == 0, "{what}: service frames");
    assert!(t.words_ok_total >= 2 * u64::from(t.words), "{what}: code words");
    assert_eq!(t.words_bad_total, 0, "{what}: code words");

    assert_eq!(t.network.as_bytes(), config.network, "{what}");
    assert_eq!(t.country, "CHN", "{what}");
    let ids: Vec<u16> = t.services.iter().map(|s| s.id).collect();
    assert_eq!(ids, SERVICES[..if config.text.is_some() { 3 } else { 2 }], "{what}");
    assert_eq!(t.service, Some(SERVICES[0]), "{what}: the first one with sound");
    let [a, b, rest @ ..] = &t.services[..] else { unreachable!() };
    assert!(a.seen && a.audio && !a.data, "{what}: {a:?}");
    assert_eq!((a.sample_rate, a.channels, a.language.as_str()), (48_000, 2, "chi"), "{what}");
    assert!(b.seen && b.audio && !b.data, "{what}: {b:?}");
    assert_eq!((b.sample_rate, b.channels), (32_000, 1), "{what}");
    // A service takes its sound's bit rate and some for the headers.
    for (i, s) in [a, b].into_iter().enumerate() {
        let sound = f32::from(plan.rate_100(i)) / 10.0;
        assert!((sound..sound + 5.0).contains(&s.kbps), "{what}: {} of {sound}", s.kbps);
    }
    if let [c] = rest {
        assert!(c.seen && c.data && !c.audio, "{what}: {c:?}");
        assert_eq!(Some(c.text.as_bytes()), config.text.as_deref(), "{what}");
    }
}

fn config(
    (tm, sm): (u8, u8),
    msd: CdrModulation,
    rate: CdrCodeRate,
    sdi: CdrModulation,
    alloc: u8,
) -> Config {
    Config { tm, sm, msd, rate, sdi, alloc, ..Config::default() }
}

#[test]
fn a_100_khz_station() {
    check(config((1, 1), Qpsk, ThreeQuarters, Qpsk, 1), 20.0, 1500.0, 3.0);
}

#[test]
fn a_200_khz_station() {
    check(config((2, 2), Qam16, Half, Qpsk, 2), 25.0, -2500.0, 4.0);
}

#[test]
fn a_station_beside_its_stereo_programme() {
    check(hybrid(), 30.0, 300.0, 6.5);
}

#[test]
fn a_wide_station_beside_its_stereo_programme() {
    let config = Config { text: None, ..config((1, 10), Qpsk, Third, Qam64, 1) };
    check(config, 12.0, -700.0, 3.0);
}

#[test]
fn a_weak_station_beside_its_mono_programme() {
    check(config((2, 22), Qpsk, Quarter, Qpsk, 1), 4.0, 3000.0, 3.0);
}

#[test]
fn a_wide_station_beside_its_mono_programme() {
    check(config((3, 23), Qam16, ThreeQuarters, Qpsk, 2), 22.0, -4000.0, 4.0);
}

#[test]
fn a_200_khz_station_at_64qam() {
    check(config((1, 2), Qam64, Half, Qpsk, 1), 24.0, 50.0, 3.0);
}

/// What does not decode is counted, not passed on as if it had.
#[test]
fn too_much_noise_shows_in_the_count() {
    let iq = Source::new(hybrid(), RATE, 16.0, 300.0).unwrap().take(6.5);
    let t = receive(&iq, RATE);
    println!("words {} good {} bad", t.words_ok_total, t.words_bad_total);
    assert!(t.words_bad_total > 0, "{t:?}");
}

#[test]
fn noise_alone_is_no_station() {
    let mut rng = Rng::new(1);
    let iq: Vec<Complex32> = (0..(2.0 * RATE) as usize)
        .map(|_| 0.1 * Complex32::new(rng.gauss(), rng.gauss()))
        .collect();
    let t = receive(&iq, RATE);
    assert!(!t.locked && t.locks == 0 && t.si_ok == 0 && t.services.is_empty(), "{t:?}");
}
