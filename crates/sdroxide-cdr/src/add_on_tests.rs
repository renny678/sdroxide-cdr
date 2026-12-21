// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//
// Ported from OnAir SDR v5.3 (tests/cdr/test_cdr_audio.cpp) to Rust for
// sdroxide, 2026-12-21. See ../ADDITIONAL-TERMS.md.

//! The sound path with the real add-on and the sound of a real station.
//!
//! Neither comes with sdroxide, so these tests do nothing unless two variables
//! say where they are: `SDROXIDE_DRA_LIB` the add-on's file, and
//! `SDROXIDE_ONAIR_CDR_TESTS` the folder `tests/cdr` of OnAir's source, whose
//! `cdr_dra_clip.h` and `cdr_dra_ext_units.h` hold the sound.
//!
//! ```text
//! SDROXIDE_DRA_LIB=~/libonair_dra.so SDROXIDE_ONAIR_CDR_TESTS=~/OnAir-SDR/tests/cdr \
//!     cargo test -p sdroxide-cdr add_on -- --nocapture
//! ```

use std::path::PathBuf;
use std::time::Duration;

use num_complex::Complex32;
use sdroxide_dsp::Demodulator;
use sdroxide_types::CdrSound;

use crate::audio::{Player, frame_len};
use crate::demod::CdrDemod;
use crate::mux::AudioUnit;
use crate::testsig::{Config, Rng, SERVICES, Sound, Source};

/// Bytes the station of the clip gives each frame of its sound, its extension
/// included.
const UNIT: usize = 340;

/// The bytes one of OnAir's headers holds, or `None` where there are none.
fn sound(file: &str) -> Option<Vec<u8>> {
    let Some(dir) = std::env::var_os("SDROXIDE_ONAIR_CDR_TESTS").map(PathBuf::from) else {
        eprintln!("skipping: SDROXIDE_ONAIR_CDR_TESTS does not name OnAir's tests/cdr");
        return None;
    };
    let text = std::fs::read_to_string(dir.join(file)).expect("the header");
    let (_, values) = text.split_once('{').expect("an array");
    let bytes = values.split("0x").skip(1);
    Some(bytes.map(|v| u8::from_str_radix(&v[..2], 16).expect("a byte")).collect())
}

/// The sound `units` give, one after the other.
fn play<'a>(units: impl IntoIterator<Item = &'a [u8]>) -> Vec<Complex32> {
    let mut player = Player::new();
    assert_eq!(player.sound, CdrSound::Waiting, "the add-on has to be there");
    let mut out = Vec::new();
    for unit in units {
        player.play(&[AudioUnit { data: unit.to_vec(), ..AudioUnit::default() }], &mut out);
    }
    out
}

/// How much sound is left of what the clip gives when its units are damaged,
/// lost, or cut elsewhere.
#[test]
fn a_damaged_link_costs_no_more_than_it_damages() {
    let Some(clip) = sound("cdr_dra_clip.h") else { return };
    // Cut without regard to its frames, as OnAir's test does.
    let units: Vec<Vec<u8>> = clip.chunks(400).map(<[u8]>::to_vec).collect();
    let samples = |units: &[Vec<u8>]| play(units.iter().map(Vec::as_slice)).len();
    let clean = samples(&units);
    // 1024 samples at 24 kHz are twice that many here.
    assert!(clean >= 60 * 2048, "{clean}");

    let mut rng = Rng::new(1);
    let mut damaged = units.clone();
    for unit in damaged.iter_mut().step_by(5) {
        for _ in 0..12 {
            let at = usize::from(rng.byte()) * unit.len() / 256;
            unit[at] ^= rng.byte() | 1;
        }
    }
    let damaged = samples(&damaged);

    let lost: Vec<Vec<u8>> =
        units.iter().enumerate().filter(|(i, _)| i % 4 != 3).map(|(_, u)| u.clone()).collect();
    let lost = samples(&lost);

    // As if the receiver had locked onto the wrong thing first.
    let mut junk: Vec<Vec<u8>> = (0..300)
        .map(|_| (0..300 + usize::from(rng.byte())).map(|_| rng.byte()).collect())
        .collect();
    junk.extend(units.iter().cloned());
    let after_junk = samples(&junk);

    let short: Vec<Vec<u8>> = clip.chunks(37).map(<[u8]>::to_vec).collect();
    let short = samples(&short);

    eprintln!("clean {clean}, damaged {damaged}, lost {lost}, junk {after_junk}, short {short}");
    assert!(damaged >= clean / 2, "{damaged} of {clean}");
    assert!(lost >= clean / 3, "{lost} of {clean}");
    assert!(after_junk >= clean * 7 / 10, "{after_junk} of {clean}");
    assert!(short >= clean * 9 / 10, "{short} of {clean}");
}

/// The decoder takes damaged units for sound, and what it makes of them can be
/// far louder than anything the station sent. Marked as damaged, they are never
/// heard.
#[test]
fn damage_that_is_marked_is_never_loud() {
    let Some(clip) = sound("cdr_dra_clip.h") else { return };
    let units: Vec<AudioUnit> = clip
        .as_chunks::<UNIT>()
        .0
        .iter()
        .map(|u| AudioUnit { data: u.to_vec(), ..AudioUnit::default() })
        .collect();
    let peak = |units: &[AudioUnit]| -> f32 {
        let mut out = Vec::new();
        Player::new().play(units, &mut out);
        out.iter().map(|z| z.re.abs().max(z.im.abs())).fold(0.0, f32::max)
    };
    let clean = peak(&units);
    let mut rng = Rng::new(3);
    let (mut unmarked, mut marked) = (0f32, 0f32);
    for round in 0..60 {
        // A code word that did not decode spoils a few units in a row.
        let from = 5 + round % (units.len() - 10);
        let mut spoilt = units.clone();
        for unit in &mut spoilt[from..from + 5] {
            for _ in 0..40 {
                let at = usize::from(rng.byte()) * UNIT / 256;
                unit.data[at] ^= 1 << (rng.byte() % 8);
            }
        }
        unmarked = unmarked.max(peak(&spoilt));
        spoilt[from..from + 5].iter_mut().for_each(|unit| unit.damaged = true);
        marked = marked.max(peak(&spoilt));
    }
    eprintln!("peaks: clean {clean:.3}, damaged {unmarked:.3}, damaged and marked {marked:.3}");
    assert!(marked < 1.5 * clean, "{marked} instead of {clean}");
}

/// Units with bytes after their frame, which hold the sync word now and then:
/// each gives its one frame.
#[test]
fn extension_bytes_cost_no_sound() {
    let Some(units) = sound("cdr_dra_ext_units.h") else { return };
    assert_eq!(units.len(), 48 * 160);
    assert!(units.chunks(160).all(|u| frame_len(u).is_some()));
    let samples = play(units.chunks(160)).len();
    eprintln!("48 units with extension bytes: {samples} samples");
    assert!(samples.abs_diff(48 * 2048) < 200, "{samples}");
}

/// From the multiplex over the air to the loudspeaker: what the program plays is
/// what the station's frames decode to, sample by sample.
#[test]
fn a_station_is_heard_as_it_was_sent() {
    const RATE: f64 = 1e6;
    let Some(clip) = sound("cdr_dra_clip.h") else { return };
    let units: Vec<Vec<u8>> = clip.as_chunks::<UNIT>().0.iter().map(|u| u.to_vec()).collect();
    assert!(units.iter().all(|u| frame_len(u).is_some()));
    let sent = Sound { units: units.clone(), per_frame: 15, sample_rate_code: 4 };
    let config = Config { sound: Some(sent), ..Config::default() };
    let mut station = Source::new(config, RATE, 25.0, 300.0).unwrap();
    let mut demod = CdrDemod::new(RATE);
    let (mut sum, mut side, mut last) = (Vec::new(), Vec::new(), None);
    for _ in 0..400 {
        let iq = station.take(0.02);
        demod.process(&iq, &mut sum);
        demod.take_side(&mut side);
        while demod.queued_input() > iq.len() {
            std::thread::sleep(Duration::from_millis(1));
        }
        last = demod.take_cdr().or(last);
    }
    let status = last.expect("a status");
    assert_eq!((status.sound, status.service), (CdrSound::Playing, Some(SERVICES[0])));
    assert!(demod.stereo_locked());
    assert_eq!(demod.backlog_drops(), 0);

    let heard: Vec<Complex32> =
        sum.iter().zip(&side).map(|(m, s)| Complex32::new(m + s, m - s)).collect();
    let start = |x: &[Complex32]| x.iter().position(|z| z.norm() > 0.0).expect("some sound");
    let heard = &heard[start(&heard)..];
    let n = 4 * 48_000;
    assert!(heard.len() > n, "{} samples", heard.len());
    let power = heard[..n].iter().map(|z| z.norm_sqr()).sum::<f32>() / n as f32;
    eprintln!("{} samples of sound at {:.1} dBFS", heard.len(), 10.0 * power.log10());
    assert!(power > 1e-5, "{power}");
    // The clip goes round, and the receiver came in at the start of some logical
    // frame.
    let best = (0..units.len())
        .map(|first| {
            let round = units.iter().cycle().skip(first).take(110).map(Vec::as_slice);
            let expect = play(round);
            let expect = &expect[start(&expect)..];
            let error = heard[..n].iter().zip(expect).map(|(a, b)| (a - b).norm_sqr()).sum::<f32>();
            error / n as f32 / power
        })
        .fold(f32::INFINITY, f32::min);
    eprintln!("off by {:.1} dB", 10.0 * best.log10());
    assert!(best < 1e-6, "{best}");
}
