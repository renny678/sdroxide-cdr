// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//
// Ported from OnAir SDR v5.3 (core/src/cdr/cdr_audio.cpp) to Rust for sdroxide,
// 2026-12-21. See ../ADDITIONAL-TERMS.md.

//! From the coded units of a service to sound at one steady rate.
//!
//! Two parts. [`Player`] feeds the decoder and gets it going again when what it
//! was fed has upset it. [`Playback`] is the queue behind it, and what makes
//! the arrival of sound in lumps — a whole logical frame at a time, and up to
//! four of those at once — come out as an even stream.

use std::collections::VecDeque;
use std::time::{Duration, Instant};

use num_complex::Complex32;
use sdroxide_types::CdrSound;
use tracing::{debug, info};

use crate::dra::{self, Api, Decoder, Problem};
use crate::mux::AudioUnit;
use crate::params::LOGICAL_FRAME_S;
use crate::resample::Resampler;

/// The rate the sound comes out at, whatever the station codes it at, in
/// samples per second.
pub const AUDIO_RATE: f64 = 48_000.0;

/// Units fed in without a frame of sound coming out, about 1.7 s of them, before
/// the decoder is made anew: a bad header can leave it waiting for the end of a
/// frame that never comes.
const STUCK_AFTER_UNITS: u32 = 80;

/// How often the add-on is looked for while sound arrives and there is none.
const LOOK_AGAIN: Duration = Duration::from_secs(5);

/// Length of the frame `bytes` start with, from its own header, if there is one
/// and it is all there.
pub(crate) fn frame_len(bytes: &[u8]) -> Option<usize> {
    let &[0x7F, 0xFF, a, b, c, d, ..] = bytes else { return None };
    let header = u32::from_be_bytes([a, b, c, d]);
    // A long frame counts its length in 13 bits, a short one in 10.
    let long = header >> 31 == 1;
    let words = if long { (header >> 17) & 0x1FFF } else { (header >> 21) & 0x3FF };
    let len = words as usize * 4;
    (words >= 2 && len <= bytes.len()).then_some(len)
}

/// Decodes the units of one service.
pub(crate) struct Player {
    /// Where the decoder's calls come from: the add-on, or a stand-in in tests.
    find: fn() -> Result<Api, Problem>,
    decoder: Option<Decoder>,
    /// When looking for the add-on is worth it again.
    look_at: Option<Instant>,
    units_without_sound: u32,
    /// Up to 48 kHz, and the rate it is for.
    resampler: Option<(u32, Resampler)>,
    /// How many samples the last unit with sound gave, and the last one of them.
    unit_len: usize,
    last: Complex32,
    /// Silence stood in for the unit before this one.
    gap: bool,
    /// How far it gets.
    pub sound: CdrSound,
    /// The station codes its sound in stereo.
    pub stereo: bool,
}

impl Player {
    /// A player with the add-on found on this machine, if any.
    pub fn new() -> Self {
        Player::with(dra::find)
    }

    fn with(find: fn() -> Result<Api, Problem>) -> Self {
        let mut player = Player {
            find,
            decoder: None,
            look_at: None,
            units_without_sound: 0,
            resampler: None,
            unit_len: 0,
            last: Complex32::default(),
            gap: false,
            sound: CdrSound::Waiting,
            stereo: false,
        };
        // So that a missing add-on is said before a station is found.
        player.look();
        player
    }

    /// Look for the add-on if there is no decoder and it is time to.
    fn look(&mut self) {
        if self.decoder.is_some() || self.look_at.is_some_and(|t| Instant::now() < t) {
            return;
        }
        self.look_at = Some(Instant::now() + LOOK_AGAIN);
        self.sound = match (self.find)() {
            Ok(api) => {
                self.decoder = Decoder::new(api);
                self.units_without_sound = 0;
                CdrSound::Waiting
            }
            Err(Problem::Missing) => {
                CdrSound::NoDecoder(dra::preferred_path().display().to_string())
            }
            Err(Problem::Unusable(why)) => CdrSound::BadDecoder(why),
        };
    }

    /// Another signal or another service: what the decoder holds is of the old
    /// one.
    pub fn reset(&mut self) {
        self.decoder = None;
        self.look_at = None;
        self.resampler = None;
        self.gap = false;
        self.stereo = false;
        self.look();
    }

    /// Decode one logical frame's worth of units and append the sound to `out`,
    /// left in the real part and right in the imaginary.
    pub fn play(&mut self, units: &[AudioUnit], out: &mut Vec<Complex32>) {
        self.look();
        if self.decoder.is_none() {
            return;
        }
        let before = out.len();
        let mut silence = 0;
        // A service with more than one stream sends the same programme in
        // another language or layout: only one of them is the programme.
        let first = units.iter().map(|u| u.stream).min();
        for unit in units.iter().filter(|u| Some(u.stream) == first) {
            if unit.damaged {
                silence += self.skip_unit(out);
            } else if !unit.data.is_empty() {
                self.play_unit(&unit.data, out);
            }
        }
        if out.len() > before + silence {
            self.sound = CdrSound::Playing;
        } else if self.units_without_sound > STUCK_AFTER_UNITS / 4 {
            self.sound = CdrSound::Waiting;
        }
    }

    /// Silence in place of a unit that is damaged, and how much of it. The
    /// decoder does not notice damage, and what it makes of it can be a bang at
    /// full volume.
    fn skip_unit(&mut self, out: &mut Vec<Complex32>) -> usize {
        // Before there was any sound there is no time to keep.
        let Some((_, resampler)) = &mut self.resampler else { return 0 };
        self.gap = true;
        let last = std::mem::take(&mut self.last);
        let silence: Vec<Complex32> = (0..self.unit_len).map(|i| last * fade(i)).collect();
        let before = out.len();
        resampler.process(&silence, out);
        out.len() - before
    }

    fn play_unit(&mut self, unit: &[u8], out: &mut Vec<Complex32>) {
        let Some(decoder) = &mut self.decoder else { return };
        // A unit is a frame and extension bytes after it. Those hold the sync
        // word now and then, and a decoder that saw them would read a frame
        // that is not there over the start of the next one: a click, about
        // every tenth unit on the air. So only the frames themselves go in.
        let mut rest = unit;
        let mut frames = 0;
        while let Some(len) = frame_len(rest) {
            decoder.send(&rest[..len]);
            rest = &rest[len..];
            frames += 1;
        }
        if frames == 0 {
            // No header where one belongs: the decoder may still find its way.
            decoder.send(unit);
        }
        let decoded = decoder.receive();
        if decoded.is_empty() {
            self.units_without_sound += 1;
            if self.units_without_sound > STUCK_AFTER_UNITS {
                debug!("no sound out of the DRA+ decoder, starting it over");
                self.decoder = None;
                self.look_at = None;
                self.look();
            }
            return;
        }
        self.units_without_sound = 0;
        self.unit_len = decoded.iter().map(|frame| frame.pcm.len()).sum();
        for frame in decoded {
            let resampler = match &mut self.resampler {
                Some((rate, r)) if *rate == frame.sample_rate => r,
                other => {
                    info!(rate = frame.sample_rate, "CDR sound");
                    let r = Resampler::new(f64::from(frame.sample_rate), AUDIO_RATE);
                    &mut other.insert((frame.sample_rate, r)).1
                }
            };
            self.stereo = frame.stereo;
            let scale = |v: i16| f32::from(v) / 32_768.0;
            let mut pcm: Vec<Complex32> =
                frame.pcm.iter().map(|&[l, r]| Complex32::new(scale(l), scale(r))).collect();
            if std::mem::take(&mut self.gap) {
                pcm.iter_mut().enumerate().for_each(|(i, z)| *z *= 1.0 - fade(i));
            }
            self.last = pcm.last().copied().unwrap_or_default();
            resampler.process(&pcm, out);
        }
    }
}

/// What is left of the sound `i` samples after it began to fade: nothing within
/// a few milliseconds, and still too slow to click.
fn fade(i: usize) -> f32 {
    (i as f32 / -32.0).exp()
}

/// The sound of one logical frame, in frames of the output.
const LOGICAL: usize = (LOGICAL_FRAME_S * AUDIO_RATE) as usize;

/// Silence played ahead of the first sound. It is what is left in the queue
/// when the next lump arrives, and so how late that may be.
const MARGIN: usize = (0.25 * AUDIO_RATE) as usize;

/// Decoded sound on its way out.
///
/// It plays at the pace of the radio's sample clock, and arrives at the
/// station's: the two differ by a few parts in a million, so once in some hours
/// the margin runs out or grows too long, and is set right in one go.
#[derive(Default)]
pub(crate) struct Playback {
    frames: VecDeque<Complex32>,
    /// Silence still to come before them.
    lead: usize,
    playing: bool,
    /// Frames dropped because too many were waiting.
    dropped: u64,
}

impl Playback {
    /// Forget everything: another station or service.
    pub fn clear(&mut self) {
        *self = Playback { dropped: self.dropped, ..Playback::default() };
    }

    /// Sound has arrived, of a station that sends `at_once` logical frames of it
    /// in one lump.
    pub fn push(&mut self, sound: &[Complex32], at_once: usize) {
        if sound.is_empty() {
            return;
        }
        if !self.playing {
            self.playing = true;
            self.lead = MARGIN;
        }
        self.frames.extend(sound);
        let lump = at_once * LOGICAL;
        let waiting = self.lead + self.frames.len();
        if waiting > lump + 2 * MARGIN {
            let drop = (waiting - lump - MARGIN).min(self.frames.len());
            self.frames.drain(..drop);
            self.dropped += drop as u64;
            debug!(frames = drop, "dropped a CDR sound backlog");
        }
    }

    /// A logical frame of sound was lost. Silence takes its place, or all that
    /// follows would come too early.
    pub fn lost(&mut self, at_once: usize) {
        if self.playing {
            self.push(&vec![Complex32::default(); LOGICAL], at_once);
        }
    }

    /// The next `want` frames, as the sum `(L + R) / 2` and the difference
    /// `(L - R) / 2`. What is not there is silence: the block has to be as long
    /// as real time says.
    pub fn play(&mut self, want: usize, sum: &mut Vec<f32>, difference: &mut Vec<f32>) {
        let lead = self.lead.min(want);
        self.lead -= lead;
        let sound = (want - lead).min(self.frames.len());
        let silence = want - lead - sound;
        // Dry: the next sound starts with a margin again.
        self.playing &= silence == 0;
        for out in [&mut *sum, &mut *difference] {
            out.resize(out.len() + lead, 0.0);
        }
        for z in self.frames.drain(..sound) {
            sum.push((z.re + z.im) * 0.5);
            difference.push((z.re - z.im) * 0.5);
        }
        for out in [sum, difference] {
            out.resize(out.len() + silence, 0.0);
        }
    }

    /// Frames dropped so far because too many were waiting.
    pub fn dropped(&self) -> u64 {
        self.dropped
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dra::fake;

    fn unit(stream: u8, data: Vec<u8>) -> AudioUnit {
        AudioUnit { stream, data, damaged: false }
    }

    fn good() -> Result<Api, Problem> {
        Ok(fake::GOOD)
    }

    fn missing() -> Result<Api, Problem> {
        Err(Problem::Missing)
    }

    #[test]
    fn a_frame_knows_its_length() {
        let mut f = fake::frame(35, 1);
        f.extend([0x7F, 0xFF, 0, 0, 0, 0]);
        assert_eq!(frame_len(&f), Some(140));
        assert_eq!(frame_len(&f[..139]), None, "not all there");
        assert_eq!(frame_len(&f[1..]), None);
        assert_eq!(frame_len(&[0x7F, 0xFF, 0]), None);
        // A long frame of 600 words.
        let mut f = vec![0; 2400];
        f[..2].copy_from_slice(&[0x7F, 0xFF]);
        f[2..6].copy_from_slice(&((1u32 << 31) | (600 << 17)).to_be_bytes());
        assert_eq!(frame_len(&f), Some(2400));
        // A length of nothing would never end.
        assert_eq!(frame_len(&[0x7F, 0xFF, 0, 0, 0, 0]), None);
    }

    /// Each unit gives its one frame, whatever follows the frame in it, and
    /// only the first of two streams is played.
    #[test]
    fn units_with_extension_bytes_play_whole() {
        let mut player = Player::with(good);
        assert_eq!(player.sound, CdrSound::Waiting);
        let mut units = Vec::new();
        for _ in 0..30 {
            let mut data = fake::frame(33, 100);
            data.extend([0x7F, 0xFF, 0xFF, 0xFF, 0x12, 0x34, 0x56, 0x78]);
            units.push(unit(1, data));
            units.push(unit(2, fake::frame(33, 50)));
        }
        let mut out = Vec::new();
        player.play(&units, &mut out);
        assert_eq!(out.len(), 30 * 1024);
        let expect = Complex32::new(10_000.0 / 32_768.0, 132.0 / 32_768.0);
        assert!(out.iter().all(|z| (z - expect).norm() < 1e-6), "{:?}", out[0]);
        assert!(player.stereo);
        assert_eq!(player.sound, CdrSound::Playing);
    }

    /// What is no sound does not stop the sound after it, and a decoder that
    /// gives nothing is not called playing.
    #[test]
    fn junk_is_skipped_and_silence_is_not_playing() {
        let mut player = Player::with(good);
        let mut out = Vec::new();
        for _ in 0..200 {
            player.play(&[unit(0, vec![0x55; 90])], &mut out);
        }
        assert!(out.is_empty());
        assert_eq!(player.sound, CdrSound::Waiting);
        player.play(&[unit(0, fake::frame(20, 1))], &mut out);
        assert_eq!(out.len(), 1024);
        assert_eq!(player.sound, CdrSound::Playing);

        let mut player = Player::with(|| Ok(fake::SILENT));
        for _ in 0..200 {
            player.play(&[unit(0, fake::frame(20, 1))], &mut out);
        }
        assert_eq!((out.len(), &player.sound), (1024, &CdrSound::Waiting));
    }

    /// A damaged unit does not reach the decoder. What is heard for it is silence
    /// of the same length, without a jump at either end.
    #[test]
    fn a_damaged_unit_is_silence() {
        let good_unit = || unit(0, fake::frame(33, 100));
        let bad_unit = || AudioUnit { damaged: true, ..unit(0, fake::frame(33, 255)) };
        let mut player = Player::with(good);
        let mut out = Vec::new();
        player.play(&[bad_unit(), bad_unit()], &mut out);
        assert!(out.is_empty(), "nothing has said how long a unit is");
        assert_eq!(player.sound, CdrSound::Waiting);

        player.play(&[good_unit(), bad_unit(), bad_unit(), good_unit()], &mut out);
        assert_eq!(player.sound, CdrSound::Playing);
        assert_eq!(out.len(), 4 * 1024);
        let level = 10_000.0 / 32_768.0;
        let is = |part: &[Complex32], level: f32| part.iter().all(|z| (z.re - level).abs() < 1e-5);
        assert!(is(&out[..1024], level));
        assert!(is(&out[1024 + 512..3 * 1024], 0.0));
        assert!(is(&out[3 * 1024 + 512..], level));
        assert!(out.windows(2).all(|w| (w[1] - w[0]).norm() < 0.04 * level));

        // A unit of nothing but damage does not count as sound, nor against it.
        player.play(&[bad_unit()], &mut out);
        assert_eq!((out.len(), &player.sound), (5 * 1024, &CdrSound::Playing));
    }

    /// Without the add-on the units go nowhere, and the user is told which file
    /// is missing.
    #[test]
    fn a_missing_add_on_is_named() {
        let mut player = Player::with(missing);
        let mut out = Vec::new();
        player.play(&[unit(0, fake::frame(20, 1))], &mut out);
        assert!(out.is_empty());
        let CdrSound::NoDecoder(file) = &player.sound else { panic!("{:?}", player.sound) };
        assert!(file.contains("onair_dra"), "{file}");
        // Found later: the next look has it.
        player.find = good;
        player.look_at = None;
        player.play(&[unit(0, fake::frame(20, 1))], &mut out);
        assert_eq!((out.len(), &player.sound), (1024, &CdrSound::Playing));

        let player = Player::with(|| Err(Problem::Unusable("it makes no decoder".into())));
        assert_eq!(player.sound, CdrSound::BadDecoder("it makes no decoder".into()));
    }

    /// Run `seconds` of playback in 10 ms blocks, handing over a lump of
    /// `at_once` logical frames at every one of `arrivals` (in blocks). Returns
    /// what was played.
    fn run(
        playback: &mut Playback,
        seconds: usize,
        at_once: usize,
        arrivals: &[usize],
    ) -> Vec<f32> {
        let (mut sum, mut difference) = (Vec::new(), Vec::new());
        for block in 0..seconds * 100 {
            if arrivals.contains(&block) {
                for _ in 0..at_once {
                    playback.push(&vec![Complex32::new(1.0, 0.5); LOGICAL], at_once);
                }
            }
            playback.play(480, &mut sum, &mut difference);
        }
        assert_eq!((sum.len(), difference.len()), (seconds * 48_000, seconds * 48_000));
        assert!(sum.iter().zip(&difference).all(|(s, d)| (s - 3.0 * d).abs() < 1e-6));
        sum
    }

    /// Lumps that come every 0.64 s, or every 2.56 s, and up to 200 ms late,
    /// play without a gap.
    #[test]
    fn lumps_play_evenly() {
        for at_once in [1, 2, 4] {
            let period = 64 * at_once;
            let late = |i: usize| [0, 20, 3, 11][i % 4];
            let arrivals: Vec<usize> = (0..40).map(|i| 5 + i * period + late(i)).collect();
            let mut playback = Playback::default();
            let out = run(&mut playback, 20, at_once, &arrivals);
            let start = out.iter().position(|&s| s != 0.0).unwrap();
            assert_eq!(start, 5 * 480 + MARGIN, "the margin comes first");
            assert!(out[start..].iter().all(|&s| s == 0.75), "a gap with {at_once} at once");
            assert_eq!(playback.dropped(), 0);
        }
    }

    /// A lump that never comes is a pause; the sound after it starts with its
    /// margin again and runs on.
    #[test]
    fn a_pause_does_not_eat_the_margin() {
        let mut playback = Playback::default();
        let arrivals: Vec<usize> = (0..30).filter(|i| *i != 5).map(|i| 64 * i).collect();
        let out = run(&mut playback, 12, 1, &arrivals);
        let changes = out.windows(2).filter(|w| (w[0] == 0.0) != (w[1] == 0.0)).count();
        assert_eq!(changes, 3, "silence, sound, one pause, sound");

        // Known to be lost, it is exactly as long as what it replaces.
        let mut playback = Playback::default();
        let (mut sum, mut difference) = (Vec::new(), Vec::new());
        playback.lost(1);
        assert!(playback.frames.is_empty(), "nothing is playing yet");
        playback.push(&[Complex32::new(1.0, 1.0); 100], 1);
        playback.lost(1);
        playback.push(&[Complex32::new(1.0, 1.0); 100], 1);
        playback.play(MARGIN + LOGICAL + 200, &mut sum, &mut difference);
        let loud = sum.iter().filter(|&&s| s != 0.0).count();
        assert_eq!((loud, sum[MARGIN + 100 + LOGICAL]), (200, 1.0));
    }

    /// More than a lump and two margins is latency, and is cut back.
    #[test]
    fn a_backlog_is_cut_back() {
        let mut playback = Playback::default();
        for _ in 0..10 {
            playback.push(&vec![Complex32::new(1.0, 1.0); LOGICAL], 1);
        }
        assert!(playback.lead + playback.frames.len() <= LOGICAL + 2 * MARGIN);
        assert!(playback.dropped() > 0);
        playback.clear();
        assert!(playback.frames.is_empty() && !playback.playing && playback.lead == 0);
    }
}
