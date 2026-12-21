// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//
// Ported from OnAir SDR v5.3 (core/src/cdr/cdr_mux.cpp) to Rust for sdroxide,
// 2026-12-21. See ../ADDITIONAL-TERMS.md.

//! The CDR multiplex, GY/T 268.2-2013.
//!
//! The service description channel carries control multiplex frames (clause 6):
//! the service multiplex configuration table, which lists the services, and the
//! network information table, which names the network. The service data channel
//! carries service multiplex frames (clause 7), made of sub-frames with an
//! audio and a data section each.
//!
//! What the standard leaves to later documents is not read: the electronic
//! programme guide (table 0x03, where the names of the programmes would be) and
//! the meaning of the audio algorithm codes.

use std::ops::Range;

use crate::phy::{crc8, crc32};

/// Id of the service multiplex configuration table.
pub const TABLE_SMCT: u8 = 0x01;
/// Id of the network information table.
pub const TABLE_NIT: u8 = 0x02;

/// Data unit type of a plain data broadcast (Table 12), which in practice is
/// text.
pub const DATA_BROADCAST: u8 = 160;

/// Reads fields most significant bit first. Past the end it returns `None`.
struct Bits<'a> {
    bytes: &'a [u8],
    at: usize,
}

impl<'a> Bits<'a> {
    fn new(bytes: &'a [u8]) -> Self {
        Bits { bytes, at: 0 }
    }

    fn get(&mut self, n: usize) -> Option<u64> {
        if self.at + n > self.bytes.len() * 8 {
            return None;
        }
        let v = (self.at..self.at + n)
            .fold(0, |v, i| (v << 1) | u64::from((self.bytes[i / 8] >> (7 - i % 8)) & 1));
        self.at += n;
        Some(v)
    }

    fn flag(&mut self) -> Option<bool> {
        self.get(1).map(|b| b == 1)
    }

    fn byte(&mut self) -> Option<u8> {
        self.get(8).map(|v| v as u8)
    }

    /// A length or a count.
    fn count(&mut self, n: usize) -> Option<usize> {
        self.get(n).map(|v| v as usize)
    }
}

/// `n` bytes followed by their CRC-32: the bytes, if the CRC is right.
fn checked(bytes: &[u8], n: usize) -> Option<&[u8]> {
    let crc = bytes.get(n..n + 4)?;
    let data = &bytes[..n];
    (crc32(data).to_be_bytes()[..] == *crc).then_some(data)
}

// ---------------------------------------------------------------- clause 6

/// One service multiplex frame of the configuration table (Table 3).
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct SmctEntry {
    /// The number service multiplex frames carry in their header.
    pub smf_id: u8,
    /// Its service data uses hierarchical modulation.
    pub hier: bool,
    /// Which of the four logical frames of a super frame carry it, the first
    /// one in bit 3.
    pub tx_mode: u8,
    /// The service identifier of each of its sub-frames, in order.
    pub services: Vec<u16>,
}

/// The service multiplex configuration table, or one segment of it.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct Smct {
    /// Number of this segment.
    pub segment: u8,
    /// How many segments the table has.
    pub segments: u8,
    /// Counts up when the table changes.
    pub update: u8,
    /// The multiplex frames it describes.
    pub frames: Vec<SmctEntry>,
}

/// The network information table, or one segment of it.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct Nit {
    /// Number of this segment. Only segment 0 says who is transmitting.
    pub segment: u8,
    /// Counts up when the table changes.
    pub update: u8,
    /// Three letters (GB/T 2659), `CHN` in practice.
    pub country: [u8; 3],
    /// 36 bits; 0 to 31 are reserved.
    pub network_id: u64,
    /// The network's frequencies, in units of 10 Hz.
    pub freqs_10hz: Vec<u32>,
    /// The network's name, coded as GB/T 28161 Annex A says.
    pub name: Vec<u8>,
}

/// What one control multiplex frame held.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct ControlFrame {
    /// The configuration table, if it was there and its CRC was right.
    pub smct: Option<Smct>,
    /// The network table, likewise.
    pub nit: Option<Nit>,
    /// Tables of those two kinds whose CRC or syntax was wrong.
    pub bad_tables: u32,
    /// Ids of the tables this does not read.
    pub other_tables: Vec<u8>,
}

impl ControlFrame {
    /// Read a frame. `None` if its header failed the CRC.
    pub fn parse(bytes: &[u8]) -> Option<ControlFrame> {
        let mut r = Bits::new(bytes);
        let header = r.count(10)?;
        let tables = r.count(6)?;
        if header != 2 + 2 * tables || crc8(bytes.get(..header)?) != *bytes.get(header)? {
            return None;
        }
        let mut out = ControlFrame::default();
        let mut at = header + 1;
        for _ in 0..tables {
            let len = r.count(16)?;
            let Some(table) = bytes.get(at..at + len).filter(|t| !t.is_empty()) else {
                out.bad_tables += 1;
                break;
            };
            match table[0] {
                TABLE_SMCT => match Smct::parse(table) {
                    Some(t) => out.smct = Some(t),
                    None => out.bad_tables += 1,
                },
                TABLE_NIT => match Nit::parse(table) {
                    Some(t) => out.nit = Some(t),
                    None => out.bad_tables += 1,
                },
                id => out.other_tables.push(id),
            }
            at += len;
        }
        Some(out)
    }
}

/// The body of a table, after its id and the length of everything but the CRC
/// that ends it.
fn table_body(bytes: &[u8]) -> Option<Bits<'_>> {
    let len = usize::from(u16::from_be_bytes([*bytes.get(1)?, *bytes.get(2)?]));
    let mut r = Bits::new(checked(bytes, len)?);
    r.get(24)?;
    Some(r)
}

impl Smct {
    /// Read the table. `None` for a wrong CRC or a field that runs off the end.
    pub fn parse(bytes: &[u8]) -> Option<Smct> {
        let mut r = table_body(bytes)?;
        let segment = r.get(4)? as u8;
        let segments = r.get(4)? as u8;
        let update = r.get(4)? as u8;
        r.get(6)?;
        let count = r.count(6)?;
        let mut frames = Vec::with_capacity(count);
        for _ in 0..count {
            let smf_id = r.get(6)? as u8;
            let hier = r.flag()?;
            // Which of the two protection levels it uses, with hierarchical
            // modulation.
            r.get(1)?;
            let tx_mode = r.get(4)? as u8;
            let services = (0..r.count(4)?)
                .map(|_| r.get(16).map(|id| id as u16))
                .collect::<Option<Vec<u16>>>()?;
            r.get(16)?;
            frames.push(SmctEntry { smf_id, hier, tx_mode, services });
        }
        Some(Smct { segment, segments, update, frames })
    }
}

impl Nit {
    /// Read the table. `None` for a wrong CRC or a field that runs off the end.
    /// The neighbouring networks it also lists are not kept.
    pub fn parse(bytes: &[u8]) -> Option<Nit> {
        let mut r = table_body(bytes)?;
        let mut nit = Nit { segment: r.get(4)? as u8, ..Nit::default() };
        r.get(4)?;
        nit.update = r.get(4)? as u8;
        r.get(4)?;
        if nit.segment == 0 {
            nit.country = [r.byte()?, r.byte()?, r.byte()?];
            nit.network_id = r.get(36)?;
            nit.freqs_10hz = (0..r.count(12)?)
                .map(|_| r.get(32).map(|f| f as u32))
                .collect::<Option<Vec<u32>>>()?;
            nit.name = (0..r.count(8)?).map(|_| r.byte()).collect::<Option<Vec<u8>>>()?;
        }
        Some(nit)
    }
}

// ---------------------------------------------------------------- clause 7

/// What the header of a sub-frame says about one of its audio streams
/// (Table 6).
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct AudioStream {
    /// Bit rate in bit/s, 0 when not sent.
    pub bit_rate: u32,
    /// Sample rate in Hz, 0 when not sent.
    pub sample_rate: u32,
    /// Table 8: 1 mono, 2 two channels, 3 is 5.1; 0 when not sent.
    pub channels_code: u8,
    /// Three letters (GB/T 4880.2), empty when not sent.
    pub language: String,
}

/// One coded audio frame with whatever extension bytes follow it.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct AudioUnit {
    /// Which of the service's streams it belongs to.
    pub stream: u8,
    /// The bytes.
    pub data: Vec<u8>,
    /// Some of them are wrong. The unit itself does not tell: the CRC of its
    /// section covers the lengths and nothing else.
    pub damaged: bool,
}

/// One piece of a data section.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct DataUnit {
    /// Table 12; see [`DATA_BROADCAST`].
    pub kind: u8,
    /// The bytes.
    pub data: Vec<u8>,
}

/// One service's share of a logical frame.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct SubFrame {
    /// Bytes it took in the multiplex.
    pub len: usize,
    /// It has an audio section, received well or not.
    pub has_audio: bool,
    /// It has a data section, received well or not.
    pub has_data: bool,
    /// Its audio streams.
    pub streams: Vec<AudioStream>,
    /// Its audio, where the section's CRC was right.
    pub audio: Vec<AudioUnit>,
    /// Its data, likewise, without the units that are damaged.
    pub data: Vec<DataUnit>,
}

/// The service multiplex frame of one logical frame.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct ServiceFrame {
    /// Which entry of the configuration table describes it.
    pub smf_id: u8,
    /// Its sub-frames; `None` where a header failed its CRC.
    pub subs: Vec<Option<SubFrame>>,
}

impl ServiceFrame {
    /// Read a frame, of which the bytes `lost` are known to be wrong. `None` if
    /// its header failed the CRC.
    pub fn parse(bytes: &[u8], lost: &[Range<usize>]) -> Option<ServiceFrame> {
        let header = usize::from(*bytes.first()?);
        let mut r = Bits::new(checked(bytes, header)?);
        // Header length, version, emergency broadcast, reserved.
        r.get(8 + 4 + 2 + 2)?;
        let smf_id = r.get(6)? as u8;
        // Reserved, the update counters of the three tables, reserved.
        r.get(6 + 4 + 4 + 4 + 4)?;
        let count = r.count(4)?;
        let lens = (0..count).map(|_| r.count(24)).collect::<Option<Vec<usize>>>()?;
        let mut subs = Vec::with_capacity(count);
        let mut at = header + 4;
        for len in lens {
            let Some(sub) = bytes.get(at..at + len) else {
                subs.push(None);
                break;
            };
            subs.push(SubFrame::parse(sub, &counted_from(at, lost)));
            at += len;
        }
        Some(ServiceFrame { smf_id, subs })
    }
}

impl SubFrame {
    /// Read a sub-frame, of which the bytes `lost` are known to be wrong. `None`
    /// if its header failed the CRC; a section that failed its own is left
    /// empty.
    pub fn parse(bytes: &[u8], lost: &[Range<usize>]) -> Option<SubFrame> {
        let header = usize::from(*bytes.first()?);
        let mut r = Bits::new(checked(bytes, header)?);
        r.get(8)?;
        let has_start_time = r.flag()?;
        let has_audio = r.flag()?;
        let has_data = r.flag()?;
        let has_ext = r.flag()?;
        // Segment mode packs the units as they are; block mode cuts them up.
        let segments = r.flag()?;
        r.get(3)?;
        if has_start_time {
            r.get(32)?;
        }
        let (mut audio_len, mut streams, mut data_len) = (0, 0, 0);
        if has_audio {
            audio_len = r.count(21)?;
            streams = r.count(3)?;
        }
        if has_data {
            data_len = r.count(21)?;
            r.get(3)?;
        }
        let mut out = SubFrame { len: bytes.len(), has_audio, has_data, ..SubFrame::default() };
        for _ in 0..streams {
            let stream = if has_ext { AudioStream::parse(&mut r)? } else { AudioStream::default() };
            out.streams.push(stream);
        }
        let audio_at = header + 4;
        if has_audio && let Some(section) = bytes.get(audio_at..audio_at + audio_len) {
            let lost = counted_from(audio_at, lost);
            out.audio = audio_section(section, segments, &lost).unwrap_or_default();
        }
        let data_at = audio_at + audio_len;
        if has_data && let Some(section) = bytes.get(data_at..data_at + data_len) {
            let lost = counted_from(data_at, lost);
            out.data = data_section(section, segments, &lost).unwrap_or_default();
        }
        Some(out)
    }
}

impl AudioStream {
    fn parse(r: &mut Bits<'_>) -> Option<AudioStream> {
        let mut s = AudioStream::default();
        // The algorithm code: its values are left to later documents.
        r.get(4)?;
        let (rate, sample_rate, language) = (r.flag()?, r.flag()?, r.flag()?);
        s.channels_code = r.get(3)? as u8;
        r.get(6)?;
        if rate {
            s.bit_rate = r.get(14)? as u32 * 100;
            r.get(2)?;
        }
        if sample_rate {
            r.get(4)?;
            s.sample_rate = sample_rate_hz(r.get(4)? as u8);
        }
        if language {
            for _ in 0..3 {
                let c = r.byte()?;
                if c.is_ascii_alphabetic() {
                    s.language.push(char::from(c.to_ascii_lowercase()));
                }
            }
        }
        Some(s)
    }
}

/// Table 9: a sample rate code in Hz, 0 for a reserved one.
pub fn sample_rate_hz(code: u8) -> u32 {
    match code {
        2 => 16_000,
        3 => 22_050,
        4 => 24_000,
        5 => 32_000,
        6 => 44_100,
        7 => 48_000,
        8 => 96_000,
        _ => 0,
    }
}

/// The places `lost`, counted from byte `start` on.
fn counted_from(start: usize, lost: &[Range<usize>]) -> Vec<Range<usize>> {
    let count = |at: usize| at.saturating_sub(start);
    lost.iter().map(|l| count(l.start)..count(l.end)).collect()
}

/// Whether any of `lost` is in `part`.
fn touches(lost: &[Range<usize>], part: &Range<usize>) -> bool {
    lost.iter().any(|l| l.start < part.end && part.start < l.end)
}

/// The audio units of a section, or `None` if its header failed the CRC.
fn audio_section(section: &[u8], segments: bool, lost: &[Range<usize>]) -> Option<Vec<AudioUnit>> {
    let units = usize::from(*section.first()?);
    let header = 1 + 5 * units;
    let mut r = Bits::new(checked(section, header)?);
    r.get(8)?;
    let mut at = header + 4;
    let mut out = Vec::with_capacity(units);
    for _ in 0..units {
        let len = r.count(16)?;
        let stream = r.get(3)? as u8;
        // Reserved, then the unit's time within the frame.
        r.get(5 + 16)?;
        let place = at..at + len;
        let damaged = touches(lost, &place);
        let Some(data) = section.get(place) else { break };
        let data = if segments { data.to_vec() } else { unblock(data) };
        out.push(AudioUnit { stream, data, damaged });
        at += len;
    }
    Some(out)
}

/// The data units of a section that are not damaged, or `None` if its header
/// failed the CRC.
fn data_section(section: &[u8], segments: bool, lost: &[Range<usize>]) -> Option<Vec<DataUnit>> {
    let units = usize::from(*section.first()?);
    let header = 1 + 3 * units;
    let mut r = Bits::new(checked(section, header)?);
    r.get(8)?;
    let mut at = header + 4;
    let mut out = Vec::with_capacity(units);
    for _ in 0..units {
        let kind = r.byte()?;
        let len = r.count(16)?;
        let place = at..at + len;
        let damaged = touches(lost, &place);
        let Some(data) = section.get(place) else { break };
        if !damaged {
            let data = if segments { data.to_vec() } else { unblock(data) };
            out.push(DataUnit { kind, data });
        }
        at += len;
    }
    Some(out)
}

/// Block mode (7.3.4): the payloads of the blocks of one unit, joined. Stops at
/// the first block whose header is wrong.
fn unblock(unit: &[u8]) -> Vec<u8> {
    let mut out = Vec::new();
    let mut at = 0;
    while let Some(len) = next_block(&unit[at..], &mut out) {
        at += len;
    }
    out
}

/// Append the payload of the block `bytes` starts with to `out`, and return how
/// long the whole block is.
fn next_block(bytes: &[u8], out: &mut Vec<u8>) -> Option<usize> {
    let mut r = Bits::new(bytes);
    if r.byte()? != 0x55 {
        return None;
    }
    r.get(2)?;
    let kind = r.get(2)?;
    let len = r.count(12)?;
    // The first block of a unit names the unit's type in one byte more.
    let header = if kind == 2 { 5 } else { 4 };
    let payload = bytes.get(header..header + len)?;
    if crc8(&bytes[..header - 1]) != bytes[header - 1] {
        return None;
    }
    out.extend_from_slice(payload);
    Some(header + len)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::testsig::write;

    fn control_frame() -> (Smct, Nit, Vec<u8>) {
        let smct = Smct {
            segment: 0,
            segments: 1,
            update: 0,
            frames: vec![SmctEntry {
                smf_id: 1,
                hier: false,
                tx_mode: 0xF,
                services: vec![0x1001, 0x1002, 0x1003],
            }],
        };
        let nit = Nit {
            segment: 0,
            update: 0,
            country: *b"CHN",
            network_id: 0x1_2345_6789,
            freqs_10hz: vec![10_610_000],
            name: b"OnAir".to_vec(),
        };
        let bytes = write::control_frame(&[write::smct(&smct), write::nit(&nit)]);
        (smct, nit, bytes)
    }

    #[test]
    fn the_control_tables_survive_a_round_trip() {
        let (smct, nit, bytes) = control_frame();
        let raw = write::smct(&smct);
        assert_eq!(raw.len(), 6 + 2 + 6 + 2 + 4);
        assert_eq!(usize::from(u16::from_be_bytes([raw[1], raw[2]])), raw.len() - 4);
        // The example of 6.3.2: CHN is 0100 0011 0100 1000 0100 1110.
        assert_eq!(write::nit(&nit)[5..8], [0x43, 0x48, 0x4E]);

        let frame = ControlFrame::parse(&bytes).expect("the header");
        assert_eq!(frame.smct, Some(smct));
        assert_eq!(frame.nit, Some(nit));
        assert_eq!((frame.bad_tables, frame.other_tables.len()), (0, 0));
    }

    /// A damaged table is counted and the other one still read; a damaged
    /// header loses the frame.
    #[test]
    fn a_wrong_crc_costs_only_what_it_covers() {
        let (smct, _, bytes) = control_frame();
        let mut bad = bytes.clone();
        let near_the_end = bad.len() - 10;
        bad[near_the_end] ^= 4;
        let frame = ControlFrame::parse(&bad).expect("the header is untouched");
        assert_eq!((frame.smct, frame.nit, frame.bad_tables), (Some(smct), None, 1));

        let mut bad = bytes;
        bad[3] ^= 1;
        assert!(ControlFrame::parse(&bad).is_none());
    }

    fn sub_frame() -> write::Sub {
        write::Sub {
            start_time: Some(14_400),
            streams: vec![write::Stream {
                rate_100: 480,
                sample_rate_code: 7,
                channels_code: 2,
                language: *b"chi",
            }],
            audio: vec![
                AudioUnit { data: vec![7; 100], ..AudioUnit::default() },
                AudioUnit { data: vec![9; 101], ..AudioUnit::default() },
            ],
            data: vec![DataUnit { kind: DATA_BROADCAST, data: b"hi".to_vec() }],
        }
    }

    #[test]
    fn a_service_frame_survives_a_round_trip() {
        let sub = sub_frame().bytes();
        let bytes = write::service_frame(3, &[sub.clone(), sub.clone()], 1000);
        assert_eq!(bytes.len(), 1000);
        let frame = ServiceFrame::parse(&bytes, &[]).expect("the header");
        assert_eq!((frame.smf_id, frame.subs.len()), (3, 2));
        for got in frame.subs {
            let got = got.expect("a sub-frame header");
            assert_eq!(got.len, sub.len());
            assert!(got.has_audio && got.has_data);
            let stream = AudioStream {
                bit_rate: 48_000,
                sample_rate: 48_000,
                channels_code: 2,
                language: "chi".into(),
            };
            assert_eq!(got.streams, [stream]);
            assert_eq!(got.audio, sub_frame().audio);
            assert_eq!(got.data, sub_frame().data);
        }
    }

    /// Bytes known to be wrong mark the unit of sound they are in and no other,
    /// and take away the unit of data they are in.
    #[test]
    fn lost_bytes_mark_what_they_are_in() {
        let sub = sub_frame().bytes();
        let bytes = write::service_frame(3, &[sub.clone(), sub], 1000);
        let marks = |lost: Range<usize>| -> Vec<(Vec<bool>, usize)> {
            let frame = ServiceFrame::parse(&bytes, &[lost]).expect("the header");
            let subs = frame.subs.into_iter().flatten();
            subs.map(|s| (s.audio.iter().map(|u| u.damaged).collect(), s.data.len())).collect()
        };
        // In the second of the two sub-frames.
        let place = |what: &[u8]| {
            let at = bytes.windows(what.len()).rposition(|w| w == what).expect("it is there");
            at..at + what.len()
        };
        let (sound, text) = (place(&[9; 101]), place(b"hi"));
        let untouched = (vec![false, false], 1);
        let marked = |first, second, texts| [untouched.clone(), (vec![first, second], texts)];
        assert_eq!(marks(0..0), marked(false, false, 1));
        assert_eq!(marks(sound.start..sound.start + 1), marked(false, true, 1));
        assert_eq!(marks(sound.end - 1..sound.end), marked(false, true, 1));
        assert_eq!(marks(sound.start - 1..sound.start), marked(true, false, 1));
        assert_eq!(marks(sound.end..text.start), marked(false, false, 1));
        assert_eq!(marks(text.end - 1..1000), marked(false, false, 0));
        assert_eq!(marks(0..1000), [(vec![true, true], 0), (vec![true, true], 0)]);
    }

    /// Whatever a damaged signal makes of the lengths, reading it ends without
    /// a panic: every byte of a frame changed in turn, and every shorter piece.
    #[test]
    fn no_damage_makes_the_parsers_panic() {
        let parse_all = |bytes: &[u8]| {
            let _ = ControlFrame::parse(bytes);
            let _ = ServiceFrame::parse(bytes, &[]);
            let _ = SubFrame::parse(bytes, &[]);
        };
        let (_, _, control) = control_frame();
        let sub = sub_frame().bytes();
        let service = write::service_frame(3, &[sub.clone(), sub], 500);
        for good in [control, service] {
            for i in 0..good.len() {
                for flip in [0x01, 0x80, 0xFF] {
                    let mut bad = good.clone();
                    bad[i] ^= flip;
                    parse_all(&bad);
                }
                parse_all(&good[..i]);
                parse_all(&good[i..]);
            }
        }
    }

    /// Block mode: a first block with the unit's type in it, a middle one, and
    /// a damaged one that ends the unit.
    #[test]
    fn blocks_are_joined_until_one_is_wrong() {
        let block = |kind: u8, payload: &[u8]| {
            let mut b = vec![0x55, kind << 4, payload.len() as u8];
            if kind == 2 {
                b.push(DATA_BROADCAST);
            }
            b.push(crc8(&b));
            b.extend_from_slice(payload);
            b
        };
        let mut unit = [block(2, b"first "), block(0, b"second")].concat();
        assert_eq!(unblock(&unit), b"first second");
        let mut third = block(1, b" third");
        third[3] ^= 1;
        unit.extend(third);
        assert_eq!(unblock(&unit), b"first second");
    }
}
