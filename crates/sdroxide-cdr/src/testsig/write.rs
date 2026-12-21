// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//
// Ported from OnAir SDR v5.3 (core/src/cdr/cdr_mux.cpp) to Rust for sdroxide,
// 2026-12-21. See ../../ADDITIONAL-TERMS.md.

//! The other end of [`crate::mux`]: the tables and frames of the multiplex, as
//! bytes. Reserved and padding bits are ones, as the standard asks for.

use crate::mux::{AudioUnit, DataUnit, Nit, Smct, TABLE_NIT, TABLE_SMCT};
use crate::phy::{crc8, crc32};

/// Writes fields most significant bit first.
#[derive(Default)]
struct BitWriter {
    bytes: Vec<u8>,
    bits: usize,
}

impl BitWriter {
    fn put(&mut self, value: u64, n: usize) {
        for i in (0..n).rev() {
            let place = self.bits % 8;
            if place == 0 {
                self.bytes.push(0);
            }
            if let Some(last) = self.bytes.last_mut()
                && (value >> i) & 1 == 1
            {
                *last |= 0x80 >> place;
            }
            self.bits += 1;
        }
    }

    fn put_bytes(&mut self, bytes: &[u8]) {
        for &b in bytes {
            self.put(b.into(), 8);
        }
    }
}

fn with_crc(mut bytes: Vec<u8>) -> Vec<u8> {
    let crc = crc32(&bytes);
    bytes.extend_from_slice(&crc.to_be_bytes());
    bytes
}

/// Fill in the length of a table, which counts all but the CRC, and add that.
fn table(w: BitWriter) -> Vec<u8> {
    let mut bytes = w.bytes;
    let len = bytes.len() as u16;
    bytes[1..3].copy_from_slice(&len.to_be_bytes());
    with_crc(bytes)
}

/// The service multiplex configuration table (Table 3).
pub fn smct(t: &Smct) -> Vec<u8> {
    let mut w = BitWriter::default();
    w.put(TABLE_SMCT.into(), 8);
    w.put(0, 16);
    w.put(t.segment.into(), 4);
    w.put(t.segments.into(), 4);
    w.put(t.update.into(), 4);
    w.put(0x3F, 6);
    w.put(t.frames.len() as u64, 6);
    for f in &t.frames {
        w.put(f.smf_id.into(), 6);
        w.put(f.hier.into(), 1);
        w.put(0, 1);
        w.put(f.tx_mode.into(), 4);
        w.put(f.services.len() as u64, 4);
        for &id in &f.services {
            w.put(id.into(), 16);
        }
        w.put(0xFFFF, 16);
    }
    table(w)
}

/// The network information table, without neighbouring networks.
pub fn nit(t: &Nit) -> Vec<u8> {
    let mut w = BitWriter::default();
    w.put(TABLE_NIT.into(), 8);
    w.put(0, 16);
    w.put(t.segment.into(), 4);
    w.put(1, 4);
    w.put(t.update.into(), 4);
    w.put(0xF, 4);
    if t.segment == 0 {
        w.put_bytes(&t.country);
        w.put(t.network_id, 36);
        w.put(t.freqs_10hz.len() as u64, 12);
        for &f in &t.freqs_10hz {
            w.put(f.into(), 32);
        }
        w.put(t.name.len() as u64, 8);
        w.put_bytes(&t.name);
    }
    w.put(0, 6);
    w.put(3, 2);
    table(w)
}

/// A control multiplex frame holding `tables`.
pub fn control_frame(tables: &[Vec<u8>]) -> Vec<u8> {
    let mut w = BitWriter::default();
    w.put(2 + 2 * tables.len() as u64, 10);
    w.put(tables.len() as u64, 6);
    for t in tables {
        w.put(t.len() as u64, 16);
    }
    let mut bytes = w.bytes;
    bytes.push(crc8(&bytes));
    bytes.extend(tables.iter().flatten());
    bytes
}

/// What a sub-frame says about one of its audio streams.
#[derive(Debug, Clone, Copy)]
pub struct Stream {
    /// Bit rate in units of 100 bit/s.
    pub rate_100: u16,
    /// Table 9.
    pub sample_rate_code: u8,
    /// Table 8.
    pub channels_code: u8,
    /// Three letters.
    pub language: [u8; 3],
}

/// One service's share of a logical frame. A section with nothing in it is left
/// out.
#[derive(Debug, Clone, Default)]
pub struct Sub {
    /// In units of 1/22500 s.
    pub start_time: Option<u32>,
    /// The audio streams.
    pub streams: Vec<Stream>,
    /// The audio.
    pub audio: Vec<AudioUnit>,
    /// The data.
    pub data: Vec<DataUnit>,
}

impl Sub {
    /// The sub-frame, in segment mode.
    pub fn bytes(&self) -> Vec<u8> {
        /// A logical frame in the unit times are given in.
        const FRAME_TICKS: usize = 14_400;
        let (has_audio, has_data) = (!self.audio.is_empty(), !self.data.is_empty());
        let mut audio = Vec::new();
        if has_audio {
            let mut w = BitWriter::default();
            w.put(self.audio.len() as u64, 8);
            for (i, u) in self.audio.iter().enumerate() {
                w.put(u.data.len() as u64, 16);
                w.put(u.stream.into(), 3);
                w.put(0x1F, 5);
                w.put((i * FRAME_TICKS / self.audio.len()) as u64, 16);
            }
            audio = with_crc(w.bytes);
            audio.extend(self.audio.iter().flat_map(|u| &u.data));
        }
        let mut data = Vec::new();
        if has_data {
            let mut w = BitWriter::default();
            w.put(self.data.len() as u64, 8);
            for u in &self.data {
                w.put(u.kind.into(), 8);
                w.put(u.data.len() as u64, 16);
            }
            data = with_crc(w.bytes);
            data.extend(self.data.iter().flat_map(|u| &u.data));
        }

        let mut w = BitWriter::default();
        w.put(0, 8);
        w.put(self.start_time.is_some().into(), 1);
        w.put(has_audio.into(), 1);
        w.put(has_data.into(), 1);
        w.put(has_audio.into(), 1);
        w.put(1, 1);
        w.put(7, 3);
        if let Some(t) = self.start_time {
            w.put(t.into(), 32);
        }
        if has_audio {
            w.put(audio.len() as u64, 21);
            w.put(self.streams.len() as u64, 3);
        }
        if has_data {
            w.put(data.len() as u64, 21);
            w.put(7, 3);
        }
        if has_audio {
            for s in &self.streams {
                // Algorithm 0; bit rate, sample rate and language are there.
                w.put(0, 4);
                w.put(7, 3);
                w.put(s.channels_code.into(), 3);
                w.put(0x3F, 6);
                w.put(s.rate_100.into(), 14);
                w.put(3, 2);
                w.put(0xF, 4);
                w.put(s.sample_rate_code.into(), 4);
                w.put_bytes(&s.language);
            }
        }
        let mut header = w.bytes;
        header[0] = header.len() as u8;
        [with_crc(header), audio, data].concat()
    }
}

/// A service multiplex frame holding `subs`, filled up to `capacity` bytes.
pub fn service_frame(smf_id: u8, subs: &[Vec<u8>], capacity: usize) -> Vec<u8> {
    let mut w = BitWriter::default();
    w.put(0, 8);
    // Version 0, no emergency broadcast, reserved.
    w.put(0, 4);
    w.put(0, 2);
    w.put(3, 2);
    w.put(smf_id.into(), 6);
    w.put(0x3F, 6);
    // The update counters of the three tables, reserved.
    w.put(0, 12);
    w.put(0xF, 4);
    w.put(subs.len() as u64, 4);
    for s in subs {
        w.put(s.len() as u64, 24);
    }
    let mut header = w.bytes;
    header[0] = header.len() as u8;
    let mut bytes = with_crc(header);
    bytes.extend(subs.iter().flatten());
    if bytes.len() < capacity {
        bytes.resize(capacity, 0xFF);
    }
    bytes
}
