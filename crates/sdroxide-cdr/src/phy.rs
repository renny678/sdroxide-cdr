// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//
// Ported from OnAir SDR v5.3 (core/src/cdr/cdr_phy.cpp and the Viterbi decoder
// of core/src/drm/drm_fec.cpp) to Rust for sdroxide, 2026-12-21. See
// ../ADDITIONAL-TERMS.md.

//! The building blocks of the CDR physical layer: constellations, the bit
//! interleaver, the scrambler, the system information with its convolutional
//! code, and the checksums. Clause numbers are GY/T 268.1-2013's.
//!
//! Bits are held one to a byte, 0 or 1. Soft bits are log-likelihood ratios,
//! positive for a 0.

use std::f32::consts::{FRAC_1_SQRT_2, SQRT_2};

use num_complex::Complex32;
use sdroxide_types::CdrModulation;

use crate::params::{SI_BITS, SI_CODED, SI_SYMBOLS};

/// 5.3.1: the bit interleaver of a block of `n`. The bit sent in place `i` is
/// bit `interleaver(n)[i]` of the block.
pub fn interleaver(n: usize) -> Vec<u32> {
    let s = n.next_power_of_two();
    let step = s / 4 - 1;
    let mut out = Vec::with_capacity(n);
    let mut p = 0;
    for _ in 0..s {
        if p < n {
            out.push(p as u32);
        }
        p = (5 * p + step) % s;
    }
    out
}

// ---------------------------------------------------------------- constellations

/// Scale of the 16QAM grid, 1 / sqrt(10).
const Q16: f32 = 0.316_227_77;
/// Scale of the 64QAM grid, 1 / sqrt(42).
const Q64: f32 = 0.154_303_35;

/// The level of one axis of 16QAM: sign bit, then the magnitude bit.
fn level16(sign: u8, a: u8) -> f32 {
    (1.0 - 2.0 * f32::from(sign)) * (3.0 - 2.0 * f32::from(a)) * Q16
}

/// The level of one axis of 64QAM: sign bit, then the two magnitude bits.
fn level64(sign: u8, a: u8, b: u8) -> f32 {
    (1.0 - 2.0 * f32::from(sign)) * (7.0 - 4.0 * f32::from(a) - 2.0 * f32::from(a ^ b)) * Q64
}

/// 5.4.1: the point `modulation.bits()` bits are sent as. `beta` scales QPSK
/// only: 1 for data, sqrt 2 for the system information and the pilots.
pub fn map_bits(bits: &[u8], modulation: CdrModulation, beta: f32) -> Complex32 {
    match modulation {
        CdrModulation::Qpsk => {
            let a = beta * FRAC_1_SQRT_2;
            Complex32::new(
                (1.0 - 2.0 * f32::from(bits[0])) * a,
                (1.0 - 2.0 * f32::from(bits[1])) * a,
            )
        }
        CdrModulation::Qam16 => {
            Complex32::new(level16(bits[0], bits[2]), level16(bits[1], bits[3]))
        }
        CdrModulation::Qam64 => {
            Complex32::new(level64(bits[0], bits[2], bits[4]), level64(bits[1], bits[3], bits[5]))
        }
    }
}

/// Soft bits of the point `z`, `modulation.bits()` of them into `llr`.
/// `noise` is the noise variance of the complex point. Max-log.
pub fn demap(z: Complex32, noise: f32, modulation: CdrModulation, beta: f32, llr: &mut [f32]) {
    let noise = noise.max(1e-6);
    // The real part carries bits 0, 2 and 4, the imaginary part 1, 3 and 5.
    for (axis, x) in [z.re, z.im].into_iter().enumerate() {
        match modulation {
            CdrModulation::Qpsk => llr[axis] = 4.0 * beta * FRAC_1_SQRT_2 * x / noise,
            CdrModulation::Qam16 => {
                let mut best = [[f32::MAX; 2]; 2];
                for v in 0..4u8 {
                    let bits = [v >> 1, v & 1];
                    let d = (x - level16(bits[0], bits[1])).powi(2);
                    for (b, bit) in best.iter_mut().zip(bits) {
                        let slot = &mut b[usize::from(bit)];
                        *slot = slot.min(d);
                    }
                }
                for (k, b) in best.iter().enumerate() {
                    llr[2 * k + axis] = (b[1] - b[0]) / noise;
                }
            }
            CdrModulation::Qam64 => {
                let mut best = [[f32::MAX; 2]; 3];
                for v in 0..8u8 {
                    let bits = [v >> 2, (v >> 1) & 1, v & 1];
                    let d = (x - level64(bits[0], bits[1], bits[2])).powi(2);
                    for (b, bit) in best.iter_mut().zip(bits) {
                        let slot = &mut b[usize::from(bit)];
                        *slot = slot.min(d);
                    }
                }
                for (k, b) in best.iter().enumerate() {
                    llr[2 * k + axis] = (b[1] - b[0]) / noise;
                }
            }
        }
    }
}

// ---------------------------------------------------------------- scrambling

/// 5.1: scramble or descramble bits with the sequence of x^12 + x^11 + x^8 +
/// x^6 + 1, which starts over at every logical frame.
pub fn scramble(bits: &mut [u8]) {
    let mut s = 1u16;
    for b in bits {
        *b ^= ((s >> 11) & 1) as u8;
        let back = ((s >> 5) ^ (s >> 7) ^ (s >> 10) ^ (s >> 11)) & 1;
        s = ((s << 1) | back) & 0xFFF;
    }
}

/// The first `n` bits of `bytes`, most significant first; ones past the end,
/// which is what the standard pads with.
pub fn unpack(bytes: &[u8], n: usize) -> Vec<u8> {
    (0..n).map(|i| bytes.get(i / 8).map_or(1, |b| (b >> (7 - i % 8)) & 1)).collect()
}

/// Bits into bytes, most significant first. A last byte that is not full is
/// padded with ones.
pub fn pack(bits: &[u8]) -> Vec<u8> {
    bits.chunks(8)
        .map(|c| c.iter().enumerate().fold(0xFF, |b, (i, &bit)| b & !((bit ^ 1) << (7 - i))))
        .collect()
}

// ---------------------------------------------------------------- system information

/// 4.6: what the 48 bits sent in every sub-frame say.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SysInfo {
    /// The station uses more than one frequency together (b0 is 0).
    pub multi_freq: bool,
    /// The next frequency of that hop, all ones when there is none.
    pub next_freq: u16,
    /// Table 3 code of the sub-band frequency, in steps of 50 kHz.
    pub nominal: u8,
    /// Spectrum mode index.
    pub spectrum: u8,
    /// Which physical frame of the super frame this is, 0 to 3.
    pub frame: u8,
    /// Which sub-frame of the physical frame, 0 to 3.
    pub subframe: u8,
    /// Sub-frame allocation, 1 to 3: how far the time interleaving reaches.
    pub alloc: u8,
    /// Constellation code of the service description.
    pub sdi_mod: u8,
    /// Constellation code of the service data.
    pub msd_mod: u8,
    /// Hierarchical modulation: 0 none, else alpha 1, 2 or 4.
    pub hier: u8,
    /// One code rate for all of the service data.
    pub uniform: bool,
    /// Code rate index of the service data, or of its better protected part.
    pub rate: u8,
    /// Code rate index of the other part, with hierarchical modulation.
    pub rate_low: u8,
}

impl Default for SysInfo {
    fn default() -> Self {
        SysInfo {
            multi_freq: false,
            next_freq: 511,
            nominal: 0,
            spectrum: 1,
            frame: 0,
            subframe: 0,
            alloc: 1,
            sdi_mod: 0,
            msd_mod: 0,
            hier: 0,
            uniform: true,
            rate: 3,
            rate_low: 0,
        }
    }
}

/// The CRC of 4.6 (Figure 5), its first bit the most significant of six.
pub fn crc6(bits: &[u8]) -> u8 {
    let mut r = [1u8; 6];
    for &b in bits {
        let f = b ^ r[5];
        r = [f, r[0] ^ f, r[1] ^ f, r[2] ^ f, r[3], r[4] ^ f];
    }
    r.iter().rev().fold(0, |v, b| (v << 1) | b)
}

fn put(bits: &mut [u8], at: usize, n: usize, value: u16) {
    for (i, b) in bits[at..at + n].iter_mut().enumerate() {
        *b = ((value >> (n - 1 - i)) & 1) as u8;
    }
}

fn get(bits: &[u8], at: usize, n: usize) -> u16 {
    bits[at..at + n].iter().fold(0, |v, &b| (v << 1) | u16::from(b))
}

impl SysInfo {
    /// The 48 bits, with their CRC.
    pub fn to_bits(&self) -> [u8; SI_BITS] {
        let mut b = [0u8; SI_BITS];
        b[0] = u8::from(!self.multi_freq);
        put(&mut b, 1, 9, if self.multi_freq { self.next_freq } else { 511 });
        put(&mut b, 10, 3, self.nominal.into());
        put(&mut b, 13, 6, self.spectrum.into());
        put(&mut b, 19, 2, self.frame.into());
        put(&mut b, 21, 2, self.subframe.into());
        put(&mut b, 23, 2, self.alloc.into());
        put(&mut b, 25, 2, self.sdi_mod.into());
        put(&mut b, 27, 2, self.msd_mod.into());
        put(&mut b, 29, 2, self.hier.into());
        b[31] = u8::from(self.uniform);
        put(&mut b, 32, 2, self.rate.into());
        put(&mut b, 34, 2, if self.hier != 0 { self.rate_low.into() } else { 0 });
        let crc = crc6(&b[..42]);
        put(&mut b, 42, 6, crc.into());
        b
    }

    /// Read them back. `None` if the CRC says they were received wrong.
    pub fn from_bits(b: &[u8; SI_BITS]) -> Option<SysInfo> {
        if u16::from(crc6(&b[..42])) != get(b, 42, 6) {
            return None;
        }
        Some(SysInfo {
            multi_freq: b[0] == 0,
            next_freq: get(b, 1, 9),
            nominal: get(b, 10, 3) as u8,
            spectrum: get(b, 13, 6) as u8,
            frame: get(b, 19, 2) as u8,
            subframe: get(b, 21, 2) as u8,
            alloc: get(b, 23, 2) as u8,
            sdi_mod: get(b, 25, 2) as u8,
            msd_mod: get(b, 27, 2) as u8,
            hier: get(b, 29, 2) as u8,
            uniform: b[31] != 0,
            rate: get(b, 32, 2) as u8,
            rate_low: get(b, 34, 2) as u8,
        })
    }

    /// The 108 symbols they are sent as: convolutional code, interleaver, QPSK
    /// at sqrt 2.
    pub fn symbols(&self) -> [Complex32; SI_SYMBOLS] {
        let code = conv_encode(&self.to_bits());
        let order = interleaver(SI_CODED);
        std::array::from_fn(|i| {
            let bits = [code[order[2 * i] as usize], code[order[2 * i + 1] as usize]];
            map_bits(&bits, CdrModulation::Qpsk, SQRT_2)
        })
    }
}

/// 5.10: which logical frame of the super frame, and which of its sub-frames,
/// physical sub-frame `sub` of physical frame `frame` carries.
pub fn physical_to_logical(alloc: u8, frame: usize, sub: usize) -> (usize, usize) {
    match alloc {
        // Figure 25: two logical frames alternate over two physical ones.
        2 => {
            let z = (frame & 1) * 4 + sub;
            ((frame & !1) + (z & 1), z >> 1)
        }
        // Figure 26: physical frame f carries sub-frame f of every logical one.
        3 => (sub, frame),
        _ => (frame, sub),
    }
}

// ---------------------------------------------------------------- convolutional code

/// The generators of 5.2.1, 133, 171 and 145; the fourth output repeats the
/// first. Bit `t` of each is the tap on the input `t` bits ago.
const GENERATORS: [u32; 3] = [taps(0o133), taps(0o171), taps(0o145)];

/// An octal polynomial, whose most significant bit is the newest input, as a
/// mask over a register whose bit 0 is.
const fn taps(octal: u32) -> u32 {
    let mut mask = 0;
    let mut t = 0;
    while t < 7 {
        if (octal >> (6 - t)) & 1 == 1 {
            mask |= 1 << t;
        }
        t += 1;
    }
    mask
}

/// The three distinct output bits for a register of the newest seven inputs.
const fn outputs(register: u32) -> u8 {
    let mut out = 0;
    let mut j = 0;
    while j < 3 {
        out |= (((register & GENERATORS[j]).count_ones() & 1) as u8) << j;
        j += 1;
    }
    out
}

/// Rate 1/4, constraint length 7: `4 (n + 6)` code bits, the last six inputs
/// being zeros that end the trellis.
pub fn conv_encode(bits: &[u8]) -> Vec<u8> {
    let mut register = 0u32;
    let mut out = Vec::with_capacity(4 * (bits.len() + 6));
    for &b in bits.iter().chain(&[0u8; 6]) {
        register = ((register << 1) | u32::from(b)) & 0x7F;
        let o = outputs(register);
        out.extend([o & 1, (o >> 1) & 1, (o >> 2) & 1, o & 1]);
    }
    out
}

/// For every state the trellis can come to, the output bits on the branch from
/// each of its two predecessors.
const BRANCHES: [[u8; 2]; 64] = {
    let mut table = [[0u8; 2]; 64];
    let mut next = 0;
    while next < 64 {
        let mut b = 0;
        while b < 2 {
            let from = (next >> 1) | (b << 5);
            table[next][b] = outputs(((from as u32) << 1) | (next as u32 & 1));
            b += 1;
        }
        next += 1;
    }
    table
};

/// Soft Viterbi decoding of what [`conv_encode`] made: `4 (n + 6)` soft bits in,
/// `n` bits out.
pub fn conv_decode(llr: &[f32]) -> Vec<u8> {
    let steps = llr.len() / 4;
    let mut metric = [-1e30f32; 64];
    metric[0] = 0.0;
    let mut choice = Vec::with_capacity(steps);
    for l in llr.as_chunks::<4>().0 {
        // The first and the fourth output are the same bit sent twice.
        let soft = [l[0] + l[3], l[1], l[2]];
        let branch: [f32; 8] = std::array::from_fn(|o| {
            soft.iter().enumerate().map(|(j, &s)| if (o >> j) & 1 == 1 { -s } else { s }).sum()
        });
        let mut next = [0f32; 64];
        let mut picked = 0u64;
        let mut top = f32::MIN;
        for (state, n) in next.iter_mut().enumerate() {
            let [b0, b1] = BRANCHES[state];
            let a = metric[state >> 1] + branch[usize::from(b0)];
            let b = metric[(state >> 1) | 32] + branch[usize::from(b1)];
            *n = if b > a {
                picked |= 1 << state;
                b
            } else {
                a
            };
            top = top.max(*n);
        }
        choice.push(picked);
        // Keeps the metrics near zero however long the block is.
        for (m, n) in metric.iter_mut().zip(next) {
            *m = n - top;
        }
    }
    // The tail left the trellis in state 0; walk back from there.
    let mut state = 0usize;
    let mut bits = vec![0u8; steps];
    for (bit, picked) in bits.iter_mut().zip(&choice).rev() {
        *bit = (state & 1) as u8;
        state = (state >> 1) | ((((picked >> state) & 1) as usize) << 5);
    }
    bits.truncate(steps.saturating_sub(6));
    bits
}

// ---------------------------------------------------------------- checksums

/// The CRC-8 of GY/T 268.2 Annex C: x^8 + x^5 + x^4 + 1, from all ones, sent
/// inverted.
pub fn crc8(bytes: &[u8]) -> u8 {
    !bytes.iter().fold(0xFFu8, |r, &b| {
        (0..8).fold(r ^ b, |r, _| if r & 0x80 != 0 { (r << 1) ^ 0x31 } else { r << 1 })
    })
}

/// The CRC-32 of the same annex: the usual polynomial, most significant bit
/// first, from all ones, sent inverted.
pub fn crc32(bytes: &[u8]) -> u32 {
    !bytes.iter().fold(u32::MAX, |r, &b| {
        (0..8).fold(r ^ (u32::from(b) << 24), |r, _| {
            if r & 0x8000_0000 != 0 { (r << 1) ^ 0x04C1_1DB7 } else { r << 1 }
        })
    })
}

#[cfg(test)]
mod tests {
    use std::collections::HashSet;

    use super::*;
    use crate::testsig::Rng;

    fn near(z: Complex32, re: f64, im: f64) -> bool {
        (f64::from(z.re) - re).abs() < 1e-5 && (f64::from(z.im) - im).abs() < 1e-5
    }

    /// Figures 8 to 10, a few points of each.
    #[test]
    fn the_constellations_are_the_ones_printed() {
        use CdrModulation::{Qam16, Qam64, Qpsk};
        let h = std::f64::consts::FRAC_1_SQRT_2;
        assert!(near(map_bits(&[1, 0], Qpsk, 1.0), -h, h));
        assert!(near(map_bits(&[0, 1], Qpsk, SQRT_2), 1.0, -1.0));
        let s = 1.0 / 10f64.sqrt();
        assert!(near(map_bits(&[0, 0, 0, 0], Qam16, 1.0), 3.0 * s, 3.0 * s));
        assert!(near(map_bits(&[1, 1, 0, 1], Qam16, 1.0), -3.0 * s, -s));
        assert!(near(map_bits(&[0, 1, 1, 1], Qam16, 1.0), s, -s));
        let s = 1.0 / 42f64.sqrt();
        assert!(near(map_bits(&[0, 0, 0, 0, 0, 0], Qam64, 1.0), 7.0 * s, 7.0 * s));
        assert!(near(map_bits(&[1, 1, 0, 1, 0, 0], Qam64, 1.0), -7.0 * s, -s));
        assert!(near(map_bits(&[0, 1, 1, 0, 1, 1], Qam64, 1.0), 3.0 * s, -5.0 * s));
        assert!(near(map_bits(&[1, 0, 1, 1, 1, 1], Qam64, 1.0), -3.0 * s, 3.0 * s));
    }

    #[test]
    fn the_demapper_undoes_the_mapper() {
        for m in [CdrModulation::Qpsk, CdrModulation::Qam16, CdrModulation::Qam64] {
            for v in 0..1u8 << m.bits() {
                let bits: Vec<u8> = (0..m.bits()).map(|i| (v >> i) & 1).collect();
                let mut llr = [0f32; 6];
                demap(map_bits(&bits, m, 1.0), 0.01, m, 1.0, &mut llr);
                for (k, &b) in bits.iter().enumerate() {
                    assert_eq!(llr[k] < 0.0, b == 1, "{m:?} {v:06b} bit {k}");
                }
            }
        }
    }

    /// 5.3.1: p(0) = 0, p(i) = 5 p(i - 1) + g, with s = 256 and g = 63 for the
    /// system information, 65 536 and 16 383 for the service data.
    #[test]
    fn the_interleaver_is_the_recursion_of_the_standard() {
        let r = interleaver(216);
        assert_eq!(r[..4], [0, 63, 122, (5 * 122 + 63) % 256]);
        let once: HashSet<u32> = r.iter().copied().collect();
        assert_eq!((r.len(), once.len(), once.iter().max()), (216, 216, Some(&215)));
        let r = interleaver(46_080);
        assert_eq!((r.len(), r[1]), (46_080, 16_383));
    }

    /// 5.1: the single one of the initial state leaves the last stage after
    /// eleven shifts.
    #[test]
    fn the_scrambler_starts_with_eleven_zeros() {
        let mut bits = [0u8; 40];
        scramble(&mut bits);
        assert_eq!(bits.iter().position(|&b| b == 1), Some(11));
        scramble(&mut bits);
        assert_eq!(bits, [0u8; 40], "applied twice it is undone");
    }

    #[test]
    fn bits_and_bytes_convert_back_and_forth() {
        let bytes = [0x80, 0x01, 0xC3];
        assert_eq!(pack(&unpack(&bytes, 24)), bytes);
        assert_eq!(unpack(&bytes, 28)[24..], [1, 1, 1, 1], "ones past the end");
        assert_eq!(pack(&[0, 1, 0]), [0b0101_1111], "a short byte ends in ones");
    }

    /// The code written out as 5.2.1 gives it, delay by delay, against the
    /// register form.
    #[test]
    fn the_convolutional_code_is_the_sum_of_the_printed_delays() {
        let mut rng = Rng::new(5);
        let bits: Vec<u8> = (0..300).map(|_| rng.bit()).collect();
        let at = |i: usize, d: usize| i.checked_sub(d).and_then(|i| bits.get(i)).unwrap_or(&0);
        let expect: Vec<u8> = (0..306)
            .flat_map(|i| {
                let sum = |delays: &[usize]| delays.iter().fold(0, |x, &d| x ^ at(i, d));
                let x0 = sum(&[0, 2, 3, 5, 6]);
                [x0, sum(&[0, 1, 2, 3, 6]), sum(&[0, 1, 4, 6]), x0]
            })
            .collect();
        assert_eq!(conv_encode(&bits), expect);
    }

    #[test]
    fn the_viterbi_decoder_corrects_one_bit_in_seven() {
        let mut rng = Rng::new(6);
        let bits: Vec<u8> = (0..300).map(|_| rng.bit()).collect();
        let llr: Vec<f32> = conv_encode(&bits)
            .iter()
            .enumerate()
            .map(|(i, &c)| {
                let good = if c == 1 { -1.0 } else { 1.0 };
                if i % 7 == 0 { -0.6 * good } else { good }
            })
            .collect();
        assert_eq!(conv_decode(&llr), bits);
    }

    #[test]
    fn the_system_information_survives_a_round_trip() {
        let si = SysInfo {
            spectrum: 23,
            nominal: 3,
            frame: 2,
            subframe: 1,
            alloc: 3,
            sdi_mod: 1,
            msd_mod: 2,
            rate: 1,
            ..SysInfo::default()
        };
        let mut b = si.to_bits();
        assert_eq!((b[0], b[1], b[9]), (1, 1, 1), "no frequency hopping: all ones");
        assert_eq!(b[13..19], [0, 1, 0, 1, 1, 1], "Table 4: 23 is 010111");
        assert_eq!(SysInfo::from_bits(&b), Some(si));

        // The CRC once more, as a long division: the message with its first six
        // bits inverted, times x^6, by x^6 + x^5 + x^3 + x^2 + x + 1.
        let mut m = b;
        for (i, v) in m.iter_mut().enumerate() {
            *v = if i < 6 {
                *v ^ 1
            } else if i < 42 {
                *v
            } else {
                0
            };
        }
        for i in 0..42 {
            if m[i] == 1 {
                for (k, g) in [1, 1, 0, 1, 1, 1, 1].into_iter().enumerate() {
                    m[i + k] ^= g;
                }
            }
        }
        assert_eq!(m[42..], b[42..]);

        b[20] ^= 1;
        assert_eq!(SysInfo::from_bits(&b), None, "one wrong bit is noticed");
    }

    /// Figures 25 and 26.
    #[test]
    fn the_sub_frames_are_spread_as_the_figures_show() {
        let all = |alloc: u8| -> Vec<(usize, usize)> {
            (0..16).map(|i| physical_to_logical(alloc, i / 4, i % 4)).collect()
        };
        assert_eq!(all(1), (0..16).map(|i| (i / 4, i % 4)).collect::<Vec<_>>());
        assert_eq!(all(3), (0..16).map(|i| (i % 4, i / 4)).collect::<Vec<_>>());
        let pair = [(0, 0), (1, 0), (0, 1), (1, 1), (0, 2), (1, 2), (0, 3), (1, 3)];
        let second = pair.map(|(p, q)| (p + 2, q));
        assert_eq!(all(2), [pair, second].concat());
    }

    /// The published check values of the two checksums.
    #[test]
    fn the_checksums_match_their_check_values() {
        assert_eq!(crc32(b"123456789"), 0xFC89_1918);
        assert_eq!(crc8(b"123456789"), !0xF7);
    }
}
