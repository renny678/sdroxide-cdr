// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//
// Ported from OnAir SDR v5.3 (core/src/cdr/cdr_ldpc.cpp) to Rust for sdroxide,
// 2026-12-21. See ../ADDITIONAL-TERMS.md.

//! The LDPC decoder of the CDR service data: code words of 9216 bits at rates
//! 1/4, 1/3, 1/2 and 3/4 (GY/T 268.1-2013, 5.2.2 and Annex D).
//!
//! A code word is the information bits followed by the parity bits.

use std::sync::OnceLock;

use sdroxide_types::CdrCodeRate;

use crate::ldpc_tables::{
    Block, HOLES_1_2, HOLES_3_4, Hole, RATE_1_2, RATE_1_3, RATE_1_4, RATE_3_4,
};

/// Size of the circulants the matrices are built from.
pub const Z: usize = 256;
/// Bits in a code word: 36 circulants.
pub const BITS: usize = 9216;

/// Passes over the checks before a code word is given up.
const MAX_ITERATIONS: u32 = 40;

/// Information bits in a code word of `rate`.
pub fn info_bits(rate: CdrCodeRate) -> usize {
    match rate {
        CdrCodeRate::Quarter => 2304,
        CdrCodeRate::Third => 3072,
        CdrCodeRate::Half => 4608,
        CdrCodeRate::ThreeQuarters => 6912,
    }
}

/// The published matrix of `rate`, and what it leaves out.
pub fn matrix(rate: CdrCodeRate) -> (&'static [Block], &'static [Hole]) {
    match rate {
        CdrCodeRate::Quarter => (&RATE_1_4, &[]),
        CdrCodeRate::Third => (&RATE_1_3, &[]),
        CdrCodeRate::Half => (&RATE_1_2, &HOLES_1_2),
        CdrCodeRate::ThreeQuarters => (&RATE_3_4, &HOLES_3_4),
    }
}

/// One code: its parity checks, laid out for the decoder.
#[derive(Debug)]
pub struct Ldpc {
    k: usize,
    /// How much of the smallest message is passed on. The low rates have checks
    /// of only four to six bits and want less damping (measured on white
    /// noise).
    alpha: f32,
    /// Check `r` contains `vars[starts[r]..starts[r + 1]]`.
    starts: Vec<u32>,
    vars: Vec<u16>,
}

/// The buffers a decoder works in, kept between code words.
#[derive(Debug, Default)]
pub struct Work {
    /// The running log-likelihood ratio of every bit.
    bits: Vec<f32>,
    /// The last message of every check to every one of its bits.
    messages: Vec<f32>,
}

/// How decoding a code word went.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Decoded {
    /// Every parity check is met.
    pub ok: bool,
    /// Passes it took.
    pub iterations: u32,
}

impl Ldpc {
    /// The code of `rate`, built on first use.
    pub fn get(rate: CdrCodeRate) -> &'static Ldpc {
        static CODES: [OnceLock<Ldpc>; 4] = [const { OnceLock::new() }; 4];
        CODES[usize::from(rate.code())].get_or_init(|| Ldpc::new(rate))
    }

    fn new(rate: CdrCodeRate) -> Ldpc {
        let (blocks, holes) = matrix(rate);
        let k = info_bits(rate);
        let mut rows: Vec<Vec<u16>> = vec![Vec::new(); BITS - k];
        for &block in blocks {
            let (row, col, shift) = block;
            let left_out = |i: usize| {
                holes.iter().any(|h| h.block == block && (h.first..h.first + h.count).contains(&i))
            };
            for i in (0..Z).filter(|&i| !left_out(i)) {
                let var = usize::from(col) * Z + (i + usize::from(shift)) % Z;
                rows[usize::from(row) * Z + i].push(var as u16);
            }
        }
        let mut starts = Vec::with_capacity(rows.len() + 1);
        let mut vars = Vec::with_capacity(blocks.len() * Z);
        starts.push(0);
        for mut row in rows {
            row.sort_unstable();
            vars.extend_from_slice(&row);
            starts.push(vars.len() as u32);
        }
        let alpha = match rate {
            CdrCodeRate::Quarter => 0.9,
            CdrCodeRate::Third => 0.85,
            CdrCodeRate::Half => 0.8,
            CdrCodeRate::ThreeQuarters => 0.75,
        };
        Ldpc { k, alpha, starts, vars }
    }

    /// Information bits per code word.
    pub fn k(&self) -> usize {
        self.k
    }

    /// How many parity checks the code has.
    pub fn checks(&self) -> usize {
        self.starts.len() - 1
    }

    /// The bits check `r` runs over, ascending.
    pub fn check(&self, r: usize) -> &[u16] {
        &self.vars[self.starts[r] as usize..self.starts[r + 1] as usize]
    }

    /// Whether every check is met by the signs of `llr`.
    fn satisfied(&self, llr: &[f32]) -> bool {
        self.starts.windows(2).all(|w| {
            let odd = self.vars[w[0] as usize..w[1] as usize]
                .iter()
                .fold(false, |odd, &v| odd ^ (llr[usize::from(v)] < 0.0));
            !odd
        })
    }

    /// Decode one code word of [`BITS`] soft bits, appending its `k`
    /// information bits to `info` — the best guess where it did not decode.
    ///
    /// Layered normalised min-sum.
    pub fn decode(&self, llr: &[f32], work: &mut Work, info: &mut Vec<u8>) -> Decoded {
        work.bits.clear();
        work.bits.extend_from_slice(llr);
        work.messages.clear();
        work.messages.resize(self.vars.len(), 0.0);
        let Work { bits, messages } = work;

        let mut result = Decoded { ok: self.satisfied(bits), iterations: 0 };
        while !result.ok && result.iterations < MAX_ITERATIONS {
            for w in self.starts.windows(2) {
                let range = w[0] as usize..w[1] as usize;
                self.pass_check(&self.vars[range.clone()], &mut messages[range], bits);
            }
            result.iterations += 1;
            result.ok = self.satisfied(bits);
        }
        info.extend(bits[..self.k].iter().map(|&l| u8::from(l < 0.0)));
        result
    }

    /// One check's turn: take its last message off its bits, work out the new
    /// one from the others, and put that on.
    fn pass_check(&self, vars: &[u16], messages: &mut [f32], bits: &mut [f32]) {
        let (mut least, mut second, mut at) = (f32::MAX, f32::MAX, usize::MAX);
        let mut odd = false;
        for (i, (&v, m)) in vars.iter().zip(messages.iter_mut()).enumerate() {
            // What the bit is worth without this check. The old message is not
            // needed again, so its place holds this for the second loop.
            let q = bits[usize::from(v)] - *m;
            *m = q;
            odd ^= q < 0.0;
            let size = q.abs();
            if size < least {
                second = least;
                least = size;
                at = i;
            } else if size < second {
                second = size;
            }
        }
        for (i, (&v, m)) in vars.iter().zip(messages.iter_mut()).enumerate() {
            let q = *m;
            let size = self.alpha * if i == at { second } else { least };
            let message = if odd ^ (q < 0.0) { -size } else { size };
            *m = message;
            bits[usize::from(v)] = q + message;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::testsig::{Encoder, Rng};

    /// Checks as Annex D prints them, one or more of every matrix, with the two
    /// rows that fall in a hole.
    #[test]
    fn the_matrices_have_the_rows_annex_d_prints() {
        use CdrCodeRate::{Half, Quarter, Third, ThreeQuarters};
        let row = |rate, r| Ldpc::get(rate).check(r).to_vec();
        assert_eq!(row(Quarter, 0), [2755, 3458, 3798, 4650]);
        assert_eq!(row(Quarter, 61), [2560, 3519, 3603, 4711]);
        assert_eq!(row(Quarter, 3000), [163, 313, 824, 3896]);
        assert_eq!(row(Third, 0), [320, 2062, 2827, 7581, 8339]);
        assert_eq!(row(Third, 3002), [589, 3101, 6953, 8596, 9139]);
        assert_eq!(row(Half, 2430), [144, 2430, 3291, 3714, 7038, 7294]);
        assert_eq!(row(Half, 2432), [146, 2432, 3293, 7040, 7296], "in the hole");
        assert_eq!(row(Half, 3000), [942, 1186, 3567, 3803, 7608, 7864]);
        assert_eq!(
            row(ThreeQuarters, 1616),
            [66, 583, 844, 1862, 2098, 2891, 3147, 3846, 4362, 4947, 5655, 5911, 6679, 8528, 8784],
            "in the hole"
        );
        assert_eq!(
            row(ThreeQuarters, 1632),
            [
                82, 599, 860, 1878, 2114, 2907, 3163, 3390, 3862, 4378, 4963, 5671, 5927, 6695,
                8544, 8800
            ]
        );
    }

    /// Every rate decodes a noisy code word, and reports one that is noise and
    /// nothing else as failed.
    #[test]
    fn every_rate_decodes_and_owns_up_to_what_it_cannot() {
        let mut rng = Rng::new(9);
        let mut work = Work::default();
        for rate in CdrCodeRate::ALL {
            let code = Ldpc::get(rate);
            assert_eq!((code.k(), code.checks()), (info_bits(rate), BITS - info_bits(rate)));
            let info: Vec<u8> = (0..code.k()).map(|_| rng.bit()).collect();
            let mut word = Vec::new();
            Encoder::get(rate).encode(&info, &mut word);
            assert_eq!(word.len(), BITS);
            assert_eq!(word[..code.k()], info, "{rate:?}: the information comes first");
            let clean: Vec<f32> = word.iter().map(|&b| if b == 1 { -1.0 } else { 1.0 }).collect();
            assert!(code.satisfied(&clean), "{rate:?}: the encoder meets every check");

            let noisy: Vec<f32> = clean.iter().map(|c| 8.0 * (c + 0.5 * rng.gauss())).collect();
            let mut out = Vec::new();
            let r = code.decode(&noisy, &mut work, &mut out);
            assert!(r.ok, "{rate:?}: {r:?}");
            assert_eq!(out, info, "{rate:?}");

            let noise: Vec<f32> = (0..BITS).map(|_| rng.gauss()).collect();
            out.clear();
            let r = code.decode(&noise, &mut work, &mut out);
            assert_eq!(r, Decoded { ok: false, iterations: MAX_ITERATIONS }, "{rate:?}");
            assert_eq!(out.len(), code.k());
        }
    }
}
