// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//
// Ported from OnAir SDR v5.3 (core/src/cdr/cdr_ldpc.cpp) to Rust for sdroxide,
// 2026-12-21. See ../../ADDITIONAL-TERMS.md.

//! The LDPC encoder. The standard only prints the parity-check matrices, so the
//! parity bits are found by solving for them once.
//!
//! The matrices are built from circulants of 256 rows, and those multiply like
//! polynomials over GF(2) modulo x^256 + 1. In that ring everything with an odd
//! number of terms has an inverse, which is all an elimination needs.

use std::sync::OnceLock;

use sdroxide_types::CdrCodeRate;

use crate::ldpc::{Ldpc, Z, info_bits, matrix};

/// A polynomial over GF(2) modulo x^256 + 1.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
struct Poly([u64; Z / 64]);

impl Poly {
    /// x^n.
    fn monomial(n: usize) -> Poly {
        let mut p = Poly::default();
        p.flip(n % Z);
        p
    }

    fn flip(&mut self, n: usize) {
        self.0[n / 64] ^= 1 << (n % 64);
    }

    fn bit(&self, n: usize) -> u8 {
        ((self.0[n / 64] >> (n % 64)) & 1) as u8
    }

    fn is_zero(&self) -> bool {
        self.0.iter().all(|&w| w == 0)
    }

    /// An odd number of terms: what has an inverse.
    fn is_unit(&self) -> bool {
        self.0.iter().map(|w| w.count_ones()).sum::<u32>() % 2 == 1
    }

    fn add(&mut self, other: &Poly) {
        for (a, b) in self.0.iter_mut().zip(other.0) {
            *a ^= b;
        }
    }

    /// Times x^n.
    fn shifted(&self, n: usize) -> Poly {
        let (words, bits) = (n / 64, n % 64);
        let len = self.0.len();
        Poly(std::array::from_fn(|i| {
            let low = self.0[(i + len - words) % len];
            let under = self.0[(i + 2 * len - words - 1) % len];
            if bits == 0 { low } else { (low << bits) | (under >> (64 - bits)) }
        }))
    }

    fn times(&self, other: &Poly) -> Poly {
        let mut product = Poly::default();
        for n in (0..Z).filter(|&n| self.bit(n) == 1) {
            product.add(&other.shifted(n));
        }
        product
    }

    /// The inverse of a unit. With u = 1 + v, u^256 = 1 + v^256 = 1, since v is
    /// a multiple of x + 1 and (x + 1)^256 = x^256 + 1 = 0. So it is u^255.
    fn inverse(&self) -> Poly {
        let mut power = *self;
        let mut inverse = *self;
        for _ in 0..7 {
            power = power.times(&power);
            inverse = inverse.times(&power);
        }
        inverse
    }
}

/// The encoder of one code.
#[derive(Debug)]
pub struct Encoder {
    code: &'static Ldpc,
    /// The inverse of the part of the matrix that covers the parity bits.
    inverse: Vec<Vec<Poly>>,
}

impl Encoder {
    /// The encoder of `rate`, built on first use.
    pub fn get(rate: CdrCodeRate) -> &'static Encoder {
        static ENCODERS: [OnceLock<Encoder>; 4] = [const { OnceLock::new() }; 4];
        ENCODERS[usize::from(rate.code())].get_or_init(|| Encoder::new(rate))
    }

    /// Gauss and Jordan's elimination of the parity part, on the side a unit
    /// matrix that turns into its inverse.
    fn new(rate: CdrCodeRate) -> Encoder {
        let code = Ldpc::get(rate);
        let size = code.checks() / Z;
        let first_parity = info_bits(rate) / Z;
        let mut rows = vec![vec![Poly::default(); 2 * size]; size];
        for (i, row) in rows.iter_mut().enumerate() {
            row[size + i] = Poly::monomial(0);
        }
        // The holes of two of the matrices are all in the information part.
        for &(row, col, shift) in matrix(rate).0 {
            if let Some(c) = usize::from(col).checked_sub(first_parity) {
                // Row i of a block of shift s holds column i + s: it maps the
                // polynomial v to x^-s v.
                rows[usize::from(row)][c].add(&Poly::monomial(Z - usize::from(shift)));
            }
        }
        for c in 0..size {
            let pivot = (c..size)
                .find(|&r| rows[r][c].is_unit())
                .expect("the parity part of every matrix of the standard has an inverse");
            rows.swap(c, pivot);
            let inverse = rows[c][c].inverse();
            for p in &mut rows[c] {
                *p = inverse.times(p);
            }
            let pivot_row = rows[c].clone();
            for (r, row) in rows.iter_mut().enumerate() {
                let factor = row[c];
                if r == c || factor.is_zero() {
                    continue;
                }
                for (p, q) in row.iter_mut().zip(&pivot_row).filter(|(_, q)| !q.is_zero()) {
                    p.add(&factor.times(q));
                }
            }
        }
        let inverse = rows.into_iter().map(|row| row[size..].to_vec()).collect();
        Encoder { code, inverse }
    }

    /// Append the code word of the `k` information bits `info` to `word`: those
    /// bits, and the parity bits after them.
    pub fn encode(&self, info: &[u8], word: &mut Vec<u8>) {
        let k = self.code.k();
        word.extend_from_slice(&info[..k]);
        // What the information bits leave of every check ...
        let mut left = vec![Poly::default(); self.inverse.len()];
        for r in 0..self.code.checks() {
            let vars = self.code.check(r).iter().map(|&v| usize::from(v));
            if vars.filter(|&v| v < k).fold(0, |sum, v| sum ^ info[v]) == 1 {
                left[r / Z].flip(r % Z);
            }
        }
        // ... is what the parity bits have to make up for.
        for row in &self.inverse {
            let mut parity = Poly::default();
            for (p, q) in left.iter().zip(row) {
                parity.add(&p.times(q));
            }
            word.extend((0..Z).map(|i| parity.bit(i)));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_ring_has_the_inverses_the_elimination_needs() {
        let mut u = Poly::monomial(3);
        u.flip(77);
        u.flip(200);
        assert!(u.is_unit());
        assert_eq!(u.times(&u.inverse()), Poly::monomial(0));
        assert_eq!(Poly::monomial(200).shifted(100), Poly::monomial(44));
        assert_eq!(Poly::monomial(1).shifted(0), Poly::monomial(1));
        assert_eq!(Poly::monomial(255).times(&Poly::monomial(1)), Poly::monomial(0));
        let mut even = Poly::monomial(3);
        even.flip(9);
        assert!(!even.is_unit());
    }
}
