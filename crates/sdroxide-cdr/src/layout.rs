// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//
// Ported from OnAir SDR v5.3 (core/src/cdr/cdr_phy.cpp) to Rust for sdroxide,
// 2026-12-21. See ../ADDITIONAL-TERMS.md.

//! Where every symbol of a CDR signal goes: the sub-carrier matrix of a
//! sub-frame, and the order the service data is spread over a logical frame.
//!
//! One [`Layout`] per pair of transmission and spectrum mode, built on first
//! use and kept for the life of the process.

use std::f32::consts::SQRT_2;
use std::sync::OnceLock;

use num_complex::Complex32;
use sdroxide_types::{CdrCodeRate, CdrModulation};

use crate::ldpc;
use crate::params::{SPECTRUM_MODES, SpectrumMode, TX_MODES, TxParams, half_carriers};
use crate::phy::{interleaver, map_bits};

/// What one element of the sub-carrier matrix carries (5.6).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Elem {
    /// Service description or service data.
    Data,
    /// System information, and which of its 108 symbols.
    Si(u8),
    /// A scattered pilot.
    Pilot,
}

/// Two neighbouring sync carriers of the beacon, and the turn between them that
/// was sent.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SyncPair {
    /// Number of the lower carrier; the other is the next one up.
    pub carrier: i32,
    /// Conjugate of `Pb(n + 1) conj(Pb(n))`: multiplied onto what was received,
    /// it leaves only the turn the timing makes.
    pub expect: Complex32,
}

/// Everything about where the symbols of one mode pair go.
#[derive(Debug)]
pub struct Layout {
    /// The transmission mode.
    pub tp: &'static TxParams,
    /// The spectrum mode.
    pub spec: &'static SpectrumMode,
    /// Columns of the matrix: the active carriers, in ascending frequency.
    pub cols: usize,
    /// Per column, its OFDM carrier number.
    pub carrier: Vec<i32>,
    /// The beacon's sync carriers, ascending.
    pub sync_carrier: Vec<i32>,
    /// What the beacon sends on them, `Pb(n)` of 5.9.1.
    pub beacon_seq: Vec<Complex32>,
    /// The neighbouring pairs among them.
    pub sync_pairs: Vec<SyncPair>,
    /// One sub-frame, row by row; the same in all four of a logical frame.
    pub kind: Vec<Elem>,
    /// The pilot values, zero where there is none.
    pub pilot: Vec<Complex32>,
    /// Where the service description symbols of a logical frame go, in order.
    /// Element `p` is `q * sn * cols + row * cols + column`, `q` being the
    /// logical sub-frame 0 to 3.
    pub sdis_pos: Vec<u32>,
    /// Where service data symbol `m` ends up after the interleaving of 5.7.
    pub msds_pos: Vec<u32>,
}

impl Layout {
    /// The layout of transmission mode `tm` with spectrum mode `sm`, or `None`
    /// for numbers the standard does not define.
    pub fn get(tm: u8, sm: u8) -> Option<&'static Layout> {
        static CACHE: [[OnceLock<Option<Layout>>; 6]; 3] =
            [const { [const { OnceLock::new() }; 6] }; 3];
        let t = TX_MODES.iter().position(|p| p.tm == tm)?;
        let s = SPECTRUM_MODES.iter().position(|p| p.index == sm)?;
        CACHE[t][s].get_or_init(|| Layout::build(&TX_MODES[t], &SPECTRUM_MODES[s])).as_ref()
    }

    /// Elements in one sub-frame.
    pub fn sub_len(&self) -> usize {
        self.tp.sn * self.cols
    }

    /// LDPC code words in a logical frame of service data.
    pub fn code_words(&self, modulation: CdrModulation) -> usize {
        self.msds_pos.len() * modulation.bits() / ldpc::BITS
    }

    /// Service data payload of a logical frame, in bits (Table A.1 times NI).
    pub fn msd_bits(&self, modulation: CdrModulation, rate: CdrCodeRate) -> usize {
        self.code_words(modulation) * ldpc::info_bits(rate)
    }

    /// Service description payload of a logical frame, in bits.
    pub fn sdi_bits(&self, modulation: CdrModulation) -> usize {
        let q = match modulation {
            CdrModulation::Qpsk => self.tp.sdi_q[0],
            CdrModulation::Qam16 => self.tp.sdi_q[1],
            CdrModulation::Qam64 => self.tp.sdi_q[2],
        };
        (q + 6) * self.spec.ni - 6
    }

    /// Lay the modes out. `None` only if the tables contradicted each other,
    /// which the tests rule out for every pair.
    fn build(tp: &'static TxParams, spec: &'static SpectrumMode) -> Option<Layout> {
        let (sn, nv, ni) = (tp.sn, tp.nv, spec.ni);
        let cols = nv * ni;
        let mut carrier = Vec::with_capacity(cols);
        let mut sync_carrier = Vec::with_capacity(tp.sync_per_band * ni);
        for &h in spec.halves {
            carrier.extend(half_carriers(tp.tm, spec.class_a, h, false));
            sync_carrier.extend(half_carriers(tp.tm, spec.class_a, h, true));
        }
        if carrier.len() != cols || sync_carrier.len() != tp.sync_per_band * ni {
            return None;
        }

        // 5.9.1: Pb(n) = exp(-j (-1)^n 2 pi m (n (n + 1) / 2) / Nzc)
        let beacon_seq: Vec<Complex32> = (0..sync_carrier.len())
            .map(|n| {
                let tri = (n * (n + 1) / 2) % tp.nzc;
                let turn = std::f64::consts::TAU * (tp.m * tri) as f64 / tp.nzc as f64;
                let phase = if n % 2 == 1 { turn } else { -turn };
                Complex32::new(phase.cos() as f32, phase.sin() as f32)
            })
            .collect();
        let sync_pairs = (1..sync_carrier.len())
            .filter(|&n| sync_carrier[n] == sync_carrier[n - 1] + 1)
            .map(|n| SyncPair {
                carrier: sync_carrier[n - 1],
                expect: (beacon_seq[n] * beacon_seq[n - 1].conj()).conj(),
            })
            .collect();

        let kind = elements(tp, ni)?;
        let pilot = pilots(tp, cols, &kind);

        // 5.6.3: the service description fills the first rows of every
        // sub-frame, the service data the rest; sub-frame after sub-frame, then
        // the next sub-band (Figure 19).
        let per_sub = sn * cols;
        const NONE: u32 = u32::MAX;
        let mut fill_index = vec![NONE; 4 * per_sub];
        let mut filled = 0u32;
        let mut sdis_pos = Vec::with_capacity(tp.sdis_per_band * ni);
        for t in 0..ni {
            for q in 0..4 {
                for a in 0..sn {
                    let mut seen = 0;
                    for c in t * nv..(t + 1) * nv {
                        if kind[a * cols + c] != Elem::Data {
                            continue;
                        }
                        let pos = q * per_sub + a * cols + c;
                        let description =
                            a < tp.sdis_rows || (a == tp.sdis_rows && seen < tp.sdis_valid);
                        seen += 1;
                        if description {
                            sdis_pos.push(pos as u32);
                        } else {
                            fill_index[pos] = filled;
                            filled += 1;
                        }
                    }
                }
            }
        }
        if sdis_pos.len() != tp.sdis_per_band * ni || filled as usize != tp.msds_per_band * ni {
            return None;
        }

        // 5.7: the service data goes into NI blocks. Row r' (counted over the
        // service data rows of the logical frame) of sub-band l belongs to block
        // ((r' - 1)(NI - 1) + (l - 1)) mod NI; each block goes through the
        // interleaver of 5.3.1 and back to the same places.
        let rows = sn - tp.sdis_rows;
        let order = interleaver(tp.msds_per_band);
        let mut msds_pos = vec![NONE; filled as usize];
        let mut block = Vec::with_capacity(tp.msds_per_band);
        for j in 0..ni {
            block.clear();
            for row in 0..4 * rows {
                let (q, a) = (row / rows, tp.sdis_rows + row % rows);
                let band =
                    (j as i64 - (row * (ni - 1)) as i64).rem_euclid(ni as i64) as usize * nv;
                block.extend(
                    (band..band + nv)
                        .map(|c| q * per_sub + a * cols + c)
                        .filter(|&pos| fill_index[pos] != NONE),
                );
            }
            if block.len() != tp.msds_per_band {
                return None;
            }
            for (&to, &from) in block.iter().zip(&order) {
                msds_pos[fill_index[block[from as usize]] as usize] = to as u32;
            }
        }

        Some(Layout {
            tp,
            spec,
            cols,
            carrier,
            sync_carrier,
            beacon_seq,
            sync_pairs,
            kind,
            pilot,
            sdis_pos,
            msds_pos,
        })
    }
}

/// The kinds of the elements of one sub-frame. `None` if a pilot fell on a
/// system-information symbol.
fn elements(tp: &TxParams, ni: usize) -> Option<Vec<Elem>> {
    let cols = tp.nv * ni;
    let mut kind = vec![Elem::Data; tp.sn * cols];
    for a in 0..tp.sn {
        let row = &mut kind[a * cols..(a + 1) * cols];
        for band in row.chunks_exact_mut(tp.nv) {
            for half in &tp.si_pos {
                for (k, &column) in half[..tp.si_per_row].iter().enumerate() {
                    let symbol = (a % tp.si_rows) * tp.si_per_row + k;
                    band[column - 1] = Elem::Si(symbol as u8);
                }
            }
            for column in pilot_columns(tp.tm, a % 3) {
                if band[column - 1] != Elem::Data {
                    return None;
                }
                band[column - 1] = Elem::Pilot;
            }
        }
    }
    Some(kind)
}

/// 5.6.2: the columns, counted from 1, of the scattered pilots in a row of a
/// sub-band. They repeat every three rows; `kind` is the row number mod 3.
fn pilot_columns(tm: u8, kind: usize) -> Vec<usize> {
    let (lower, upper, count) = if tm == 2 {
        ([61, 57, 53][kind], [62, 66, 70][kind], [5, 4, 4][kind])
    } else {
        ([121, 117, 113][kind], [122, 126, 130][kind], [10, 9, 9][kind])
    };
    let mut c: Vec<usize> = (0..=count).rev().map(|p| lower - 12 * p).collect();
    c.extend((0..=count).map(|p| upper + 12 * p));
    c
}

/// 5.5 and 5.6.2: the pilot values. A register of x^11 + x^9 + 1 fills the
/// pilots of the first three rows from left to right, and later rows repeat
/// them.
fn pilots(tp: &TxParams, cols: usize, kind: &[Elem]) -> Vec<Complex32> {
    const INIT: [u16; 11] = [1, 0, 1, 0, 0, 1, 0, 1, 0, 1, 0];
    // Bit i of the register is its stage i + 1.
    let mut r = INIT.iter().enumerate().fold(0u16, |r, (i, &b)| r | (b << i));
    let mut pilot = vec![Complex32::default(); tp.sn * cols];
    for e in 0..3 * cols {
        if kind[e] != Elem::Pilot {
            continue;
        }
        let bits = [((r >> 10) & 1) as u8, ((r >> 2) & 1) as u8];
        let back = ((r >> 8) ^ (r >> 10)) & 1;
        r = ((r << 1) | back) & 0x7FF;
        pilot[e] = map_bits(&bits, CdrModulation::Qpsk, SQRT_2);
    }
    for e in 3 * cols..pilot.len() {
        if kind[e] == Elem::Pilot {
            pilot[e] = pilot[e - 3 * cols];
        }
    }
    pilot
}

#[cfg(test)]
mod tests {
    use std::collections::HashSet;

    use super::*;

    fn every_pair() -> impl Iterator<Item = &'static Layout> {
        TX_MODES.iter().flat_map(|t| {
            SPECTRUM_MODES.iter().map(move |s| {
                Layout::get(t.tm, s.index)
                    .unwrap_or_else(|| panic!("no layout for {}/{}", t.tm, s.index))
            })
        })
    }

    /// Tables 9 to 13, A.1 and A.2, and the pilot count of 5.5, for every pair
    /// of modes.
    #[test]
    fn every_layout_has_the_counts_of_the_tables() {
        for l in every_pair() {
            let (tm, ni) = (l.tp.tm, l.spec.ni);
            let who = format!("{tm}/{}", l.spec.index);
            let i = usize::from(tm) - 1;
            assert_eq!(l.msds_pos.len(), [46_080, 46_080, 50_688][i] * ni, "{who}");
            assert_eq!(l.sdis_pos.len(), [1704, 1576, 1360][i] * ni, "{who}");
            assert_eq!(
                l.msd_bits(CdrModulation::Qpsk, CdrCodeRate::Quarter),
                [23_040, 23_040, 25_344][i] * ni,
                "{who}"
            );
            assert_eq!(
                l.msd_bits(CdrModulation::Qam64, CdrCodeRate::ThreeQuarters),
                [207_360, 207_360, 228_096][i] * ni,
                "{who}"
            );
            let q = [[846, 1698, 2550], [782, 1570, 2358], [674, 1354, 2034]][i];
            for (m, q) in
                [CdrModulation::Qpsk, CdrModulation::Qam16, CdrModulation::Qam64].into_iter().zip(q)
            {
                assert_eq!(l.sdi_bits(m), (q + 6) * ni - 6, "{who}");
            }
            assert_eq!(l.sync_carrier.len(), [120, 60, 120][i] * ni, "{who}");
            let pilots = l.kind[..3 * l.cols].iter().filter(|&&k| k == Elem::Pilot).count();
            assert_eq!(pilots, [62, 32, 62][i] * ni, "{who}");

            // Every element is used once.
            let used: HashSet<u32> = l.sdis_pos.iter().chain(&l.msds_pos).copied().collect();
            assert_eq!(used.len(), l.sdis_pos.len() + l.msds_pos.len(), "{who}");
            assert!(used.iter().all(|&p| (p as usize) < 4 * l.sub_len()), "{who}");

            // Table 9: the first system-information columns; Table 10: they
            // come round again after `si_rows` rows.
            let (c0, c1) = if tm == 2 { (14, 83) } else { (10, 143) };
            assert_eq!(l.kind[c0], Elem::Si(0), "{who}");
            assert_eq!(l.kind[c1], Elem::Si(0), "{who}");
            assert_eq!(l.kind[l.tp.si_rows * l.cols + c0], Elem::Si(0), "{who}");
            // 5.6.2: the pilots either side of the middle of a sub-band.
            let mid = if tm == 2 { 60 } else { 120 };
            for c in [0, mid, mid + 1] {
                assert_eq!(l.kind[c], Elem::Pilot, "{who} column {c}");
            }
            assert!((l.beacon_seq[0] - Complex32::new(1.0, 0.0)).norm() < 1e-6, "{who}");
        }
    }

    /// 5.9.1 written out for the first carriers, and which carriers a few
    /// spectrum modes light.
    #[test]
    fn the_beacon_and_the_carriers_are_where_the_standard_puts_them() {
        let l = Layout::get(1, 1).unwrap();
        let near = |z: Complex32, a: f64| {
            (f64::from(z.re) - a.cos()).abs() < 1e-5 && (f64::from(z.im) - a.sin()).abs() < 1e-5
        };
        let step = std::f64::consts::TAU * 48.0 / 967.0;
        assert!(near(l.beacon_seq[1], step), "Pb(1) turns forward: n is odd");
        assert!(near(l.beacon_seq[2], -3.0 * step), "Pb(2) turns back");
        assert_eq!((l.carrier[0], l.carrier[l.cols - 1]), (-121, 121));
        assert_eq!(l.sync_carrier[0], -60);

        let l = Layout::get(1, 9).unwrap();
        assert_eq!((l.carrier[0], l.carrier[120], l.carrier[121]), (-497, -377, 377));
        let l = Layout::get(1, 22).unwrap();
        assert_eq!((l.carrier[0], l.carrier[l.cols - 1]), (-371, 371));
    }

    #[test]
    fn numbers_the_standard_reserves_have_no_layout() {
        for (tm, sm) in [(0, 1), (4, 1), (1, 0), (1, 3), (2, 63)] {
            assert!(Layout::get(tm, sm).is_none(), "{tm}/{sm}");
        }
    }
}
