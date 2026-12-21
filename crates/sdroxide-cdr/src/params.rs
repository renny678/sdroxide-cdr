// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//
// Ported from OnAir SDR v5.3 (core/src/cdr/cdr_phy.cpp, cdr_defs.h) to Rust for
// sdroxide, 2026-12-21. See ../ADDITIONAL-TERMS.md.

//! The numbers of the CDR physical layer, as the tables of GY/T 268.1-2013 give
//! them.
//!
//! The signal is OFDM counted at 816 kS/s. A sub-frame lasts 160 ms: a beacon
//! and a fixed number of OFDM symbols. Four sub-frames are a logical frame of
//! 640 ms, four of those a super frame. The spectrum is built from 100 kHz
//! sub-bands, some only half used, placed around the centre of an FM channel so
//! that an analogue FM programme can keep the middle.

/// The rate the standard counts samples in, 1 / T, in samples per second.
pub const FS: f64 = 816_000.0;

/// Samples in one 160 ms sub-frame.
pub const SUBFRAME_LEN: usize = 130_560;

/// How long one logical frame lasts, in seconds: the unit services are
/// multiplexed and sound arrives in.
pub const LOGICAL_FRAME_S: f64 = 0.64;

/// Bits of the system information one sub-frame carries, with its CRC.
pub const SI_BITS: usize = 48;
/// The same after the rate 1/4 convolutional code with its six tail bits.
pub const SI_CODED: usize = 216;
/// The QPSK symbols those are sent as.
pub const SI_SYMBOLS: usize = 108;

/// Table 1, and the tables of clause 5 that follow from the transmission mode.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TxParams {
    /// Transmission mode: 1, 2 or 3.
    pub tm: u8,
    /// Transform size of the OFDM symbols.
    pub ns: usize,
    /// Transform size of the beacon's sync signal.
    pub nb: usize,
    /// Cyclic prefix of an OFDM symbol, in samples.
    pub tcp: usize,
    /// A whole OFDM symbol, prefix included.
    pub ts: usize,
    /// Cyclic prefix of the beacon.
    pub tbcp: usize,
    /// The whole beacon: the prefix and two copies of the sync signal.
    pub tb: usize,
    /// Overlap of the windowed symbol edges (Table 15).
    pub tg: usize,
    /// OFDM symbols in a sub-frame.
    pub sn: usize,
    /// Active carriers of a fully used 100 kHz sub-band.
    pub nv: usize,
    /// Sync carriers of a fully used sub-band (Table 13).
    pub sync_per_band: usize,
    /// `Nzc` of the beacon formula.
    pub nzc: usize,
    /// `m` of the beacon formula.
    pub m: usize,
    /// The 108 system-information symbols of a half sub-band take this many
    /// rows ...
    pub si_rows: usize,
    /// ... with this many symbols in each (Tables 9 and 10).
    pub si_per_row: usize,
    /// The columns of those symbols, counted from 1, in the lower and in the
    /// upper half of a sub-band. Only the first `si_per_row` are used.
    pub si_pos: [[usize; 4]; 2],
    /// Rows of a sub-frame that belong to the service description wholly
    /// (Table 11) ...
    pub sdis_rows: usize,
    /// ... and how many data elements of the row after them do too.
    pub sdis_valid: usize,
    /// Service data symbols per sub-band and logical frame (Table 12): the
    /// length of their interleaver.
    pub msds_per_band: usize,
    /// Service description symbols per sub-band and logical frame.
    pub sdis_per_band: usize,
    /// Service description payload `Q` per constellation (Table A.2); a logical
    /// frame carries `(Q + 6) NI - 6` bits.
    pub sdi_q: [usize; 3],
}

impl TxParams {
    /// Spacing of the OFDM carriers, in Hz.
    pub fn carrier_hz(&self) -> f64 {
        FS / self.ns as f64
    }

    /// Spacing of the beacon's sync carriers, in Hz.
    pub fn sync_carrier_hz(&self) -> f64 {
        FS / self.nb as f64
    }

    /// The parameters of transmission mode `tm`, or `None` for a number the
    /// standard does not define.
    pub fn get(tm: u8) -> Option<&'static TxParams> {
        TX_MODES.get(usize::from(tm).checked_sub(1)?)
    }
}

/// The three transmission modes, 1 to 3.
pub static TX_MODES: [TxParams; 3] = [
    TxParams {
        tm: 1,
        ns: 2048,
        nb: 1024,
        tcp: 240,
        ts: 2288,
        tbcp: 384,
        tb: 2432,
        tg: 23,
        sn: 56,
        nv: 242,
        sync_per_band: 120,
        nzc: 967,
        m: 48,
        si_rows: 27,
        si_per_row: 4,
        si_pos: [[11, 55, 75, 103], [144, 164, 192, 228]],
        sdis_rows: 2,
        sdis_valid: 0,
        msds_per_band: 46_080,
        sdis_per_band: 1704,
        sdi_q: [846, 1698, 2550],
    },
    TxParams {
        tm: 2,
        ns: 1024,
        nb: 512,
        tcp: 140,
        ts: 1164,
        tbcp: 332,
        tb: 1356,
        tg: 12,
        sn: 111,
        nv: 122,
        sync_per_band: 60,
        nzc: 487,
        m: 12,
        si_rows: 54,
        si_per_row: 2,
        si_pos: [[15, 43, 0, 0], [84, 104, 0, 0]],
        sdis_rows: 3,
        sdis_valid: 72,
        msds_per_band: 46_080,
        sdis_per_band: 1576,
        sdi_q: [782, 1570, 2358],
    },
    TxParams {
        tm: 3,
        ns: 2048,
        nb: 1024,
        tcp: 56,
        ts: 2104,
        tbcp: 168,
        tb: 2216,
        tg: 21,
        sn: 61,
        nv: 242,
        sync_per_band: 120,
        nzc: 967,
        m: 48,
        si_rows: 27,
        si_per_row: 4,
        si_pos: [[11, 55, 75, 103], [144, 164, 192, 228]],
        sdis_rows: 1,
        sdis_valid: 128,
        msds_per_band: 50_688,
        sdis_per_band: 1360,
        sdi_q: [674, 1354, 2034],
    },
];

/// One half of a 100 kHz sub-band.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HalfBand {
    /// `DB1`..`DB5` or `DA1`..`DA4`, counted from 1 with the frequency.
    pub band: usize,
    /// The half above the sub-band's centre.
    pub upper: bool,
}

const fn half(band: usize, upper: bool) -> HalfBand {
    HalfBand { band, upper }
}

/// Table 2: which sub-bands carry the digital signal.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SpectrumMode {
    /// The number the system information signals: 1, 2, 9, 10, 22 or 23.
    pub index: u8,
    /// Class A sub-bands are centred on (100 i + 50) kHz, class B ones on
    /// 100 i kHz.
    pub class_a: bool,
    /// Bandwidth of the digital signal in units of 100 kHz.
    pub ni: usize,
    /// The sub-band frequency the system information names (Table 3), in kHz.
    pub nominal_khz: u16,
    /// The active half sub-bands, in increasing frequency.
    pub halves: &'static [HalfBand],
    /// The digital signal covers this distance from the centre ...
    pub inner_khz: u16,
    /// ... to this one, on both sides. An inner edge of 0 is one block with no
    /// analogue programme in it.
    pub outer_khz: u16,
}

impl SpectrumMode {
    /// The mode of that index, or `None` for a reserved one.
    pub fn get(index: u8) -> Option<&'static SpectrumMode> {
        SPECTRUM_MODES.iter().find(|m| m.index == index)
    }
}

/// The six spectrum modes the standard defines.
pub static SPECTRUM_MODES: [SpectrumMode; 6] = [
    // 100 kHz, all digital.
    SpectrumMode {
        index: 1,
        class_a: false,
        ni: 1,
        nominal_khz: 0,
        halves: &[half(3, false), half(3, true)],
        inner_khz: 0,
        outer_khz: 50,
    },
    // 200 kHz, all digital.
    SpectrumMode {
        index: 2,
        class_a: true,
        ni: 2,
        nominal_khz: 50,
        halves: &[half(2, false), half(2, true), half(3, false), half(3, true)],
        inner_khz: 0,
        outer_khz: 100,
    },
    // 2 x 50 kHz beside stereo FM.
    SpectrumMode {
        index: 9,
        class_a: true,
        ni: 1,
        nominal_khz: 150,
        halves: &[half(1, false), half(4, true)],
        inner_khz: 150,
        outer_khz: 200,
    },
    // 2 x 100 kHz beside stereo FM.
    SpectrumMode {
        index: 10,
        class_a: false,
        ni: 2,
        nominal_khz: 200,
        halves: &[half(1, false), half(1, true), half(5, false), half(5, true)],
        inner_khz: 150,
        outer_khz: 250,
    },
    // 2 x 50 kHz beside mono FM.
    SpectrumMode {
        index: 22,
        class_a: false,
        ni: 1,
        nominal_khz: 100,
        halves: &[half(2, false), half(4, true)],
        inner_khz: 100,
        outer_khz: 150,
    },
    // 2 x 100 kHz beside mono FM.
    SpectrumMode {
        index: 23,
        class_a: true,
        ni: 2,
        nominal_khz: 150,
        halves: &[half(1, false), half(1, true), half(4, false), half(4, true)],
        inner_khz: 100,
        outer_khz: 200,
    },
];

/// Annex C: the carrier numbers of one half sub-band, ascending, counted from
/// the centre of the channel. With `sync`, those of the beacon's sync signal
/// instead of the OFDM symbols'.
///
/// Empty for a sub-band the class does not have.
pub fn half_carriers(tm: u8, class_a: bool, half: HalfBand, sync: bool) -> Vec<i32> {
    let short = tm == 2;
    let centres: &[i32] = match (sync, short, class_a) {
        (false, false, false) => &[-502, -250, 0, 250, 502],
        (false, false, true) => &[-376, -126, 126, 376],
        (false, true, false) => &[-250, -126, 0, 126, 250],
        (false, true, true) => &[-188, -62, 62, 188],
        (true, false, false) => &[-251, -125, 0, 125, 251],
        (true, false, true) => &[-188, -63, 63, 188],
        (true, true, false) => &[-125, -63, 0, 63, 125],
        (true, true, true) => &[-94, -31, 31, 94],
    };
    let count = match (sync, short) {
        (false, false) => 121,
        (false, true) => 61,
        (true, false) => 60,
        (true, true) => 30,
    };
    let Some(&centre) = half.band.checked_sub(1).and_then(|i| centres.get(i)) else {
        return Vec::new();
    };
    let first = if half.upper { centre + 1 } else { centre - count };
    (first..first + count).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn range(lo: i32, hi: i32) -> Vec<i32> {
        (lo..=hi).collect()
    }

    /// Table 1: a sub-frame always lasts 130 560 samples, and the parts add up.
    #[test]
    fn the_transmission_modes_fill_a_sub_frame() {
        for p in &TX_MODES {
            assert_eq!(p.ts, p.tcp + p.ns, "mode {}", p.tm);
            assert_eq!(p.tb, p.tbcp + 2 * p.nb, "mode {}", p.tm);
            assert_eq!(p.tb + p.sn * p.ts, SUBFRAME_LEN, "mode {}", p.tm);
        }
        assert_eq!(TX_MODES[0].carrier_hz(), 398.4375);
        assert_eq!(TX_MODES[0].sync_carrier_hz(), 796.875);
        assert_eq!(TX_MODES[1].carrier_hz(), 796.875);
        assert_eq!(TX_MODES[1].sync_carrier_hz(), 1593.75);
        assert!(TxParams::get(0).is_none());
        assert!(TxParams::get(4).is_none());
        assert_eq!(TxParams::get(2).map(|p| p.tm), Some(2));
    }

    /// Annex C, Tables C.1 to C.4, as printed.
    #[test]
    fn the_carriers_are_the_ones_annex_c_prints() {
        // C.1 and C.2: the OFDM symbols.
        assert_eq!(half_carriers(1, false, half(5, true), false), range(503, 623));
        assert_eq!(half_carriers(1, false, half(4, false), false), range(129, 249));
        assert_eq!(half_carriers(3, false, half(3, false), false), range(-121, -1));
        assert_eq!(half_carriers(1, false, half(1, false), false), range(-623, -503));
        assert_eq!(half_carriers(2, false, half(5, true), false), range(251, 311));
        assert_eq!(half_carriers(1, true, half(4, true), false), range(377, 497));
        assert_eq!(half_carriers(1, true, half(3, false), false), range(5, 125));
        assert_eq!(half_carriers(1, true, half(2, true), false), range(-125, -5));
        assert_eq!(half_carriers(2, true, half(3, false), false), range(1, 61));
        assert_eq!(half_carriers(2, true, half(1, false), false), range(-249, -189));
        // C.3 and C.4: the sync signal.
        assert_eq!(half_carriers(1, false, half(5, false), true), range(191, 250));
        assert_eq!(half_carriers(1, false, half(2, false), true), range(-185, -126));
        assert_eq!(half_carriers(2, false, half(4, true), true), range(64, 93));
        assert_eq!(half_carriers(1, true, half(4, true), true), range(189, 248));
        assert_eq!(half_carriers(1, true, half(2, false), true), range(-123, -64));
        assert_eq!(half_carriers(2, true, half(3, true), true), range(32, 61));
        // A sub-band the class does not have.
        assert!(half_carriers(1, true, half(5, true), false).is_empty());
        assert!(half_carriers(1, false, half(0, true), false).is_empty());
    }

    /// The width the window and the panadapter show is that of the standard.
    #[test]
    fn the_status_knows_how_wide_a_station_is() {
        for sm in &SPECTRUM_MODES {
            let status = sdroxide_types::CdrStatus {
                sys_info: true,
                spectrum_mode: sm.index,
                ..Default::default()
            };
            assert_eq!(status.half_width_hz(), Some(f32::from(sm.outer_khz) * 1e3), "{}", sm.index);
        }
    }

    /// Nothing reaches further out than the channel the receiver asks for.
    #[test]
    fn no_spectrum_mode_reaches_past_the_channel() {
        for tm in &TX_MODES {
            for sm in &SPECTRUM_MODES {
                let edge = sm
                    .halves
                    .iter()
                    .flat_map(|&h| half_carriers(tm.tm, sm.class_a, h, false))
                    .map(i32::abs)
                    .max()
                    .unwrap();
                let hz = f64::from(edge) * tm.carrier_hz();
                assert!(hz < crate::EDGE_HZ, "{}/{}: {hz}", tm.tm, sm.index);
            }
        }
    }
}
