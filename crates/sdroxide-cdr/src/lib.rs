// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//
// The decoder of this crate is ported from OnAir SDR v5.3 to Rust for sdroxide,
// 2026-12-21. See ../ADDITIONAL-TERMS.md.

//! CDR, China Digital Radio (GY/T 268): the digital radio of the FM band in
//! China.
//!
//! A CDR station sends its programmes as OFDM, either in a channel of its own or
//! in two sidebands beside its analogue FM programme. This crate is the whole
//! receiver, in Rust: [`CdrDemod`] takes the raw channel I/Q of the receive
//! chain and gives back the sound of one of the programmes, the analogue one
//! included, and what the station says about itself.
//!
//! From the antenna to the loudspeaker, the modules are:
//!
//! * [`params`], [`layout`], [`phy`], [`ldpc`] — the numbers of the standard,
//!   where each symbol goes, and the coding: GY/T 268.1;
//! * [`rx`] with [`resample`] and `search` — finding the signal, following it,
//!   and taking it apart;
//! * [`mux`], [`text`] — the multiplex, GY/T 268.2, and the texts in it;
//! * `dra`, [`audio`] — the sound. It is coded with DRA+, for which sdroxide has
//!   no decoder: it is played with an add-on library the user puts beside the
//!   program;
//! * `analogue` — the FM programme between the sidebands, where there is one;
//! * `worker`, [`demod`] — all of it on a thread of its own, behind the
//!   interface the receive chain knows.
//!
//! The decoder is that of OnAir SDR, by Kristijonas Adomaitis and the OnAir
//! contributors, written anew in Rust. `ADDITIONAL-TERMS.md` holds the terms
//! that come with it, and `sdroxide_types::CDR_ATTRIBUTION` the two lines they
//! ask to be shown.

#[cfg(test)]
mod add_on_tests;
mod analogue;
pub mod audio;
pub mod demod;
mod dra;
pub mod layout;
pub mod ldpc;
mod ldpc_tables;
pub mod mux;
pub mod params;
pub mod phy;
pub mod resample;
pub mod rx;
mod search;
#[doc(hidden)]
pub mod testsig;
pub mod text;
mod worker;

pub use demod::{CdrDemod, MIN_CHANNEL_RATE_HZ};
pub use dra::LIB_ENV;

/// How far from the middle of the channel the widest CDR signal reaches, in Hz.
pub const EDGE_HZ: f64 = 250_000.0;
