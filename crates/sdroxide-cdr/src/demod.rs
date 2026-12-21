// SPDX-License-Identifier: GPL-3.0-or-later

//! [`CdrDemod`] — CDR as a demodulator: channel-rate complex baseband in,
//! decoded programme sound out.
//!
//! It sits where `HdDemod` or `WfmDemod` would, because that is what it is — RF
//! in, sound out, no keyboard, no transmit, no QSO. The differences from an
//! analogue demodulator are the ones HD Radio has:
//!
//! * the sound for a block is not made from that block's samples. CDR sends it
//!   in lumps of 640 ms and spreads them over up to 2.56 s, so what comes back
//!   now was transmitted that long ago;
//! * the analogue programme beside the digital signal is one of those there are
//!   to listen to, and the one a new station starts with (see
//!   `src/analogue.rs`);
//! * decoding is far too much for the receive chain's thread, and comes in
//!   bursts at that. So it runs on a thread of its own (see `src/worker.rs`):
//!   this side queues channel I/Q for it and plays back what it has decoded.

use std::sync::atomic::Ordering;

use num_complex::Complex32;
use sdroxide_dsp::Demodulator;
use sdroxide_types::{CdrSound, CdrStatus};
use tracing::{debug, warn};

use crate::analogue::Analogue;
use crate::audio::AUDIO_RATE;
use crate::params::SpectrumMode;
use crate::worker::Worker;

/// The narrowest channel the widest CDR signal fits in, in samples per second:
/// its outermost carriers are 248.3 kHz from the centre, and the filter ahead of
/// the decoder needs a little room beyond them.
pub const MIN_CHANNEL_RATE_HZ: f64 = 512_000.0;

/// CDR as a receive-chain demodulator.
pub struct CdrDemod {
    /// `None` when the decoder could not start — the mode then behaves as a
    /// silent receiver rather than taking the radio down.
    worker: Option<Worker>,
    /// The FM programme in the middle of the channel. There when `worker` is.
    analogue: Option<Analogue>,
    /// The operator's choice: the analogue programme, or a digital one. `None`
    /// until there has been one for this station.
    picked_analogue: Option<bool>,
    /// The station is one with an analogue programme, or one without, by its own
    /// word. `None` until it has given it.
    beside_fm: Option<bool>,
    /// Whether there was an analogue programme, and whether it was the one
    /// listened to, when the status was last taken.
    told: (bool, bool),
    channel_rate: f64,

    /// The side, `(L - R) / 2`, of the block being played, for the stereo
    /// blend. Built by `process`, read once by `take_side`.
    side: Vec<f32>,

    /// Post-filter signal power for the S-meter.
    power: f32,
    /// Fractional part of the input-to-audio sample accounting.
    frame_debt: f64,

    /// The status to publish once when there is no decoder to ask.
    idle_status: Option<CdrStatus>,
}

impl CdrDemod {
    /// Build a CDR demodulator for a chain whose channel rate is
    /// `channel_rate`.
    pub fn new(channel_rate: f64) -> Self {
        let mut unavailable = None;
        let worker = if channel_rate < MIN_CHANNEL_RATE_HZ {
            let why = format!(
                "CDR needs at least {:.0} kHz of stream, and this one is {:.1} kHz — raise the \
                 device sample rate, or use a receiver that hands over I/Q rather than \
                 demodulated audio",
                MIN_CHANNEL_RATE_HZ / 1e3,
                channel_rate / 1e3
            );
            warn!("{why}");
            unavailable = Some(why);
            None
        } else {
            match Worker::new(channel_rate) {
                Ok(w) => {
                    debug!(channel_rate, "CDR decoder attached to the receive chain");
                    Some(w)
                }
                Err(e) => {
                    warn!(%e, "could not start the CDR decoder; the mode will be silent");
                    unavailable = Some("the CDR decoder could not be started".to_string());
                    None
                }
            }
        };
        let idle_status = worker.is_none().then(|| CdrStatus { unavailable, ..Default::default() });
        CdrDemod {
            analogue: worker.is_some().then(|| Analogue::new(channel_rate)),
            worker,
            picked_analogue: None,
            beside_fm: None,
            told: (false, false),
            channel_rate,
            side: Vec::new(),
            power: 0.0,
            frame_debt: 0.0,
            idle_status,
        }
    }

    /// Search again from scratch. The demod cannot see a retune — the DDC ahead
    /// of it absorbs that — so the engine says.
    ///
    /// What is listened to goes back to the analogue programme, or the first
    /// service with sound where there is none: the one picked belonged to the
    /// station tuned away from. Reset here rather than on the decoder
    /// thread, so a service picked straight after the retune is not undone when
    /// the thread gets round to restarting.
    pub fn restart(&mut self) {
        self.frame_debt = 0.0;
        self.picked_analogue = None;
        self.beside_fm = None;
        if let Some(analogue) = self.analogue.as_mut() {
            analogue.restart();
        }
        let Some(w) = self.worker.as_ref() else { return };
        let mut listening = w.shared.listening();
        listening.switch_to(None);
        listening.restart = true;
        *w.shared.status() = CdrStatus::default();
        w.shared.status_dirty.store(true, Ordering::Relaxed);
    }

    /// There is an analogue programme: the station says so, or, until it has
    /// been read, there is an FM carrier.
    fn has_analogue(&self) -> bool {
        self.beside_fm.unwrap_or_else(|| self.analogue.as_ref().is_some_and(Analogue::on_the_air))
    }

    /// It is the one to listen to: picked, or there and nothing else picked. It
    /// plays at once, where the digital ones take seconds. A digital programme
    /// that fails is not replaced by it, for it may be another programme.
    fn on_analogue(&self) -> bool {
        self.picked_analogue.unwrap_or_else(|| self.has_analogue())
    }

    /// Listen to the analogue programme, if there is one. The digital ones are
    /// decoded all the same.
    pub fn select_analogue(&mut self) {
        if self.has_analogue() {
            self.picked_analogue = Some(true);
        }
    }

    /// Listen to another service of the multiplex, by its identifier. Sound of
    /// the previous one is dropped rather than mixed in.
    ///
    /// A service the multiplex does not list with sound is ignored: a stale
    /// click from a client that has not seen the multiplex change should do
    /// nothing rather than land somewhere else.
    pub fn select_service(&mut self, id: u16) {
        let Some(w) = self.worker.as_ref() else { return };
        let mut listening = w.shared.listening();
        let mut status = w.shared.status();
        if !status.services.iter().any(|s| s.id == id && s.audio) {
            debug!(id, "ignored a CDR service the multiplex does not carry");
            return;
        }
        self.picked_analogue = Some(false);
        if status.service != Some(id) {
            // Shown at once; the decoder thread will say the same.
            status.service = Some(id);
            listening.switch_to(Some(id));
            w.shared.status_dirty.store(true, Ordering::Relaxed);
        }
    }

    /// Channel samples handed to [`Demodulator::process`] that the decoder
    /// thread has not taken yet — zero when no decoder is running.
    ///
    /// A receiver never needs this: it hands over I/Q in real time. Something
    /// feeding a recording can go far faster, and waiting on this between blocks
    /// is how it keeps the queue from overflowing.
    pub fn queued_input(&self) -> usize {
        self.worker.as_ref().map_or(0, Worker::queued)
    }

    /// Frames of sound dropped because too many were waiting, since
    /// construction. Zero on a healthy decode at the right rate.
    pub fn backlog_drops(&self) -> u64 {
        self.worker.as_ref().map_or(0, |w| w.shared.listening().playback.dropped())
    }
}

impl Demodulator for CdrDemod {
    fn process(&mut self, iq: &[Complex32], out: &mut Vec<f32>) {
        self.side.clear();
        if iq.is_empty() {
            return;
        }
        self.power = iq.iter().map(|z| z.norm_sqr()).sum::<f32>() / iq.len() as f32;

        if let Some(worker) = &self.worker {
            let status = worker.shared.status();
            if status.sys_info {
                let mode = SpectrumMode::get(status.spectrum_mode);
                self.beside_fm = Some(mode.is_some_and(|m| m.inner_khz > 0));
            }
        }
        let on_analogue = self.on_analogue();
        let (Some(worker), Some(analogue)) = (&mut self.worker, &mut self.analogue) else {
            return;
        };
        worker.push(iq);
        analogue.process(iq);

        // How much sound this block is worth in real time. The decoder's output
        // is paced by the broadcast, so this keeps the two clocks together
        // instead of playing back whatever happens to have arrived.
        self.frame_debt += iq.len() as f64 * AUDIO_RATE / self.channel_rate;
        let want = self.frame_debt as usize;
        self.frame_debt -= want as f64;
        if want > 0 {
            let from = out.len();
            worker.shared.listening().playback.play(want, out, &mut self.side);
            analogue.mix_into(on_analogue, &mut out[from..], &mut self.side);
        }
    }

    /// Nothing to do: the width of a CDR channel is fixed by its spectrum mode,
    /// which the decoder finds out for itself. The operator's filter edges still
    /// set what the panadapter draws and what the S-meter measures.
    fn set_filter(&mut self, _lo_hz: f32, _hi_hz: f32) {}

    fn audio_rate(&self) -> f64 {
        AUDIO_RATE
    }

    /// Of the analogue programme where there is one: the channel is wide enough
    /// to hold some of the next station, which says nothing of this one.
    fn power_dbfs(&self) -> f32 {
        if self.has_analogue()
            && let Some(analogue) = &self.analogue
        {
            return analogue.power_dbfs();
        }
        if self.power <= 1e-20 { -200.0 } else { 10.0 * self.power.log10() }
    }

    /// The side channel of the block just decoded, for the stereo blend. A mono
    /// programme has a zero side, which sums back to the same mono signal.
    fn take_side(&mut self, out: &mut Vec<f32>) -> bool {
        if self.side.is_empty() {
            return false;
        }
        out.extend_from_slice(&self.side);
        true
    }

    /// Of the analogue programme only: a digital one is what the station made it.
    fn set_stereo_enabled(&mut self, on: bool) {
        if let Some(analogue) = &mut self.analogue {
            analogue.set_stereo_enabled(on);
        }
    }

    fn stereo_locked(&self) -> bool {
        if self.on_analogue() {
            return self.analogue.as_ref().is_some_and(Analogue::stereo);
        }
        self.worker.as_ref().is_some_and(|w| {
            w.shared.listening().stereo && w.shared.status().sound == CdrSound::Playing
        })
    }

    fn reset_cdr(&mut self) {
        self.restart();
    }

    fn set_cdr_service(&mut self, id: u16) {
        self.select_service(id);
    }

    fn set_cdr_analogue(&mut self) {
        self.select_analogue();
    }

    fn take_cdr(&mut self) -> Option<CdrStatus> {
        let Some(w) = self.worker.as_ref() else {
            return self.idle_status.take();
        };
        let now = (self.has_analogue(), self.on_analogue());
        let moved = std::mem::replace(&mut self.told, now) != now;
        if !w.shared.status_dirty.swap(false, Ordering::Relaxed) && !moved {
            return None;
        }
        let (analogue, on_analogue) = now;
        Some(CdrStatus { analogue, on_analogue, ..w.shared.status().clone() })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A stream too narrow for the signal starts no decoder, and the status says
    /// why, naming the rate.
    #[test]
    fn a_channel_too_narrow_for_the_signal_says_so() {
        let mut demod = CdrDemod::new(192_000.0);
        let status = demod.take_cdr().expect("the reason is published");
        let why = status.unavailable.expect("unavailable");
        assert!(why.contains("192.0 kHz"), "{why}");
        assert!(demod.take_cdr().is_none(), "once, not every poll");
        let mut out = Vec::new();
        demod.process(&[Complex32::new(0.1, 0.0); 480], &mut out);
        assert!(out.is_empty());
        demod.restart();
        demod.select_service(1);
    }

    /// Every block gives as much sound as it lasts, decoded or not, and a
    /// service nobody announced is not picked.
    #[test]
    fn silence_keeps_time_until_there_is_sound() {
        let mut demod = CdrDemod::new(816_000.0);
        let (mut out, mut side) = (Vec::new(), Vec::new());
        for _ in 0..100 {
            demod.process(&[Complex32::new(0.001, 0.0); 4097], &mut out);
            assert!(demod.take_side(&mut side));
        }
        assert_eq!(out.len(), 100 * 4097 * 48 / 816);
        assert_eq!(side.len(), out.len());
        assert!(out.iter().all(|&v| v == 0.0));
        let status = demod.take_cdr().expect("a first status");
        assert!(!status.locked && status.unavailable.is_none());
        demod.select_service(0x1001);
        assert_eq!(demod.take_cdr().and_then(|s| s.service), None);
        assert!(!demod.stereo_locked());
    }
}
