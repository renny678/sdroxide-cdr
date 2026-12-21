// SPDX-License-Identifier: GPL-3.0-or-later

//! The CDR decoder on its own thread.
//!
//! Synchronisation, the transforms, the error correction and the sound decoder
//! work in lumps: nothing for most of a sub-frame, then up to a megabit of LDPC
//! at once. On the receive chain's thread every lane that thread serves would
//! wait on that. So the chain only queues its channel I/Q, and this thread does
//! the rest — the arrangement `sdroxide-nrsc5` and `sdroxide-drm` have, and for
//! the same reason.
//!
//! The two sides meet in [`Shared`]: channel I/Q goes in over a lock-free ring,
//! and decoded sound and the status snapshot come back under short locks.

use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};
use std::thread::JoinHandle;
use std::time::Duration;

use num_complex::Complex32;
use sdroxide_types::{CdrCodeRate, CdrModulation, CdrSound, CdrStatus};
use tracing::warn;

use crate::audio::{Playback, Player};
use crate::rx::{Event, Receiver, Telemetry, Undecoded};

/// How much channel I/Q the queue into this thread holds, in seconds. A decoder
/// that falls further behind than this loses samples rather than stalling the
/// receive chain, and finds its place again.
const INPUT_SECONDS: f64 = 0.5;

/// The most channel samples taken off the queue per pass, so a restart or a
/// stop is noticed within a block rather than after a backlog.
const CHUNK: usize = 32_768;

/// How long the thread sleeps when the queue is empty. Channel I/Q arrives in
/// blocks a few milliseconds apart; this only has to keep an idle decoder from
/// spinning.
const IDLE: Duration = Duration::from_millis(2);

/// What the receive chain and the decoder thread share. Whoever needs both locks
/// takes `listening` first.
pub(crate) struct Shared {
    /// The sound, and which service it is of. One lock for both, so a change of
    /// service and the sound it clears cannot interleave with a lump of the old
    /// service arriving.
    listening: Mutex<Listening>,
    status: Mutex<CdrStatus>,
    /// Set whenever `status` has moved and not yet been taken.
    pub status_dirty: AtomicBool,
    stop: AtomicBool,
}

/// What is being listened to.
#[derive(Default)]
pub(crate) struct Listening {
    /// The service picked, or `None` for the first one there is.
    pub picked: Option<u16>,
    /// Counts up with every change of station or service: what was decoded
    /// before one must be neither heard nor shown after it.
    pub change: u64,
    /// The station is another one. The decoder has yet to start over.
    pub restart: bool,
    pub playback: Playback,
    pub stereo: bool,
}

impl Listening {
    /// Listen to something else from here on.
    pub fn switch_to(&mut self, service: Option<u16>) {
        self.picked = service;
        self.change += 1;
        self.stereo = false;
        self.playback.clear();
    }
}

impl Shared {
    fn new() -> Self {
        Shared {
            listening: Mutex::default(),
            status: Mutex::default(),
            status_dirty: AtomicBool::new(true),
            stop: AtomicBool::new(false),
        }
    }

    pub fn listening(&self) -> MutexGuard<'_, Listening> {
        self.listening.lock().unwrap_or_else(PoisonError::into_inner)
    }

    pub fn status(&self) -> MutexGuard<'_, CdrStatus> {
        self.status.lock().unwrap_or_else(PoisonError::into_inner)
    }

    /// Publish `status`, which was found out while `change` was the last one, if
    /// it still is and there is anything new in it.
    fn publish(&self, change: u64, status: CdrStatus) {
        let listening = self.listening();
        let mut current = self.status();
        if listening.change == change && *current != status {
            *current = status;
            self.status_dirty.store(true, Ordering::Relaxed);
        }
    }
}

/// The decoder thread and the queue into it.
pub(crate) struct Worker {
    input: rtrb::Producer<Complex32>,
    pub shared: Arc<Shared>,
    /// Channel samples dropped because the queue was full.
    input_drops: AtomicU64,
    thread: Option<JoinHandle<()>>,
}

impl Worker {
    /// Start a decoder for a chain whose channel rate is `channel_rate`.
    pub fn new(channel_rate: f64) -> std::io::Result<Self> {
        let capacity = ((channel_rate * INPUT_SECONDS) as usize).max(CHUNK);
        let (input, queue) = rtrb::RingBuffer::new(capacity);
        let shared = Arc::new(Shared::new());
        let thread = {
            let shared = Arc::clone(&shared);
            std::thread::Builder::new()
                .name("cdr".into())
                .spawn(move || run(queue, &shared, channel_rate))?
        };
        Ok(Worker { input, shared, input_drops: AtomicU64::new(0), thread: Some(thread) })
    }

    /// Queue channel I/Q for the decoder. Never blocks: what does not fit is
    /// dropped and counted.
    pub fn push(&mut self, iq: &[Complex32]) {
        let n = iq.len().min(self.input.slots());
        if n > 0
            && let Ok(chunk) = self.input.write_chunk_uninit(n)
        {
            chunk.fill_from_iter(iq.iter().copied());
        }
        let dropped = iq.len() - n;
        if dropped > 0 {
            let before = self.input_drops.fetch_add(dropped as u64, Ordering::Relaxed);
            if before == 0 {
                warn!(dropped, "the CDR decoder is not keeping up with the channel");
            }
        }
    }

    /// Channel samples queued and not yet taken by the decoder thread.
    pub fn queued(&self) -> usize {
        self.input.buffer().capacity() - self.input.slots()
    }
}

impl Drop for Worker {
    fn drop(&mut self) {
        self.shared.stop.store(true, Ordering::Relaxed);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

/// The thread's loop: take channel I/Q off the queue, decode it, and publish
/// what came out.
fn run(mut queue: rtrb::Consumer<Complex32>, shared: &Shared, channel_rate: f64) {
    let mut decoder = Decoder::new(channel_rate);
    let mut block: Vec<Complex32> = Vec::with_capacity(CHUNK);
    shared.publish(0, decoder.status());
    while !shared.stop.load(Ordering::Relaxed) {
        let (picked, change, restart) = {
            let mut listening = shared.listening();
            (listening.picked, listening.change, std::mem::take(&mut listening.restart))
        };
        if restart {
            // The station the queue holds is the one being tuned away from.
            let pending = queue.slots();
            if let Ok(chunk) = queue.read_chunk(pending) {
                chunk.commit_all();
            }
            decoder = Decoder::new(channel_rate);
            shared.publish(change, decoder.status());
        }

        let n = queue.slots().min(CHUNK);
        if n == 0 {
            std::thread::sleep(IDLE);
            continue;
        }
        block.clear();
        if let Ok(chunk) = queue.read_chunk(n) {
            let (a, b) = chunk.as_slices();
            block.extend_from_slice(a);
            block.extend_from_slice(b);
            chunk.commit_all();
        }
        decoder.process(&block, picked, change, shared);
    }
}

/// The receiver and the sound decoder behind it.
struct Decoder {
    receiver: Receiver,
    player: Player,
    /// The service the player last had sound of.
    playing: Option<u16>,
    events: Vec<Event>,
    sound: Vec<Complex32>,
}

impl Decoder {
    fn new(channel_rate: f64) -> Self {
        Decoder {
            receiver: Receiver::new(channel_rate),
            player: Player::new(),
            playing: None,
            events: Vec::new(),
            sound: Vec::new(),
        }
    }

    /// Decode a block, listening to service `picked` since `change`.
    fn process(&mut self, iq: &[Complex32], picked: Option<u16>, change: u64, shared: &Shared) {
        self.receiver.listen_to(picked);
        self.receiver.feed(iq, &mut self.events);
        let at_once = at_once(self.receiver.telemetry());
        for event in self.events.drain(..) {
            match event {
                Event::LockChanged => {
                    self.player.reset();
                    self.playing = None;
                }
                Event::Audio { service, units } => {
                    if self.playing != Some(service) {
                        // What the decoder holds is of the service before.
                        if self.playing.is_some() {
                            self.player.reset();
                        }
                        self.playing = Some(service);
                    }
                    self.sound.clear();
                    self.player.play(&units, &mut self.sound);
                    let mut listening = shared.listening();
                    if listening.change == change {
                        listening.stereo = self.player.stereo;
                        listening.playback.push(&self.sound, at_once);
                    }
                }
                Event::Gap => {
                    let mut listening = shared.listening();
                    if listening.change == change {
                        listening.playback.lost(at_once);
                    }
                }
            }
        }
        shared.publish(change, self.status());
    }

    fn status(&self) -> CdrStatus {
        status(self.receiver.telemetry(), &self.player.sound)
    }
}

/// How many logical frames of sound a signal delivers in one lump: with the
/// longer time interleavings, two or four of them are complete only at the end
/// of all.
fn at_once(t: &Telemetry) -> usize {
    match t.sys_info.map(|si| si.alloc) {
        Some(2) => 2,
        Some(3) => 4,
        _ => 1,
    }
}

/// The snapshot the window shows. Rounded to what it shows, so that one is only
/// sent when something can be seen to have moved.
fn status(t: &Telemetry, sound: &CdrSound) -> CdrStatus {
    let round = |v: f64, steps: f64| ((v * steps).round() / steps) as f32;
    let si = t.sys_info;
    CdrStatus {
        // A guess that nothing has been read of yet is not worth showing: beside
        // an FM programme most of them are wrong.
        locked: t.locked && !t.doubtful,
        sys_info: si.is_some(),
        multiplex: t.multiplex,
        sound: sound.clone(),
        snr_db: round(t.snr_db.into(), 2.0),
        freq_offset_hz: round(t.offset_hz, 1.0),
        clock_ppm: round(t.clock_ppm, 2.0),
        tx_mode: t.tm,
        spectrum_mode: t.sm,
        modulation: si.and_then(|si| CdrModulation::from_code(si.msd_mod)),
        code_rate: si.and_then(|si| CdrCodeRate::from_code(si.rate)),
        unsupported: t.undecoded != Undecoded::default(),
        words: t.words,
        words_bad: t.words_bad,
        network: t.network.clone(),
        country: t.country.clone(),
        services: t.services.clone(),
        service: t.service,
        // The analogue programme is the demodulator's, which adds these.
        analogue: false,
        on_analogue: false,
        unavailable: None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A block that was being decoded when the dial moved says nothing of the
    /// new station.
    #[test]
    fn what_was_decoded_before_a_change_is_not_shown_after_it() {
        let shared = Shared::new();
        let old = CdrStatus { locked: true, network: "old".into(), ..CdrStatus::default() };
        shared.publish(0, old.clone());
        assert!(shared.status().locked);
        shared.listening().switch_to(None);
        *shared.status() = CdrStatus::default();
        shared.status_dirty.store(false, Ordering::Relaxed);
        shared.publish(0, old.clone());
        assert!(!shared.status().locked && !shared.status_dirty.load(Ordering::Relaxed));
        shared.publish(1, old);
        assert!(shared.status().locked && shared.status_dirty.load(Ordering::Relaxed));
    }
}
