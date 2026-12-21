//! The decoder where it sits in the program: behind the receive chain, on a
//! thread of its own.

use std::time::{Duration, Instant};

use sdroxide_cdr::CdrDemod;
use sdroxide_cdr::testsig::{Config, SERVICES, Source};
use sdroxide_dsp::Demodulator;
use sdroxide_types::{CdrSound, CdrStatus};

/// The channel the receive chain hands over on a radio of 2 MS/s.
const CHANNEL_RATE: f64 = 1e6;

/// A station, a demodulator, and what the program knows of the one from the
/// other.
struct Radio {
    station: Source,
    demod: CdrDemod,
    status: CdrStatus,
}

impl Radio {
    fn new(station: Source) -> Self {
        Radio { station, demod: CdrDemod::new(CHANNEL_RATE), status: CdrStatus::default() }
    }

    /// Receive for `seconds`, or until the status is `enough`, as fast as the
    /// decoder's thread takes it.
    fn run(&mut self, seconds: f64, enough: impl Fn(&CdrStatus) -> bool) -> &CdrStatus {
        let (mut sound, mut side) = (Vec::new(), Vec::new());
        for block in 1..=(seconds / 0.02) as usize {
            let iq = self.station.take(0.02);
            self.demod.process(&iq, &mut sound);
            self.demod.take_side(&mut side);
            assert_eq!((sound.len(), side.len()), (block * 960, block * 960), "real time");
            while self.demod.queued_input() > iq.len() {
                std::thread::sleep(Duration::from_millis(1));
            }
            if let Some(status) = self.demod.take_cdr() {
                self.status = status;
            }
            if enough(&self.status) {
                break;
            }
        }
        &self.status
    }
}

/// Everything the test station has to say has been read.
fn complete(status: &CdrStatus) -> bool {
    status.services.len() == SERVICES.len() && status.services.iter().all(|s| s.seen)
}

#[test]
fn the_chain_gets_the_station_and_its_programmes() {
    let config = Config::default();
    let (network, text) = (config.network.clone(), config.text.clone().unwrap());
    let mut radio = Radio::new(Source::new(config, CHANNEL_RATE, 25.0, 800.0).unwrap());
    let status = radio.run(5.0, complete);
    assert!(status.locked && status.sys_info && status.decoding(), "{status:?}");
    assert_eq!((status.tx_mode, status.spectrum_mode), (1, 1));
    assert!((status.freq_offset_hz - 800.0).abs() < 5.0, "{status:?}");
    assert!((20.0..30.0).contains(&status.snr_db), "{status:?}");
    assert_eq!(status.network.as_bytes(), network);
    assert_eq!(status.services[2].text.as_bytes(), text);
    assert_eq!(status.service, Some(SERVICES[0]));
    // Its sound is noise, which nothing plays.
    assert_ne!(status.sound, CdrSound::Playing);
    assert!(status.unavailable.is_none() && !status.unsupported);

    // The other programme; one that has no sound is not picked.
    radio.demod.select_service(SERVICES[1]);
    assert_eq!(radio.run(1.0, |_| false).service, Some(SERVICES[1]));
    radio.demod.select_service(SERVICES[2]);
    assert_eq!(radio.run(1.0, |_| false).service, Some(SERVICES[1]));

    // Tuned away: nothing is left of the station, and it is found again.
    radio.demod.restart();
    let gone = radio.demod.take_cdr().expect("said at once");
    assert!(!gone.locked && gone.services.is_empty() && gone.network.is_empty(), "{gone:?}");
    radio.status = gone;
    let status = radio.run(5.0, complete);
    assert_eq!((status.services.len(), status.service), (3, Some(SERVICES[0])), "{status:?}");
    assert_eq!(radio.demod.backlog_drops(), 0);
}

/// Changing the mode must not wait for the decoder.
#[test]
fn a_decoder_in_the_middle_of_its_work_stops_at_once() {
    let mut station = Source::new(Config::default(), CHANNEL_RATE, 25.0, 0.0).unwrap();
    let mut demod = CdrDemod::new(CHANNEL_RATE);
    demod.process(&station.take(0.4), &mut Vec::new());
    let start = Instant::now();
    drop(demod);
    assert!(start.elapsed() < Duration::from_secs(1), "{:?}", start.elapsed());
}
