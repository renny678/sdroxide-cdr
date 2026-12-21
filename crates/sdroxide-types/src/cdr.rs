//! CDR (China Digital Radio, GY/T 268) receive status.
//!
//! What the decoder knows about the multiplex it is listening to, as one
//! latest-wins snapshot — the same shape as [`crate::HdRadioStatus`], and for
//! the same reason. The lock, the signal quality and the network's own name are
//! simply *current*: none of them is a delta, and each is worth showing as the
//! present state of its stage.

use serde::{Deserialize, Serialize};

/// Who the decoder is by. The terms it comes under
/// (`crates/sdroxide-cdr/ADDITIONAL-TERMS.md`) ask for these two lines to be
/// shown by the program, as they are.
pub const CDR_ATTRIBUTION: &str = "\
Based on OnAir by Kristijonas Adomaitis - https://on-air.dev
OnAir contributors: https://github.com/adswill/OnAir-SDR/blob/main/CONTRIBUTORS.md";

/// The constellation of a CDR signal's service data.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum CdrModulation {
    Qpsk,
    Qam16,
    Qam64,
}

impl CdrModulation {
    /// Bits in one symbol.
    pub fn bits(self) -> usize {
        match self {
            CdrModulation::Qpsk => 2,
            CdrModulation::Qam16 => 4,
            CdrModulation::Qam64 => 6,
        }
    }

    /// The two-bit code the system information carries. Code 3 is reserved.
    pub fn from_code(code: u8) -> Option<Self> {
        match code {
            0 => Some(CdrModulation::Qpsk),
            1 => Some(CdrModulation::Qam16),
            2 => Some(CdrModulation::Qam64),
            _ => None,
        }
    }

    /// The other way round.
    pub fn code(self) -> u8 {
        match self {
            CdrModulation::Qpsk => 0,
            CdrModulation::Qam16 => 1,
            CdrModulation::Qam64 => 2,
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            CdrModulation::Qpsk => "QPSK",
            CdrModulation::Qam16 => "16QAM",
            CdrModulation::Qam64 => "64QAM",
        }
    }
}

/// How much of a CDR signal's service data is payload; the rest corrects
/// errors.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum CdrCodeRate {
    Quarter,
    Third,
    Half,
    ThreeQuarters,
}

impl CdrCodeRate {
    pub const ALL: [CdrCodeRate; 4] =
        [CdrCodeRate::Quarter, CdrCodeRate::Third, CdrCodeRate::Half, CdrCodeRate::ThreeQuarters];

    /// The two-bit code the system information carries.
    pub fn from_code(code: u8) -> Option<Self> {
        Self::ALL.get(usize::from(code)).copied()
    }

    /// The other way round.
    pub fn code(self) -> u8 {
        match self {
            CdrCodeRate::Quarter => 0,
            CdrCodeRate::Third => 1,
            CdrCodeRate::Half => 2,
            CdrCodeRate::ThreeQuarters => 3,
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            CdrCodeRate::Quarter => "1/4",
            CdrCodeRate::Third => "1/3",
            CdrCodeRate::Half => "1/2",
            CdrCodeRate::ThreeQuarters => "3/4",
        }
    }
}

/// One service of the multiplex: a programme, or a stream of data.
///
/// The standard has no place for a programme's *name* — it is left to an
/// electronic programme guide a later document was to describe — so a service
/// is known by its number, and by what it carries.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
pub struct CdrService {
    /// Its identifier, unique in the network.
    #[serde(default)]
    pub id: u16,
    /// Its share of the multiplex has been read, so what follows is known. The
    /// configuration table lists a service before that.
    #[serde(default)]
    pub seen: bool,
    /// It carries sound.
    #[serde(default)]
    pub audio: bool,
    /// It carries data.
    #[serde(default)]
    pub data: bool,
    /// Its share of the multiplex, in kbit/s.
    #[serde(default)]
    pub kbps: f32,
    /// Sample rate of its sound in Hz, 0 when the station does not say.
    #[serde(default)]
    pub sample_rate: u32,
    /// 1 mono, 2 stereo, 3 for 5.1; 0 when the station does not say.
    #[serde(default)]
    pub channels: u8,
    /// Three letters (`chi`, `eng`), empty when the station does not say.
    #[serde(default)]
    pub language: String,
    /// The last text it sent.
    #[serde(default)]
    pub text: String,
}

impl CdrService {
    /// How the services are told apart on screen: the number as the station's
    /// tables write it.
    pub fn label(&self) -> String {
        format!("{:04X}", self.id)
    }

    /// The channel layout, or `None` when the station does not say.
    pub fn channels_label(&self) -> Option<&'static str> {
        match self.channels {
            1 => Some("mono"),
            2 => Some("stereo"),
            3 => Some("5.1"),
            _ => None,
        }
    }
}

/// How far the sound of the selected service gets.
#[derive(Debug, Clone, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum CdrSound {
    /// None has arrived yet, or none that decodes.
    #[default]
    Waiting,
    /// It is playing.
    Playing,
    /// It arrives, but this machine has no DRA+ decoder. sdroxide ships none;
    /// this is the file to add, with the folder it is looked for in first.
    NoDecoder(String),
    /// There is such a file, and it cannot be used: why.
    BadDecoder(String),
}

/// Everything the CDR decoder knows right now.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
pub struct CdrStatus {
    /// A signal is being followed. Everything about it below is only meaningful
    /// while this holds.
    #[serde(default)]
    pub locked: bool,
    /// Its system information has been read: the modes below are what the
    /// station says.
    #[serde(default)]
    pub sys_info: bool,
    /// Its tables have been read: the services below are what it carries.
    #[serde(default)]
    pub multiplex: bool,
    #[serde(default)]
    pub sound: CdrSound,

    /// Signal to noise ratio on the data carriers, in dB.
    #[serde(default)]
    pub snr_db: f32,
    /// Where the signal is, in Hz from the middle of the channel.
    #[serde(default)]
    pub freq_offset_hz: f32,
    /// How fast the radio's sample clock runs against the station's, in parts
    /// per million.
    #[serde(default)]
    pub clock_ppm: f32,

    /// Transmission mode, 1 to 3.
    #[serde(default)]
    pub tx_mode: u8,
    /// Spectrum mode: 1, 2, 9, 10, 22 or 23.
    #[serde(default)]
    pub spectrum_mode: u8,
    #[serde(default)]
    pub modulation: Option<CdrModulation>,
    #[serde(default)]
    pub code_rate: Option<CdrCodeRate>,
    /// The signal uses an option of the standard this decoder does not have, so
    /// no service data can be read.
    #[serde(default)]
    pub unsupported: bool,

    /// Code words in the last 640 ms of service data, and how many of them
    /// could not be corrected.
    #[serde(default)]
    pub words: u32,
    #[serde(default)]
    pub words_bad: u32,

    /// The network's name.
    #[serde(default)]
    pub network: String,
    /// Its country, as three letters.
    #[serde(default)]
    pub country: String,
    #[serde(default)]
    pub services: Vec<CdrService>,
    /// The service whose sound is decoded, by [`CdrService::id`]. `None` until
    /// one with sound has been found. It is the one listened to unless
    /// [`Self::on_analogue`] says otherwise.
    #[serde(default)]
    pub service: Option<u16>,

    /// There is an analogue FM programme in the middle of the channel, with or
    /// without a digital signal beside it.
    #[serde(default)]
    pub analogue: bool,
    /// That one is being listened to.
    #[serde(default)]
    pub on_analogue: bool,

    /// Why no decoder is running, when none can: the sentence names the number
    /// it is about. `None` while decoding is possible, locked or not.
    #[serde(default)]
    pub unavailable: Option<String>,
}

impl CdrStatus {
    /// Programmes are being received, whether or not this machine can play
    /// them.
    pub fn decoding(&self) -> bool {
        self.locked && self.multiplex && !self.services.is_empty()
    }

    /// The digital signal of a station that was being received has gone. What
    /// the status says of the station is from before.
    pub fn lost(&self) -> bool {
        !self.services.is_empty() && !(self.locked && self.sys_info)
    }

    /// How far the station reaches to either side of the dial, in Hz, once it
    /// has said how it sends.
    pub fn half_width_hz(&self) -> Option<f32> {
        if !self.sys_info {
            return None;
        }
        match self.spectrum_mode {
            1 => Some(50e3),
            2 => Some(100e3),
            22 => Some(150e3),
            9 | 23 => Some(200e3),
            10 => Some(250e3),
            _ => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_codes_of_the_system_information_go_both_ways() {
        for code in 0..3 {
            assert_eq!(CdrModulation::from_code(code).map(CdrModulation::code), Some(code));
        }
        assert_eq!(CdrModulation::from_code(3), None, "reserved");
        for (code, rate) in (0u8..).zip(CdrCodeRate::ALL) {
            assert_eq!(rate.code(), code);
            assert_eq!(CdrCodeRate::from_code(code), Some(rate));
        }
        assert_eq!(CdrCodeRate::from_code(4), None);
    }

    /// Without the add-on nothing plays, and the light still has to show that
    /// the station is being received.
    #[test]
    fn a_station_that_cannot_be_played_is_still_decoding() {
        let mut s = CdrStatus { locked: true, multiplex: true, ..CdrStatus::default() };
        assert!(!s.decoding(), "no service yet");
        s.services.push(CdrService { id: 0x1001, audio: true, ..CdrService::default() });
        s.sound = CdrSound::NoDecoder("onair_dra.dll".into());
        assert!(s.decoding());
        assert!(s.lost(), "nothing of it has been read since it was found");
        s.sys_info = true;
        assert!(!s.lost());
        s.locked = false;
        assert!(!s.decoding() && s.lost());
        assert!(!CdrStatus::default().lost(), "there was none");
    }

    #[test]
    fn a_service_is_labelled_with_its_number() {
        let s = CdrService { id: 0x00A1, channels: 2, ..CdrService::default() };
        assert_eq!(s.label(), "00A1");
        assert_eq!(s.channels_label(), Some("stereo"));
        assert_eq!(CdrService::default().channels_label(), None);
    }
}
