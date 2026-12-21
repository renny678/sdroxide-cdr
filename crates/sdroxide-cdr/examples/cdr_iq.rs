//! Write a synthetic CDR station as an IQ file the radio can tune.
//!
//! For exercising the whole engine and the CDR window without a transmitter:
//! CDR is on the air in China only, and there only in some cities.
//!
//! ```text
//! cargo run --release -p sdroxide-cdr --example cdr_iq -- station.iq [fm]
//! cargo run --release -- --file station.iq --rate 1000000 --freq 106100000 --mode CDR
//! ```
//!
//! With `fm` the station keeps an analogue programme in the middle of its
//! channel and sends the digital ones in two sidebands, as most of them do.
//! Without it the digital signal is alone, 100 kHz wide.
//!
//! Two more arguments, a file of DRA+ sound coded at 24 kHz and the bytes one
//! frame of it takes, give the main programme something to play. Without them it
//! sends noise in place of coded sound, and nothing is heard:
//!
//! ```text
//! cargo run --release -p sdroxide-cdr --example cdr_iq -- station.iq fm sound.dra 340
//! ```
//!
//! Interleaved little-endian `f32` pairs (CF32) at 1 MS/s, which is what
//! `FileSource` reads. The file loops, and holds a whole number of super frames
//! so that the loop shows no seam.

use std::io::{BufWriter, Write};

use sdroxide_cdr::testsig::{Config, Sound, Source};
use sdroxide_types::{CdrCodeRate, CdrModulation};

const RATE: f64 = 1e6;
/// How long a super frame lasts, in seconds.
const SUPER_FRAME_S: f64 = 2.56;
const SUPER_FRAMES: usize = 5;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut args = std::env::args().skip(1).peekable();
    let path = args.next().ok_or("usage: cdr_iq <file.iq> [fm] [<sound.dra> <bytes per frame>]")?;
    let mut config = Config::default();
    if args.next_if_eq("fm").is_some() {
        config = Config {
            tm: 1,
            sm: 9,
            msd: CdrModulation::Qam16,
            rate: CdrCodeRate::Half,
            ..config
        };
    }
    if let Some(file) = args.next() {
        let bytes: usize = args.next().ok_or("how many bytes does a frame take?")?.parse()?;
        let units: Vec<Vec<u8>> =
            std::fs::read(file)?.chunks_exact(bytes).map(<[u8]>::to_vec).collect();
        // 640 ms of 1024 samples each at 24 kHz, which is code 4 of Table 9.
        config.sound = Some(Sound { units, per_frame: 15, sample_rate_code: 4 });
    }

    let what = format!("{}/{} {}", config.tm, config.sm, config.msd.label());
    let mut station = Source::new(config, RATE, 25.0, 0.0).ok_or("no such mode")?;
    let mut out = BufWriter::new(std::fs::File::create(&path)?);
    for _ in 0..SUPER_FRAMES {
        for z in station.take(SUPER_FRAME_S) {
            out.write_all(&z.re.to_le_bytes())?;
            out.write_all(&z.im.to_le_bytes())?;
        }
    }
    out.flush()?;
    println!("{path}: {:.1} s of {what} at {RATE} S/s", SUPER_FRAMES as f64 * SUPER_FRAME_S);
    Ok(())
}
