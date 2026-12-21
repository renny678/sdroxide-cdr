// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//
// Ported from OnAir SDR v5.3 (core/src/cdr/cdr_dra.cpp) to Rust for sdroxide,
// 2026-12-21. See ../ADDITIONAL-TERMS.md.

//! The DRA+ sound decoder, found at run time.
//!
//! CDR's sound is DRA+, and sdroxide carries no decoder for it: whether the
//! codec is free of patents, and under what terms, is not known. What there is,
//! is the add-on OnAir describes in its `docs/CODECS.md` — one small library
//! made from published source, with five calls. A user who has it puts it
//! beside the program; without it everything of a station is shown and nothing
//! is heard.
//!
//! The library is looked for again whenever sound is wanted and none was found,
//! so adding it does not take a restart.

use std::ffi::{c_int, c_void};
use std::path::{Path, PathBuf};
use std::ptr::NonNull;
use std::sync::{Mutex, PoisonError};

use tracing::{info, warn};

/// The environment variable naming the add-on's file outright.
pub const LIB_ENV: &str = "SDROXIDE_DRA_LIB";
/// OnAir's own name for the same thing.
const ONAIR_LIB_ENV: &str = "DECT2_DRA_PATH";

/// The file names OnAir's build gives the add-on.
const FILES: &[&str] = if cfg!(target_os = "windows") {
    &["onair_dra.dll", "libonair_dra.dll"]
} else if cfg!(target_os = "macos") {
    &["libonair_dra.dylib"]
} else {
    &["libonair_dra.so"]
};

/// What the add-on says of the frame it decoded last.
#[repr(C)]
#[derive(Debug, Clone, Copy, Default)]
pub(crate) struct FrameInfo {
    pub channels: c_int,
    pub sample_rate: c_int,
    pub frame_size: c_int,
}

/// The add-on's calls. All that return a number return 0 for success.
#[derive(Clone, Copy)]
pub(crate) struct Api {
    pub create: unsafe extern "C" fn() -> *mut c_void,
    pub destroy: unsafe extern "C" fn(*mut c_void),
    pub info: unsafe extern "C" fn(*mut c_void, *mut FrameInfo) -> c_int,
    pub send: unsafe extern "C" fn(*mut c_void, *mut u8, c_int) -> c_int,
    pub receive: unsafe extern "C" fn(*mut c_void, *mut *mut u8, *mut c_int) -> c_int,
}

/// Why there is no decoder.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) enum Problem {
    /// None was found.
    Missing,
    /// One was, and it cannot be used.
    Unusable(String),
}

/// The add-on, looked for now unless it has been found before.
pub(crate) fn find() -> Result<Api, Problem> {
    /// The add-on once found, and the last complaint about one that is no good,
    /// so that the log gets each only once.
    static FOUND: Mutex<(Option<Api>, String)> = Mutex::new((None, String::new()));
    let mut found = FOUND.lock().unwrap_or_else(PoisonError::into_inner);
    if let Some(api) = found.0 {
        return Ok(api);
    }
    let mut problem = Problem::Missing;
    for path in candidates().into_iter().filter(|p| p.is_file()) {
        match load(&path) {
            Ok(api) => {
                info!(library = %path.display(), "loaded the DRA+ add-on for CDR");
                found.0 = Some(api);
                return Ok(api);
            }
            Err(why) => {
                let why = format!("{}: {why}", path.display());
                if found.1 != why {
                    warn!("the DRA+ add-on for CDR cannot be used: {why}");
                    found.1.clone_from(&why);
                }
                problem = Problem::Unusable(why);
            }
        }
    }
    Err(problem)
}

/// Where a user is told to put the add-on: beside the program.
pub(crate) fn preferred_path() -> PathBuf {
    program_dir().unwrap_or_default().join(FILES[0])
}

fn program_dir() -> Option<PathBuf> {
    std::env::current_exe().ok()?.parent().map(Path::to_path_buf)
}

/// Every place the add-on may be, best first. Whole paths only: a bare name
/// would have the system look for it in places anyone may have written to.
fn candidates() -> Vec<PathBuf> {
    let var = |name: &str| std::env::var_os(name).filter(|v| !v.is_empty()).map(PathBuf::from);
    let mut out: Vec<PathBuf> = [LIB_ENV, ONAIR_LIB_ENV].into_iter().filter_map(var).collect();
    let mut dirs = Vec::new();
    if let Some(dir) = program_dir() {
        let codecs = dir.join("codecs");
        dirs.extend([dir, codecs]);
    }
    // The folders OnAir keeps its codecs in.
    dirs.extend(var("ONAIR_CODEC_DIR"));
    if cfg!(target_os = "windows") {
        dirs.extend(var("LOCALAPPDATA").map(|d| d.join("OnAir").join("codecs")));
    } else if cfg!(target_os = "macos") {
        let support = |d: PathBuf| d.join("Library/Application Support/OnAir/codecs");
        dirs.extend(var("HOME").map(support));
    } else {
        let data = var("XDG_DATA_HOME").or_else(|| var("HOME").map(|d| d.join(".local/share")));
        dirs.extend(data.map(|d| d.join("onair/codecs")));
    }
    out.extend(dirs.iter().flat_map(|dir| FILES.iter().map(move |file| dir.join(file))));
    out
}

/// Load the library at `path`, for good: its calls are used for as long as the
/// program runs.
fn load(path: &Path) -> Result<Api, String> {
    let library = open(path).map_err(|e| e.to_string())?;
    macro_rules! symbol {
        ($name:literal) => {
            // SAFETY: the type is the one OnAir declares for this call.
            *unsafe { library.get(concat!($name, "\0").as_bytes()) }
                .map_err(|_| concat!("this is no DRA+ add-on, it has no ", $name).to_string())?
        };
    }
    let api = Api {
        create: symbol!("DRADecCreate"),
        destroy: symbol!("DRADecDestroy"),
        info: symbol!("DRADecGetFrameInfo"),
        send: symbol!("DRADecSendData"),
        receive: symbol!("DRADecRecvFrame"),
    };
    if Decoder::new(api).is_none() {
        return Err("it makes no decoder".to_string());
    }
    std::mem::forget(library);
    Ok(api)
}

#[cfg(windows)]
fn open(path: &Path) -> Result<libloading::Library, libloading::Error> {
    use libloading::os::windows::Library;
    /// LOAD_LIBRARY_SEARCH_DLL_LOAD_DIR | LOAD_LIBRARY_SEARCH_DEFAULT_DIRS: what
    /// the library itself needs may lie beside it.
    const SEARCH: u32 = 0x100 | 0x1000;
    let path = std::path::absolute(path).unwrap_or_else(|_| path.to_path_buf());
    // SAFETY: a library the user put there for this.
    unsafe { Library::load_with_flags(path, SEARCH) }.map(Into::into)
}

#[cfg(not(windows))]
fn open(path: &Path) -> Result<libloading::Library, libloading::Error> {
    // SAFETY: a library the user put there for this.
    unsafe { libloading::Library::new(path) }
}

/// Zeros after what is handed to the add-on, for a bit reader that looks ahead.
const PADDING: usize = 64;

/// Frames taken out of the add-on in one go before it is taken for stuck.
const MOST_FRAMES: usize = 32;

/// One decoder of the add-on.
pub(crate) struct Decoder {
    api: Api,
    handle: NonNull<c_void>,
    input: Vec<u8>,
}

/// One decoded frame.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) struct Frame {
    pub sample_rate: u32,
    pub stereo: bool,
    /// Left and right. The same in a mono one.
    pub pcm: Vec<[i16; 2]>,
}

impl Decoder {
    pub fn new(api: Api) -> Option<Self> {
        // SAFETY: takes nothing; hands over a decoder, or null.
        let handle = NonNull::new(unsafe { (api.create)() })?;
        Some(Decoder { api, handle, input: Vec::new() })
    }

    /// Hand over coded sound. False if the add-on refused it.
    pub fn send(&mut self, bytes: &[u8]) -> bool {
        self.input.clear();
        self.input.extend_from_slice(bytes);
        self.input.resize(bytes.len() + PADDING, 0);
        let Ok(len) = c_int::try_from(bytes.len()) else { return false };
        // SAFETY: the buffer holds `len` bytes and more, and the decoder is ours.
        unsafe { (self.api.send)(self.handle.as_ptr(), self.input.as_mut_ptr(), len) == 0 }
    }

    /// Every frame that is ready.
    pub fn receive(&mut self) -> Vec<Frame> {
        std::iter::repeat_with(|| self.next_frame())
            .take(MOST_FRAMES)
            .map_while(|frame| frame)
            .flatten()
            .collect()
    }

    /// The next frame; `Some(None)` for one that makes no sense, `None` when
    /// there are no more.
    fn next_frame(&mut self) -> Option<Option<Frame>> {
        let mut pcm: *mut u8 = std::ptr::null_mut();
        let mut len: c_int = 0;
        // SAFETY: both pointers are to variables of ours.
        if unsafe { (self.api.receive)(self.handle.as_ptr(), &mut pcm, &mut len) } != 0 {
            return None;
        }
        let mut info = FrameInfo::default();
        // SAFETY: as above.
        if unsafe { (self.api.info)(self.handle.as_ptr(), &mut info) } != 0 {
            return Some(None);
        }
        let (Ok(channels), Ok(sample_rate), Ok(len)) = (
            usize::try_from(info.channels),
            u32::try_from(info.sample_rate),
            usize::try_from(len),
        ) else {
            return Some(None);
        };
        if pcm.is_null() || channels == 0 || !(8000..=192_000).contains(&sample_rate) {
            return Some(None);
        }
        // SAFETY: `len` bytes, the add-on's own until its next call.
        let bytes = unsafe { std::slice::from_raw_parts(pcm, len) };
        // A frame is 1024 samples, mono or a stereo pair; 5.1 comes mixed down
        // to one.
        let channels = channels.min(2);
        let sample = |b: &[u8]| i16::from_ne_bytes([b[0], b[1]]);
        let pcm = bytes
            .chunks_exact(2 * channels)
            .take(1024)
            .map(|c| [sample(c), sample(&c[c.len() - 2..])])
            .collect();
        Some(Some(Frame { sample_rate, stereo: channels == 2, pcm }))
    }
}

impl Drop for Decoder {
    fn drop(&mut self) {
        // SAFETY: made by `create`, and not used after this.
        unsafe { (self.api.destroy)(self.handle.as_ptr()) }
    }
}

/// A stand-in for the add-on, which needs no codec: a frame "decodes" to 1024
/// samples at 48 kHz, on the left a hundred times the byte after its header and
/// on the right its length. Anything that is not exactly one frame is refused.
#[cfg(test)]
pub(crate) mod fake {
    use super::*;
    use crate::audio::frame_len;

    #[derive(Default)]
    struct State {
        ready: bool,
        pcm: Vec<i16>,
    }

    unsafe extern "C" fn create() -> *mut c_void {
        Box::into_raw(Box::<State>::default()).cast()
    }

    unsafe extern "C" fn destroy(d: *mut c_void) {
        drop(unsafe { Box::from_raw(d.cast::<State>()) });
    }

    unsafe extern "C" fn info(_: *mut c_void, info: *mut FrameInfo) -> c_int {
        unsafe { *info = FrameInfo { channels: 2, sample_rate: 48_000, frame_size: 0 } };
        0
    }

    unsafe extern "C" fn send(d: *mut c_void, bytes: *mut u8, len: c_int) -> c_int {
        let bytes = unsafe { std::slice::from_raw_parts(bytes, len as usize) };
        if frame_len(bytes) != Some(bytes.len()) {
            return -1;
        }
        let state = unsafe { &mut *d.cast::<State>() };
        state.pcm = [i16::from(bytes[6]) * 100, len as i16].repeat(1024);
        state.ready = true;
        0
    }

    unsafe extern "C" fn receive(d: *mut c_void, pcm: *mut *mut u8, len: *mut c_int) -> c_int {
        let state = unsafe { &mut *d.cast::<State>() };
        if !std::mem::take(&mut state.ready) {
            return -1;
        }
        unsafe {
            *pcm = state.pcm.as_mut_ptr().cast();
            *len = 4096;
        }
        0
    }

    /// Never any sound, whatever goes in.
    unsafe extern "C" fn receive_nothing(_: *mut c_void, _: *mut *mut u8, _: *mut c_int) -> c_int {
        -1
    }

    pub(crate) const GOOD: Api = Api { create, destroy, info, send, receive };
    pub(crate) const SILENT: Api = Api { receive: receive_nothing, ..GOOD };

    /// One frame of `words` 32-bit words that comes out as `level`.
    pub(crate) fn frame(words: u16, level: u8) -> Vec<u8> {
        let mut f = vec![level; usize::from(words) * 4];
        let header = (u32::from(words) << 21).to_be_bytes();
        f[..2].copy_from_slice(&[0x7F, 0xFF]);
        f[2..6].copy_from_slice(&header);
        f
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_decoder_hands_over_its_frames_and_no_more() {
        let mut decoder = Decoder::new(fake::GOOD).expect("the stand-in makes one");
        assert_eq!(decoder.receive(), []);
        assert!(decoder.send(&fake::frame(20, 7)));
        let frames = decoder.receive();
        assert_eq!(frames.len(), 1);
        assert_eq!((frames[0].sample_rate, frames[0].stereo), (48_000, true));
        assert_eq!(frames[0].pcm, [[700, 80]; 1024]);
        assert!(!decoder.send(&[0x55; 100]), "no frame, refused");
        assert_eq!(decoder.receive(), []);
    }

    /// A library that is something else is named as such rather than called.
    #[test]
    fn a_library_without_the_calls_is_refused() {
        let other = if cfg!(target_os = "windows") {
            PathBuf::from(std::env::var_os("SystemRoot").unwrap()).join("System32\\version.dll")
        } else if cfg!(target_os = "macos") {
            PathBuf::from("/usr/lib/libz.1.dylib")
        } else {
            PathBuf::from("/lib/x86_64-linux-gnu/libm.so.6")
        };
        let why = load(&other).err().expect("not an add-on");
        assert!(why.contains("DRADec") || !other.is_file(), "{why}");
        assert!(load(Path::new("nowhere/onair_dra.dll")).is_err());
    }

    #[test]
    fn the_program_folder_comes_before_onairs() {
        let places = candidates();
        let beside = preferred_path();
        let at = |p: &Path| places.iter().position(|c| c == p);
        let first = at(&beside).expect("beside the program");
        assert!(first <= 2, "only a file named outright comes before it");
        let codecs = beside.with_file_name("codecs").join(FILES[0]);
        assert!(at(&codecs).is_some_and(|i| i > first));
        assert!(places.iter().all(|p| p.components().count() > 1), "never a bare name");
    }
}
