// SPDX-License-Identifier: GPL-3.0-or-later

//! The text a CDR multiplex carries: the name of the network, and the short
//! messages of a data service.
//!
//! A name is coded as GB/T 28161 Annex A says, the Chinese edition of the rules
//! DVB has: a first byte below 0x20 names the character set. Stations also send
//! text without that byte, in UTF-8 or in the GB sets, so what has none is
//! taken for whichever of those it is valid in.

use encoding_rs::{BIG5, Encoding, GB18030, UTF_16BE};

/// The name of a network. Bytes that are no text at all are written out as
/// `\xNN` rather than lost: an odd name still tells two networks apart.
pub fn name(bytes: &[u8]) -> String {
    broadcast(bytes).unwrap_or_else(|| {
        bytes
            .iter()
            .map(|&b| match b {
                0x20..0x7F => char::from(b).to_string(),
                _ => format!("\\x{b:02X}"),
            })
            .collect()
    })
}

/// A text a data service sends, or `None` where the bytes are not text.
pub fn broadcast(bytes: &[u8]) -> Option<String> {
    let text = match bytes {
        [0x10, 0x00, part, rest @ ..] => {
            decode(Encoding::for_label(format!("iso-8859-{part}").as_bytes())?, rest)?
        }
        [0x11, rest @ ..] => decode(UTF_16BE, rest)?,
        [0x13, rest @ ..] => decode(GB18030, rest)?,
        [0x14, rest @ ..] => decode(BIG5, rest)?,
        [0x15, rest @ ..] => std::str::from_utf8(rest).ok()?.to_string(),
        _ => match std::str::from_utf8(bytes) {
            Ok(text) => text.to_string(),
            Err(_) => decode(GB18030, bytes)?,
        },
    };
    let text = text.trim_matches(|c: char| c == '\0' || c.is_whitespace());
    let readable = |c: char| !c.is_control() || matches!(c, '\n' | '\r' | '\t');
    // The private use area is where a decoder puts what has no character.
    let assigned = |c: char| !('\u{E000}'..='\u{F8FF}').contains(&c);
    (!text.is_empty() && text.chars().all(|c| readable(c) && assigned(c)))
        .then(|| text.to_string())
}

/// `bytes` in `encoding`, or `None` if they are not valid in it.
fn decode(encoding: &'static Encoding, bytes: &[u8]) -> Option<String> {
    // A block of fixed size is often filled up with zeros, which a wide
    // character set would read as characters.
    let end = bytes.iter().rposition(|&b| b != 0).map_or(0, |i| i + 1);
    let end = if encoding == UTF_16BE { end.next_multiple_of(2).min(bytes.len()) } else { end };
    encoding
        .decode_without_bom_handling_and_without_replacement(&bytes[..end])
        .map(|text| text.into_owned())
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 中国 in each of the character sets, and what stations are known to send
    /// without saying which.
    #[test]
    fn chinese_names_are_read_in_every_character_set() {
        let utf16 = [0x11, 0x4E, 0x2D, 0x56, 0xFD];
        let gb = [0x13, 0xD6, 0xD0, 0xB9, 0xFA];
        let big5 = [0x14, 0xA4, 0xA4, 0xB0, 0xEA];
        assert_eq!(name(&utf16), "中国");
        assert_eq!(name(&gb), "中国");
        assert_eq!(name(&gb[1..]), "中国", "GB without the byte that says so");
        assert_eq!(name(&big5), "中國");
        assert_eq!(name("\u{15}中国".as_bytes()), "中国");
        assert_eq!(name("中国之声".as_bytes()), "中国之声", "plain UTF-8");
        assert_eq!(name(b"OnAir SDR CDR"), "OnAir SDR CDR");
        assert_eq!(name(&[0x10, 0x00, 0x01, 0x47, 0xE9]), "Gé");
    }

    #[test]
    fn padding_is_taken_off() {
        assert_eq!(name(b"CNR 1\0\0\0"), "CNR 1");
        assert_eq!(name(&[0x11, 0x4E, 0x2D, 0x56, 0xFD, 0, 0, 0, 0]), "中国");
        // U+4E00 ends in a zero byte that belongs to it.
        assert_eq!(name(&[0x11, 0x4E, 0x00]), "一");
        assert_eq!(name(&[0x13, 0xD6, 0xD0, 0, 0]), "中");
    }

    /// A data service may carry anything; only text is shown as text.
    #[test]
    fn what_is_not_text_is_not_shown_as_text() {
        assert_eq!(broadcast(b""), None);
        assert_eq!(broadcast(b"\0\0"), None);
        assert_eq!(broadcast(&[0x89, 0x50, 0x4E, 0x47, 0x0D, 0x0A, 0x1A, 0x0A]), None);
        assert_eq!(broadcast(&[0x55, 0x01, 0x02]), None);
        assert_eq!(broadcast("第一行\n第二行".as_bytes()).as_deref(), Some("第一行\n第二行"));
        assert_eq!(name(&[0x41, 0x01, 0xFF]), "A\\x01\\xFF", "a name keeps its bytes");
    }
}
