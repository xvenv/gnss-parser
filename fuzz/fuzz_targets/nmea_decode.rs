#![no_main]

use gnss_parser::nmea::{decode_frame, decode_frame_with_config, decode_str};
use gnss_parser::{ChecksumPolicy, FieldPolicy, ParserConfig};
use libfuzzer_sys::fuzz_target;

fuzz_target!(|data: &[u8]| {
    // Arbitrary bytes must never panic. An accepted frame must preserve the
    // exact input as its raw bytes.
    let default = decode_frame(data);
    if let Ok(message) = &default {
        assert_eq!(message.raw(), data);
    }

    // Permissive policies must also be total functions over arbitrary input.
    let lenient = ParserConfig::new()
        .with_checksum_policy(ChecksumPolicy::Optional)
        .with_field_policy(FieldPolicy::Lenient);
    let lenient_result = decode_frame_with_config(data, &lenient);
    if let Ok(message) = &lenient_result {
        assert_eq!(message.raw(), data);
    }

    // The text entry point accepts valid UTF-8 without panicking. With a
    // trailing terminator it follows the same byte path as `decode_frame`.
    if let Ok(text) = core::str::from_utf8(data) {
        let from_text = decode_str(text);
        if matches!(data.last(), Some(b'\r' | b'\n')) {
            assert_eq!(
                from_text.as_ref().map(|message| message.raw()),
                default.as_ref().map(|message| message.raw())
            );
        }
    }
});
