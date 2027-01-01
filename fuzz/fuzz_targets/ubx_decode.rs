#![no_main]

use gnss_parser::ubx::{decode_frame, decode_frame_with_config};
use gnss_parser::{ChecksumPolicy, FieldPolicy, ParserConfig, ProtocolMode};
use libfuzzer_sys::fuzz_target;

fuzz_target!(|data: &[u8]| {
    // Arbitrary bytes must never panic. An accepted frame must preserve the
    // exact input as its raw bytes and expose a consistent frame view.
    let default = decode_frame(data);
    if let Ok(message) = &default {
        assert_eq!(message.raw(), data);
        let frame = message.frame();
        assert_eq!(frame.raw, data);
        assert_eq!(frame.payload.len().saturating_add(8), data.len());
    }

    // Permissive checksum and field policies must also be total functions
    // over arbitrary input; the mandatory UBX checksum is still verified.
    let lenient = ParserConfig::new()
        .with_checksum_policy(ChecksumPolicy::Optional)
        .with_field_policy(FieldPolicy::Lenient)
        .with_protocol_mode(ProtocolMode::Ubx);
    let lenient_result = decode_frame_with_config(data, &lenient);
    if let Ok(message) = &lenient_result {
        assert_eq!(message.raw(), data);
    }

    // Top-level detection must route a UBX sync sequence to the UBX decoder.
    if data.first() == Some(&0xB5) {
        if let Ok(gnss_parser::Message::Ubx(message)) = gnss_parser::decode_frame(data) {
            assert_eq!(message.raw(), data);
        }
    }
});
