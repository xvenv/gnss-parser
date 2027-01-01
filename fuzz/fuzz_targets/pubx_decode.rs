#![no_main]

use gnss_parser::checksum::nmea_checksum;
use gnss_parser::nmea::{NmeaMessage, PubxMessage, decode_frame, decode_frame_with_config};
use gnss_parser::{ChecksumPolicy, FieldPolicy, ParserConfig};
use libfuzzer_sys::fuzz_target;

const ALPHABET: &[u8] = b"0123456789,-. +DNFG2RKTUe@";

const PUBX00_TEMPLATE: [&str; 20] = [
    "00",
    "081350.00",
    "4717.113210",
    "N",
    "00833.915187",
    "E",
    "546.589",
    "G3",
    "2.1",
    "2.0",
    "0.007",
    "77.52",
    "0.007",
    "",
    "0.92",
    "1.19",
    "0.77",
    "9",
    "0",
    "0",
];

const PUBX03_TEMPLATE: [&str; 14] = [
    "03", "2", "23", "-", "", "", "45", "010", "29", "U", "067", "31", "42", "025",
];

const PUBX04_TEMPLATE: [&str; 9] = [
    "04",
    "073731.00",
    "091202",
    "113851.00",
    "1196",
    "15D",
    "1930035",
    "-2660.664",
    "43",
];

fn mapped(data: &[u8]) -> String {
    let mut text = String::new();
    for &byte in data.iter().take(16) {
        let index = usize::from(byte).checked_rem(ALPHABET.len()).unwrap_or(0);
        if let Some(&character) = ALPHABET.get(index) {
            text.push(char::from(character));
        }
    }
    text
}

fn frame(payload: &str) -> Vec<u8> {
    let mut raw = Vec::new();
    raw.push(b'$');
    raw.extend_from_slice(payload.as_bytes());
    let checksum = nmea_checksum(payload.as_bytes());
    raw.extend_from_slice(format!("*{checksum:02X}\r\n").as_bytes());
    raw
}

fn template_payload(template: &[&str]) -> String {
    format!("PUBX,{}", template.join(","))
}

fn mutated_payload(template: &[&str], data: &[u8]) -> String {
    let mut fields: Vec<String> = template.iter().map(|field| (*field).to_owned()).collect();
    if let Some(&selector) = data.first() {
        let index = usize::from(selector).checked_rem(fields.len()).unwrap_or(0);
        let token = mapped(data.get(1..).unwrap_or(&[]));
        if let Some(slot) = fields.get_mut(index) {
            *slot = token;
        }
        let extra = usize::from(data.get(1).copied().unwrap_or(0))
            .checked_rem(4)
            .unwrap_or(0);
        match extra {
            0 => fields.push(String::new()),
            1 => fields.push("X".to_owned()),
            _ => {}
        }
    }
    format!("PUBX,{}", fields.join(","))
}

fn check_message(message: &NmeaMessage<'_>) {
    match message {
        NmeaMessage::Pubx(PubxMessage::SatelliteStatus(status)) => {
            let count = usize::from(status.satellite_count);
            assert_eq!(status.satellites().len(), count);
            let collected: Vec<_> = status.satellites().collect();
            assert_eq!(collected.len(), count);
            assert_eq!(status.satellite(0), collected.first().copied());
            assert_eq!(
                status.satellite(count.saturating_sub(1)),
                collected.last().copied()
            );
            assert_eq!(status.satellite(count), None);
        }
        NmeaMessage::Pubx(PubxMessage::Position(position)) => {
            match (
                position.speed_over_ground_kmh,
                position.speed_over_ground_mps,
            ) {
                (Some(kmh), Some(mps)) => {
                    // Relative tolerance: large km/h tokens lose absolute
                    // precision while remaining a valid conversion.
                    let expected = kmh / 3.6;
                    let tolerance = 1e-12 * mps.abs().max(expected.abs()).max(1.0);
                    assert!((mps - expected).abs() <= tolerance);
                }
                (None, None) => {}
                _ => panic!("PUBX,00 speed conversion must follow the km/h field"),
            }
            if let Some(latitude) = position.latitude {
                assert!((-90.0..=90.0).contains(&latitude.degrees()));
            }
            if let Some(longitude) = position.longitude {
                assert!((-180.0..=180.0).contains(&longitude.degrees()));
            }
        }
        _ => {}
    }
}

fuzz_target!(|data: &[u8]| {
    let config = ParserConfig::default();
    let lenient = ParserConfig::new()
        .with_checksum_policy(ChecksumPolicy::Optional)
        .with_field_policy(FieldPolicy::Lenient);

    for template in [
        &PUBX00_TEMPLATE[..],
        &PUBX03_TEMPLATE[..],
        &PUBX04_TEMPLATE[..],
    ] {
        for payload in [template_payload(template), mutated_payload(template, data)] {
            let raw = frame(&payload);
            let strict_result = decode_frame(&raw);
            if let Ok(message) = &strict_result {
                assert_eq!(message.raw(), raw.as_slice());
                check_message(message);
                assert!(decode_frame(message.raw()).is_ok());
            }
            if let Ok(message) = decode_frame_with_config(&raw, &lenient) {
                assert_eq!(message.raw(), raw.as_slice());
                check_message(&message);
            }
            // The default configuration is deterministic: the two default
            // entry points must agree for every payload, including generic
            // proprietary fallbacks for empty or unknown PUBX message ids.
            assert_eq!(strict_result, decode_frame_with_config(&raw, &config));
        }
    }

    // An arbitrary mapped payload after `PUBX` exercises dispatch, poll, and
    // generic-proprietary paths with arbitrary field counts and tokens.
    let payload = format!("PUBX,{}", mapped(data));
    let raw = frame(&payload);
    let _ = decode_frame(&raw);
    let _ = decode_frame_with_config(&raw, &lenient);
});
