#![no_main]

use gnss_parser::checksum::crc24q;
use gnss_parser::rtcm::{RtcmMessage, decode_frame, decode_frame_with_config};
use gnss_parser::{ChecksumPolicy, FieldPolicy, ParserConfig};
use libfuzzer_sys::fuzz_target;

const FIXED_TYPES: [(u16, usize); 8] = [
    (1005, 19),
    (1006, 21),
    (1019, 61),
    (1020, 45),
    (1042, 64),
    (1044, 61),
    (1045, 62),
    (1046, 63),
];

const MSM_TYPES: [u16; 21] = [
    1074, 1075, 1077, 1084, 1085, 1087, 1094, 1095, 1097, 1104, 1105, 1107, 1114, 1115, 1117, 1124,
    1125, 1127, 1134, 1135, 1137,
];

struct BitWriter {
    bytes: Vec<u8>,
    bit_len: usize,
}

impl BitWriter {
    fn new() -> Self {
        Self {
            bytes: Vec::new(),
            bit_len: 0,
        }
    }

    fn write_bit(&mut self, bit: u64) {
        let byte_index = self.bit_len >> 3;
        if byte_index == self.bytes.len() {
            self.bytes.push(0);
        }
        let bit_in_byte = 7 - (self.bit_len & 7);
        if let Some(byte) = self.bytes.get_mut(byte_index) {
            *byte |= ((bit & 1) as u8) << bit_in_byte;
        }
        self.bit_len += 1;
    }

    fn write_u(&mut self, value: u64, bits: u32) {
        for shift in (0..bits).rev() {
            self.write_bit((value >> shift) & 1);
        }
    }

    fn write_data(&mut self, data: &[u8], bits: usize) {
        for index in 0..bits {
            let bit = data
                .get(index >> 3)
                .map(|byte| (byte >> (7 - (index & 7))) & 1)
                .unwrap_or(0);
            self.write_bit(u64::from(bit));
        }
    }

    fn finish(self) -> Vec<u8> {
        self.bytes
    }
}

fn envelope(payload: &[u8]) -> Vec<u8> {
    let length = u16::try_from(payload.len()).unwrap_or(0);
    let mut raw = Vec::with_capacity(payload.len() + 6);
    raw.push(0xD3);
    raw.push(u8::try_from((length >> 8) & 0x03).unwrap_or(0));
    raw.push(u8::try_from(length & 0xFF).unwrap_or(0));
    raw.extend_from_slice(payload);
    let crc = crc24q(&raw);
    raw.push(u8::try_from((crc >> 16) & 0xFF).unwrap_or(0));
    raw.push(u8::try_from((crc >> 8) & 0xFF).unwrap_or(0));
    raw.push(u8::try_from(crc & 0xFF).unwrap_or(0));
    raw
}

fn byte_at(data: &[u8], index: usize) -> u8 {
    data.get(index).copied().unwrap_or(0)
}

fn payload_from_data(message_type: u16, payload_bytes: usize, data: &[u8]) -> Vec<u8> {
    let mut writer = BitWriter::new();
    writer.write_u(u64::from(message_type), 12);
    writer.write_data(data, payload_bytes.saturating_mul(8).saturating_sub(12));
    writer.finish()
}

fn descriptor_1007(data: &[u8]) -> Vec<u8> {
    let count = usize::from(byte_at(data, 0) & 0x07);
    let mut writer = BitWriter::new();
    writer.write_u(1007, 12);
    writer.write_data(data, 12);
    writer.write_u(u64::try_from(count).unwrap_or(0), 8);
    writer.write_data(data, count.saturating_mul(8));
    writer.write_u(u64::from(byte_at(data, 1)), 8);
    writer.finish()
}

fn descriptor_1008(data: &[u8]) -> Vec<u8> {
    let count = usize::from(byte_at(data, 0) & 0x07);
    let serial_count = usize::from(byte_at(data, 1) & 0x07);
    let mut writer = BitWriter::new();
    writer.write_u(1008, 12);
    writer.write_data(data, 12);
    writer.write_u(u64::try_from(count).unwrap_or(0), 8);
    writer.write_data(data, count.saturating_mul(8));
    writer.write_u(u64::from(byte_at(data, 2)), 8);
    writer.write_u(u64::try_from(serial_count).unwrap_or(0), 8);
    writer.write_data(data, serial_count.saturating_mul(8));
    writer.finish()
}

fn descriptor_1033(data: &[u8]) -> Vec<u8> {
    let counts: Vec<usize> = (0..5)
        .map(|index| usize::from(byte_at(data, index) & 0x03))
        .collect();
    let mut writer = BitWriter::new();
    writer.write_u(1033, 12);
    writer.write_data(data, 12);
    for (index, count) in counts.into_iter().enumerate() {
        writer.write_u(u64::try_from(count).unwrap_or(0), 8);
        writer.write_data(data, count.saturating_mul(8));
        if index == 0 {
            writer.write_u(u64::from(byte_at(data, 5)), 8);
        }
    }
    writer.finish()
}

fn biases_1230(data: &[u8]) -> Vec<u8> {
    let mask = byte_at(data, 0) & 0x0F;
    let mut writer = BitWriter::new();
    writer.write_u(1230, 12);
    writer.write_data(data, 12);
    writer.write_u(u64::from(byte_at(data, 1) & 1), 1);
    writer.write_u(u64::from(byte_at(data, 2) & 0x07), 3);
    writer.write_u(u64::from(mask), 4);
    for bit in 0..4 {
        if mask & (1 << bit) != 0 {
            writer.write_data(data, 16);
        }
    }
    writer.finish()
}

fn msm_payload(message_type: u16, data: &[u8]) -> Vec<u8> {
    let (satellite_bits, cell_bits) = match message_type % 10 {
        4 => (18usize, 48usize),
        5 => (36, 63),
        _ => (36, 80),
    };
    let satellite_mask: u64 = (1u64 << 61) | (1u64 << 57);
    let signal_mask: u32 = (1u32 << 30) | (1u32 << 27);
    // Two satellites times two signals gives a four-bit cell mask.
    let cell_mask = byte_at(data, 0) & 0x0F;
    let cell_count = usize::try_from(cell_mask.count_ones()).unwrap_or(0);
    let mut writer = BitWriter::new();
    writer.write_u(u64::from(message_type), 12);
    writer.write_data(data, 12);
    writer.write_data(data, 30);
    writer.write_data(data, 19);
    writer.write_u(satellite_mask, 64);
    writer.write_u(u64::from(signal_mask), 32);
    writer.write_u(u64::from(cell_mask), 4);
    writer.write_data(
        data,
        satellite_bits
            .saturating_mul(2)
            .saturating_add(cell_bits.saturating_mul(cell_count)),
    );
    writer.finish()
}

fn check_decoded(frame: &[u8]) {
    let Ok(message) = decode_frame(frame) else {
        panic!("constructed catalog frame must decode");
    };
    assert_eq!(message.raw(), frame);
    let view = message.frame();
    assert_eq!(view.raw, frame);
    assert_eq!(view.message_type, message.message_type());
    assert_eq!(view.payload.len().saturating_add(6), frame.len());
    if let RtcmMessage::Msm(msm) = message {
        assert_eq!(
            msm.cell_mask_bits(),
            msm.satellite_count().saturating_mul(msm.signal_count())
        );
        let satellites = msm.satellite_count();
        for index in 0..satellites {
            assert!(msm.satellite(index).is_some());
            assert!(msm.satellite_id(index).is_some());
        }
        assert!(msm.satellite(satellites).is_none());
        let cells = msm.cell_count();
        for index in 0..cells {
            assert!(msm.cell(index).is_some());
        }
        assert!(msm.cell(cells).is_none());
        let signals = msm.signal_count();
        for index in 0..signals {
            assert!(msm.signal_id(index).is_some());
        }
        assert!(msm.signal_id(signals).is_none());
    }
}

fn top_raw(
    result: &Result<gnss_parser::Message<'_>, gnss_parser::Error>,
) -> Result<Vec<u8>, gnss_parser::Error> {
    match result {
        Ok(gnss_parser::Message::Rtcm(message)) => Ok(message.raw().to_vec()),
        Ok(_) => Ok(Vec::new()),
        Err(error) => Err(*error),
    }
}

fuzz_target!(|data: &[u8]| {
    // Arbitrary bytes must never panic. An accepted frame preserves the exact
    // input as its raw bytes and exposes a consistent frame view.
    let default = decode_frame(data);
    if let Ok(message) = &default {
        assert_eq!(message.raw(), data);
        let frame = message.frame();
        assert_eq!(frame.raw, data);
        assert_eq!(frame.message_type, message.message_type());
        assert_eq!(frame.payload.len().saturating_add(6), data.len());
    }

    // Permissive policies must also be total functions over arbitrary input.
    let lenient = ParserConfig::new()
        .with_checksum_policy(ChecksumPolicy::Ignore)
        .with_field_policy(FieldPolicy::Lenient);
    if let Ok(message) = &decode_frame_with_config(data, &lenient) {
        assert_eq!(message.raw(), data);
    }

    // Top-level detection must route a 0xD3 preamble to the RTCM decoder.
    if data.first() == Some(&0xD3) {
        let top = gnss_parser::decode_frame(data);
        let expected = default
            .as_ref()
            .map(|message| message.raw().to_vec())
            .map_err(|error| *error);
        assert_eq!(top_raw(&top), expected);
    }

    // Wrap arbitrary bytes as payloads of every fixed-length catalog message.
    for (message_type, payload_bytes) in FIXED_TYPES {
        let payload = payload_from_data(message_type, payload_bytes, data);
        check_decoded(&envelope(&payload));
    }

    // Variable-length messages with data-driven counters and masks.
    check_decoded(&envelope(&descriptor_1007(data)));
    check_decoded(&envelope(&descriptor_1008(data)));
    check_decoded(&envelope(&descriptor_1033(data)));
    check_decoded(&envelope(&biases_1230(data)));

    for message_type in MSM_TYPES {
        let payload = msm_payload(message_type, data);
        check_decoded(&envelope(&payload));
    }
});
