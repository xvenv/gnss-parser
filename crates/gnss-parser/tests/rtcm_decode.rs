//! RTCM decoding coverage: framing and CRC-24Q errors, station and antenna
//! records, GLONASS code-phase biases, broadcast ephemerides, the shared
//! MSM4/MSM5/MSM7 decoder, generic frame preservation, and top-level
//! detection.

use gnss_parser::checksum::crc24q;
use gnss_parser::rtcm::{
    MsmType, RtcmConstellation, RtcmFrame, RtcmMessage, decode_frame as decode_rtcm,
    decode_frame_with_config as decode_rtcm_with_config,
};
use gnss_parser::{
    ChecksumPolicy, Error, FieldPolicy, LimitKind, Limits, Message, ParserConfig, Protocol,
    decode_frame, decode_frame_with,
};

type TestResult = Result<(), String>;

const PI: f64 = core::f64::consts::PI;
const P2_M4: f64 = 0.0625;
const P2_M5: f64 = 0.03125;
const P2_M6: f64 = 0.015625;
const P2_M10: f64 = 0.0009765625;
const P2_M11: f64 = 0.00048828125;
const P2_M19: f64 = 1.9073486328125e-6;
const P2_M20: f64 = 9.5367431640625e-7;
const P2_M24: f64 = 5.960464477539063e-8;
const P2_M29: f64 = 1.862645149230957e-9;
const P2_M30: f64 = 9.313225746154785e-10;
const P2_M31: f64 = 4.656612873077393e-10;
const P2_M32: f64 = 2.3283064365386963e-10;
const P2_M33: f64 = 1.1641532182693481e-10;
const P2_M34: f64 = 5.820766091346741e-11;
const P2_M40: f64 = 9.094947017729282e-13;
const P2_M43: f64 = 1.1368683772161603e-13;
const P2_M46: f64 = 1.4210854715202004e-14;
const P2_M50: f64 = 8.881784197001252e-16;
const P2_M55: f64 = 2.7755575615628914e-17;
const P2_M59: f64 = 1.734723475976807e-18;
const P2_M66: f64 = 1.3552527156068805e-20;

fn close(actual: f64, expected: f64) -> bool {
    if expected == 0.0 {
        actual == 0.0
    } else {
        (actual - expected).abs() <= expected.abs() * 1e-12
    }
}

fn scaled(raw: i64, factor: f64) -> f64 {
    (raw as f64) * factor
}

fn semicircles(raw: i64, factor: f64) -> f64 {
    (raw as f64) * factor * PI
}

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

    fn write_u(&mut self, value: u64, bits: u32) {
        let mut remaining = bits;
        while remaining > 0 {
            remaining = remaining.saturating_sub(1);
            let bit = (value >> remaining) & 1;
            let byte_index = self.bit_len >> 3;
            if byte_index == self.bytes.len() {
                self.bytes.push(0);
            }
            let bit_in_byte = u32::try_from(7usize.saturating_sub(self.bit_len & 7)).unwrap_or(0);
            if let Some(byte) = self.bytes.get_mut(byte_index) {
                *byte |= u8::try_from(bit << bit_in_byte).unwrap_or(0);
            }
            self.bit_len = self.bit_len.saturating_add(1);
        }
    }

    fn write_s(&mut self, value: i64, bits: u32) {
        let mask = if bits >= 64 {
            u64::MAX
        } else {
            (1u64 << bits).saturating_sub(1)
        };
        let raw = (value as u64) & mask;
        self.write_u(raw, bits);
    }

    fn write_sm(&mut self, value: i64, bits: u32) {
        let sign = u64::from(value < 0);
        self.write_u(sign, 1);
        self.write_u(value.unsigned_abs(), bits.saturating_sub(1));
    }

    fn write_bytes(&mut self, bytes: &[u8]) {
        for &byte in bytes {
            self.write_u(u64::from(byte), 8);
        }
    }

    fn finish(self) -> Vec<u8> {
        self.bytes
    }
}

fn wrap_with_reserved(reserved: u8, payload: &[u8]) -> Vec<u8> {
    let length = u16::try_from(payload.len()).unwrap_or(u16::MAX);
    let mut raw = Vec::with_capacity(payload.len().saturating_add(6));
    raw.push(0xD3);
    raw.push((reserved << 2) | u8::try_from((length >> 8) & 0x03).unwrap_or(0));
    raw.push(u8::try_from(length & 0xFF).unwrap_or(0));
    raw.extend_from_slice(payload);
    let crc = crc24q(&raw);
    raw.push(u8::try_from((crc >> 16) & 0xFF).unwrap_or(0));
    raw.push(u8::try_from((crc >> 8) & 0xFF).unwrap_or(0));
    raw.push(u8::try_from(crc & 0xFF).unwrap_or(0));
    raw
}

fn wrap(payload: &[u8]) -> Vec<u8> {
    wrap_with_reserved(0, payload)
}

macro_rules! variant {
    ($message:expr, $variant:ident) => {
        match $message {
            RtcmMessage::$variant(message) => message,
            other => return Err(format!("expected {}, got {other:?}", stringify!($variant))),
        }
    };
}

fn check_views(
    message: &RtcmMessage<'_>,
    raw: &[u8],
    message_type: u16,
    payload: &[u8],
) -> TestResult {
    assert_eq!(message.raw(), raw);
    assert_eq!(message.message_type(), message_type);
    assert_eq!(
        message.frame(),
        RtcmFrame {
            raw,
            message_type,
            payload,
        }
    );
    assert!(!message.is_unknown());
    Ok(())
}

fn decode<'a>(raw: &'a [u8]) -> Result<RtcmMessage<'a>, String> {
    decode_rtcm(raw).map_err(|error| format!("{error:?}"))
}

const FRAME_1005_STANDARD: [u8; 25] = [
    0xD3, 0x00, 0x13, 0x3E, 0xD7, 0xD3, 0x02, 0x02, 0x98, 0x0E, 0xDE, 0xEF, 0x34, 0xB4, 0xBD, 0x62,
    0xAC, 0x09, 0x41, 0x98, 0x6F, 0x33, 0x36, 0x0B, 0x98,
];
const FRAME_1005_KALMIX: [u8; 25] = [
    0xD3, 0x00, 0x13, 0x3E, 0xD0, 0x2A, 0x03, 0xB9, 0xB6, 0xAC, 0xAD, 0x2E, 0x8A, 0x03, 0x00, 0x04,
    0x2E, 0x08, 0xF6, 0xC7, 0x61, 0x01, 0xF6, 0x32, 0xB5,
];
const FRAME_1006_KALMIX: [u8; 27] = [
    0xD3, 0x00, 0x15, 0x3E, 0xE0, 0x2A, 0x03, 0xB9, 0xB6, 0xAC, 0xAD, 0x2E, 0x8A, 0x03, 0x00, 0x04,
    0x2E, 0x08, 0xF6, 0xC7, 0x61, 0x01, 0x3B, 0x6A, 0x97, 0x4F, 0x61,
];
const FRAME_1008_GNSSWIRE: [u8; 42] = [
    0xD3, 0x00, 0x24, 0x3F, 0x07, 0xD3, 0x14, 0x54, 0x52, 0x4D, 0x35, 0x39, 0x38, 0x30, 0x30, 0x2E,
    0x30, 0x30, 0x20, 0x20, 0x20, 0x20, 0x20, 0x53, 0x43, 0x49, 0x53, 0x00, 0x0A, 0x35, 0x30, 0x30,
    0x30, 0x31, 0x31, 0x32, 0x33, 0x34, 0x35, 0x3A, 0x64, 0x41,
];
const FRAME_1230_KALMIX: [u8; 14] = [
    0xD3, 0x00, 0x08, 0x4C, 0xE0, 0x2A, 0x0A, 0x00, 0x0A, 0xFF, 0xEC, 0x29, 0x2F, 0x7B,
];
const FRAME_1074_KALMIX: [u8; 65] = [
    0xD3, 0x00, 0x3B, 0x43, 0x20, 0x2A, 0x52, 0x41, 0x21, 0x00, 0x00, 0x00, 0x12, 0x08, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x20, 0x00, 0x40, 0x00, 0x76, 0x8C, 0x8E, 0x91, 0x00, 0x20, 0x18, 0x00,
    0x3E, 0x8F, 0x06, 0x00, 0x00, 0x00, 0xFA, 0x7D, 0x12, 0x01, 0x38, 0x83, 0xF8, 0xAD, 0x00, 0x09,
    0xC4, 0x00, 0x61, 0xA8, 0xFF, 0x15, 0xA1, 0x9E, 0x26, 0x89, 0x6D, 0x74, 0x5F, 0x50, 0xA0, 0x21,
    0x25,
];
const FRAME_1077_GNSSWIRE: [u8; 57] = [
    0xD3, 0x00, 0x33, 0x43, 0x57, 0xD3, 0x52, 0x65, 0xC0, 0x00, 0x00, 0x00, 0x40, 0x08, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x20, 0x00, 0x00, 0x00, 0x68, 0xC9, 0x80, 0x10, 0x00, 0xC9, 0xF6, 0x40,
    0x33, 0x5F, 0x9F, 0x8E, 0x01, 0x15, 0xC2, 0x5A, 0xD0, 0xFF, 0xFF, 0xF9, 0x36, 0x05, 0x80, 0x5A,
    0x14, 0x56, 0xF1, 0xF0, 0x7D, 0x00, 0xF3, 0xB2, 0x84,
];

#[test]
fn standard_1005_example_decodes() -> TestResult {
    let raw = FRAME_1005_STANDARD;
    let message = decode_frame(&raw).map_err(|error| format!("{error:?}"))?;
    let Message::Rtcm(message) = message else {
        return Err("expected an RTCM message".to_string());
    };
    let station = variant!(message, StationCoordinates);
    assert_eq!(station.message_type, 1005);
    assert_eq!(station.reference_station_id, 2003);
    assert_eq!(station.itrf_realization_year, 0);
    assert!(station.gps_indicator);
    assert!(!station.glonass_indicator);
    assert!(!station.galileo_indicator);
    assert!(!station.reference_station_indicator);
    assert_eq!(station.arp_ecef_x_raw, 11_141_045_999);
    assert!(close(station.arp_ecef_x_m, 1_114_104.599_9));
    assert!(!station.single_receiver_oscillator);
    assert_eq!(station.arp_ecef_y_raw, -48_507_297_108);
    assert!(close(station.arp_ecef_y_m, -4_850_729.710_8));
    assert_eq!(station.quarter_cycle_indicator, 0);
    assert_eq!(station.arp_ecef_z_raw, 39_755_214_643);
    assert!(close(station.arp_ecef_z_m, 3_975_521.464_3));
    assert_eq!(station.antenna_height_raw, None);
    assert_eq!(station.antenna_height_m, None);
    check_views(&message, &raw, 1005, raw.get(3..22).unwrap_or(&[]))?;
    Ok(())
}

#[test]
fn station_coordinates_1005_and_1006_examples() -> TestResult {
    let message = decode(&FRAME_1005_KALMIX)?;
    let station = variant!(message, StationCoordinates);
    assert_eq!(station.message_type, 1005);
    assert_eq!(station.reference_station_id, 42);
    assert_eq!(station.itrf_realization_year, 0);
    assert!(station.gps_indicator);
    assert!(station.glonass_indicator);
    assert!(station.galileo_indicator);
    assert!(!station.reference_station_indicator);
    assert_eq!(station.arp_ecef_x_raw, -27_000_001_234);
    assert!(close(station.arp_ecef_x_m, -2_700_000.123_4));
    assert!(station.single_receiver_oscillator);
    assert_eq!(station.arp_ecef_y_raw, 43_000_005_678);
    assert!(close(station.arp_ecef_y_m, 4_300_000.567_8));
    assert_eq!(station.quarter_cycle_indicator, 0);
    assert_eq!(station.arp_ecef_z_raw, 38_500_000_001);
    assert!(close(station.arp_ecef_z_m, 3_850_000.000_1));
    assert_eq!(station.antenna_height_raw, None);
    assert_eq!(station.antenna_height_m, None);
    check_views(
        &message,
        &FRAME_1005_KALMIX,
        1005,
        FRAME_1005_KALMIX.get(3..22).unwrap_or(&[]),
    )?;

    let message = decode(&FRAME_1006_KALMIX)?;
    let station = variant!(message, StationCoordinates);
    assert_eq!(station.message_type, 1006);
    assert_eq!(station.reference_station_id, 42);
    assert_eq!(station.arp_ecef_x_raw, -27_000_001_234);
    assert_eq!(station.arp_ecef_y_raw, 43_000_005_678);
    assert_eq!(station.arp_ecef_z_raw, 38_500_000_001);
    assert_eq!(station.antenna_height_raw, Some(15210));
    assert!(close(station.antenna_height_m.unwrap_or(0.0), 1.521));
    check_views(
        &message,
        &FRAME_1006_KALMIX,
        1006,
        FRAME_1006_KALMIX.get(3..24).unwrap_or(&[]),
    )?;
    Ok(())
}

#[test]
fn station_coordinates_decode_signed_extremes_and_antenna_height() -> TestResult {
    let mut writer = BitWriter::new();
    writer.write_u(1006, 12);
    writer.write_u(0xABC, 12);
    writer.write_u(63, 6);
    writer.write_u(1, 1);
    writer.write_u(1, 1);
    writer.write_u(1, 1);
    writer.write_u(1, 1);
    writer.write_s(-137_438_953_472, 38);
    writer.write_u(1, 1);
    writer.write_u(0, 1);
    writer.write_s(137_438_953_471, 38);
    writer.write_u(3, 2);
    writer.write_s(-1, 38);
    writer.write_u(65_535, 16);
    let payload = writer.finish();
    assert_eq!(payload.len(), 21);
    let raw = wrap(&payload);
    let message = decode(&raw)?;
    let station = variant!(message, StationCoordinates);
    assert_eq!(station.reference_station_id, 0xABC);
    assert_eq!(station.itrf_realization_year, 63);
    assert!(station.gps_indicator);
    assert!(station.glonass_indicator);
    assert!(station.galileo_indicator);
    assert!(station.reference_station_indicator);
    assert_eq!(station.arp_ecef_x_raw, -137_438_953_472);
    assert!(close(station.arp_ecef_x_m, -13_743_895.347_2));
    assert!(station.single_receiver_oscillator);
    assert_eq!(station.arp_ecef_y_raw, 137_438_953_471);
    assert!(close(station.arp_ecef_y_m, 13_743_895.347_1));
    assert_eq!(station.quarter_cycle_indicator, 3);
    assert_eq!(station.arp_ecef_z_raw, -1);
    assert!(close(station.arp_ecef_z_m, -0.0001));
    assert_eq!(station.antenna_height_raw, Some(65_535));
    assert!(close(station.antenna_height_m.unwrap_or(0.0), 6.5535));
    check_views(&message, &raw, 1006, &payload)?;
    Ok(())
}

#[test]
fn station_coordinate_length_mismatches_are_reported() -> TestResult {
    let mut payload_1005 = Vec::new();
    payload_1005.extend_from_slice(&[0x3E, 0xD0]);
    payload_1005.extend_from_slice(&[0u8; 19]);
    assert_eq!(payload_1005.len(), 21);
    for len in [18usize, 20usize, 21usize] {
        let payload = payload_1005.get(..len).unwrap_or(&payload_1005);
        let raw = wrap(payload);
        assert_eq!(
            decode_rtcm(&raw),
            Err(Error::LengthMismatch {
                protocol: Protocol::Rtcm,
                expected: 19,
                actual: len,
            })
        );
    }
    let mut payload_1006 = Vec::new();
    payload_1006.extend_from_slice(&[0x3E, 0xE0]);
    payload_1006.extend_from_slice(&[0u8; 20]);
    assert_eq!(payload_1006.len(), 22);
    for len in [19usize, 20usize, 22usize] {
        let payload = payload_1006.get(..len).unwrap_or(&payload_1006);
        let raw = wrap(payload);
        assert_eq!(
            decode_rtcm(&raw),
            Err(Error::LengthMismatch {
                protocol: Protocol::Rtcm,
                expected: 21,
                actual: len,
            })
        );
    }
    Ok(())
}

#[test]
fn antenna_descriptor_1007_decodes_counted_strings() -> TestResult {
    let mut writer = BitWriter::new();
    writer.write_u(1007, 12);
    writer.write_u(1234, 12);
    writer.write_u(12, 8);
    writer.write_bytes(b"TRM59800.00 ");
    writer.write_u(7, 8);
    let payload = writer.finish();
    assert_eq!(payload.len(), 17);
    let raw = wrap(&payload);
    let message = decode(&raw)?;
    let antenna = variant!(message, AntennaDescriptor);
    assert_eq!(antenna.message_type, 1007);
    assert_eq!(antenna.reference_station_id, 1234);
    assert_eq!(antenna.antenna_descriptor, b"TRM59800.00 ");
    assert_eq!(antenna.antenna_setup_id, 7);
    assert_eq!(antenna.antenna_serial_number, None);
    check_views(&message, &raw, 1007, &payload)?;

    // Empty descriptor is legal: 5 payload bytes, 11 frame bytes.
    let mut writer = BitWriter::new();
    writer.write_u(1007, 12);
    writer.write_u(9, 12);
    writer.write_u(0, 8);
    writer.write_u(255, 8);
    let payload = writer.finish();
    assert_eq!(payload.len(), 5);
    let raw = wrap(&payload);
    let message = decode(&raw)?;
    let antenna = variant!(message, AntennaDescriptor);
    assert_eq!(antenna.antenna_descriptor, b"");
    assert_eq!(antenna.antenna_setup_id, 255);
    Ok(())
}

#[test]
fn antenna_descriptor_1008_example_and_empty_strings() -> TestResult {
    let message = decode(&FRAME_1008_GNSSWIRE)?;
    let antenna = variant!(message, AntennaDescriptor);
    assert_eq!(antenna.message_type, 1008);
    assert_eq!(antenna.reference_station_id, 2003);
    assert_eq!(antenna.antenna_descriptor, b"TRM59800.00     SCIS");
    assert_eq!(antenna.antenna_setup_id, 0);
    assert_eq!(
        antenna.antenna_serial_number,
        Some(b"5000112345".as_slice())
    );
    check_views(
        &message,
        &FRAME_1008_GNSSWIRE,
        1008,
        FRAME_1008_GNSSWIRE.get(3..39).unwrap_or(&[]),
    )?;

    // Empty descriptor and serial: 6 payload bytes, 12 frame bytes.
    let mut writer = BitWriter::new();
    writer.write_u(1008, 12);
    writer.write_u(1, 12);
    writer.write_u(0, 8);
    writer.write_u(0, 8);
    writer.write_u(0, 8);
    let payload = writer.finish();
    assert_eq!(payload.len(), 6);
    let raw = wrap(&payload);
    let message = decode(&raw)?;
    let antenna = variant!(message, AntennaDescriptor);
    assert_eq!(antenna.reference_station_id, 1);
    assert_eq!(antenna.antenna_descriptor, b"");
    assert_eq!(antenna.antenna_serial_number, Some(b"".as_slice()));
    check_views(&message, &raw, 1008, &payload)?;
    Ok(())
}

#[test]
fn antenna_descriptor_length_mismatches_are_reported() -> TestResult {
    // 1007: counter says 5 descriptor bytes but only 4 payload bytes exist.
    let raw = wrap(&[0x3E, 0xF0, 0x00, 0x05]);
    assert_eq!(
        decode_rtcm(&raw),
        Err(Error::LengthMismatch {
            protocol: Protocol::Rtcm,
            expected: 10,
            actual: 4,
        })
    );
    // 1007: header too short to hold the counter.
    let raw = wrap(&[0x3E, 0xF0, 0x00]);
    assert_eq!(
        decode_rtcm(&raw),
        Err(Error::LengthMismatch {
            protocol: Protocol::Rtcm,
            expected: 5,
            actual: 3,
        })
    );
    // 1007: one extra trailing byte after the setup ID.
    let raw = wrap(&[0x3E, 0xF0, 0x00, 0x00, 0x00, 0x00]);
    assert_eq!(
        decode_rtcm(&raw),
        Err(Error::LengthMismatch {
            protocol: Protocol::Rtcm,
            expected: 5,
            actual: 6,
        })
    );
    // 1008: descriptor counter 2 with no setup byte: minimum valid is 8.
    let raw = wrap(&[0x3F, 0x00, 0x00, 0x02, b'A', b'B']);
    assert_eq!(
        decode_rtcm(&raw),
        Err(Error::LengthMismatch {
            protocol: Protocol::Rtcm,
            expected: 8,
            actual: 6,
        })
    );
    // 1008: serial counter 3 with only 1 serial byte: expected 9.
    let raw = wrap(&[0x3F, 0x00, 0x00, 0x00, 0x00, 0x03, b'S']);
    assert_eq!(
        decode_rtcm(&raw),
        Err(Error::LengthMismatch {
            protocol: Protocol::Rtcm,
            expected: 9,
            actual: 7,
        })
    );
    Ok(())
}

#[test]
fn receiver_antenna_descriptors_1033_decodes_all_strings() -> TestResult {
    let mut writer = BitWriter::new();
    writer.write_u(1033, 12);
    writer.write_u(2003, 12);
    writer.write_u(4, 8);
    writer.write_bytes(b"ANT1");
    writer.write_u(9, 8);
    writer.write_u(3, 8);
    writer.write_bytes(b"SN1");
    writer.write_u(4, 8);
    writer.write_bytes(b"RECV");
    writer.write_u(3, 8);
    writer.write_bytes(b"1.2");
    writer.write_u(3, 8);
    writer.write_bytes(b"RS9");
    let payload = writer.finish();
    assert_eq!(payload.len(), 26);
    let raw = wrap(&payload);
    let message = decode(&raw)?;
    let descriptors = variant!(message, ReceiverAntennaDescriptors);
    assert_eq!(descriptors.message_type, 1033);
    assert_eq!(descriptors.reference_station_id, 2003);
    assert_eq!(descriptors.antenna_descriptor, b"ANT1");
    assert_eq!(descriptors.antenna_setup_id, 9);
    assert_eq!(descriptors.antenna_serial_number, b"SN1");
    assert_eq!(descriptors.receiver_type, b"RECV");
    assert_eq!(descriptors.receiver_firmware_version, b"1.2");
    assert_eq!(descriptors.receiver_serial_number, b"RS9");
    check_views(&message, &raw, 1033, &payload)?;

    // All strings empty: nine payload bytes, 15 frame bytes.
    let mut writer = BitWriter::new();
    writer.write_u(1033, 12);
    writer.write_u(1, 12);
    for _ in 0..5 {
        writer.write_u(0, 8);
    }
    writer.write_u(0, 8);
    let payload = writer.finish();
    assert_eq!(payload.len(), 9);
    let raw = wrap(&payload);
    let message = decode(&raw)?;
    let descriptors = variant!(message, ReceiverAntennaDescriptors);
    assert_eq!(descriptors.antenna_descriptor, b"");
    assert_eq!(descriptors.antenna_setup_id, 0);
    assert_eq!(descriptors.antenna_serial_number, b"");
    assert_eq!(descriptors.receiver_type, b"");
    assert_eq!(descriptors.receiver_firmware_version, b"");
    assert_eq!(descriptors.receiver_serial_number, b"");
    Ok(())
}

#[test]
fn receiver_antenna_descriptors_1033_length_mismatches_are_reported() -> TestResult {
    // Eight payload bytes: one byte short of the empty minimum of nine.
    let raw = wrap(&[0x40, 0x90, 0x00, 0, 0, 0, 0, 0]);
    assert_eq!(
        decode_rtcm(&raw),
        Err(Error::LengthMismatch {
            protocol: Protocol::Rtcm,
            expected: 9,
            actual: 8,
        })
    );
    // N = 3 but only two descriptor bytes follow: expected 9 + 3 = 12.
    let raw = wrap(&[0x40, 0x90, 0x00, 3, b'A', b'B']);
    assert_eq!(
        decode_rtcm(&raw),
        Err(Error::LengthMismatch {
            protocol: Protocol::Rtcm,
            expected: 12,
            actual: 6,
        })
    );
    // One trailing byte after an otherwise empty 1033.
    let raw = wrap(&[0x40, 0x90, 0x00, 0, 0, 0, 0, 0, 0, 0]);
    assert_eq!(
        decode_rtcm(&raw),
        Err(Error::LengthMismatch {
            protocol: Protocol::Rtcm,
            expected: 9,
            actual: 10,
        })
    );
    Ok(())
}

#[test]
fn glonass_code_phase_biases_example_decodes() -> TestResult {
    let message = decode(&FRAME_1230_KALMIX)?;
    let biases = variant!(message, GlonassCodePhaseBiases);
    assert_eq!(biases.message_type, 1230);
    assert_eq!(biases.reference_station_id, 42);
    assert!(!biases.code_phase_bias_indicator);
    assert_eq!(biases.fdma_signals_mask, 0b1010);
    assert_eq!(biases.l1_ca_bias_raw, Some(10));
    assert!(close(biases.l1_ca_bias_m.unwrap_or(0.0), 0.2));
    assert_eq!(biases.l1_p_bias_raw, None);
    assert_eq!(biases.l1_p_bias_m, None);
    assert_eq!(biases.l2_ca_bias_raw, Some(-20));
    assert!(close(biases.l2_ca_bias_m.unwrap_or(0.0), -0.4));
    assert_eq!(biases.l2_p_bias_raw, None);
    assert_eq!(biases.l2_p_bias_m, None);
    check_views(
        &message,
        &FRAME_1230_KALMIX,
        1230,
        FRAME_1230_KALMIX.get(3..11).unwrap_or(&[]),
    )?;
    Ok(())
}

#[test]
fn glonass_code_phase_biases_decode_all_masks_and_the_unavailable_code() -> TestResult {
    let mut writer = BitWriter::new();
    writer.write_u(1230, 12);
    writer.write_u(777, 12);
    writer.write_u(1, 1);
    writer.write_u(0, 3);
    writer.write_u(0b1111, 4);
    writer.write_s(-32_768, 16);
    writer.write_s(32_767, 16);
    writer.write_s(0, 16);
    writer.write_s(-1, 16);
    let payload = writer.finish();
    assert_eq!(payload.len(), 12);
    let raw = wrap(&payload);
    let message = decode(&raw)?;
    let biases = variant!(message, GlonassCodePhaseBiases);
    assert!(biases.code_phase_bias_indicator);
    assert_eq!(biases.fdma_signals_mask, 0b1111);
    assert_eq!(biases.l1_ca_bias_raw, Some(-32_768));
    assert_eq!(biases.l1_ca_bias_m, None);
    assert_eq!(biases.l1_p_bias_raw, Some(32_767));
    assert!(close(biases.l1_p_bias_m.unwrap_or(0.0), 655.34));
    assert_eq!(biases.l2_ca_bias_raw, Some(0));
    assert!(close(biases.l2_ca_bias_m.unwrap_or(1.0), 0.0));
    assert_eq!(biases.l2_p_bias_raw, Some(-1));
    assert!(close(biases.l2_p_bias_m.unwrap_or(0.0), -0.02));
    check_views(&message, &raw, 1230, &payload)?;

    // Empty mask: four payload bytes, no bias fields.
    let mut writer = BitWriter::new();
    writer.write_u(1230, 12);
    writer.write_u(1, 12);
    writer.write_u(0, 1);
    writer.write_u(0, 3);
    writer.write_u(0, 4);
    let payload = writer.finish();
    assert_eq!(payload.len(), 4);
    let raw = wrap(&payload);
    let message = decode(&raw)?;
    let biases = variant!(message, GlonassCodePhaseBiases);
    assert_eq!(biases.fdma_signals_mask, 0);
    assert_eq!(biases.l1_ca_bias_raw, None);
    assert_eq!(biases.l1_p_bias_raw, None);
    assert_eq!(biases.l2_ca_bias_raw, None);
    assert_eq!(biases.l2_p_bias_raw, None);
    Ok(())
}

#[test]
fn glonass_code_phase_biases_length_mismatch_is_reported() -> TestResult {
    // Mask selects two biases (4 + 4 = 8 payload bytes) but only six follow.
    let raw = wrap(&[0x4C, 0xE0, 0x00, 0x0A, 0x00, 0x00]);
    assert_eq!(
        decode_rtcm(&raw),
        Err(Error::LengthMismatch {
            protocol: Protocol::Rtcm,
            expected: 8,
            actual: 6,
        })
    );
    // Shorter than the 32-bit fixed header.
    let raw = wrap(&[0x4C, 0xE0, 0x00]);
    assert_eq!(
        decode_rtcm(&raw),
        Err(Error::LengthMismatch {
            protocol: Protocol::Rtcm,
            expected: 4,
            actual: 3,
        })
    );
    Ok(())
}

#[test]
fn unknown_message_types_are_generic_frames() -> TestResult {
    // Type 1001 is not in the typed catalog.
    let mut writer = BitWriter::new();
    writer.write_u(1001, 12);
    writer.write_u(0x123, 12);
    writer.write_u(0xABC, 12);
    let payload = writer.finish();
    let raw = wrap(&payload);
    let message = decode(&raw)?;
    assert!(message.is_unknown());
    assert_eq!(message.message_type(), 1001);
    assert_eq!(message.raw(), raw.as_slice());
    let RtcmMessage::Unknown(frame) = message else {
        return Err("expected Unknown".to_string());
    };
    assert_eq!(frame.raw, raw.as_slice());
    assert_eq!(frame.message_type, 1001);
    assert_eq!(frame.payload, payload.as_slice());
    assert_eq!(message.frame(), frame);

    // Type 0 is generic too.
    let payload = [0u8, 0u8];
    let raw = wrap(&payload);
    let message = decode(&raw)?;
    let RtcmMessage::Unknown(frame) = message else {
        return Err("expected Unknown".to_string());
    };
    assert_eq!(frame.message_type, 0);
    assert_eq!(frame.payload, payload.as_slice());
    Ok(())
}

#[test]
fn maximum_payload_and_frame_are_accepted_and_bounded() -> TestResult {
    // Type 4095 with a 1023-byte payload: the protocol maximum frame of 1029.
    let mut writer = BitWriter::new();
    writer.write_u(4095, 12);
    for index in 0..1021u16 {
        writer.write_u(u64::from(index & 0xFF), 8);
    }
    writer.write_u(0, 4);
    let payload = writer.finish();
    assert_eq!(payload.len(), 1023);
    let raw = wrap(&payload);
    assert_eq!(raw.len(), 1029);
    let message = decode(&raw)?;
    let RtcmMessage::Unknown(frame) = message else {
        return Err("expected Unknown".to_string());
    };
    assert_eq!(frame.message_type, 4095);
    assert_eq!(frame.payload.len(), 1023);
    assert_eq!(message.raw(), raw.as_slice());
    assert_eq!(message.message_type(), 4095);
    assert!(message.is_unknown());
    assert_eq!(
        message.frame(),
        RtcmFrame {
            raw: &raw,
            message_type: 4095,
            payload: &payload,
        }
    );

    // A bound one byte lower rejects the same frame from its header.
    let limits = Limits::default()
        .with_max_rtcm_bytes(1028)
        .map_err(|error| format!("{error:?}"))?;
    assert_eq!(
        decode_frame_with(&raw, &limits),
        Err(Error::LimitExceeded {
            limit: LimitKind::MaxRtcmBytes,
            value: 1029,
            maximum: 1028,
        })
    );
    Ok(())
}

#[test]
fn framing_errors_are_typed() -> TestResult {
    let raw = FRAME_1005_STANDARD;
    // Empty and lone preamble.
    assert_eq!(
        decode_rtcm(&[]),
        Err(Error::Truncated {
            protocol: Protocol::Rtcm,
            needed: 8,
            available: 0,
        })
    );
    assert_eq!(
        decode_rtcm(&[0xD3]),
        Err(Error::Truncated {
            protocol: Protocol::Rtcm,
            needed: 8,
            available: 1,
        })
    );
    assert_eq!(
        decode_rtcm(&[0xD3, 0x00]),
        Err(Error::Truncated {
            protocol: Protocol::Rtcm,
            needed: 8,
            available: 2,
        })
    );
    // Not a preamble.
    assert_eq!(
        decode_rtcm(&[0x00, 0x01, 0x02]),
        Err(Error::MalformedFrame {
            protocol: Protocol::Rtcm,
            offset: 0,
        })
    );
    // Truncated payload/CRC.
    assert_eq!(
        decode_rtcm(raw.get(..24).unwrap_or(&[])),
        Err(Error::Truncated {
            protocol: Protocol::Rtcm,
            needed: 25,
            available: 24,
        })
    );
    // Trailing byte.
    let mut trailing = raw.to_vec();
    trailing.push(0);
    assert_eq!(
        decode_rtcm(&trailing),
        Err(Error::MalformedFrame {
            protocol: Protocol::Rtcm,
            offset: 25,
        })
    );
    // CRC mismatch reports the computed and stored 24-bit values.
    let mut corrupted = raw;
    if let Some(last) = corrupted.last_mut() {
        *last ^= 0x01;
    }
    let expected = crc24q(corrupted.get(..22).unwrap_or(&[]));
    let actual = u32::from_be_bytes([
        0,
        corrupted.get(22).copied().unwrap_or(0),
        corrupted.get(23).copied().unwrap_or(0),
        corrupted.get(24).copied().unwrap_or(0),
    ]);
    assert_ne!(expected, actual);
    assert_eq!(
        decode_rtcm(&corrupted),
        Err(Error::ChecksumMismatch {
            protocol: Protocol::Rtcm,
            expected,
            actual,
        })
    );
    Ok(())
}

#[test]
fn payload_shorter_than_message_number_is_malformed() {
    for payload in [&[][..], &[0x00][..]] {
        let raw = wrap(payload);
        assert_eq!(
            decode_rtcm(&raw),
            Err(Error::MalformedFrame {
                protocol: Protocol::Rtcm,
                offset: 1,
            })
        );
    }
}

#[test]
fn reserved_header_bits_follow_the_field_policy() -> TestResult {
    let raw = wrap_with_reserved(1, FRAME_1005_STANDARD.get(3..22).unwrap_or(&[]));
    assert_eq!(raw.get(1), Some(&0x04));
    assert_eq!(
        decode_rtcm(&raw),
        Err(Error::MalformedFrame {
            protocol: Protocol::Rtcm,
            offset: 1,
        })
    );
    let config = ParserConfig::new().with_field_policy(FieldPolicy::Lenient);
    let message = decode_rtcm_with_config(&raw, &config).map_err(|error| format!("{error:?}"))?;
    let station = variant!(message, StationCoordinates);
    assert_eq!(station.reference_station_id, 2003);
    assert_eq!(station.raw, raw.as_slice());

    // CRC is mandatory in every checksum policy mode.
    let mut corrupted = raw.clone();
    if let Some(last) = corrupted.last_mut() {
        *last ^= 0xFF;
    }
    let ignore = ParserConfig::new()
        .with_field_policy(FieldPolicy::Lenient)
        .with_checksum_policy(ChecksumPolicy::Ignore);
    assert!(matches!(
        decode_rtcm_with_config(&corrupted, &ignore),
        Err(Error::ChecksumMismatch {
            protocol: Protocol::Rtcm,
            ..
        })
    ));
    Ok(())
}

#[test]
fn top_level_detection_routes_rtcm_frames() -> TestResult {
    let raw = FRAME_1005_STANDARD;
    let message = decode_frame(&raw).map_err(|error| format!("{error:?}"))?;
    assert!(matches!(message, Message::Rtcm(_)));
    let Message::Rtcm(message) = message else {
        return Err("expected an RTCM message".to_string());
    };
    let station = variant!(message, StationCoordinates);
    assert_eq!(station.message_type, 1005);
    // A lone preamble at crate level is a truncated RTCM frame.
    assert_eq!(
        decode_frame(&[0xD3]),
        Err(Error::Truncated {
            protocol: Protocol::Rtcm,
            needed: 8,
            available: 1,
        })
    );
    // Other syncs still report an unknown protocol at crate level.
    assert_eq!(
        decode_frame(&[0x01, 0x02]),
        Err(Error::UnknownProtocol { offset: 0 })
    );
    Ok(())
}

#[test]
fn rtcm_decode_frame_with_config_uses_the_configured_limit() -> TestResult {
    let raw = FRAME_1005_STANDARD;
    let limits = Limits::default()
        .with_max_rtcm_bytes(24)
        .map_err(|error| format!("{error:?}"))?;
    let config = ParserConfig::new().with_limits(limits);
    assert_eq!(
        decode_rtcm_with_config(&raw, &config),
        Err(Error::LimitExceeded {
            limit: LimitKind::MaxRtcmBytes,
            value: 25,
            maximum: 24,
        })
    );
    Ok(())
}

#[test]
fn gps_ephemeris_1019_decodes_all_fields() -> TestResult {
    let mut writer = BitWriter::new();
    writer.write_u(1019, 12);
    writer.write_u(17, 6);
    writer.write_u(512, 10);
    writer.write_u(5, 4);
    writer.write_u(2, 2);
    writer.write_s(-1234, 14);
    writer.write_u(200, 8);
    writer.write_u(3456, 16);
    writer.write_s(-12, 8);
    writer.write_s(-12345, 16);
    writer.write_s(-1_234_567, 22);
    writer.write_u(777, 10);
    writer.write_s(-12345, 16);
    writer.write_s(23456, 16);
    writer.write_s(-1_234_567_890, 32);
    writer.write_s(-12345, 16);
    writer.write_u(0x1234_5678, 32);
    writer.write_s(12345, 16);
    writer.write_u(0x0ABC_DEF0, 32);
    writer.write_u(4096, 16);
    writer.write_s(-20000, 16);
    writer.write_s(1_234_567_890, 32);
    writer.write_s(20000, 16);
    writer.write_s(-987_654_321, 32);
    writer.write_s(30000, 16);
    writer.write_s(765_432_109, 32);
    writer.write_s(-1_234_567, 24);
    writer.write_s(-100, 8);
    writer.write_u(42, 6);
    writer.write_u(1, 1);
    writer.write_u(1, 1);
    let payload = writer.finish();
    assert_eq!(payload.len(), 61);
    let raw = wrap(&payload);
    let message = decode(&raw)?;
    let eph = variant!(message, GpsEphemeris);
    assert_eq!(eph.message_type, 1019);
    assert_eq!(eph.satellite_id, 17);
    assert_eq!(eph.week_number, 512);
    assert_eq!(eph.sv_accuracy, 5);
    assert_eq!(eph.code_on_l2, 2);
    assert_eq!(eph.idot_raw, -1234);
    assert!(close(eph.idot_rad_s, semicircles(-1234, P2_M43)));
    assert_eq!(eph.iode, 200);
    assert_eq!(eph.toc_raw, 3456);
    assert!(close(eph.toc_s, 3456.0 * 16.0));
    assert_eq!(eph.af2_raw, -12);
    assert!(close(eph.af2_s_s2, scaled(-12, P2_M55)));
    assert_eq!(eph.af1_raw, -12345);
    assert!(close(eph.af1_s_s, scaled(-12345, P2_M43)));
    assert_eq!(eph.af0_raw, -1_234_567);
    assert!(close(eph.af0_s, scaled(-1_234_567, P2_M31)));
    assert_eq!(eph.iodc, 777);
    assert_eq!(eph.crs_raw, -12345);
    assert!(close(eph.crs_m, scaled(-12345, P2_M5)));
    assert_eq!(eph.delta_n_raw, 23456);
    assert!(close(eph.delta_n_rad_s, semicircles(23456, P2_M43)));
    assert_eq!(eph.m0_raw, -1_234_567_890);
    assert!(close(eph.m0_rad, semicircles(-1_234_567_890, P2_M31)));
    assert_eq!(eph.cuc_raw, -12345);
    assert!(close(eph.cuc_rad, scaled(-12345, P2_M29)));
    assert_eq!(eph.eccentricity_raw, 0x1234_5678);
    assert!(close(eph.eccentricity, scaled(0x1234_5678, P2_M33)));
    assert_eq!(eph.cus_raw, 12345);
    assert!(close(eph.cus_rad, scaled(12345, P2_M29)));
    assert_eq!(eph.sqrt_a_raw, 0x0ABC_DEF0);
    assert!(close(eph.sqrt_a_sqrt_m, scaled(0x0ABC_DEF0, P2_M19)));
    assert_eq!(eph.toe_raw, 4096);
    assert!(close(eph.toe_s, 4096.0 * 16.0));
    assert_eq!(eph.cic_raw, -20000);
    assert!(close(eph.cic_rad, scaled(-20000, P2_M29)));
    assert_eq!(eph.omega0_raw, 1_234_567_890);
    assert!(close(eph.omega0_rad, semicircles(1_234_567_890, P2_M31)));
    assert_eq!(eph.cis_raw, 20000);
    assert!(close(eph.cis_rad, scaled(20000, P2_M29)));
    assert_eq!(eph.i0_raw, -987_654_321);
    assert!(close(eph.i0_rad, semicircles(-987_654_321, P2_M31)));
    assert_eq!(eph.crc_raw, 30000);
    assert!(close(eph.crc_m, scaled(30000, P2_M5)));
    assert_eq!(eph.omega_raw, 765_432_109);
    assert!(close(eph.omega_rad, semicircles(765_432_109, P2_M31)));
    assert_eq!(eph.omega_dot_raw, -1_234_567);
    assert!(close(eph.omega_dot_rad_s, semicircles(-1_234_567, P2_M43)));
    assert_eq!(eph.tgd_raw, -100);
    assert!(close(eph.tgd_s, scaled(-100, P2_M31)));
    assert_eq!(eph.sv_health, 42);
    assert!(eph.l2_p_data_flag);
    assert!(eph.fit_interval);
    check_views(&message, &raw, 1019, &payload)?;

    let short = wrap(payload.get(..60).unwrap_or(&[]));
    assert_eq!(
        decode_rtcm(&short),
        Err(Error::LengthMismatch {
            protocol: Protocol::Rtcm,
            expected: 61,
            actual: 60,
        })
    );
    let mut longer_payload = payload.clone();
    longer_payload.push(0);
    let longer = wrap(&longer_payload);
    assert_eq!(
        decode_rtcm(&longer),
        Err(Error::LengthMismatch {
            protocol: Protocol::Rtcm,
            expected: 61,
            actual: 62,
        })
    );
    Ok(())
}

#[test]
fn glonass_ephemeris_1020_decodes_all_fields() -> TestResult {
    let mut writer = BitWriter::new();
    writer.write_u(1020, 12);
    writer.write_u(12, 6);
    writer.write_u(14, 5);
    writer.write_u(1, 1);
    writer.write_u(1, 1);
    writer.write_u(2, 2);
    writer.write_u(2261, 12);
    writer.write_u(1, 1);
    writer.write_u(1, 1);
    writer.write_u(37, 7);
    writer.write_sm(-1_234_567, 24);
    writer.write_sm(-12_345_678, 27);
    writer.write_sm(-15, 5);
    writer.write_sm(7_654_321, 24);
    writer.write_sm(54_321_098, 27);
    writer.write_sm(12, 5);
    writer.write_sm(-1_000_000, 24);
    writer.write_sm(-20_000_000, 27);
    writer.write_sm(-9, 5);
    writer.write_u(1, 1);
    writer.write_sm(-123, 11);
    writer.write_u(2, 2);
    writer.write_u(1, 1);
    writer.write_sm(-123_456, 22);
    writer.write_sm(-13, 5);
    writer.write_u(21, 5);
    writer.write_u(1, 1);
    writer.write_u(9, 4);
    writer.write_u(1234, 11);
    writer.write_u(2, 2);
    writer.write_u(1, 1);
    writer.write_u(1000, 11);
    writer.write_sm(-1_000_000_000, 32);
    writer.write_u(7, 5);
    writer.write_sm(-1_234_567, 22);
    writer.write_u(1, 1);
    writer.write_u(0, 7);
    let payload = writer.finish();
    assert_eq!(payload.len(), 45);
    let raw = wrap(&payload);
    let message = decode(&raw)?;
    let eph = variant!(message, GlonassEphemeris);
    assert_eq!(eph.message_type, 1020);
    assert_eq!(eph.satellite_id, 12);
    assert_eq!(eph.frequency_channel_raw, 14);
    assert_eq!(eph.frequency_channel, 7);
    assert!(eph.almanac_health);
    assert!(eph.almanac_health_available);
    assert_eq!(eph.p1, 2);
    assert_eq!(eph.tk_raw, 2261);
    assert_eq!(eph.tk_s, 63_750);
    assert!(eph.bn_msb);
    assert!(eph.p2);
    assert_eq!(eph.tb_raw, 37);
    assert_eq!(eph.tb_s, 33_300);
    assert_eq!(eph.x_velocity_raw, -1_234_567);
    assert!(close(
        eph.x_velocity_m_s,
        scaled(-1_234_567, P2_M20) * 1000.0
    ));
    assert_eq!(eph.x_raw, -12_345_678);
    assert!(close(eph.x_m, scaled(-12_345_678, P2_M11) * 1000.0));
    assert_eq!(eph.x_acceleration_raw, -15);
    assert!(close(eph.x_acceleration_m_s2, scaled(-15, P2_M30) * 1000.0));
    assert_eq!(eph.y_velocity_raw, 7_654_321);
    assert!(close(
        eph.y_velocity_m_s,
        scaled(7_654_321, P2_M20) * 1000.0
    ));
    assert_eq!(eph.y_raw, 54_321_098);
    assert!(close(eph.y_m, scaled(54_321_098, P2_M11) * 1000.0));
    assert_eq!(eph.y_acceleration_raw, 12);
    assert!(close(eph.y_acceleration_m_s2, scaled(12, P2_M30) * 1000.0));
    assert_eq!(eph.z_velocity_raw, -1_000_000);
    assert!(close(
        eph.z_velocity_m_s,
        scaled(-1_000_000, P2_M20) * 1000.0
    ));
    assert_eq!(eph.z_raw, -20_000_000);
    assert!(close(eph.z_m, scaled(-20_000_000, P2_M11) * 1000.0));
    assert_eq!(eph.z_acceleration_raw, -9);
    assert!(close(eph.z_acceleration_m_s2, scaled(-9, P2_M30) * 1000.0));
    assert!(eph.p3);
    assert_eq!(eph.gamma_raw, -123);
    assert!(close(eph.gamma, scaled(-123, P2_M40)));
    assert_eq!(eph.p, 2);
    assert!(eph.ln_third);
    assert_eq!(eph.tau_n_raw, -123_456);
    assert!(close(eph.tau_n_s, scaled(-123_456, P2_M30)));
    assert_eq!(eph.delta_tau_n_raw, -13);
    assert!(close(eph.delta_tau_n_s, scaled(-13, P2_M30)));
    assert_eq!(eph.en, 21);
    assert!(eph.p4);
    assert_eq!(eph.ft, 9);
    assert_eq!(eph.nt, 1234);
    assert_eq!(eph.m, 2);
    assert!(eph.additional_data_available);
    assert_eq!(eph.na, 1000);
    assert_eq!(eph.tau_c_raw, -1_000_000_000);
    assert!(close(eph.tau_c_s, scaled(-1_000_000_000, P2_M31)));
    assert_eq!(eph.n4, 7);
    assert_eq!(eph.tau_gps_raw, -1_234_567);
    assert!(close(eph.tau_gps_s, scaled(-1_234_567, P2_M30)));
    assert!(eph.ln_fifth);
    check_views(&message, &raw, 1020, &payload)?;

    let short = wrap(payload.get(..44).unwrap_or(&[]));
    assert_eq!(
        decode_rtcm(&short),
        Err(Error::LengthMismatch {
            protocol: Protocol::Rtcm,
            expected: 45,
            actual: 44,
        })
    );
    let mut longer_payload = payload.clone();
    longer_payload.push(0);
    let longer = wrap(&longer_payload);
    assert_eq!(
        decode_rtcm(&longer),
        Err(Error::LengthMismatch {
            protocol: Protocol::Rtcm,
            expected: 45,
            actual: 46,
        })
    );
    Ok(())
}

#[test]
fn beidou_ephemeris_1042_decodes_all_fields() -> TestResult {
    let mut writer = BitWriter::new();
    writer.write_u(1042, 12);
    writer.write_u(33, 6);
    writer.write_u(5000, 13);
    writer.write_u(7, 4);
    writer.write_s(-3000, 14);
    writer.write_u(17, 5);
    writer.write_u(100_000, 17);
    writer.write_s(-1000, 11);
    writer.write_s(-1_234_567, 22);
    writer.write_s(-1_234_567, 24);
    writer.write_u(21, 5);
    writer.write_s(-123_456, 18);
    writer.write_s(-20_000, 16);
    writer.write_s(1_234_567_890, 32);
    writer.write_s(-123_456, 18);
    writer.write_u(987_654_321, 32);
    writer.write_s(123_456, 18);
    writer.write_u(1_234_567_890, 32);
    writer.write_u(100_000, 17);
    writer.write_s(-100_000, 18);
    writer.write_s(-1_234_567_890, 32);
    writer.write_s(100_000, 18);
    writer.write_s(555_555_555, 32);
    writer.write_s(-100_000, 18);
    writer.write_s(444_444_444, 32);
    writer.write_s(-1_234_567, 24);
    writer.write_s(-123, 10);
    writer.write_s(234, 10);
    writer.write_u(1, 1);
    let payload = writer.finish();
    assert_eq!(payload.len(), 64);
    let raw = wrap(&payload);
    let message = decode(&raw)?;
    let eph = variant!(message, BeidouEphemeris);
    assert_eq!(eph.message_type, 1042);
    assert_eq!(eph.satellite_id, 33);
    assert_eq!(eph.week_number, 5000);
    assert_eq!(eph.urai, 7);
    assert_eq!(eph.idot_raw, -3000);
    assert!(close(eph.idot_rad_s, semicircles(-3000, P2_M43)));
    assert_eq!(eph.aode, 17);
    assert_eq!(eph.toc_raw, 100_000);
    assert!(close(eph.toc_s, 100_000.0 * 8.0));
    assert_eq!(eph.a2_raw, -1000);
    assert!(close(eph.a2_s_s2, scaled(-1000, P2_M66)));
    assert_eq!(eph.a1_raw, -1_234_567);
    assert!(close(eph.a1_s_s, scaled(-1_234_567, P2_M50)));
    assert_eq!(eph.a0_raw, -1_234_567);
    assert!(close(eph.a0_s, scaled(-1_234_567, P2_M33)));
    assert_eq!(eph.aodc, 21);
    assert_eq!(eph.crs_raw, -123_456);
    assert!(close(eph.crs_m, scaled(-123_456, P2_M6)));
    assert_eq!(eph.delta_n_raw, -20_000);
    assert!(close(eph.delta_n_rad_s, semicircles(-20_000, P2_M43)));
    assert_eq!(eph.m0_raw, 1_234_567_890);
    assert!(close(eph.m0_rad, semicircles(1_234_567_890, P2_M31)));
    assert_eq!(eph.cuc_raw, -123_456);
    assert!(close(eph.cuc_rad, scaled(-123_456, P2_M31)));
    assert_eq!(eph.eccentricity_raw, 987_654_321);
    assert!(close(eph.eccentricity, scaled(987_654_321, P2_M33)));
    assert_eq!(eph.cus_raw, 123_456);
    assert!(close(eph.cus_rad, scaled(123_456, P2_M31)));
    assert_eq!(eph.sqrt_a_raw, 1_234_567_890);
    assert!(close(eph.sqrt_a_sqrt_m, scaled(1_234_567_890, P2_M19)));
    assert_eq!(eph.toe_raw, 100_000);
    assert!(close(eph.toe_s, 100_000.0 * 8.0));
    assert_eq!(eph.cic_raw, -100_000);
    assert!(close(eph.cic_rad, scaled(-100_000, P2_M31)));
    assert_eq!(eph.omega0_raw, -1_234_567_890);
    assert!(close(eph.omega0_rad, semicircles(-1_234_567_890, P2_M31)));
    assert_eq!(eph.cis_raw, 100_000);
    assert!(close(eph.cis_rad, scaled(100_000, P2_M31)));
    assert_eq!(eph.i0_raw, 555_555_555);
    assert!(close(eph.i0_rad, semicircles(555_555_555, P2_M31)));
    assert_eq!(eph.crc_raw, -100_000);
    assert!(close(eph.crc_m, scaled(-100_000, P2_M6)));
    assert_eq!(eph.omega_raw, 444_444_444);
    assert!(close(eph.omega_rad, semicircles(444_444_444, P2_M31)));
    assert_eq!(eph.omega_dot_raw, -1_234_567);
    assert!(close(eph.omega_dot_rad_s, semicircles(-1_234_567, P2_M43)));
    assert_eq!(eph.tgd1_raw, -123);
    assert!(close(eph.tgd1_s, scaled(-123, 1.0e-10)));
    assert_eq!(eph.tgd2_raw, 234);
    assert!(close(eph.tgd2_s, scaled(234, 1.0e-10)));
    assert_eq!(eph.sv_health, 1);
    check_views(&message, &raw, 1042, &payload)?;

    let short = wrap(payload.get(..63).unwrap_or(&[]));
    assert_eq!(
        decode_rtcm(&short),
        Err(Error::LengthMismatch {
            protocol: Protocol::Rtcm,
            expected: 64,
            actual: 63,
        })
    );
    let mut longer_payload = payload.clone();
    longer_payload.push(0);
    let longer = wrap(&longer_payload);
    assert_eq!(
        decode_rtcm(&longer),
        Err(Error::LengthMismatch {
            protocol: Protocol::Rtcm,
            expected: 64,
            actual: 65,
        })
    );
    Ok(())
}

#[test]
fn qzss_ephemeris_1044_decodes_all_fields() -> TestResult {
    let mut writer = BitWriter::new();
    writer.write_u(1044, 12);
    writer.write_u(9, 4);
    writer.write_u(40000, 16);
    writer.write_s(-30, 8);
    writer.write_s(-12345, 16);
    writer.write_s(-1_234_567, 22);
    writer.write_u(200, 8);
    writer.write_s(-12345, 16);
    writer.write_s(12345, 16);
    writer.write_s(-1_234_567_890, 32);
    writer.write_s(-12345, 16);
    writer.write_u(0x1234_5678, 32);
    writer.write_s(12345, 16);
    writer.write_u(0x0ABC_DEF0, 32);
    writer.write_u(40000, 16);
    writer.write_s(-20000, 16);
    writer.write_s(1_234_567_890, 32);
    writer.write_s(20000, 16);
    writer.write_s(-987_654_321, 32);
    writer.write_s(30000, 16);
    writer.write_s(765_432_109, 32);
    writer.write_s(-1_234_567, 24);
    writer.write_s(-2345, 14);
    writer.write_u(2, 2);
    writer.write_u(800, 10);
    writer.write_u(8, 4);
    writer.write_u(33, 6);
    writer.write_s(-77, 8);
    writer.write_u(555, 10);
    writer.write_u(1, 1);
    let payload = writer.finish();
    assert_eq!(payload.len(), 61);
    let raw = wrap(&payload);
    let message = decode(&raw)?;
    let eph = variant!(message, QzssEphemeris);
    assert_eq!(eph.message_type, 1044);
    assert_eq!(eph.satellite_id, 9);
    assert_eq!(eph.prn, 201);
    assert_eq!(eph.toc_raw, 40000);
    assert!(close(eph.toc_s, 40000.0 * 16.0));
    assert_eq!(eph.af2_raw, -30);
    assert!(close(eph.af2_s_s2, scaled(-30, P2_M55)));
    assert_eq!(eph.af1_raw, -12345);
    assert!(close(eph.af1_s_s, scaled(-12345, P2_M43)));
    assert_eq!(eph.af0_raw, -1_234_567);
    assert!(close(eph.af0_s, scaled(-1_234_567, P2_M31)));
    assert_eq!(eph.iode, 200);
    assert_eq!(eph.crs_raw, -12345);
    assert!(close(eph.crs_m, scaled(-12345, P2_M5)));
    assert_eq!(eph.delta_n_raw, 12345);
    assert!(close(eph.delta_n_rad_s, semicircles(12345, P2_M43)));
    assert_eq!(eph.m0_raw, -1_234_567_890);
    assert!(close(eph.m0_rad, semicircles(-1_234_567_890, P2_M31)));
    assert_eq!(eph.cuc_raw, -12345);
    assert!(close(eph.cuc_rad, scaled(-12345, P2_M29)));
    assert_eq!(eph.eccentricity_raw, 0x1234_5678);
    assert!(close(eph.eccentricity, scaled(0x1234_5678, P2_M33)));
    assert_eq!(eph.cus_raw, 12345);
    assert!(close(eph.cus_rad, scaled(12345, P2_M29)));
    assert_eq!(eph.sqrt_a_raw, 0x0ABC_DEF0);
    assert!(close(eph.sqrt_a_sqrt_m, scaled(0x0ABC_DEF0, P2_M19)));
    assert_eq!(eph.toe_raw, 40000);
    assert!(close(eph.toe_s, 40000.0 * 16.0));
    assert_eq!(eph.cic_raw, -20000);
    assert!(close(eph.cic_rad, scaled(-20000, P2_M29)));
    assert_eq!(eph.omega0_raw, 1_234_567_890);
    assert!(close(eph.omega0_rad, semicircles(1_234_567_890, P2_M31)));
    assert_eq!(eph.cis_raw, 20000);
    assert!(close(eph.cis_rad, scaled(20000, P2_M29)));
    assert_eq!(eph.i0_raw, -987_654_321);
    assert!(close(eph.i0_rad, semicircles(-987_654_321, P2_M31)));
    assert_eq!(eph.crc_raw, 30000);
    assert!(close(eph.crc_m, scaled(30000, P2_M5)));
    assert_eq!(eph.omega_raw, 765_432_109);
    assert!(close(eph.omega_rad, semicircles(765_432_109, P2_M31)));
    assert_eq!(eph.omega_dot_raw, -1_234_567);
    assert!(close(eph.omega_dot_rad_s, semicircles(-1_234_567, P2_M43)));
    assert_eq!(eph.idot_raw, -2345);
    assert!(close(eph.idot_rad_s, semicircles(-2345, P2_M43)));
    assert_eq!(eph.code_on_l2, 2);
    assert_eq!(eph.week_number, 800);
    assert_eq!(eph.ura, 8);
    assert_eq!(eph.sv_health, 33);
    assert_eq!(eph.tgd_raw, -77);
    assert!(close(eph.tgd_s, scaled(-77, P2_M31)));
    assert_eq!(eph.iodc, 555);
    assert!(eph.fit_interval);
    check_views(&message, &raw, 1044, &payload)?;

    let short = wrap(payload.get(..60).unwrap_or(&[]));
    assert_eq!(
        decode_rtcm(&short),
        Err(Error::LengthMismatch {
            protocol: Protocol::Rtcm,
            expected: 61,
            actual: 60,
        })
    );
    let mut longer_payload = payload.clone();
    longer_payload.push(0);
    let longer = wrap(&longer_payload);
    assert_eq!(
        decode_rtcm(&longer),
        Err(Error::LengthMismatch {
            protocol: Protocol::Rtcm,
            expected: 61,
            actual: 62,
        })
    );
    Ok(())
}

#[test]
fn galileo_fnav_ephemeris_1045_decodes_all_fields() -> TestResult {
    let mut writer = BitWriter::new();
    writer.write_u(1045, 12);
    writer.write_u(5, 6);
    writer.write_u(1000, 12);
    writer.write_u(700, 10);
    writer.write_u(123, 8);
    writer.write_s(-1234, 14);
    writer.write_u(12345, 14);
    writer.write_s(-20, 6);
    writer.write_s(-123_456, 21);
    writer.write_s(-123_456_789, 31);
    writer.write_s(-12345, 16);
    writer.write_s(23456, 16);
    writer.write_s(-1_234_567_890, 32);
    writer.write_s(-12345, 16);
    writer.write_u(0x1234_5678, 32);
    writer.write_s(12345, 16);
    writer.write_u(0x0ABC_DEF0, 32);
    writer.write_u(12345, 14);
    writer.write_s(-20000, 16);
    writer.write_s(1_234_567_890, 32);
    writer.write_s(20000, 16);
    writer.write_s(-987_654_321, 32);
    writer.write_s(30000, 16);
    writer.write_s(765_432_109, 32);
    writer.write_s(-1_234_567, 24);
    writer.write_s(-321, 10);
    writer.write_u(2, 2);
    writer.write_u(1, 1);
    writer.write_u(0, 7);
    let payload = writer.finish();
    assert_eq!(payload.len(), 62);
    let raw = wrap(&payload);
    let message = decode(&raw)?;
    let eph = variant!(message, GalileoFnavEphemeris);
    assert_eq!(eph.message_type, 1045);
    assert_eq!(eph.satellite_id, 5);
    assert_eq!(eph.week_number, 1000);
    assert_eq!(eph.iod_nav, 700);
    assert_eq!(eph.sisa, 123);
    assert_eq!(eph.idot_raw, -1234);
    assert!(close(eph.idot_rad_s, semicircles(-1234, P2_M43)));
    assert_eq!(eph.toc_raw, 12345);
    assert!(close(eph.toc_s, 12345.0 * 60.0));
    assert_eq!(eph.af2_raw, -20);
    assert!(close(eph.af2_s_s2, scaled(-20, P2_M59)));
    assert_eq!(eph.af1_raw, -123_456);
    assert!(close(eph.af1_s_s, scaled(-123_456, P2_M46)));
    assert_eq!(eph.af0_raw, -123_456_789);
    assert!(close(eph.af0_s, scaled(-123_456_789, P2_M34)));
    assert_eq!(eph.crs_raw, -12345);
    assert!(close(eph.crs_m, scaled(-12345, P2_M5)));
    assert_eq!(eph.delta_n_raw, 23456);
    assert!(close(eph.delta_n_rad_s, semicircles(23456, P2_M43)));
    assert_eq!(eph.m0_raw, -1_234_567_890);
    assert!(close(eph.m0_rad, semicircles(-1_234_567_890, P2_M31)));
    assert_eq!(eph.cuc_raw, -12345);
    assert!(close(eph.cuc_rad, scaled(-12345, P2_M29)));
    assert_eq!(eph.eccentricity_raw, 0x1234_5678);
    assert!(close(eph.eccentricity, scaled(0x1234_5678, P2_M33)));
    assert_eq!(eph.cus_raw, 12345);
    assert!(close(eph.cus_rad, scaled(12345, P2_M29)));
    assert_eq!(eph.sqrt_a_raw, 0x0ABC_DEF0);
    assert!(close(eph.sqrt_a_sqrt_m, scaled(0x0ABC_DEF0, P2_M19)));
    assert_eq!(eph.toe_raw, 12345);
    assert!(close(eph.toe_s, 12345.0 * 60.0));
    assert_eq!(eph.cic_raw, -20000);
    assert!(close(eph.cic_rad, scaled(-20000, P2_M29)));
    assert_eq!(eph.omega0_raw, 1_234_567_890);
    assert!(close(eph.omega0_rad, semicircles(1_234_567_890, P2_M31)));
    assert_eq!(eph.cis_raw, 20000);
    assert!(close(eph.cis_rad, scaled(20000, P2_M29)));
    assert_eq!(eph.i0_raw, -987_654_321);
    assert!(close(eph.i0_rad, semicircles(-987_654_321, P2_M31)));
    assert_eq!(eph.crc_raw, 30000);
    assert!(close(eph.crc_m, scaled(30000, P2_M5)));
    assert_eq!(eph.omega_raw, 765_432_109);
    assert!(close(eph.omega_rad, semicircles(765_432_109, P2_M31)));
    assert_eq!(eph.omega_dot_raw, -1_234_567);
    assert!(close(eph.omega_dot_rad_s, semicircles(-1_234_567, P2_M43)));
    assert_eq!(eph.bgd_e1_e5a_raw, -321);
    assert!(close(eph.bgd_e1_e5a_s, scaled(-321, P2_M32)));
    assert_eq!(eph.e5a_signal_health, 2);
    assert_eq!(eph.e5a_data_validity, 1);
    check_views(&message, &raw, 1045, &payload)?;

    let short = wrap(payload.get(..61).unwrap_or(&[]));
    assert_eq!(
        decode_rtcm(&short),
        Err(Error::LengthMismatch {
            protocol: Protocol::Rtcm,
            expected: 62,
            actual: 61,
        })
    );
    let mut longer_payload = payload.clone();
    longer_payload.push(0);
    let longer = wrap(&longer_payload);
    assert_eq!(
        decode_rtcm(&longer),
        Err(Error::LengthMismatch {
            protocol: Protocol::Rtcm,
            expected: 62,
            actual: 63,
        })
    );
    Ok(())
}

#[test]
fn galileo_inav_ephemeris_1046_decodes_all_fields() -> TestResult {
    let mut writer = BitWriter::new();
    writer.write_u(1046, 12);
    writer.write_u(6, 6);
    writer.write_u(1001, 12);
    writer.write_u(701, 10);
    writer.write_u(124, 8);
    writer.write_s(-1235, 14);
    writer.write_u(12346, 14);
    writer.write_s(-21, 6);
    writer.write_s(-123_457, 21);
    writer.write_s(-123_456_790, 31);
    writer.write_s(-12346, 16);
    writer.write_s(23457, 16);
    writer.write_s(-1_234_567_891, 32);
    writer.write_s(-12346, 16);
    writer.write_u(0x1234_5679, 32);
    writer.write_s(12346, 16);
    writer.write_u(0x0ABC_DEF1, 32);
    writer.write_u(12346, 14);
    writer.write_s(-20001, 16);
    writer.write_s(1_234_567_891, 32);
    writer.write_s(20001, 16);
    writer.write_s(-987_654_322, 32);
    writer.write_s(30001, 16);
    writer.write_s(765_432_110, 32);
    writer.write_s(-1_234_568, 24);
    writer.write_s(-322, 10);
    writer.write_s(322, 10);
    writer.write_u(1, 2);
    writer.write_u(1, 1);
    writer.write_u(2, 2);
    writer.write_u(0, 1);
    writer.write_u(0, 2);
    let payload = writer.finish();
    assert_eq!(payload.len(), 63);
    let raw = wrap(&payload);
    let message = decode(&raw)?;
    let eph = variant!(message, GalileoInavEphemeris);
    assert_eq!(eph.message_type, 1046);
    assert_eq!(eph.satellite_id, 6);
    assert_eq!(eph.week_number, 1001);
    assert_eq!(eph.iod_nav, 701);
    assert_eq!(eph.sisa, 124);
    assert_eq!(eph.idot_raw, -1235);
    assert!(close(eph.idot_rad_s, semicircles(-1235, P2_M43)));
    assert_eq!(eph.toc_raw, 12346);
    assert!(close(eph.toc_s, 12346.0 * 60.0));
    assert_eq!(eph.af2_raw, -21);
    assert!(close(eph.af2_s_s2, scaled(-21, P2_M59)));
    assert_eq!(eph.af1_raw, -123_457);
    assert!(close(eph.af1_s_s, scaled(-123_457, P2_M46)));
    assert_eq!(eph.af0_raw, -123_456_790);
    assert!(close(eph.af0_s, scaled(-123_456_790, P2_M34)));
    assert_eq!(eph.crs_raw, -12346);
    assert!(close(eph.crs_m, scaled(-12346, P2_M5)));
    assert_eq!(eph.delta_n_raw, 23457);
    assert!(close(eph.delta_n_rad_s, semicircles(23457, P2_M43)));
    assert_eq!(eph.m0_raw, -1_234_567_891);
    assert!(close(eph.m0_rad, semicircles(-1_234_567_891, P2_M31)));
    assert_eq!(eph.cuc_raw, -12346);
    assert!(close(eph.cuc_rad, scaled(-12346, P2_M29)));
    assert_eq!(eph.eccentricity_raw, 0x1234_5679);
    assert!(close(eph.eccentricity, scaled(0x1234_5679, P2_M33)));
    assert_eq!(eph.cus_raw, 12346);
    assert!(close(eph.cus_rad, scaled(12346, P2_M29)));
    assert_eq!(eph.sqrt_a_raw, 0x0ABC_DEF1);
    assert!(close(eph.sqrt_a_sqrt_m, scaled(0x0ABC_DEF1, P2_M19)));
    assert_eq!(eph.toe_raw, 12346);
    assert!(close(eph.toe_s, 12346.0 * 60.0));
    assert_eq!(eph.cic_raw, -20001);
    assert!(close(eph.cic_rad, scaled(-20001, P2_M29)));
    assert_eq!(eph.omega0_raw, 1_234_567_891);
    assert!(close(eph.omega0_rad, semicircles(1_234_567_891, P2_M31)));
    assert_eq!(eph.cis_raw, 20001);
    assert!(close(eph.cis_rad, scaled(20001, P2_M29)));
    assert_eq!(eph.i0_raw, -987_654_322);
    assert!(close(eph.i0_rad, semicircles(-987_654_322, P2_M31)));
    assert_eq!(eph.crc_raw, 30001);
    assert!(close(eph.crc_m, scaled(30001, P2_M5)));
    assert_eq!(eph.omega_raw, 765_432_110);
    assert!(close(eph.omega_rad, semicircles(765_432_110, P2_M31)));
    assert_eq!(eph.omega_dot_raw, -1_234_568);
    assert!(close(eph.omega_dot_rad_s, semicircles(-1_234_568, P2_M43)));
    assert_eq!(eph.bgd_e1_e5a_raw, -322);
    assert!(close(eph.bgd_e1_e5a_s, scaled(-322, P2_M32)));
    assert_eq!(eph.bgd_e5b_e1_raw, 322);
    assert!(close(eph.bgd_e5b_e1_s, scaled(322, P2_M32)));
    assert_eq!(eph.e5b_signal_health, 1);
    assert_eq!(eph.e5b_data_validity, 1);
    assert_eq!(eph.e1b_signal_health, 2);
    assert_eq!(eph.e1b_data_validity, 0);
    check_views(&message, &raw, 1046, &payload)?;

    let short = wrap(payload.get(..62).unwrap_or(&[]));
    assert_eq!(
        decode_rtcm(&short),
        Err(Error::LengthMismatch {
            protocol: Protocol::Rtcm,
            expected: 63,
            actual: 62,
        })
    );
    let mut longer_payload = payload.clone();
    longer_payload.push(0);
    let longer = wrap(&longer_payload);
    assert_eq!(
        decode_rtcm(&longer),
        Err(Error::LengthMismatch {
            protocol: Protocol::Rtcm,
            expected: 63,
            actual: 64,
        })
    );
    Ok(())
}

#[test]
fn msm4_worked_example_1074_decodes() -> TestResult {
    let raw = FRAME_1074_KALMIX;
    let message = decode(&raw)?;
    let msm = variant!(message, Msm);
    assert_eq!(msm.message_type, 1074);
    assert_eq!(msm.constellation, RtcmConstellation::Gps);
    assert_eq!(msm.msm_type, MsmType::Msm4);
    assert_eq!(msm.reference_station_id, 42);
    assert_eq!(msm.epoch_time_raw, 345_000_000);
    assert_eq!(msm.epoch_time_ms, 345_000_000);
    assert_eq!(msm.glonass_day_of_week(), None);
    assert_eq!(msm.glonass_ms_of_day(), None);
    assert!(!msm.multiple_message);
    assert_eq!(msm.issue_of_data_station, 0);
    assert_eq!(msm.clock_steering_indicator, 0);
    assert_eq!(msm.external_clock_indicator, 0);
    assert!(!msm.divergence_free_smoothing);
    assert_eq!(msm.smoothing_interval, 0);
    assert_eq!(msm.satellite_mask, 0x2410_0000_0000_0000);
    assert_eq!(msm.signal_mask, 0x4000_8000);
    assert_eq!(msm.cell_mask, 0b111011);
    assert_eq!(msm.satellite_count(), 3);
    assert_eq!(msm.signal_count(), 2);
    assert_eq!(msm.cell_count(), 5);
    assert_eq!(msm.cell_mask_bits(), 6);

    assert_eq!(msm.satellite_id(0), Some(3));
    assert_eq!(msm.satellite_id(1), Some(6));
    assert_eq!(msm.satellite_id(2), Some(12));
    assert_eq!(msm.satellite_id(3), None);
    assert_eq!(msm.signal_id(0), Some(2));
    assert_eq!(msm.signal_id(1), Some(17));
    assert_eq!(msm.signal_id(2), None);

    let expected_satellites = [
        (3u8, 70u8, 512u16, 70.5f64),
        (6, 71, 256, 71.25),
        (12, 72, 768, 72.75),
    ];
    for (index, (id, integer, modulo_raw, range_ms)) in expected_satellites.into_iter().enumerate()
    {
        let satellite = msm.satellite(index).ok_or("missing satellite")?;
        assert_eq!(satellite.satellite_id, id);
        assert_eq!(satellite.rough_range_integer_ms, integer);
        assert_eq!(satellite.rough_range_modulo_raw, modulo_raw);
        assert!(close(
            satellite.rough_range_modulo_ms,
            f64::from(modulo_raw) * P2_M10
        ));
        assert!(
            satellite
                .rough_range_ms
                .is_some_and(|value| close(value, range_ms))
        );
        assert_eq!(satellite.extended_info, None);
        assert_eq!(satellite.rough_phase_range_rate_mps, None);
    }
    assert!(msm.satellite(3).is_none());

    let expected_cells = [
        (
            0usize, 0usize, 3u8, 2u8, 1000i32, 20000i32, 6u16, false, 45u16,
        ),
        (0, 1, 3, 17, -2000, -30000, 7, false, 43),
        (1, 0, 6, 2, 0, 10000, 8, true, 40),
        (2, 0, 12, 2, 500, 25000, 9, false, 47),
        (2, 1, 12, 17, -750, -15000, 10, false, 42),
    ];
    for (index, (sat_index, sig_index, sat_id, sig_id, pr_raw, phase_raw, lock, half, cnr)) in
        expected_cells.into_iter().enumerate()
    {
        let cell = msm.cell(index).ok_or("missing cell")?;
        assert_eq!(cell.satellite_index, sat_index);
        assert_eq!(cell.signal_index, sig_index);
        assert_eq!(cell.satellite_id, sat_id);
        assert_eq!(cell.signal_id, sig_id);
        assert_eq!(cell.fine_pseudorange_raw, pr_raw);
        assert!(close(cell.fine_pseudorange_ms, f64::from(pr_raw) * P2_M24));
        assert_eq!(cell.fine_phase_range_raw, phase_raw);
        assert!(close(
            cell.fine_phase_range_ms,
            f64::from(phase_raw) * P2_M29
        ));
        assert_eq!(cell.lock_time_indicator, lock);
        assert_eq!(cell.half_cycle_ambiguity, half);
        assert_eq!(cell.cnr_raw, cnr);
        assert!(close(cell.cnr_db_hz, f64::from(cnr)));
        assert_eq!(cell.fine_phase_range_rate_raw, None);
        assert_eq!(cell.fine_phase_range_rate_mps, None);
    }
    assert!(msm.cell(5).is_none());
    check_views(&message, &raw, 1074, raw.get(3..62).unwrap_or(&[]))?;
    Ok(())
}

#[test]
fn msm7_example_1077_decodes() -> TestResult {
    let raw = FRAME_1077_GNSSWIRE;
    let message = decode(&raw)?;
    let msm = variant!(message, Msm);
    assert_eq!(msm.message_type, 1077);
    assert_eq!(msm.constellation, RtcmConstellation::Gps);
    assert_eq!(msm.msm_type, MsmType::Msm7);
    assert_eq!(msm.reference_station_id, 2003);
    assert_eq!(msm.epoch_time_raw, 345_600_000);
    assert_eq!(msm.epoch_time_ms, 345_600_000);
    assert!(!msm.multiple_message);
    assert_eq!(msm.satellite_mask, 0x8010_0000_0000_0000);
    assert_eq!(msm.signal_mask, 0x4000_0000);
    assert_eq!(msm.satellite_count(), 2);
    assert_eq!(msm.signal_count(), 1);
    assert_eq!(msm.cell_count(), 2);
    assert_eq!(msm.cell_mask, 0b11);
    assert_eq!(msm.satellite_id(0), Some(1));
    assert_eq!(msm.satellite_id(1), Some(12));
    assert_eq!(msm.signal_id(0), Some(2));

    let first_satellite = msm.satellite(0).ok_or("missing satellite")?;
    assert_eq!(first_satellite.satellite_id, 1);
    assert_eq!(first_satellite.rough_range_integer_ms, 70);
    assert_eq!(first_satellite.rough_range_modulo_raw, 512);
    assert!(
        first_satellite
            .rough_range_ms
            .is_some_and(|value| close(value, 70.5))
    );
    assert_eq!(first_satellite.extended_info, Some(0));
    assert_eq!(first_satellite.rough_phase_range_rate_mps, Some(-312));
    let second_satellite = msm.satellite(1).ok_or("missing satellite")?;
    assert_eq!(second_satellite.satellite_id, 12);
    assert_eq!(second_satellite.rough_range_integer_ms, 76);
    assert_eq!(second_satellite.rough_range_modulo_raw, 100);
    assert!(
        second_satellite
            .rough_range_ms
            .is_some_and(|value| close(value, 76.097_656_25))
    );
    assert_eq!(second_satellite.extended_info, Some(0));
    assert_eq!(second_satellite.rough_phase_range_rate_mps, Some(410));

    let first_cell = msm.cell(0).ok_or("missing cell")?;
    assert_eq!(first_cell.satellite_index, 0);
    assert_eq!(first_cell.signal_index, 0);
    assert_eq!(first_cell.satellite_id, 1);
    assert_eq!(first_cell.signal_id, 2);
    assert_eq!(first_cell.fine_pseudorange_raw, -12345);
    assert!(close(
        first_cell.fine_pseudorange_ms,
        scaled(-12345, P2_M29)
    ));
    assert_eq!(first_cell.fine_phase_range_raw, 1_234_567);
    assert!(close(
        first_cell.fine_phase_range_ms,
        scaled(1_234_567, P2_M31)
    ));
    assert_eq!(first_cell.lock_time_indicator, 704);
    assert!(!first_cell.half_cycle_ambiguity);
    assert_eq!(first_cell.cnr_raw, 720);
    assert!(close(first_cell.cnr_db_hz, 45.0));
    assert_eq!(first_cell.fine_phase_range_rate_raw, Some(-4321));
    assert!(close(
        first_cell.fine_phase_range_rate_mps.unwrap_or(0.0),
        -0.4321
    ));

    let second_cell = msm.cell(1).ok_or("missing cell")?;
    assert_eq!(second_cell.satellite_index, 1);
    assert_eq!(second_cell.signal_index, 0);
    assert_eq!(second_cell.satellite_id, 12);
    assert_eq!(second_cell.signal_id, 2);
    assert_eq!(second_cell.fine_pseudorange_raw, 2222);
    assert!(close(second_cell.fine_pseudorange_ms, scaled(2222, P2_M29)));
    assert_eq!(second_cell.fine_phase_range_raw, -55);
    assert!(close(second_cell.fine_phase_range_ms, scaled(-55, P2_M31)));
    assert_eq!(second_cell.lock_time_indicator, 704);
    assert!(!second_cell.half_cycle_ambiguity);
    assert_eq!(second_cell.cnr_raw, 650);
    assert!(close(second_cell.cnr_db_hz, 40.625));
    assert_eq!(second_cell.fine_phase_range_rate_raw, Some(1000));
    assert!(close(
        second_cell.fine_phase_range_rate_mps.unwrap_or(0.0),
        0.1
    ));
    assert!(msm.cell(2).is_none());
    check_views(&message, &raw, 1077, raw.get(3..54).unwrap_or(&[]))?;
    Ok(())
}

#[test]
fn msm7_worked_example_with_five_cells_decodes() -> TestResult {
    // Kalmix AN-002 constructed MSM7 frame: 86-byte payload, 92-byte frame,
    // CRC-24Q 0xBA2464.
    const FRAME_1077_KALMIX: [u8; 92] = [
        0xD3, 0x00, 0x56, 0x43, 0x50, 0x2A, 0x52, 0x41, 0x21, 0x00, 0x00, 0x00, 0x12, 0x08, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x20, 0x00, 0x40, 0x00, 0x76, 0x8C, 0x8E, 0x90, 0x00, 0x10,
        0x02, 0x01, 0x80, 0x7C, 0xE0, 0x03, 0x20, 0x1F, 0x40, 0x4E, 0x21, 0xF6, 0x3C, 0x00, 0x00,
        0x00, 0x02, 0x71, 0x1F, 0xC5, 0x68, 0x06, 0x1A, 0x81, 0xF6, 0xD8, 0x40, 0x03, 0x0D, 0x40,
        0x07, 0xA1, 0x21, 0xFB, 0x6C, 0x20, 0x32, 0x12, 0xC6, 0x41, 0xF4, 0x96, 0x12, 0xD0, 0xAC,
        0x28, 0x0B, 0xC2, 0xA0, 0x00, 0xC9, 0xFC, 0xE0, 0x00, 0x00, 0x03, 0x2F, 0xF6, 0xA0, 0xBA,
        0x24, 0x64,
    ];
    let message = decode(&FRAME_1077_KALMIX)?;
    let msm = variant!(message, Msm);
    assert_eq!(msm.message_type, 1077);
    assert_eq!(msm.constellation, RtcmConstellation::Gps);
    assert_eq!(msm.msm_type, MsmType::Msm7);
    assert_eq!(msm.reference_station_id, 42);
    assert_eq!(msm.epoch_time_raw, 345_000_000);
    assert_eq!(msm.epoch_time_ms, 345_000_000);
    assert_eq!(msm.satellite_mask, 0x2410_0000_0000_0000);
    assert_eq!(msm.signal_mask, 0x4000_8000);
    assert_eq!(msm.cell_mask, 0b111011);
    assert_eq!(msm.cell_count(), 5);
    assert_eq!(msm.satellite_id(0), Some(3));
    assert_eq!(msm.satellite_id(1), Some(6));
    assert_eq!(msm.satellite_id(2), Some(12));
    assert_eq!(msm.signal_id(0), Some(2));
    assert_eq!(msm.signal_id(1), Some(17));

    let expected_satellites = [
        (3u8, 70u8, 512u16, -400i16),
        (6, 71, 256, 100),
        (12, 72, 768, 250),
    ];
    for (index, (id, integer, modulo_raw, rate)) in expected_satellites.into_iter().enumerate() {
        let satellite = msm.satellite(index).ok_or("missing satellite")?;
        assert_eq!(satellite.satellite_id, id);
        assert_eq!(satellite.rough_range_integer_ms, integer);
        assert_eq!(satellite.rough_range_modulo_raw, modulo_raw);
        assert_eq!(satellite.extended_info, Some(0));
        assert_eq!(satellite.rough_phase_range_rate_mps, Some(rate));
    }

    let expected_cells = [
        (10000i32, 200_000i32, 100u16, false, 720u16, 100i16),
        (-20000, -300_000, 150, false, 688, -200),
        (0, 100_000, 200, true, 640, 0),
        (5000, 250_000, 250, false, 752, 50),
        (-7500, -150_000, 300, false, 672, -75),
    ];
    for (index, (pr, phase, lock, half, cnr, rate)) in expected_cells.into_iter().enumerate() {
        let cell = msm.cell(index).ok_or("missing cell")?;
        assert_eq!(cell.fine_pseudorange_raw, pr);
        assert_eq!(cell.fine_phase_range_raw, phase);
        assert_eq!(cell.lock_time_indicator, lock);
        assert_eq!(cell.half_cycle_ambiguity, half);
        assert_eq!(cell.cnr_raw, cnr);
        assert_eq!(cell.fine_phase_range_rate_raw, Some(rate));
    }
    assert_eq!(msm.cell(0).map(|cell| cell.satellite_id), Some(3));
    assert_eq!(msm.cell(1).map(|cell| cell.satellite_id), Some(3));
    assert_eq!(msm.cell(2).map(|cell| cell.satellite_id), Some(6));
    assert_eq!(msm.cell(3).map(|cell| cell.satellite_id), Some(12));
    assert_eq!(msm.cell(3).map(|cell| cell.signal_id), Some(2));
    assert_eq!(msm.cell(4).map(|cell| cell.signal_id), Some(17));
    Ok(())
}

/// MSM layouts accepted by the shared decoder: message number, constellation,
/// and MSM layout.
const MSM_TYPES: [(u16, RtcmConstellation, MsmType); 21] = [
    (1074, RtcmConstellation::Gps, MsmType::Msm4),
    (1075, RtcmConstellation::Gps, MsmType::Msm5),
    (1077, RtcmConstellation::Gps, MsmType::Msm7),
    (1084, RtcmConstellation::Glonass, MsmType::Msm4),
    (1085, RtcmConstellation::Glonass, MsmType::Msm5),
    (1087, RtcmConstellation::Glonass, MsmType::Msm7),
    (1094, RtcmConstellation::Galileo, MsmType::Msm4),
    (1095, RtcmConstellation::Galileo, MsmType::Msm5),
    (1097, RtcmConstellation::Galileo, MsmType::Msm7),
    (1104, RtcmConstellation::Sbas, MsmType::Msm4),
    (1105, RtcmConstellation::Sbas, MsmType::Msm5),
    (1107, RtcmConstellation::Sbas, MsmType::Msm7),
    (1114, RtcmConstellation::Qzss, MsmType::Msm4),
    (1115, RtcmConstellation::Qzss, MsmType::Msm5),
    (1117, RtcmConstellation::Qzss, MsmType::Msm7),
    (1124, RtcmConstellation::BeiDou, MsmType::Msm4),
    (1125, RtcmConstellation::BeiDou, MsmType::Msm5),
    (1127, RtcmConstellation::BeiDou, MsmType::Msm7),
    (1134, RtcmConstellation::Navic, MsmType::Msm4),
    (1135, RtcmConstellation::Navic, MsmType::Msm5),
    (1137, RtcmConstellation::Navic, MsmType::Msm7),
];

/// Builds a synthetic MSM frame: satellites 3 and 7, signals 2 and 5, and
/// cells `(3,2)`, `(7,2)`, `(7,5)`.
fn build_msm(message_type: u16, msm_type: MsmType) -> Vec<u8> {
    let mut writer = BitWriter::new();
    writer.write_u(u64::from(message_type), 12);
    writer.write_u(77, 12);
    writer.write_u(123_456_789, 30);
    writer.write_u(1, 1);
    writer.write_u(5, 3);
    writer.write_u(0, 7);
    writer.write_u(2, 2);
    writer.write_u(1, 2);
    writer.write_u(1, 1);
    writer.write_u(6, 3);
    let satellite_mask: u64 = (1u64 << 61) | (1u64 << 57);
    writer.write_u(satellite_mask, 64);
    let signal_mask: u32 = (1u32 << 30) | (1u32 << 27);
    writer.write_u(u64::from(signal_mask), 32);
    writer.write_u(0b1011, 4);

    for value in [10u64, 20] {
        writer.write_u(value, 8);
    }
    if msm_type != MsmType::Msm4 {
        for value in [3u64, 4] {
            writer.write_u(value, 4);
        }
    }
    for value in [512u64, 256] {
        writer.write_u(value, 10);
    }
    if msm_type != MsmType::Msm4 {
        for value in [-5i64, 6] {
            writer.write_s(value, 14);
        }
    }
    match msm_type {
        MsmType::Msm4 | MsmType::Msm5 => {
            for value in [100i64, -200, 300] {
                writer.write_s(value, 15);
            }
            for value in [1000i64, -2000, 3000] {
                writer.write_s(value, 22);
            }
            for value in [1u64, 2, 3] {
                writer.write_u(value, 4);
            }
            for value in [0u64, 1, 0] {
                writer.write_u(value, 1);
            }
            for value in [40u64, 41, 42] {
                writer.write_u(value, 6);
            }
            if msm_type == MsmType::Msm5 {
                for value in [10i64, -20, 30] {
                    writer.write_s(value, 15);
                }
            }
        }
        MsmType::Msm7 => {
            for value in [100i64, -200, 300] {
                writer.write_s(value, 20);
            }
            for value in [1000i64, -2000, 3000] {
                writer.write_s(value, 24);
            }
            for value in [10u64, 20, 30] {
                writer.write_u(value, 10);
            }
            for value in [0u64, 1, 0] {
                writer.write_u(value, 1);
            }
            for value in [400u64, 410, 420] {
                writer.write_u(value, 10);
            }
            for value in [10i64, -20, 30] {
                writer.write_s(value, 15);
            }
        }
        _ => {}
    }
    let payload = writer.finish();
    wrap(&payload)
}

#[test]
fn every_msm_message_type_decodes_through_the_shared_decoder() -> TestResult {
    for (message_type, constellation, msm_type) in MSM_TYPES {
        let raw = build_msm(message_type, msm_type);
        let message = decode(&raw)?;
        let msm = variant!(message, Msm);
        assert_eq!(msm.message_type, message_type);
        assert_eq!(msm.constellation, constellation);
        assert_eq!(msm.msm_type, msm_type);
        assert_eq!(msm.reference_station_id, 77);
        assert_eq!(msm.epoch_time_raw, 123_456_789);
        assert_eq!(msm.epoch_time_ms, 123_456_789);
        assert!(msm.multiple_message);
        assert_eq!(msm.issue_of_data_station, 5);
        assert_eq!(msm.clock_steering_indicator, 2);
        assert_eq!(msm.external_clock_indicator, 1);
        assert!(msm.divergence_free_smoothing);
        assert_eq!(msm.smoothing_interval, 6);
        assert_eq!(msm.satellite_mask, (1u64 << 61) | (1u64 << 57));
        assert_eq!(msm.signal_mask, (1u32 << 30) | (1u32 << 27));
        assert_eq!(msm.cell_mask, 0b1011);
        assert_eq!(msm.satellite_count(), 2);
        assert_eq!(msm.signal_count(), 2);
        assert_eq!(msm.cell_count(), 3);
        assert_eq!(msm.satellite_id(0), Some(3));
        assert_eq!(msm.satellite_id(1), Some(7));
        assert_eq!(msm.signal_id(0), Some(2));
        assert_eq!(msm.signal_id(1), Some(5));
        assert_eq!(msm.satellite_id(2), None);
        assert_eq!(msm.signal_id(2), None);

        let first_satellite = msm.satellite(0).ok_or("missing satellite")?;
        assert_eq!(first_satellite.satellite_id, 3);
        assert_eq!(first_satellite.rough_range_integer_ms, 10);
        assert_eq!(first_satellite.rough_range_modulo_raw, 512);
        assert!(
            first_satellite
                .rough_range_ms
                .is_some_and(|value| close(value, 10.5))
        );
        let expected_ext = if msm_type == MsmType::Msm4 {
            None
        } else {
            Some(3)
        };
        let expected_rate = if msm_type == MsmType::Msm4 {
            None
        } else {
            Some(-5)
        };
        assert_eq!(first_satellite.extended_info, expected_ext);
        assert_eq!(first_satellite.rough_phase_range_rate_mps, expected_rate);
        let second_satellite = msm.satellite(1).ok_or("missing satellite")?;
        assert_eq!(second_satellite.satellite_id, 7);
        assert_eq!(second_satellite.rough_range_integer_ms, 20);
        assert_eq!(second_satellite.rough_range_modulo_raw, 256);
        assert!(
            second_satellite
                .rough_range_ms
                .is_some_and(|value| close(value, 20.25))
        );
        assert_eq!(
            second_satellite.extended_info,
            if msm_type == MsmType::Msm4 {
                None
            } else {
                Some(4)
            }
        );
        assert_eq!(
            second_satellite.rough_phase_range_rate_mps,
            if msm_type == MsmType::Msm4 {
                None
            } else {
                Some(6)
            }
        );
        assert!(msm.satellite(2).is_none());

        let first_cell = msm.cell(0).ok_or("missing cell")?;
        assert_eq!(first_cell.satellite_index, 0);
        assert_eq!(first_cell.signal_index, 0);
        assert_eq!(first_cell.satellite_id, 3);
        assert_eq!(first_cell.signal_id, 2);
        assert_eq!(first_cell.fine_pseudorange_raw, 100);
        let expected_rate = if msm_type == MsmType::Msm7 {
            assert_eq!(first_cell.lock_time_indicator, 10);
            assert!(close(first_cell.fine_pseudorange_ms, scaled(100, P2_M29)));
            assert!(close(first_cell.fine_phase_range_ms, scaled(1000, P2_M31)));
            assert!(close(first_cell.cnr_db_hz, scaled(400, P2_M4)));
            Some(10)
        } else {
            assert_eq!(first_cell.lock_time_indicator, 1);
            assert!(close(first_cell.fine_pseudorange_ms, scaled(100, P2_M24)));
            assert!(close(first_cell.fine_phase_range_ms, scaled(1000, P2_M29)));
            assert!(close(first_cell.cnr_db_hz, 40.0));
            if msm_type == MsmType::Msm5 {
                Some(10)
            } else {
                None
            }
        };
        assert_eq!(first_cell.fine_phase_range_rate_raw, expected_rate);
        assert_eq!(
            first_cell.fine_phase_range_rate_mps,
            expected_rate.map(|raw| scaled(i64::from(raw), 0.0001))
        );
        assert!(!first_cell.half_cycle_ambiguity);
        assert_eq!(
            first_cell.cnr_raw,
            if msm_type == MsmType::Msm7 { 400 } else { 40 }
        );

        let second_cell = msm.cell(1).ok_or("missing cell")?;
        assert_eq!(second_cell.satellite_index, 1);
        assert_eq!(second_cell.signal_index, 0);
        assert_eq!(second_cell.satellite_id, 7);
        assert_eq!(second_cell.signal_id, 2);
        assert_eq!(second_cell.fine_pseudorange_raw, -200);
        assert!(second_cell.half_cycle_ambiguity);
        assert_eq!(
            second_cell.fine_phase_range_rate_raw,
            if msm_type == MsmType::Msm4 {
                None
            } else {
                Some(-20)
            }
        );

        let third_cell = msm.cell(2).ok_or("missing cell")?;
        assert_eq!(third_cell.satellite_index, 1);
        assert_eq!(third_cell.signal_index, 1);
        assert_eq!(third_cell.satellite_id, 7);
        assert_eq!(third_cell.signal_id, 5);
        assert_eq!(third_cell.fine_pseudorange_raw, 300);
        assert!(!third_cell.half_cycle_ambiguity);
        assert_eq!(
            third_cell.fine_phase_range_rate_raw,
            if msm_type == MsmType::Msm4 {
                None
            } else {
                Some(30)
            }
        );
        assert!(msm.cell(3).is_none());

        check_views(
            &message,
            &raw,
            message_type,
            raw.get(3..raw.len().saturating_sub(3)).unwrap_or(&[]),
        )?;
    }
    Ok(())
}

#[test]
fn msm_masks_and_lengths_are_validated() -> TestResult {
    // Shorter than the 22-byte minimum MSM body.
    let raw = wrap(&[0x43, 0x20]);
    assert_eq!(
        decode_rtcm(&raw),
        Err(Error::LengthMismatch {
            protocol: Protocol::Rtcm,
            expected: 22,
            actual: 2,
        })
    );

    // Zero satellites and zero signals: 169 bits, 22 payload bytes.
    let mut writer = BitWriter::new();
    writer.write_u(1074, 12);
    writer.write_u(1, 12);
    writer.write_u(0, 30);
    writer.write_u(0, 1);
    writer.write_u(0, 3);
    writer.write_u(0, 7);
    writer.write_u(0, 2);
    writer.write_u(0, 2);
    writer.write_u(0, 1);
    writer.write_u(0, 3);
    writer.write_u(0, 64);
    writer.write_u(0, 32);
    let payload = writer.finish();
    assert_eq!(payload.len(), 22);
    let raw = wrap(&payload);
    let message = decode(&raw)?;
    let msm = variant!(message, Msm);
    assert_eq!(msm.satellite_count(), 0);
    assert_eq!(msm.signal_count(), 0);
    assert_eq!(msm.cell_count(), 0);
    assert_eq!(msm.cell_mask_bits(), 0);
    assert!(msm.satellite(0).is_none());
    assert!(msm.cell(0).is_none());
    check_views(&message, &raw, 1074, &payload)?;

    // Cell mask wider than 64 bits: 64 satellites times 2 signals.
    let mut writer = BitWriter::new();
    writer.write_u(1074, 12);
    writer.write_u(1, 12);
    writer.write_u(0, 30);
    writer.write_u(0, 1);
    writer.write_u(0, 3);
    writer.write_u(0, 7);
    writer.write_u(0, 2);
    writer.write_u(0, 2);
    writer.write_u(0, 1);
    writer.write_u(0, 3);
    writer.write_u(u64::MAX, 64);
    writer.write_u((1u64 << 31) | (1u64 << 30), 32);
    let payload = writer.finish();
    let raw = wrap(&payload);
    assert_eq!(
        decode_rtcm(&raw),
        Err(Error::MalformedFrame {
            protocol: Protocol::Rtcm,
            offset: 24,
        })
    );

    // MSM4 payload is 45 bytes for the synthetic two-satellite, three-cell
    // message; one byte shorter or longer is a length mismatch.
    let full = build_msm(1074, MsmType::Msm4);
    let payload = full.get(3..full.len().saturating_sub(3)).unwrap_or(&[]);
    assert_eq!(payload.len(), 45);
    let short = wrap(payload.get(..44).unwrap_or(&[]));
    assert_eq!(
        decode_rtcm(&short),
        Err(Error::LengthMismatch {
            protocol: Protocol::Rtcm,
            expected: 45,
            actual: 44,
        })
    );
    let mut longer_payload = payload.to_vec();
    longer_payload.push(0);
    let longer = wrap(&longer_payload);
    assert_eq!(
        decode_rtcm(&longer),
        Err(Error::LengthMismatch {
            protocol: Protocol::Rtcm,
            expected: 45,
            actual: 46,
        })
    );
    Ok(())
}

#[test]
fn unsupported_msm_types_remain_generic_frames() -> TestResult {
    for message_type in [1071u16, 1072, 1073, 1076, 1081, 1086, 1101, 1136] {
        let mut writer = BitWriter::new();
        writer.write_u(u64::from(message_type), 12);
        writer.write_u(0, 12);
        writer.write_u(0, 30);
        let payload = writer.finish();
        let raw = wrap(&payload);
        let message = decode(&raw)?;
        assert!(message.is_unknown());
        assert_eq!(message.message_type(), message_type);
        let RtcmMessage::Unknown(frame) = message else {
            return Err("expected Unknown".to_string());
        };
        assert_eq!(frame.payload, payload.as_slice());
    }
    Ok(())
}

#[test]
fn glonass_msm_epoch_splits_day_and_milliseconds() -> TestResult {
    // DF416 = 2 (day), DF034 = 34_500_000 ms of day.
    let epoch_raw: u32 = (2u32 << 27) | 34_500_000;
    let expected_ms: u64 = 207_300_000;

    let mut writer = BitWriter::new();
    writer.write_u(1084, 12);
    writer.write_u(7, 12);
    writer.write_u(u64::from(epoch_raw), 30);
    writer.write_u(0, 1);
    writer.write_u(0, 3);
    writer.write_u(0, 7);
    writer.write_u(0, 2);
    writer.write_u(0, 2);
    writer.write_u(0, 1);
    writer.write_u(0, 3);
    writer.write_u(0, 64);
    writer.write_u(0, 32);
    let payload = writer.finish();
    assert_eq!(payload.len(), 22);
    let raw = wrap(&payload);
    let message = decode(&raw)?;
    let msm = variant!(message, Msm);
    assert_eq!(msm.message_type, 1084);
    assert_eq!(msm.constellation, RtcmConstellation::Glonass);
    assert_eq!(msm.epoch_time_raw, epoch_raw);
    assert_eq!(msm.epoch_time_ms, expected_ms);
    assert_eq!(msm.glonass_day_of_week(), Some(2));
    assert_eq!(msm.glonass_ms_of_day(), Some(34_500_000));
    check_views(&message, &raw, 1084, &payload)?;

    // The same 30-bit value on a GPS MSM message is plain milliseconds.
    let mut writer = BitWriter::new();
    writer.write_u(1074, 12);
    writer.write_u(7, 12);
    writer.write_u(u64::from(epoch_raw), 30);
    writer.write_u(0, 1);
    writer.write_u(0, 3);
    writer.write_u(0, 7);
    writer.write_u(0, 2);
    writer.write_u(0, 2);
    writer.write_u(0, 1);
    writer.write_u(0, 3);
    writer.write_u(0, 64);
    writer.write_u(0, 32);
    let payload = writer.finish();
    let raw = wrap(&payload);
    let message = decode(&raw)?;
    let msm = variant!(message, Msm);
    assert_eq!(msm.epoch_time_raw, epoch_raw);
    assert_eq!(msm.epoch_time_ms, u64::from(epoch_raw));
    assert_eq!(msm.glonass_day_of_week(), None);
    assert_eq!(msm.glonass_ms_of_day(), None);
    Ok(())
}

const LCG_MULTIPLIER: u64 = 6_364_136_223_846_793_005;
const LCG_INCREMENT: u64 = 1_442_695_040_888_963_407;

fn next_random(state: &mut u64) -> u64 {
    *state = state
        .wrapping_mul(LCG_MULTIPLIER)
        .wrapping_add(LCG_INCREMENT);
    *state
}

#[test]
fn pseudo_random_frames_and_catalog_payloads_are_total() -> TestResult {
    let fixed_catalog: [(u16, usize); 8] = [
        (1005, 19),
        (1006, 21),
        (1019, 61),
        (1020, 45),
        (1042, 64),
        (1044, 61),
        (1045, 62),
        (1046, 63),
    ];
    let lenient = ParserConfig::new()
        .with_checksum_policy(ChecksumPolicy::Ignore)
        .with_field_policy(FieldPolicy::Lenient);
    let mut state = 0x9E37_79B9_7F4A_7C15u64;
    for round in 0..500usize {
        let len =
            usize::try_from(next_random(&mut state).checked_rem(80).unwrap_or(0)).unwrap_or(0);
        let mut bytes = Vec::with_capacity(len);
        while bytes.len() < len {
            let byte = u8::try_from(next_random(&mut state) & 0xFF).unwrap_or(0);
            bytes.push(byte);
        }

        // Arbitrary bytes must be total functions and preserve accepted input.
        let default = decode_rtcm(&bytes);
        if let Ok(message) = &default {
            assert_eq!(message.raw(), bytes.as_slice());
            let frame = message.frame();
            assert_eq!(frame.raw, bytes.as_slice());
            assert_eq!(frame.payload.len().saturating_add(6), bytes.len());
            assert_eq!(frame.message_type, message.message_type());
        }
        if let Ok(message) = decode_rtcm_with_config(&bytes, &lenient) {
            assert_eq!(message.raw(), bytes.as_slice());
        }
        if bytes.first() == Some(&0xD3) {
            let top = decode_frame(&bytes);
            let top_raw = match &top {
                Ok(Message::Rtcm(message)) => Ok(message.raw().to_vec()),
                Ok(_) => Ok(Vec::new()),
                Err(error) => Err(*error),
            };
            let default_raw = default
                .as_ref()
                .map(|message| message.raw().to_vec())
                .map_err(|error| *error);
            assert_eq!(top_raw, default_raw, "round {round}: top-level routing");
        }

        // Every fixed-length catalog message filled with pseudo-random bits
        // decodes to a typed message with a consistent frame view.
        for (message_type, payload_len) in fixed_catalog {
            let mut writer = BitWriter::new();
            writer.write_u(u64::from(message_type), 12);
            for bit_index in 0..payload_len.saturating_mul(8).saturating_sub(12) {
                let byte = bytes.get(bit_index >> 3).copied().unwrap_or(0);
                let shift = u32::try_from(7usize.saturating_sub(bit_index & 7)).unwrap_or(0);
                let bit = u64::from((byte >> shift) & 1);
                writer.write_u(bit, 1);
            }
            let payload = writer.finish();
            assert_eq!(payload.len(), payload_len);
            let raw = wrap(&payload);
            let message = decode(&raw).map_err(|error| format!("round {round}: {error}"))?;
            assert_eq!(message.message_type(), message_type);
            check_views(&message, &raw, message_type, &payload)?;
        }
    }
    Ok(())
}
