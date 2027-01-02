//! Shared builders for the gnss-state integration tests.
//!
//! Each integration test binary compiles this module independently, so not
//! every binary uses every helper; the dead-code allowance is scoped to this
//! test-helper module.
// Shared builders are compiled into each test binary; not every binary uses
// every helper.
#![allow(dead_code)]

use gnss_parser::checksum::{nmea_checksum, ubx_checksum};
use gnss_parser::decode_frame;
use gnss_state::Aggregator;

/// Builds a checksummed NMEA frame and applies it to `state`.
pub fn update_nmea(state: &mut Aggregator, payload: &str, tick: u64) -> Result<(), String> {
    let checksum = nmea_checksum(payload.as_bytes());
    let mut frame = Vec::new();
    frame.push(b'$');
    frame.extend_from_slice(payload.as_bytes());
    frame.extend_from_slice(format!("*{checksum:02X}\r\n").as_bytes());
    let message = decode_frame(&frame).map_err(|error| format!("{error:?}"))?;
    state.update(&message, tick);
    Ok(())
}

/// Builds a checksummed UBX frame and applies it to `state`.
pub fn update_ubx(
    state: &mut Aggregator,
    class: u8,
    id: u8,
    payload: &[u8],
    tick: u64,
) -> Result<(), String> {
    let length = u16::try_from(payload.len()).map_err(|_| "payload too long".to_string())?;
    let mut body = Vec::new();
    body.push(class);
    body.push(id);
    body.extend_from_slice(&length.to_le_bytes());
    body.extend_from_slice(payload);
    let checksum = ubx_checksum(&body);
    let mut frame = Vec::new();
    frame.extend_from_slice(&[0xB5, 0x62]);
    frame.extend_from_slice(&body);
    frame.extend_from_slice(&checksum);
    let message = decode_frame(&frame).map_err(|error| format!("{error:?}"))?;
    state.update(&message, tick);
    Ok(())
}

pub fn put_u8(payload: &mut [u8], offset: usize, value: u8) {
    if let Some(slot) = payload.get_mut(offset) {
        *slot = value;
    }
}

pub fn put_i8(payload: &mut [u8], offset: usize, value: i8) {
    if let Some(slot) = payload.get_mut(offset) {
        *slot = value as u8;
    }
}

pub fn put_u16(payload: &mut [u8], offset: usize, value: u16) {
    if let Some(slot) = payload.get_mut(offset..offset.saturating_add(2)) {
        slot.copy_from_slice(&value.to_le_bytes());
    }
}

pub fn put_i16(payload: &mut [u8], offset: usize, value: i16) {
    if let Some(slot) = payload.get_mut(offset..offset.saturating_add(2)) {
        slot.copy_from_slice(&value.to_le_bytes());
    }
}

pub fn put_u32(payload: &mut [u8], offset: usize, value: u32) {
    if let Some(slot) = payload.get_mut(offset..offset.saturating_add(4)) {
        slot.copy_from_slice(&value.to_le_bytes());
    }
}

pub fn put_i32(payload: &mut [u8], offset: usize, value: i32) {
    if let Some(slot) = payload.get_mut(offset..offset.saturating_add(4)) {
        slot.copy_from_slice(&value.to_le_bytes());
    }
}

/// Timestamp used by the default UBX position/velocity payloads:
/// 2027-01-01T00:00:00 UTC (GPS week 2451, TOW 432018 s).
pub const DEFAULT_ITOW_MS: u32 = 432_018_000;

/// Default UBX NAV-PVT payload with a valid 3D autonomous fix at
/// 2027-01-01T00:00:00 UTC, latitude 44.0, longitude -121.3, ellipsoid height
/// 100 m, MSL height 50 m, 9 satellites, ground speed 10 m/s, heading 90
/// degrees, down velocity 0.5 m/s, and PDOP 1.5.
pub fn nav_pvt_payload() -> Vec<u8> {
    let mut payload = vec![0u8; 92];
    put_u32(&mut payload, 0, DEFAULT_ITOW_MS);
    put_u16(&mut payload, 4, 2027);
    put_u8(&mut payload, 6, 1);
    put_u8(&mut payload, 7, 1);
    put_u8(&mut payload, 8, 0);
    put_u8(&mut payload, 9, 0);
    put_u8(&mut payload, 10, 0);
    put_u8(&mut payload, 11, 0x03);
    put_i32(&mut payload, 16, 0);
    put_u8(&mut payload, 20, 3);
    put_u8(&mut payload, 21, 0x01);
    put_u8(&mut payload, 23, 9);
    put_i32(&mut payload, 24, -1_213_000_000);
    put_i32(&mut payload, 28, 440_000_000);
    put_i32(&mut payload, 32, 100_000);
    put_i32(&mut payload, 36, 50_000);
    put_u32(&mut payload, 40, 2_000);
    put_u32(&mut payload, 44, 3_000);
    put_i32(&mut payload, 56, 500);
    put_i32(&mut payload, 60, 10_000);
    put_i32(&mut payload, 64, 9_000_000);
    put_u16(&mut payload, 76, 150);
    payload
}

/// Default UBX HNR-PVT payload: valid 3D autonomous fix at
/// 2027-01-01T00:00:00 UTC, latitude 44.0, longitude -121.3, ellipsoid height
/// 110 m, MSL height 60 m, ground speed 9 m/s, heading 180 degrees.
pub fn hnr_pvt_payload() -> Vec<u8> {
    let mut payload = vec![0u8; 72];
    put_u32(&mut payload, 0, DEFAULT_ITOW_MS);
    put_u16(&mut payload, 4, 2027);
    put_u8(&mut payload, 6, 1);
    put_u8(&mut payload, 7, 1);
    put_u8(&mut payload, 8, 0);
    put_u8(&mut payload, 9, 0);
    put_u8(&mut payload, 10, 0);
    put_u8(&mut payload, 11, 0x03);
    put_i32(&mut payload, 12, 0);
    put_u8(&mut payload, 16, 3);
    put_u8(&mut payload, 17, 0x01);
    put_i32(&mut payload, 20, -1_213_000_000);
    put_i32(&mut payload, 24, 440_000_000);
    put_i32(&mut payload, 28, 110_000);
    put_i32(&mut payload, 32, 60_000);
    put_i32(&mut payload, 36, 9_000);
    put_i32(&mut payload, 40, 9_500);
    put_i32(&mut payload, 44, 18_000_000);
    put_u32(&mut payload, 52, 2_100);
    put_u32(&mut payload, 56, 3_100);
    payload
}

/// Default UBX NAV-POSLLH payload: latitude 44.0, longitude -121.3,
/// ellipsoid height 120 m, MSL height 70 m, 1.5 m horizontal and 2.5 m
/// vertical accuracy.
pub fn nav_posllh_payload() -> Vec<u8> {
    let mut payload = vec![0u8; 28];
    put_u32(&mut payload, 0, 1_000);
    put_i32(&mut payload, 4, -1_213_000_000);
    put_i32(&mut payload, 8, 440_000_000);
    put_i32(&mut payload, 12, 120_000);
    put_i32(&mut payload, 16, 70_000);
    put_u32(&mut payload, 20, 1_500);
    put_u32(&mut payload, 24, 2_500);
    payload
}

/// Default UBX NAV-VELNED payload: ground speed 10 m/s, heading 90 degrees,
/// down velocity 0.5 m/s.
pub fn nav_velned_payload() -> Vec<u8> {
    let mut payload = vec![0u8; 36];
    put_u32(&mut payload, 0, 1_000);
    put_i32(&mut payload, 12, 50);
    put_u16(&mut payload, 16, 1_000);
    put_u16(&mut payload, 20, 1_000);
    put_i32(&mut payload, 24, 9_000_000);
    payload
}

/// Default UBX NAV-DOP payload: GDOP 2.0, PDOP 1.8, TDOP 1.5, VDOP 1.6,
/// HDOP 1.4, NDOP 1.0, EDOP 1.1.
pub fn nav_dop_payload() -> Vec<u8> {
    let mut payload = vec![0u8; 18];
    put_u32(&mut payload, 0, 1_000);
    put_u16(&mut payload, 4, 200);
    put_u16(&mut payload, 6, 180);
    put_u16(&mut payload, 8, 150);
    put_u16(&mut payload, 10, 160);
    put_u16(&mut payload, 12, 140);
    put_u16(&mut payload, 14, 100);
    put_u16(&mut payload, 16, 110);
    payload
}

/// UBX NAV-TIMEGPS payload.
pub fn nav_timegps_payload(week: i16, i_tow_ms: u32, f_tow_ns: i32, valid: u8) -> Vec<u8> {
    let mut payload = vec![0u8; 16];
    put_u32(&mut payload, 0, i_tow_ms);
    put_i32(&mut payload, 4, f_tow_ns);
    put_i16(&mut payload, 8, week);
    put_i8(&mut payload, 10, 18);
    put_u8(&mut payload, 11, valid);
    put_u32(&mut payload, 12, 100);
    payload
}

/// UBX NAV-SAT payload with `count` satellite records.
///
/// Each 12-byte record is built from a fixed pattern so tests can assert the
/// decoded fields: `gnss_id = index`, `sv_id = index + 1`, `cno = 40 + index`,
/// `elevation = 30`, `azimuth = 100`, `pr_res_raw = 0`, and a `flags` word
/// `0x0000_003A` with `qualityInd = 2` (bits 2..=0), `svUsed = 1` (bit 3), and
/// `health = 3` (bits 5..=4).
pub fn nav_sat_payload(count: u8) -> Vec<u8> {
    let count_usize = usize::from(count);
    // Each record is 12 bytes after an 8-byte header; count <= 255 keeps the
    // total well within usize, so the checked arithmetic cannot overflow.
    let total = 8usize
        .checked_add(count_usize.checked_mul(12).unwrap_or(0))
        .unwrap_or(0);
    let mut payload = vec![0u8; total];
    put_u32(&mut payload, 0, 6_000);
    put_u8(&mut payload, 4, 1);
    put_u8(&mut payload, 5, count);
    for index in 0..count_usize {
        let base = 8usize
            .checked_add(index.checked_mul(12).unwrap_or(0))
            .unwrap_or(0);
        let gnss_id = u8::try_from(index).unwrap_or(0);
        let sv_id = u8::try_from(index.saturating_add(1)).unwrap_or(0);
        let cno = 40u8.saturating_add(gnss_id);
        put_u8(&mut payload, base, gnss_id);
        put_u8(&mut payload, base.saturating_add(1), sv_id);
        put_u8(&mut payload, base.saturating_add(2), cno);
        put_i8(&mut payload, base.saturating_add(3), 30);
        put_i16(&mut payload, base.saturating_add(4), 100);
        put_i16(&mut payload, base.saturating_add(6), 0);
        put_u32(&mut payload, base.saturating_add(8), 0x0000_003A);
    }
    payload
}

/// UBX NAV-TIMEUTC payload.
// The UBX UTC fields are all public payload fields; listing them at the call
// site keeps each test vector explicit.
#[allow(clippy::too_many_arguments)]
pub fn nav_timeutc_payload(
    year: u16,
    month: u8,
    day: u8,
    hour: u8,
    min: u8,
    sec: u8,
    nano_ns: i32,
    valid: u8,
) -> Vec<u8> {
    let mut payload = vec![0u8; 20];
    put_u32(&mut payload, 0, 1_000);
    put_u32(&mut payload, 4, 100);
    put_i32(&mut payload, 8, nano_ns);
    put_u16(&mut payload, 12, year);
    put_u8(&mut payload, 14, month);
    put_u8(&mut payload, 15, day);
    put_u8(&mut payload, 16, hour);
    put_u8(&mut payload, 17, min);
    put_u8(&mut payload, 18, sec);
    put_u8(&mut payload, 19, valid);
    payload
}
