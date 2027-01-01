//! UBX decoding coverage: valid and invalid vectors for the typed catalog,
//! generic frame preservation, payload length rules, checksum and framing
//! errors, and top-level protocol detection.

use gnss_parser::checksum::ubx_checksum;
use gnss_parser::ubx::{
    UbxFixType, UbxFrame, UbxMessage, decode_frame as decode_ubx_frame,
    decode_frame_with_config as decode_ubx_with_config,
};
use gnss_parser::{
    ChecksumPolicy, Error, LimitKind, Limits, Message, ParserConfig, Protocol, decode_frame,
    decode_frame_with, decode_frame_with_config,
};

type TestResult = Result<(), String>;

const SYNC: [u8; 2] = [0xB5, 0x62];

fn build(class: u8, id: u8, payload: &[u8]) -> Vec<u8> {
    let mut raw = Vec::with_capacity(payload.len().saturating_add(8));
    raw.extend_from_slice(&SYNC);
    raw.push(class);
    raw.push(id);
    let len = u16::try_from(payload.len()).unwrap_or(u16::MAX);
    raw.extend_from_slice(&len.to_le_bytes());
    raw.extend_from_slice(payload);
    let checksum = ubx_checksum(raw.get(2..).unwrap_or_default());
    raw.extend_from_slice(&checksum);
    raw
}

fn put_u8(bytes: &mut [u8], offset: usize, value: u8) {
    if let Some(slot) = bytes.get_mut(offset) {
        *slot = value;
    }
}

fn put_i8(bytes: &mut [u8], offset: usize, value: i8) {
    let [byte] = value.to_le_bytes();
    put_u8(bytes, offset, byte);
}

fn put_u16(bytes: &mut [u8], offset: usize, value: u16) {
    if let Some(slot) = bytes.get_mut(offset..offset.saturating_add(2)) {
        slot.copy_from_slice(&value.to_le_bytes());
    }
}

fn put_i16(bytes: &mut [u8], offset: usize, value: i16) {
    if let Some(slot) = bytes.get_mut(offset..offset.saturating_add(2)) {
        slot.copy_from_slice(&value.to_le_bytes());
    }
}

fn put_u32(bytes: &mut [u8], offset: usize, value: u32) {
    if let Some(slot) = bytes.get_mut(offset..offset.saturating_add(4)) {
        slot.copy_from_slice(&value.to_le_bytes());
    }
}

fn put_i32(bytes: &mut [u8], offset: usize, value: i32) {
    if let Some(slot) = bytes.get_mut(offset..offset.saturating_add(4)) {
        slot.copy_from_slice(&value.to_le_bytes());
    }
}

fn put_f32(bytes: &mut [u8], offset: usize, value: f32) {
    if let Some(slot) = bytes.get_mut(offset..offset.saturating_add(4)) {
        slot.copy_from_slice(&value.to_le_bytes());
    }
}

fn put_f64(bytes: &mut [u8], offset: usize, value: f64) {
    if let Some(slot) = bytes.get_mut(offset..offset.saturating_add(8)) {
        slot.copy_from_slice(&value.to_le_bytes());
    }
}

fn put_string(bytes: &mut [u8], offset: usize, text: &[u8]) {
    if let Some(slot) = bytes.get_mut(offset..offset.saturating_add(text.len())) {
        slot.copy_from_slice(text);
    }
}

fn near(actual: f64, expected: f64) -> bool {
    (actual - expected).abs() < 1e-9
}

fn decode<'a>(raw: &'a [u8]) -> Result<UbxMessage<'a>, String> {
    decode_ubx_frame(raw).map_err(|error| format!("{error:?}"))
}

macro_rules! variant {
    ($message:expr, $variant:ident) => {
        match $message {
            UbxMessage::$variant(message) => message,
            other => return Err(format!("expected {}, got {other:?}", stringify!($variant))),
        }
    };
}

fn check_views(
    message: &UbxMessage<'_>,
    raw: &[u8],
    class: u8,
    id: u8,
    payload: &[u8],
) -> TestResult {
    assert_eq!(message.raw(), raw);
    assert_eq!(
        message.frame(),
        UbxFrame {
            raw,
            class,
            id,
            payload,
        }
    );
    Ok(())
}

fn assert_mismatch(class: u8, id: u8, payload: &[u8], expected: usize) -> TestResult {
    let raw = build(class, id, payload);
    assert_eq!(
        decode_ubx_frame(&raw).err(),
        Some(Error::LengthMismatch {
            protocol: Protocol::Ubx,
            expected,
            actual: payload.len(),
        })
    );
    Ok(())
}

#[test]
fn ack_ack_and_ack_nak_decode_fields() -> TestResult {
    let payload = [0x06, 0x01];
    let raw = build(0x05, 0x01, &payload);
    let message = decode(&raw)?;
    check_views(&message, &raw, 0x05, 0x01, &payload)?;
    let ack = variant!(message, AckAck);
    assert_eq!(ack.cls_id, 0x06);
    assert_eq!(ack.msg_id, 0x01);

    let raw = build(0x05, 0x00, &payload);
    let message = decode(&raw)?;
    check_views(&message, &raw, 0x05, 0x00, &payload)?;
    let nak = variant!(message, AckNak);
    assert_eq!(nak.cls_id, 0x06);
    assert_eq!(nak.msg_id, 0x01);
    Ok(())
}

#[test]
fn nav_posecef_decodes_offsets_and_scales() -> TestResult {
    let mut payload = vec![0u8; 20];
    put_u32(&mut payload, 0, 1_000);
    put_i32(&mut payload, 4, -100);
    put_i32(&mut payload, 8, 200);
    put_i32(&mut payload, 12, 300);
    put_u32(&mut payload, 16, 50);
    let raw = build(0x01, 0x01, &payload);
    let message = decode(&raw)?;
    check_views(&message, &raw, 0x01, 0x01, &payload)?;
    let nav = variant!(message, NavPosecef);
    assert_eq!(nav.i_tow_ms, 1_000);
    assert_eq!(nav.ecef_x_cm, -100);
    assert_eq!(nav.ecef_y_cm, 200);
    assert_eq!(nav.ecef_z_cm, 300);
    assert_eq!(nav.p_acc_cm, 50);
    Ok(())
}

#[test]
fn nav_posllh_decodes_offsets_and_scales() -> TestResult {
    let mut payload = vec![0u8; 28];
    put_u32(&mut payload, 0, 2_000);
    put_i32(&mut payload, 4, 87_745_363);
    put_i32(&mut payload, 8, 471_711_399);
    put_i32(&mut payload, 12, -12_345);
    put_i32(&mut payload, 16, 45_678);
    put_u32(&mut payload, 20, 100);
    put_u32(&mut payload, 24, 200);
    let raw = build(0x01, 0x02, &payload);
    let message = decode(&raw)?;
    check_views(&message, &raw, 0x01, 0x02, &payload)?;
    let nav = variant!(message, NavPosllh);
    assert_eq!(nav.i_tow_ms, 2_000);
    assert_eq!(nav.lon_raw, 87_745_363);
    assert!(near(nav.lon_deg, 8.774_536_3));
    assert_eq!(nav.lat_raw, 471_711_399);
    assert!(near(nav.lat_deg, 47.171_139_9));
    assert_eq!(nav.height_mm, -12_345);
    assert_eq!(nav.height_msl_mm, 45_678);
    assert_eq!(nav.h_acc_mm, 100);
    assert_eq!(nav.v_acc_mm, 200);
    Ok(())
}

#[test]
fn nav_status_decodes_fields_and_fix_type() -> TestResult {
    let mut payload = vec![0u8; 16];
    put_u32(&mut payload, 0, 3_000);
    put_u8(&mut payload, 4, 3);
    put_u8(&mut payload, 5, 0x01);
    put_u8(&mut payload, 6, 0x02);
    put_u8(&mut payload, 7, 0xC0);
    put_u32(&mut payload, 8, 1_234);
    put_u32(&mut payload, 12, 5_678);
    let raw = build(0x01, 0x03, &payload);
    let message = decode(&raw)?;
    check_views(&message, &raw, 0x01, 0x03, &payload)?;
    let nav = variant!(message, NavStatus);
    assert_eq!(nav.i_tow_ms, 3_000);
    assert_eq!(nav.gps_fix, UbxFixType::ThreeD);
    assert_eq!(nav.flags, 0x01);
    assert_eq!(nav.fix_stat, 0x02);
    assert_eq!(nav.flags2, 0xC0);
    assert_eq!(nav.ttff_ms, 1_234);
    assert_eq!(nav.msss_ms, 5_678);
    Ok(())
}

#[test]
fn fix_type_maps_documented_values_and_preserves_unknown_ones() -> TestResult {
    let cases = [
        (0u8, UbxFixType::NoFix),
        (1, UbxFixType::DeadReckoningOnly),
        (2, UbxFixType::TwoD),
        (3, UbxFixType::ThreeD),
        (4, UbxFixType::GnssDeadReckoning),
        (5, UbxFixType::TimeOnly),
        (6, UbxFixType::Other(6)),
        (255, UbxFixType::Other(255)),
    ];
    for (raw_fix, expected) in cases {
        let mut payload = vec![0u8; 16];
        put_u8(&mut payload, 4, raw_fix);
        let raw = build(0x01, 0x03, &payload);
        let message = decode(&raw)?;
        let status = variant!(message, NavStatus);
        assert_eq!(status.gps_fix, expected);
    }
    Ok(())
}

#[test]
fn nav_dop_decodes_raw_and_scaled_values() -> TestResult {
    let mut payload = vec![0u8; 18];
    put_u32(&mut payload, 0, 4_000);
    put_u16(&mut payload, 4, 101);
    put_u16(&mut payload, 6, 102);
    put_u16(&mut payload, 8, 103);
    put_u16(&mut payload, 10, 104);
    put_u16(&mut payload, 12, 105);
    put_u16(&mut payload, 14, 106);
    put_u16(&mut payload, 16, 107);
    let raw = build(0x01, 0x04, &payload);
    let message = decode(&raw)?;
    check_views(&message, &raw, 0x01, 0x04, &payload)?;
    let nav = variant!(message, NavDop);
    assert_eq!(nav.i_tow_ms, 4_000);
    assert_eq!(
        (
            nav.g_dop_raw,
            nav.p_dop_raw,
            nav.t_dop_raw,
            nav.v_dop_raw,
            nav.h_dop_raw,
            nav.n_dop_raw,
            nav.e_dop_raw
        ),
        (101, 102, 103, 104, 105, 106, 107)
    );
    assert!(near(nav.g_dop, 1.01));
    assert!(near(nav.p_dop, 1.02));
    assert!(near(nav.t_dop, 1.03));
    assert!(near(nav.v_dop, 1.04));
    assert!(near(nav.h_dop, 1.05));
    assert!(near(nav.n_dop, 1.06));
    assert!(near(nav.e_dop, 1.07));
    Ok(())
}

fn nav_pvt_payload(size: usize) -> Vec<u8> {
    let mut payload = vec![0u8; size];
    put_u32(&mut payload, 0, 5_000);
    put_u16(&mut payload, 4, 2026);
    put_u8(&mut payload, 6, 12);
    put_u8(&mut payload, 7, 31);
    put_u8(&mut payload, 8, 23);
    put_u8(&mut payload, 9, 59);
    put_u8(&mut payload, 10, 58);
    put_u8(&mut payload, 11, 0x07);
    put_u32(&mut payload, 12, 100);
    put_i32(&mut payload, 16, -200);
    put_u8(&mut payload, 20, 3);
    put_u8(&mut payload, 21, 0x11);
    put_u8(&mut payload, 22, 0xE0);
    put_u8(&mut payload, 23, 12);
    put_i32(&mut payload, 24, 87_745_363);
    put_i32(&mut payload, 28, 471_711_399);
    put_i32(&mut payload, 32, -10_000);
    put_i32(&mut payload, 36, 20_000);
    put_u32(&mut payload, 40, 300);
    put_u32(&mut payload, 44, 400);
    put_i32(&mut payload, 48, 100);
    put_i32(&mut payload, 52, -200);
    put_i32(&mut payload, 56, 300);
    put_i32(&mut payload, 60, 500);
    put_i32(&mut payload, 64, 9_000_000);
    put_u32(&mut payload, 68, 600);
    put_u32(&mut payload, 72, 1_500_000);
    put_u16(&mut payload, 76, 150);
    put_u16(&mut payload, 78, 0x0002);
    if size >= 88 {
        put_i32(&mut payload, 84, 18_000_000);
    }
    if size >= 92 {
        put_i16(&mut payload, 88, -150);
        put_u16(&mut payload, 90, 250);
    }
    payload
}

#[test]
fn nav_pvt_decodes_92_byte_layout() -> TestResult {
    let payload = nav_pvt_payload(92);
    let raw = build(0x01, 0x07, &payload);
    let message = decode(&raw)?;
    check_views(&message, &raw, 0x01, 0x07, &payload)?;
    let nav = variant!(message, NavPvt);
    assert_eq!(nav.i_tow_ms, 5_000);
    assert_eq!(
        (nav.year, nav.month, nav.day, nav.hour, nav.min, nav.sec),
        (2026, 12, 31, 23, 59, 58)
    );
    assert_eq!(nav.valid, 0x07);
    assert_eq!(nav.t_acc_ns, 100);
    assert_eq!(nav.nano_ns, -200);
    assert_eq!(nav.fix_type, UbxFixType::ThreeD);
    assert_eq!(nav.flags, 0x11);
    assert_eq!(nav.flags2, 0xE0);
    assert_eq!(nav.num_sv, 12);
    assert_eq!(nav.lon_raw, 87_745_363);
    assert!(near(nav.lon_deg, 8.774_536_3));
    assert_eq!(nav.lat_raw, 471_711_399);
    assert!(near(nav.lat_deg, 47.171_139_9));
    assert_eq!(nav.height_mm, -10_000);
    assert_eq!(nav.height_msl_mm, 20_000);
    assert_eq!(nav.h_acc_mm, 300);
    assert_eq!(nav.v_acc_mm, 400);
    assert_eq!(nav.vel_n_mm_s, 100);
    assert_eq!(nav.vel_e_mm_s, -200);
    assert_eq!(nav.vel_d_mm_s, 300);
    assert_eq!(nav.g_speed_mm_s, 500);
    assert_eq!(nav.head_mot_raw, 9_000_000);
    assert!(near(nav.head_mot_deg, 90.0));
    assert_eq!(nav.s_acc_mm_s, 600);
    assert_eq!(nav.head_acc_raw, 1_500_000);
    assert!(near(nav.head_acc_deg, 15.0));
    assert_eq!(nav.p_dop_raw, 150);
    assert!(near(nav.p_dop, 1.5));
    assert_eq!(nav.flags3, 0x0002);
    assert_eq!(nav.head_veh_raw, Some(18_000_000));
    assert_eq!(nav.head_veh_deg.map(|value| near(value, 180.0)), Some(true));
    assert_eq!(nav.mag_dec_raw, Some(-150));
    assert_eq!(nav.mag_dec_deg.map(|value| near(value, -1.5)), Some(true));
    assert_eq!(nav.mag_acc_raw, Some(250));
    assert_eq!(nav.mag_acc_deg.map(|value| near(value, 2.5)), Some(true));
    Ok(())
}

#[test]
fn nav_pvt_accepts_88_and_84_byte_layouts_with_optional_fields() -> TestResult {
    let payload = nav_pvt_payload(88);
    let raw = build(0x01, 0x07, &payload);
    let message = decode(&raw)?;
    let nav = variant!(message, NavPvt);
    assert_eq!(nav.head_veh_raw, Some(18_000_000));
    assert_eq!(nav.mag_dec_raw, None);
    assert_eq!(nav.mag_acc_raw, None);
    assert_eq!(nav.mag_dec_deg, None);
    assert_eq!(nav.mag_acc_deg, None);

    let payload = nav_pvt_payload(84);
    let raw = build(0x01, 0x07, &payload);
    let message = decode(&raw)?;
    let nav = variant!(message, NavPvt);
    assert_eq!(nav.head_veh_raw, None);
    assert_eq!(nav.head_veh_deg, None);
    assert_eq!(nav.mag_dec_raw, None);
    assert_eq!(nav.mag_acc_raw, None);
    assert_eq!(nav.lat_raw, 471_711_399);
    Ok(())
}

#[test]
fn nav_pvt_rejects_other_lengths_with_nearest_expected_size() -> TestResult {
    assert_mismatch(0x01, 0x07, &nav_pvt_payload(83), 84)?;
    assert_mismatch(0x01, 0x07, &nav_pvt_payload(85), 88)?;
    assert_mismatch(0x01, 0x07, &nav_pvt_payload(87), 88)?;
    assert_mismatch(0x01, 0x07, &nav_pvt_payload(89), 92)?;
    assert_mismatch(0x01, 0x07, &nav_pvt_payload(91), 92)?;
    assert_mismatch(0x01, 0x07, &nav_pvt_payload(93), 92)?;
    Ok(())
}

#[test]
fn nav_sat_decodes_records_and_accessors() -> TestResult {
    let mut payload = vec![0u8; 32];
    put_u32(&mut payload, 0, 6_000);
    put_u8(&mut payload, 4, 1);
    put_u8(&mut payload, 5, 2);
    // Satellite 0 at offset 8.
    put_u8(&mut payload, 8, 0);
    put_u8(&mut payload, 9, 1);
    put_u8(&mut payload, 10, 45);
    put_i8(&mut payload, 11, 60);
    put_i16(&mut payload, 12, -100);
    put_i16(&mut payload, 14, -25);
    put_u32(&mut payload, 16, 0x0012_3456);
    // Satellite 1 at offset 20.
    put_u8(&mut payload, 20, 6);
    put_u8(&mut payload, 21, 12);
    put_u8(&mut payload, 22, 30);
    put_i8(&mut payload, 23, -5);
    put_i16(&mut payload, 24, 359);
    put_i16(&mut payload, 26, 10);
    put_u32(&mut payload, 28, 0x00AB_CDEF);
    let raw = build(0x01, 0x35, &payload);
    let message = decode(&raw)?;
    check_views(&message, &raw, 0x01, 0x35, &payload)?;
    let nav = variant!(message, NavSat);
    assert_eq!(nav.i_tow_ms, 6_000);
    assert_eq!(nav.version, 1);
    assert_eq!(nav.num_svs, 2);
    assert_eq!(nav.satellites.len(), 24);
    let first = nav.satellite(0).ok_or_else(|| "satellite 0".to_string())?;
    assert_eq!(first.gnss_id, 0);
    assert_eq!(first.sv_id, 1);
    assert_eq!(first.cno_db_hz, 45);
    assert_eq!(first.elevation_deg, 60);
    assert_eq!(first.azimuth_deg, -100);
    assert_eq!(first.pr_res_raw, -25);
    assert!(near(first.pr_res_m, -2.5));
    assert_eq!(first.flags, 0x0012_3456);
    let second = nav.satellite(1).ok_or_else(|| "satellite 1".to_string())?;
    assert_eq!(second.gnss_id, 6);
    assert_eq!(second.sv_id, 12);
    assert_eq!(second.cno_db_hz, 30);
    assert_eq!(second.elevation_deg, -5);
    assert_eq!(second.azimuth_deg, 359);
    assert_eq!(second.pr_res_raw, 10);
    assert!(near(second.pr_res_m, 1.0));
    assert_eq!(second.flags, 0x00AB_CDEF);
    assert_eq!(nav.satellite(2), None);

    // An empty repeated block is valid.
    let mut empty = vec![0u8; 8];
    put_u32(&mut empty, 0, 6_001);
    put_u8(&mut empty, 4, 1);
    let raw = build(0x01, 0x35, &empty);
    let message = decode(&raw)?;
    let nav = variant!(message, NavSat);
    assert_eq!(nav.num_svs, 0);
    assert!(nav.satellites.is_empty());
    assert_eq!(nav.satellite(0), None);
    Ok(())
}

#[test]
fn nav_sig_decodes_records_and_accessors() -> TestResult {
    let mut payload = vec![0u8; 40];
    put_u32(&mut payload, 0, 7_000);
    put_u8(&mut payload, 4, 1);
    put_u8(&mut payload, 5, 2);
    // Signal 0 at offset 8.
    put_u8(&mut payload, 8, 0);
    put_u8(&mut payload, 9, 1);
    put_u8(&mut payload, 10, 0);
    put_u8(&mut payload, 11, 0);
    put_i16(&mut payload, 12, -25);
    put_u8(&mut payload, 14, 44);
    put_u8(&mut payload, 15, 5);
    put_u8(&mut payload, 16, 3);
    put_u8(&mut payload, 17, 1);
    put_u16(&mut payload, 18, 0x03FF);
    // Signal 1 at offset 24.
    put_u8(&mut payload, 24, 6);
    put_u8(&mut payload, 25, 12);
    put_u8(&mut payload, 26, 2);
    put_u8(&mut payload, 27, 7);
    put_i16(&mut payload, 28, 10);
    put_u8(&mut payload, 30, 31);
    put_u8(&mut payload, 31, 7);
    put_u8(&mut payload, 32, 0);
    put_u8(&mut payload, 33, 0);
    put_u16(&mut payload, 34, 0x0001);
    let raw = build(0x01, 0x43, &payload);
    let message = decode(&raw)?;
    check_views(&message, &raw, 0x01, 0x43, &payload)?;
    let nav = variant!(message, NavSig);
    assert_eq!(nav.i_tow_ms, 7_000);
    assert_eq!(nav.num_sigs, 2);
    let first = nav.signal(0).ok_or_else(|| "signal 0".to_string())?;
    assert_eq!(first.gnss_id, 0);
    assert_eq!(first.sv_id, 1);
    assert_eq!(first.sig_id, 0);
    assert_eq!(first.freq_id, 0);
    assert_eq!(first.pr_res_raw, -25);
    assert!(near(first.pr_res_m, -2.5));
    assert_eq!(first.cno_db_hz, 44);
    assert_eq!(first.quality_ind, 5);
    assert_eq!(first.corr_source, 3);
    assert_eq!(first.iono_model, 1);
    assert_eq!(first.sig_flags, 0x03FF);
    let second = nav.signal(1).ok_or_else(|| "signal 1".to_string())?;
    assert_eq!(second.gnss_id, 6);
    assert_eq!(second.sv_id, 12);
    assert_eq!(second.sig_id, 2);
    assert_eq!(second.freq_id, 7);
    assert_eq!(second.pr_res_raw, 10);
    assert_eq!(second.sig_flags, 0x0001);
    assert_eq!(nav.signal(2), None);

    let mut empty = vec![0u8; 8];
    put_u8(&mut empty, 4, 1);
    let raw = build(0x01, 0x43, &empty);
    let message = decode(&raw)?;
    let nav = variant!(message, NavSig);
    assert_eq!(nav.num_sigs, 0);
    assert_eq!(nav.signal(0), None);
    Ok(())
}

#[test]
fn nav_svinfo_decodes_records_and_accessors() -> TestResult {
    let mut payload = vec![0u8; 32];
    put_u32(&mut payload, 0, 8_000);
    put_u8(&mut payload, 4, 2);
    put_u8(&mut payload, 5, 0x07);
    // Channel 0 at offset 8.
    put_u8(&mut payload, 8, 0);
    put_u8(&mut payload, 9, 5);
    put_u8(&mut payload, 10, 0x8F);
    put_u8(&mut payload, 11, 0x04);
    put_u8(&mut payload, 12, 42);
    put_i8(&mut payload, 13, 35);
    put_i16(&mut payload, 14, 120);
    put_i32(&mut payload, 16, -123);
    // Channel 1 at offset 20.
    put_u8(&mut payload, 20, 1);
    put_u8(&mut payload, 21, 6);
    put_u8(&mut payload, 22, 0x01);
    put_u8(&mut payload, 23, 0x02);
    put_u8(&mut payload, 24, 38);
    put_i8(&mut payload, 25, -10);
    put_i16(&mut payload, 26, -45);
    put_i32(&mut payload, 28, 456);
    let raw = build(0x01, 0x30, &payload);
    let message = decode(&raw)?;
    check_views(&message, &raw, 0x01, 0x30, &payload)?;
    let nav = variant!(message, NavSvinfo);
    assert_eq!(nav.i_tow_ms, 8_000);
    assert_eq!(nav.num_ch, 2);
    assert_eq!(nav.global_flags, 0x07);
    let first = nav.channel(0).ok_or_else(|| "channel 0".to_string())?;
    assert_eq!(first.chn, 0);
    assert_eq!(first.svid, 5);
    assert_eq!(first.flags, 0x8F);
    assert_eq!(first.quality, 0x04);
    assert_eq!(first.cno_db_hz, 42);
    assert_eq!(first.elevation_deg, 35);
    assert_eq!(first.azimuth_deg, 120);
    assert_eq!(first.pr_res_cm, -123);
    let second = nav.channel(1).ok_or_else(|| "channel 1".to_string())?;
    assert_eq!(second.chn, 1);
    assert_eq!(second.svid, 6);
    assert_eq!(second.pr_res_cm, 456);
    assert_eq!(nav.channel(2), None);

    let mut empty = vec![0u8; 8];
    put_u8(&mut empty, 4, 0);
    let raw = build(0x01, 0x30, &empty);
    let message = decode(&raw)?;
    let nav = variant!(message, NavSvinfo);
    assert_eq!(nav.num_ch, 0);
    assert_eq!(nav.channel(0), None);
    Ok(())
}

#[test]
fn nav_velned_and_velecef_decode_offsets_and_scales() -> TestResult {
    let mut payload = vec![0u8; 36];
    put_u32(&mut payload, 0, 9_000);
    put_i32(&mut payload, 4, 100);
    put_i32(&mut payload, 8, -200);
    put_i32(&mut payload, 12, 300);
    put_u32(&mut payload, 16, 400);
    put_u32(&mut payload, 20, 500);
    put_i32(&mut payload, 24, 9_000_000);
    put_u32(&mut payload, 28, 600);
    put_u32(&mut payload, 32, 1_500_000);
    let raw = build(0x01, 0x12, &payload);
    let message = decode(&raw)?;
    check_views(&message, &raw, 0x01, 0x12, &payload)?;
    let nav = variant!(message, NavVelned);
    assert_eq!(nav.i_tow_ms, 9_000);
    assert_eq!(nav.vel_n_cm_s, 100);
    assert_eq!(nav.vel_e_cm_s, -200);
    assert_eq!(nav.vel_d_cm_s, 300);
    assert_eq!(nav.speed_cm_s, 400);
    assert_eq!(nav.g_speed_cm_s, 500);
    assert_eq!(nav.heading_raw, 9_000_000);
    assert!(near(nav.heading_deg, 90.0));
    assert_eq!(nav.s_acc_cm_s, 600);
    assert_eq!(nav.c_acc_raw, 1_500_000);
    assert!(near(nav.c_acc_deg, 15.0));

    let mut payload = vec![0u8; 20];
    put_u32(&mut payload, 0, 10_000);
    put_i32(&mut payload, 4, 1);
    put_i32(&mut payload, 8, -2);
    put_i32(&mut payload, 12, 3);
    put_u32(&mut payload, 16, 4);
    let raw = build(0x01, 0x11, &payload);
    let message = decode(&raw)?;
    check_views(&message, &raw, 0x01, 0x11, &payload)?;
    let nav = variant!(message, NavVelecef);
    assert_eq!(nav.i_tow_ms, 10_000);
    assert_eq!(nav.ecef_vx_cm_s, 1);
    assert_eq!(nav.ecef_vy_cm_s, -2);
    assert_eq!(nav.ecef_vz_cm_s, 3);
    assert_eq!(nav.s_acc_cm_s, 4);
    Ok(())
}

#[test]
fn nav_timeutc_decodes_fields() -> TestResult {
    let mut payload = vec![0u8; 20];
    put_u32(&mut payload, 0, 11_000);
    put_u32(&mut payload, 4, 50);
    put_i32(&mut payload, 8, -75);
    put_u16(&mut payload, 12, 2026);
    put_u8(&mut payload, 14, 12);
    put_u8(&mut payload, 15, 31);
    put_u8(&mut payload, 16, 23);
    put_u8(&mut payload, 17, 59);
    put_u8(&mut payload, 18, 60);
    put_u8(&mut payload, 19, 0x2F);
    let raw = build(0x01, 0x21, &payload);
    let message = decode(&raw)?;
    check_views(&message, &raw, 0x01, 0x21, &payload)?;
    let nav = variant!(message, NavTimeutc);
    assert_eq!(nav.i_tow_ms, 11_000);
    assert_eq!(nav.t_acc_ns, 50);
    assert_eq!(nav.nano_ns, -75);
    assert_eq!(
        (nav.year, nav.month, nav.day, nav.hour, nav.min, nav.sec),
        (2026, 12, 31, 23, 59, 60)
    );
    assert_eq!(nav.valid, 0x2F);
    Ok(())
}

#[test]
fn nav_timegps_decodes_fields() -> TestResult {
    let mut payload = vec![0u8; 16];
    put_u32(&mut payload, 0, 12_000);
    put_i32(&mut payload, 4, -250_000);
    put_i16(&mut payload, 8, 2_300);
    put_i8(&mut payload, 10, 18);
    put_u8(&mut payload, 11, 0x07);
    put_u32(&mut payload, 12, 40);
    let raw = build(0x01, 0x20, &payload);
    let message = decode(&raw)?;
    check_views(&message, &raw, 0x01, 0x20, &payload)?;
    let nav = variant!(message, NavTimegps);
    assert_eq!(nav.i_tow_ms, 12_000);
    assert_eq!(nav.f_tow_ns, -250_000);
    assert_eq!(nav.week, 2_300);
    assert_eq!(nav.leap_s, 18);
    assert_eq!(nav.valid, 0x07);
    assert_eq!(nav.t_acc_ns, 40);
    Ok(())
}

#[test]
fn nav_timels_and_clock_decode_fields() -> TestResult {
    let mut payload = vec![0u8; 24];
    put_u32(&mut payload, 0, 13_000);
    put_u8(&mut payload, 4, 0);
    put_u8(&mut payload, 8, 3);
    put_i8(&mut payload, 9, 18);
    put_u8(&mut payload, 10, 1);
    put_i8(&mut payload, 11, -1);
    put_i32(&mut payload, 12, 100);
    put_u16(&mut payload, 16, 2_300);
    put_u16(&mut payload, 18, 5);
    put_u8(&mut payload, 23, 0x03);
    let raw = build(0x01, 0x26, &payload);
    let message = decode(&raw)?;
    check_views(&message, &raw, 0x01, 0x26, &payload)?;
    let nav = variant!(message, NavTimels);
    assert_eq!(nav.i_tow_ms, 13_000);
    assert_eq!(nav.version, 0);
    assert_eq!(nav.src_of_curr_ls, 3);
    assert_eq!(nav.curr_ls, 18);
    assert_eq!(nav.src_of_ls_change, 1);
    assert_eq!(nav.ls_change, -1);
    assert_eq!(nav.time_to_ls_event_s, 100);
    assert_eq!(nav.date_of_ls_gps_week, 2_300);
    assert_eq!(nav.date_of_ls_gps_day, 5);
    assert_eq!(nav.valid, 0x03);

    let mut payload = vec![0u8; 20];
    put_u32(&mut payload, 0, 14_000);
    put_i32(&mut payload, 4, -10);
    put_i32(&mut payload, 8, 20);
    put_u32(&mut payload, 12, 30);
    put_u32(&mut payload, 16, 40);
    let raw = build(0x01, 0x22, &payload);
    let message = decode(&raw)?;
    check_views(&message, &raw, 0x01, 0x22, &payload)?;
    let nav = variant!(message, NavClock);
    assert_eq!(nav.i_tow_ms, 14_000);
    assert_eq!(nav.clk_b_ns, -10);
    assert_eq!(nav.clk_d_ns_s, 20);
    assert_eq!(nav.t_acc_ns, 30);
    assert_eq!(nav.f_acc_ps_s, 40);
    Ok(())
}

#[test]
fn hnr_pvt_decodes_offsets_and_scales() -> TestResult {
    let mut payload = vec![0u8; 72];
    put_u32(&mut payload, 0, 15_000);
    put_u16(&mut payload, 4, 2026);
    put_u8(&mut payload, 6, 1);
    put_u8(&mut payload, 7, 2);
    put_u8(&mut payload, 8, 3);
    put_u8(&mut payload, 9, 4);
    put_u8(&mut payload, 10, 5);
    put_u8(&mut payload, 11, 0x03);
    put_i32(&mut payload, 12, -500);
    put_u8(&mut payload, 16, 3);
    put_u8(&mut payload, 17, 0x11);
    put_i32(&mut payload, 20, 87_745_363);
    put_i32(&mut payload, 24, 471_711_399);
    put_i32(&mut payload, 28, -10_000);
    put_i32(&mut payload, 32, 20_000);
    put_i32(&mut payload, 36, 300);
    put_i32(&mut payload, 40, 400);
    put_i32(&mut payload, 44, 9_000_000);
    put_i32(&mut payload, 48, 18_000_000);
    put_u32(&mut payload, 52, 100);
    put_u32(&mut payload, 56, 200);
    put_u32(&mut payload, 60, 300);
    put_u32(&mut payload, 64, 1_500_000);
    let raw = build(0x28, 0x00, &payload);
    let message = decode(&raw)?;
    check_views(&message, &raw, 0x28, 0x00, &payload)?;
    let hnr = variant!(message, HnrPvt);
    assert_eq!(hnr.i_tow_ms, 15_000);
    assert_eq!(
        (hnr.year, hnr.month, hnr.day, hnr.hour, hnr.min, hnr.sec),
        (2026, 1, 2, 3, 4, 5)
    );
    assert_eq!(hnr.valid, 0x03);
    assert_eq!(hnr.nano_ns, -500);
    assert_eq!(hnr.gps_fix, UbxFixType::ThreeD);
    assert_eq!(hnr.flags, 0x11);
    assert_eq!(hnr.lon_raw, 87_745_363);
    assert!(near(hnr.lon_deg, 8.774_536_3));
    assert_eq!(hnr.lat_raw, 471_711_399);
    assert!(near(hnr.lat_deg, 47.171_139_9));
    assert_eq!(hnr.height_mm, -10_000);
    assert_eq!(hnr.height_msl_mm, 20_000);
    assert_eq!(hnr.g_speed_mm_s, 300);
    assert_eq!(hnr.speed_mm_s, 400);
    assert_eq!(hnr.head_mot_raw, 9_000_000);
    assert!(near(hnr.head_mot_deg, 90.0));
    assert_eq!(hnr.head_veh_raw, 18_000_000);
    assert!(near(hnr.head_veh_deg, 180.0));
    assert_eq!(hnr.h_acc_mm, 100);
    assert_eq!(hnr.v_acc_mm, 200);
    assert_eq!(hnr.s_acc_mm_s, 300);
    assert_eq!(hnr.head_acc_raw, 1_500_000);
    assert!(near(hnr.head_acc_deg, 15.0));
    Ok(())
}

#[test]
fn nav_relposned_and_nav_svin_decode_fields() -> TestResult {
    let mut payload = vec![0u8; 64];
    put_u8(&mut payload, 0, 1);
    put_u16(&mut payload, 2, 42);
    put_u32(&mut payload, 4, 16_000);
    put_i32(&mut payload, 8, 100);
    put_i32(&mut payload, 12, -200);
    put_i32(&mut payload, 16, 300);
    put_i32(&mut payload, 20, 400);
    put_i32(&mut payload, 24, 9_000_000);
    put_i8(&mut payload, 32, 5);
    put_i8(&mut payload, 33, -6);
    put_i8(&mut payload, 34, 7);
    put_i8(&mut payload, 35, -8);
    put_u32(&mut payload, 36, 10);
    put_u32(&mut payload, 40, 20);
    put_u32(&mut payload, 44, 30);
    put_u32(&mut payload, 48, 40);
    put_u32(&mut payload, 52, 1_500_000);
    put_u32(&mut payload, 60, 0x0000_03FF);
    let raw = build(0x01, 0x3C, &payload);
    let message = decode(&raw)?;
    check_views(&message, &raw, 0x01, 0x3C, &payload)?;
    let rel = variant!(message, NavRelposned);
    assert_eq!(rel.version, 1);
    assert_eq!(rel.ref_station_id, 42);
    assert_eq!(rel.i_tow_ms, 16_000);
    assert_eq!(rel.rel_pos_n_cm, 100);
    assert_eq!(rel.rel_pos_e_cm, -200);
    assert_eq!(rel.rel_pos_d_cm, 300);
    assert_eq!(rel.rel_pos_length_cm, 400);
    assert_eq!(rel.rel_pos_heading_raw, 9_000_000);
    assert!(near(rel.rel_pos_heading_deg, 90.0));
    assert_eq!(rel.rel_pos_hp_n_raw, 5);
    assert!(near(rel.rel_pos_hp_n_mm, 0.5));
    assert_eq!(rel.rel_pos_hp_e_raw, -6);
    assert!(near(rel.rel_pos_hp_e_mm, -0.6));
    assert_eq!(rel.rel_pos_hp_d_raw, 7);
    assert!(near(rel.rel_pos_hp_d_mm, 0.7));
    assert_eq!(rel.rel_pos_hp_length_raw, -8);
    assert!(near(rel.rel_pos_hp_length_mm, -0.8));
    assert_eq!(rel.acc_n_raw, 10);
    assert!(near(rel.acc_n_mm, 1.0));
    assert_eq!(rel.acc_e_raw, 20);
    assert!(near(rel.acc_e_mm, 2.0));
    assert_eq!(rel.acc_d_raw, 30);
    assert!(near(rel.acc_d_mm, 3.0));
    assert_eq!(rel.acc_length_raw, 40);
    assert!(near(rel.acc_length_mm, 4.0));
    assert_eq!(rel.acc_heading_raw, 1_500_000);
    assert!(near(rel.acc_heading_deg, 15.0));
    assert_eq!(rel.flags, 0x0000_03FF);

    let mut payload = vec![0u8; 40];
    put_u8(&mut payload, 0, 0);
    put_u32(&mut payload, 4, 17_000);
    put_u32(&mut payload, 8, 60);
    put_i32(&mut payload, 12, 100);
    put_i32(&mut payload, 16, -200);
    put_i32(&mut payload, 20, 300);
    put_i8(&mut payload, 24, 5);
    put_i8(&mut payload, 25, -6);
    put_i8(&mut payload, 26, 7);
    put_u32(&mut payload, 28, 25);
    put_u32(&mut payload, 32, 120);
    put_u8(&mut payload, 36, 1);
    put_u8(&mut payload, 37, 0);
    let raw = build(0x01, 0x3B, &payload);
    let message = decode(&raw)?;
    check_views(&message, &raw, 0x01, 0x3B, &payload)?;
    let svin = variant!(message, NavSvin);
    assert_eq!(svin.version, 0);
    assert_eq!(svin.i_tow_ms, 17_000);
    assert_eq!(svin.dur_s, 60);
    assert_eq!(svin.mean_x_cm, 100);
    assert_eq!(svin.mean_y_cm, -200);
    assert_eq!(svin.mean_z_cm, 300);
    assert_eq!(svin.mean_x_hp_raw, 5);
    assert!(near(svin.mean_x_hp_mm, 0.5));
    assert_eq!(svin.mean_y_hp_raw, -6);
    assert!(near(svin.mean_y_hp_mm, -0.6));
    assert_eq!(svin.mean_z_hp_raw, 7);
    assert!(near(svin.mean_z_hp_mm, 0.7));
    assert_eq!(svin.mean_acc_raw, 25);
    assert!(near(svin.mean_acc_mm, 2.5));
    assert_eq!(svin.obs, 120);
    assert_eq!(svin.valid, 1);
    assert_eq!(svin.active, 0);
    Ok(())
}

#[test]
fn mon_ver_decodes_strings_and_extensions() -> TestResult {
    let mut payload = vec![0u8; 100];
    put_string(&mut payload, 0, b"ROM BASE 1.00");
    put_string(&mut payload, 30, b"00080000");
    put_string(&mut payload, 40, b"FWVER=HPG 1.51");
    put_string(&mut payload, 70, b"PROTVER=27.50");
    let raw = build(0x0A, 0x04, &payload);
    let message = decode(&raw)?;
    check_views(&message, &raw, 0x0A, 0x04, &payload)?;
    let ver = variant!(message, MonVer);
    assert_eq!(ver.sw_version, b"ROM BASE 1.00");
    assert_eq!(ver.hw_version, b"00080000");
    assert_eq!(ver.extension_count(), 2);
    assert_eq!(ver.extension(0), Some(b"FWVER=HPG 1.51".as_slice()));
    assert_eq!(ver.extension(1), Some(b"PROTVER=27.50".as_slice()));
    assert_eq!(ver.extension(2), None);

    // A payload with only the two fixed strings is valid.
    let raw = build(0x0A, 0x04, payload.get(..40).unwrap_or_default());
    let message = decode(&raw)?;
    let ver = variant!(message, MonVer);
    assert_eq!(ver.sw_version, b"ROM BASE 1.00");
    assert_eq!(ver.extension_count(), 0);
    assert_eq!(ver.extension(0), None);
    Ok(())
}

#[test]
fn mon_hw_and_mon_msgpp_decode_fields() -> TestResult {
    let mut payload = vec![0u8; 60];
    put_u32(&mut payload, 0, 1);
    put_u32(&mut payload, 4, 2);
    put_u32(&mut payload, 8, 3);
    put_u32(&mut payload, 12, 4);
    put_u16(&mut payload, 16, 50);
    put_u16(&mut payload, 18, 60);
    put_u8(&mut payload, 20, 2);
    put_u8(&mut payload, 21, 3);
    put_u8(&mut payload, 22, 0x0D);
    put_u32(&mut payload, 24, 0x1122_3344);
    if let Some(vp) = payload.get_mut(28..45) {
        for (index, slot) in vp.iter_mut().enumerate() {
            *slot = u8::try_from(index.saturating_add(1)).unwrap_or(0);
        }
    }
    put_u8(&mut payload, 45, 9);
    put_u32(&mut payload, 48, 10);
    put_u32(&mut payload, 52, 11);
    put_u32(&mut payload, 56, 12);
    let raw = build(0x0A, 0x09, &payload);
    let message = decode(&raw)?;
    check_views(&message, &raw, 0x0A, 0x09, &payload)?;
    let hw = variant!(message, MonHw);
    assert_eq!(hw.pin_sel, 1);
    assert_eq!(hw.pin_bank, 2);
    assert_eq!(hw.pin_dir, 3);
    assert_eq!(hw.pin_val, 4);
    assert_eq!(hw.noise_per_ms, 50);
    assert_eq!(hw.agc_cnt, 60);
    assert_eq!(hw.a_status, 2);
    assert_eq!(hw.a_power, 3);
    assert_eq!(hw.flags, 0x0D);
    assert_eq!(hw.used_mask, 0x1122_3344);
    assert_eq!(hw.vp.len(), 17);
    assert_eq!((hw.vp.first(), hw.vp.last()), (Some(&1), Some(&17)));
    assert_eq!(hw.cw_suppression, 9);
    assert_eq!(hw.pin_irq, 10);
    assert_eq!(hw.pull_h, 11);
    assert_eq!(hw.pull_l, 12);

    let mut payload = vec![0u8; 120];
    for port in 0..6usize {
        for slot in 0..8usize {
            let offset = port
                .saturating_mul(16)
                .saturating_add(slot.saturating_mul(2));
            let port_value = u16::try_from(port).unwrap_or(0);
            let slot_value = u16::try_from(slot).unwrap_or(0);
            put_u16(
                &mut payload,
                offset,
                port_value.saturating_mul(10).saturating_add(slot_value),
            );
        }
        let offset = 96usize.saturating_add(port.saturating_mul(4));
        let value = u32::try_from(port).unwrap_or(0).saturating_add(1_000);
        put_u32(&mut payload, offset, value);
    }
    let raw = build(0x0A, 0x06, &payload);
    let message = decode(&raw)?;
    check_views(&message, &raw, 0x0A, 0x06, &payload)?;
    let msgpp = variant!(message, MonMsgpp);
    assert_eq!(msgpp.msg[0][0], 0);
    assert_eq!(msgpp.msg[2][3], 23);
    assert_eq!(msgpp.msg[5][7], 57);
    assert_eq!(msgpp.skipped[0], 1_000);
    assert_eq!(msgpp.skipped[5], 1_005);
    Ok(())
}

#[test]
fn mon_io_decodes_ports_and_accessors() -> TestResult {
    let mut payload = vec![0u8; 41];
    put_u32(&mut payload, 0, 10);
    put_u32(&mut payload, 4, 20);
    put_u16(&mut payload, 8, 1);
    put_u16(&mut payload, 10, 2);
    put_u16(&mut payload, 12, 3);
    put_u16(&mut payload, 14, 4);
    put_u32(&mut payload, 20, 100);
    put_u32(&mut payload, 24, 200);
    put_u16(&mut payload, 28, 5);
    put_u16(&mut payload, 30, 6);
    put_u16(&mut payload, 32, 7);
    put_u16(&mut payload, 34, 8);
    let raw = build(0x0A, 0x02, payload.get(..40).unwrap_or_default());
    let message = decode(&raw)?;
    check_views(
        &message,
        &raw,
        0x0A,
        0x02,
        payload.get(..40).unwrap_or_default(),
    )?;
    let io = variant!(message, MonIo);
    assert_eq!(io.port_count(), 2);
    let first = io.port(0).ok_or_else(|| "port 0".to_string())?;
    assert_eq!(
        (
            first.rx_bytes,
            first.tx_bytes,
            first.parity_errs,
            first.framing_errs,
            first.overrun_errs,
            first.break_cond
        ),
        (10, 20, 1, 2, 3, 4)
    );
    let second = io.port(1).ok_or_else(|| "port 1".to_string())?;
    assert_eq!(
        (
            second.rx_bytes,
            second.tx_bytes,
            second.parity_errs,
            second.framing_errs,
            second.overrun_errs,
            second.break_cond
        ),
        (100, 200, 5, 6, 7, 8)
    );
    assert_eq!(io.port(2), None);

    // An empty payload is valid and means no ports.
    let raw = build(0x0A, 0x02, &[]);
    let message = decode(&raw)?;
    let io = variant!(message, MonIo);
    assert_eq!(io.port_count(), 0);
    assert_eq!(io.port(0), None);
    Ok(())
}

#[test]
fn rxm_rawx_decodes_records_and_stddev_codes() -> TestResult {
    let mut payload = vec![0u8; 80];
    put_f64(&mut payload, 0, 123_456.5);
    put_u16(&mut payload, 8, 2_300);
    put_i8(&mut payload, 10, 18);
    put_u8(&mut payload, 11, 2);
    put_u8(&mut payload, 12, 0x01);
    put_u8(&mut payload, 13, 1);
    // Measurement 0 at offset 16.
    put_f64(&mut payload, 16, 20_000_000.25);
    put_f64(&mut payload, 24, 100_000.5);
    put_f32(&mut payload, 32, -1_234.5);
    put_u8(&mut payload, 36, 0);
    put_u8(&mut payload, 37, 1);
    put_u8(&mut payload, 38, 0);
    put_u8(&mut payload, 39, 0);
    put_u16(&mut payload, 40, 1_000);
    put_u8(&mut payload, 42, 45);
    put_u8(&mut payload, 43, 0x13);
    put_u8(&mut payload, 44, 0x0F);
    put_u8(&mut payload, 45, 0x12);
    put_u8(&mut payload, 46, 0x0B);
    // Measurement 1 at offset 48.
    put_f64(&mut payload, 48, 21_000_000.5);
    put_f64(&mut payload, 56, 101_000.25);
    put_f32(&mut payload, 64, 250.5);
    put_u8(&mut payload, 68, 6);
    put_u8(&mut payload, 69, 12);
    put_u8(&mut payload, 70, 2);
    put_u8(&mut payload, 71, 7);
    put_u16(&mut payload, 72, 2_000);
    put_u8(&mut payload, 74, 30);
    put_u8(&mut payload, 75, 0x00);
    put_u8(&mut payload, 76, 0x01);
    put_u8(&mut payload, 77, 0x03);
    put_u8(&mut payload, 78, 0x03);
    let raw = build(0x02, 0x15, &payload);
    let message = decode(&raw)?;
    check_views(&message, &raw, 0x02, 0x15, &payload)?;
    let rawx = variant!(message, RxmRawx);
    assert!(near(rawx.rcv_tow_s, 123_456.5));
    assert_eq!(rawx.week, 2_300);
    assert_eq!(rawx.leap_s, 18);
    assert_eq!(rawx.num_meas, 2);
    assert_eq!(rawx.rec_stat, 0x01);
    assert_eq!(rawx.version, 1);
    assert_eq!(rawx.measurements.len(), 64);
    let first = rawx
        .measurement(0)
        .ok_or_else(|| "measurement 0".to_string())?;
    assert!(near(first.pr_mes_m, 20_000_000.25));
    assert!(near(first.cp_mes_cycles, 100_000.5));
    assert!(near(f64::from(first.do_mes_hz), -1_234.5));
    assert_eq!(first.gnss_id, 0);
    assert_eq!(first.sv_id, 1);
    assert_eq!(first.sig_id, 0);
    assert_eq!(first.freq_id, 0);
    assert_eq!(first.lock_time_ms, 1_000);
    assert_eq!(first.cno_db_hz, 45);
    assert_eq!(first.pr_stddev_raw, 3);
    assert!(near(first.pr_stddev_m, 0.08));
    assert_eq!(first.cp_stddev_raw, 0x0F);
    assert_eq!(first.cp_stddev_cycles, None);
    assert_eq!(first.do_stddev_raw, 2);
    assert!(near(first.do_stddev_hz, 0.008));
    assert_eq!(first.trk_stat, 0x0B);
    let second = rawx
        .measurement(1)
        .ok_or_else(|| "measurement 1".to_string())?;
    assert!(near(second.pr_mes_m, 21_000_000.5));
    assert!(near(second.cp_mes_cycles, 101_000.25));
    assert!(near(f64::from(second.do_mes_hz), 250.5));
    assert_eq!(second.gnss_id, 6);
    assert_eq!(second.sv_id, 12);
    assert_eq!(second.sig_id, 2);
    assert_eq!(second.freq_id, 7);
    assert_eq!(second.lock_time_ms, 2_000);
    assert_eq!(second.cno_db_hz, 30);
    assert_eq!(second.pr_stddev_raw, 0);
    assert!(near(second.pr_stddev_m, 0.01));
    assert_eq!(second.cp_stddev_raw, 1);
    assert_eq!(
        second.cp_stddev_cycles.map(|value| near(value, 0.008)),
        Some(true)
    );
    assert_eq!(second.do_stddev_raw, 3);
    assert!(near(second.do_stddev_hz, 0.016));
    assert_eq!(second.trk_stat, 0x03);
    assert_eq!(rawx.measurement(2), None);

    let mut empty = vec![0u8; 16];
    put_u8(&mut empty, 11, 0);
    let raw = build(0x02, 0x15, &empty);
    let message = decode(&raw)?;
    let rawx = variant!(message, RxmRawx);
    assert_eq!(rawx.num_meas, 0);
    assert_eq!(rawx.measurement(0), None);
    Ok(())
}

#[test]
fn rxm_sfrbx_and_rtcm_decode_fields() -> TestResult {
    let mut payload = vec![0u8; 16];
    put_u8(&mut payload, 0, 0);
    put_u8(&mut payload, 1, 5);
    put_u8(&mut payload, 2, 0);
    put_u8(&mut payload, 3, 0);
    put_u8(&mut payload, 4, 2);
    put_u8(&mut payload, 5, 3);
    put_u8(&mut payload, 6, 2);
    put_u32(&mut payload, 8, 0x1122_3344);
    put_u32(&mut payload, 12, 0xAABB_CCDD);
    let raw = build(0x02, 0x13, &payload);
    let message = decode(&raw)?;
    check_views(&message, &raw, 0x02, 0x13, &payload)?;
    let sfrbx = variant!(message, RxmSfrbx);
    assert_eq!(sfrbx.gnss_id, 0);
    assert_eq!(sfrbx.sv_id, 5);
    assert_eq!(sfrbx.sig_id, 0);
    assert_eq!(sfrbx.freq_id, 0);
    assert_eq!(sfrbx.num_words, 2);
    assert_eq!(sfrbx.chn, 3);
    assert_eq!(sfrbx.version, 2);
    assert_eq!(sfrbx.words.len(), 8);
    assert_eq!(sfrbx.word(0), Some(0x1122_3344));
    assert_eq!(sfrbx.word(1), Some(0xAABB_CCDD));
    assert_eq!(sfrbx.word(2), None);

    let mut payload = vec![0u8; 8];
    put_u8(&mut payload, 0, 1);
    put_u8(&mut payload, 1, 0x05);
    put_u16(&mut payload, 2, 1);
    put_u16(&mut payload, 4, 100);
    put_u16(&mut payload, 6, 1_005);
    let raw = build(0x02, 0x32, &payload);
    let message = decode(&raw)?;
    check_views(&message, &raw, 0x02, 0x32, &payload)?;
    let rtcm = variant!(message, RxmRtcm);
    assert_eq!(rtcm.version, 1);
    assert_eq!(rtcm.flags, 0x05);
    assert_eq!(rtcm.sub_type, 1);
    assert_eq!(rtcm.ref_station, 100);
    assert_eq!(rtcm.msg_type, 1_005);
    Ok(())
}

#[test]
fn rxm_measx_decodes_records_and_scales() -> TestResult {
    let mut payload = vec![0u8; 92];
    put_u8(&mut payload, 0, 1);
    put_u32(&mut payload, 4, 1_000);
    put_u32(&mut payload, 8, 2_000);
    put_u32(&mut payload, 12, 3_000);
    put_u32(&mut payload, 20, 4_000);
    put_u16(&mut payload, 24, 16);
    put_u16(&mut payload, 26, 32);
    put_u16(&mut payload, 28, 48);
    put_u16(&mut payload, 32, 64);
    put_u8(&mut payload, 34, 2);
    put_u8(&mut payload, 35, 0x03);
    // Measurement 0 at offset 44.
    put_u8(&mut payload, 44, 0);
    put_u8(&mut payload, 45, 1);
    put_u8(&mut payload, 46, 40);
    put_u8(&mut payload, 47, 1);
    put_i32(&mut payload, 48, -100);
    put_i32(&mut payload, 52, 200);
    put_u16(&mut payload, 56, 10);
    put_u16(&mut payload, 58, 20);
    put_u32(&mut payload, 60, 2_097_152);
    put_u8(&mut payload, 64, 5);
    put_u8(&mut payload, 65, 3);
    // Measurement 1 at offset 68.
    put_u8(&mut payload, 68, 6);
    put_u8(&mut payload, 69, 13);
    put_u8(&mut payload, 70, 35);
    put_u8(&mut payload, 71, 2);
    put_i32(&mut payload, 72, 100);
    put_i32(&mut payload, 76, -50);
    put_u16(&mut payload, 80, 1);
    put_u16(&mut payload, 82, 2);
    put_u32(&mut payload, 84, 1_048_576);
    put_u8(&mut payload, 88, 7);
    put_u8(&mut payload, 89, 1);
    let raw = build(0x02, 0x14, &payload);
    let message = decode(&raw)?;
    check_views(&message, &raw, 0x02, 0x14, &payload)?;
    let measx = variant!(message, RxmMeasx);
    assert_eq!(measx.version, 1);
    assert_eq!(measx.gps_tow_ms, 1_000);
    assert_eq!(measx.glo_tow_ms, 2_000);
    assert_eq!(measx.bds_tow_ms, 3_000);
    assert_eq!(measx.qzss_tow_ms, 4_000);
    assert_eq!(measx.gps_tow_acc_raw, 16);
    assert!(near(measx.gps_tow_acc_ms, 1.0));
    assert_eq!(measx.glo_tow_acc_raw, 32);
    assert!(near(measx.glo_tow_acc_ms, 2.0));
    assert_eq!(measx.bds_tow_acc_raw, 48);
    assert!(near(measx.bds_tow_acc_ms, 3.0));
    assert_eq!(measx.qzss_tow_acc_raw, 64);
    assert!(near(measx.qzss_tow_acc_ms, 4.0));
    assert_eq!(measx.num_sv, 2);
    assert_eq!(measx.flags, 0x03);
    assert_eq!(measx.measurements.len(), 48);
    let first = measx
        .measurement(0)
        .ok_or_else(|| "measurement 0".to_string())?;
    assert_eq!(first.gnss_id, 0);
    assert_eq!(first.sv_id, 1);
    assert_eq!(first.cno_db_hz, 40);
    assert_eq!(first.mpath_indic, 1);
    assert_eq!(first.doppler_ms_raw, -100);
    assert!(near(first.doppler_mps, -4.0));
    assert_eq!(first.doppler_hz_raw, 200);
    assert!(near(first.doppler_hz, 40.0));
    assert_eq!(first.whole_chips, 10);
    assert_eq!(first.frac_chips, 20);
    assert_eq!(first.code_phase_raw, 2_097_152);
    assert!(near(first.code_phase_ms, 1.0));
    assert_eq!(first.int_code_phase, 5);
    assert_eq!(first.pseu_range_rms_err, 3);
    let second = measx
        .measurement(1)
        .ok_or_else(|| "measurement 1".to_string())?;
    assert_eq!(second.gnss_id, 6);
    assert_eq!(second.sv_id, 13);
    assert_eq!(second.cno_db_hz, 35);
    assert_eq!(second.mpath_indic, 2);
    assert_eq!(second.doppler_ms_raw, 100);
    assert!(near(second.doppler_mps, 4.0));
    assert_eq!(second.doppler_hz_raw, -50);
    assert!(near(second.doppler_hz, -10.0));
    assert_eq!(second.code_phase_raw, 1_048_576);
    assert!(near(second.code_phase_ms, 0.5));
    assert_eq!(second.int_code_phase, 7);
    assert_eq!(second.pseu_range_rms_err, 1);
    assert_eq!(measx.measurement(2), None);

    let empty = vec![0u8; 44];
    let raw = build(0x02, 0x14, &empty);
    let message = decode(&raw)?;
    let measx = variant!(message, RxmMeasx);
    assert_eq!(measx.num_sv, 0);
    assert!(measx.measurements.is_empty());
    assert_eq!(measx.measurement(0), None);
    Ok(())
}

#[test]
fn tim_tp_tm2_and_svin_decode_fields() -> TestResult {
    let mut payload = vec![0u8; 16];
    put_u32(&mut payload, 0, 1_000);
    put_u32(&mut payload, 4, 0x8000_0000);
    put_i32(&mut payload, 8, -25);
    put_u16(&mut payload, 12, 2_300);
    put_u8(&mut payload, 14, 0x23);
    put_u8(&mut payload, 15, 0x12);
    let raw = build(0x0D, 0x01, &payload);
    let message = decode(&raw)?;
    check_views(&message, &raw, 0x0D, 0x01, &payload)?;
    let tp = variant!(message, TimTp);
    assert_eq!(tp.tow_ms, 1_000);
    assert_eq!(tp.tow_sub_ms_raw, 0x8000_0000);
    assert!(near(tp.tow_sub_ms_ms, 0.5));
    assert_eq!(tp.q_err_ps, -25);
    assert_eq!(tp.week, 2_300);
    assert_eq!(tp.flags, 0x23);
    assert_eq!(tp.ref_info, 0x12);

    let mut payload = vec![0u8; 28];
    put_u8(&mut payload, 0, 1);
    put_u8(&mut payload, 1, 0x8B);
    put_u16(&mut payload, 2, 7);
    put_u16(&mut payload, 4, 2_300);
    put_u16(&mut payload, 6, 2_301);
    put_u32(&mut payload, 8, 100);
    put_u32(&mut payload, 12, 200);
    put_u32(&mut payload, 16, 300);
    put_u32(&mut payload, 20, 400);
    put_u32(&mut payload, 24, 500);
    let raw = build(0x0D, 0x03, &payload);
    let message = decode(&raw)?;
    check_views(&message, &raw, 0x0D, 0x03, &payload)?;
    let tm2 = variant!(message, TimTm2);
    assert_eq!(tm2.ch, 1);
    assert_eq!(tm2.flags, 0x8B);
    assert_eq!(tm2.count, 7);
    assert_eq!(tm2.wn_r, 2_300);
    assert_eq!(tm2.wn_f, 2_301);
    assert_eq!(tm2.tow_ms_r, 100);
    assert_eq!(tm2.tow_sub_ms_r_ns, 200);
    assert_eq!(tm2.tow_ms_f, 300);
    assert_eq!(tm2.tow_sub_ms_f_ns, 400);
    assert_eq!(tm2.acc_est_ns, 500);

    let mut payload = vec![0u8; 28];
    put_u32(&mut payload, 0, 60);
    put_i32(&mut payload, 4, 100);
    put_i32(&mut payload, 8, -200);
    put_i32(&mut payload, 12, 300);
    put_u32(&mut payload, 16, 400);
    put_u32(&mut payload, 20, 500);
    put_u8(&mut payload, 24, 1);
    put_u8(&mut payload, 25, 0);
    let raw = build(0x0D, 0x04, &payload);
    let message = decode(&raw)?;
    check_views(&message, &raw, 0x0D, 0x04, &payload)?;
    let svin = variant!(message, TimSvin);
    assert_eq!(svin.dur_s, 60);
    assert_eq!(svin.mean_x_cm, 100);
    assert_eq!(svin.mean_y_cm, -200);
    assert_eq!(svin.mean_z_cm, 300);
    assert_eq!(svin.mean_v_mm2, 400);
    assert_eq!(svin.obs, 500);
    assert_eq!(svin.valid, 1);
    assert_eq!(svin.active, 0);
    Ok(())
}

#[test]
fn unknown_and_generic_frames_are_preserved() -> TestResult {
    // CFG-MSG has no typed decoder and is preserved generically.
    let payload = [0xF0, 0x05, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00];
    let raw = build(0x06, 0x01, &payload);
    let message = decode(&raw)?;
    check_views(&message, &raw, 0x06, 0x01, &payload)?;
    let UbxMessage::Unknown(frame) = message else {
        return Err("expected unknown frame".to_string());
    };
    assert_eq!(frame.class, 0x06);
    assert_eq!(frame.id, 0x01);
    assert_eq!(frame.payload, payload);
    assert_eq!(frame.raw, raw);

    // Unknown class with an empty payload is still a valid eight-byte frame.
    let raw = build(0x99, 0x00, &[]);
    let message = decode(&raw)?;
    let UbxMessage::Unknown(frame) = message else {
        return Err("expected unknown frame".to_string());
    };
    assert_eq!((frame.class, frame.id), (0x99, 0x00));
    assert!(frame.payload.is_empty());
    assert_eq!(raw.len(), 8);

    // A known class/ID is never returned as Unknown.
    let raw = build(0x05, 0x01, &[0x06, 0x01]);
    let message = decode(&raw)?;
    assert!(!matches!(message, UbxMessage::Unknown(_)));
    Ok(())
}

#[test]
fn known_messages_reject_wrong_payload_lengths() -> TestResult {
    // Fixed-size layouts.
    let short = [0u8; 19];
    assert_mismatch(0x01, 0x01, &short, 20)?;
    let long = [0u8; 21];
    assert_mismatch(0x01, 0x01, &long, 20)?;
    assert_mismatch(0x01, 0x02, &[0u8; 27], 28)?;
    assert_mismatch(0x01, 0x03, &[0u8; 15], 16)?;
    assert_mismatch(0x01, 0x04, &[0u8; 17], 18)?;
    assert_mismatch(0x01, 0x11, &[0u8; 19], 20)?;
    assert_mismatch(0x01, 0x12, &[0u8; 35], 36)?;
    assert_mismatch(0x01, 0x20, &[0u8; 15], 16)?;
    assert_mismatch(0x01, 0x21, &[0u8; 19], 20)?;
    assert_mismatch(0x01, 0x22, &[0u8; 19], 20)?;
    assert_mismatch(0x01, 0x26, &[0u8; 23], 24)?;
    assert_mismatch(0x01, 0x3b, &[0u8; 39], 40)?;
    assert_mismatch(0x01, 0x3c, &[0u8; 63], 64)?;
    assert_mismatch(0x05, 0x00, &[0u8; 1], 2)?;
    assert_mismatch(0x05, 0x01, &[0u8; 3], 2)?;
    assert_mismatch(0x0a, 0x06, &[0u8; 119], 120)?;
    assert_mismatch(0x0a, 0x09, &[0u8; 59], 60)?;
    assert_mismatch(0x02, 0x32, &[0u8; 7], 8)?;
    assert_mismatch(0x0d, 0x01, &[0u8; 15], 16)?;
    assert_mismatch(0x0d, 0x03, &[0u8; 27], 28)?;
    assert_mismatch(0x0d, 0x04, &[0u8; 27], 28)?;
    assert_mismatch(0x28, 0x00, &[0u8; 71], 72)?;

    // MON-VER is 40 bytes plus 30-byte extension slots.
    assert_mismatch(0x0a, 0x04, &[0u8; 39], 40)?;
    assert_mismatch(0x0a, 0x04, &[0u8; 41], 70)?;
    assert_mismatch(0x0a, 0x04, &[0u8; 69], 70)?;
    assert_mismatch(0x0a, 0x04, &[0u8; 71], 100)?;
    assert_mismatch(0x0a, 0x04, &vec![0u8; 65_531], 65_530)?;

    // MON-IO is a whole number of 20-byte ports.
    assert_mismatch(0x0a, 0x02, &[0u8; 21], 40)?;
    assert_mismatch(0x0a, 0x02, &[0u8; 39], 40)?;
    assert_mismatch(0x0a, 0x02, &vec![0u8; 65_535], 65_520)?;

    // NAV-SAT, NAV-SIG, and NAV-SVINFO repeat 12, 16, and 12 bytes.
    let mut sat = vec![0u8; 8];
    put_u8(&mut sat, 5, 1);
    assert_mismatch(0x01, 0x35, &sat, 20)?;
    assert_mismatch(0x01, 0x35, &[0u8; 7], 8)?;
    let mut sat = vec![0u8; 20];
    put_u8(&mut sat, 5, 0);
    assert_mismatch(0x01, 0x35, &sat, 8)?;
    let mut sig = vec![0u8; 8];
    put_u8(&mut sig, 5, 1);
    assert_mismatch(0x01, 0x43, &sig, 24)?;
    assert_mismatch(0x01, 0x43, &[0u8; 7], 8)?;
    let mut svinfo = vec![0u8; 8];
    put_u8(&mut svinfo, 4, 1);
    assert_mismatch(0x01, 0x30, &svinfo, 20)?;
    assert_mismatch(0x01, 0x30, &[0u8; 7], 8)?;

    // RXM-RAWX repeats 32-byte measurements, RXM-SFRBX 4-byte words, and
    // RXM-MEASX 24-byte measurements.
    let mut rawx = vec![0u8; 16];
    put_u8(&mut rawx, 11, 1);
    assert_mismatch(0x02, 0x15, &rawx, 48)?;
    assert_mismatch(0x02, 0x15, &[0u8; 15], 16)?;
    let mut sfrbx = vec![0u8; 8];
    put_u8(&mut sfrbx, 4, 1);
    assert_mismatch(0x02, 0x13, &sfrbx, 12)?;
    assert_mismatch(0x02, 0x13, &[0u8; 7], 8)?;
    let mut measx = vec![0u8; 44];
    put_u8(&mut measx, 34, 1);
    assert_mismatch(0x02, 0x14, &measx, 68)?;
    assert_mismatch(0x02, 0x14, &[0u8; 43], 44)?;
    Ok(())
}

#[test]
fn reserved_bytes_are_accepted_and_preserved_in_raw() -> TestResult {
    let mut payload = nav_pvt_payload(84);
    if let Some(reserved) = payload.get_mut(80..84) {
        reserved.copy_from_slice(&[0xFF, 0xEE, 0xDD, 0xCC]);
    }
    let raw = build(0x01, 0x07, &payload);
    let message = decode(&raw)?;
    check_views(&message, &raw, 0x01, 0x07, &payload)?;
    let nav = variant!(message, NavPvt);
    assert_eq!(nav.lat_raw, 471_711_399);
    assert_eq!(raw.get(86..90), Some([0xFF, 0xEE, 0xDD, 0xCC].as_slice()));

    // A fixed message with all-0xFF payload decodes without field rejection.
    let raw = build(0x05, 0x01, &[0xFF, 0xFF]);
    let message = decode(&raw)?;
    let ack = variant!(message, AckAck);
    assert_eq!((ack.cls_id, ack.msg_id), (0xFF, 0xFF));
    Ok(())
}

#[test]
fn frame_checksum_and_sync_errors_are_typed() -> TestResult {
    // ACK-ACK with payload [0x06, 0x01] has checksum CK_A=0x0F, CK_B=0x38.
    let raw = build(0x05, 0x01, &[0x06, 0x01]);
    assert_eq!(raw.get(8..10), Some([0x0F, 0x38].as_slice()));
    let mut corrupted = raw.clone();
    if let Some(last) = corrupted.last_mut() {
        *last ^= 0x01;
    }
    assert_eq!(
        decode_ubx_frame(&corrupted).err(),
        Some(Error::ChecksumMismatch {
            protocol: Protocol::Ubx,
            expected: 0x0F38,
            actual: 0x0F39,
        })
    );
    let mut corrupted = raw.clone();
    if let Some(first_checksum) = corrupted.get_mut(8) {
        *first_checksum ^= 0x01;
    }
    assert_eq!(
        decode_ubx_frame(&corrupted).err(),
        Some(Error::ChecksumMismatch {
            protocol: Protocol::Ubx,
            expected: 0x0F38,
            actual: 0x0E38,
        })
    );

    // Checksum policies do not relax the mandatory UBX checksum.
    for policy in [ChecksumPolicy::Optional, ChecksumPolicy::Ignore] {
        let config = ParserConfig::new().with_checksum_policy(policy);
        assert_eq!(
            decode_ubx_with_config(&corrupted, &config).err(),
            Some(Error::ChecksumMismatch {
                protocol: Protocol::Ubx,
                expected: 0x0F38,
                actual: 0x0E38,
            })
        );
    }

    assert_eq!(
        decode_ubx_frame(&[]).err(),
        Some(Error::Truncated {
            protocol: Protocol::Ubx,
            needed: 8,
            available: 0,
        })
    );
    assert_eq!(
        decode_ubx_frame(&[0xB5]).err(),
        Some(Error::Truncated {
            protocol: Protocol::Ubx,
            needed: 8,
            available: 1,
        })
    );
    assert_eq!(
        decode_ubx_frame(&[0x00, 0x62]).err(),
        Some(Error::MalformedFrame {
            protocol: Protocol::Ubx,
            offset: 0,
        })
    );
    assert_eq!(
        decode_ubx_frame(&[0xB5, 0x00]).err(),
        Some(Error::MalformedFrame {
            protocol: Protocol::Ubx,
            offset: 1,
        })
    );
    assert_eq!(
        decode_ubx_frame(&[0xB5, 0x62]).err(),
        Some(Error::Truncated {
            protocol: Protocol::Ubx,
            needed: 8,
            available: 2,
        })
    );
    assert_eq!(
        decode_ubx_frame(&[0xB5, 0x62, 0x05, 0x01]).err(),
        Some(Error::Truncated {
            protocol: Protocol::Ubx,
            needed: 8,
            available: 4,
        })
    );
    let truncated = raw.get(..8).unwrap_or_default();
    assert_eq!(
        decode_ubx_frame(truncated).err(),
        Some(Error::Truncated {
            protocol: Protocol::Ubx,
            needed: 10,
            available: 8,
        })
    );
    let mut trailing = raw.clone();
    trailing.push(0);
    assert_eq!(
        decode_ubx_frame(&trailing).err(),
        Some(Error::MalformedFrame {
            protocol: Protocol::Ubx,
            offset: raw.len(),
        })
    );
    Ok(())
}

#[test]
fn payload_limit_is_enforced_with_configured_and_default_limits() -> TestResult {
    let payload = [0u8; 33];
    let raw = build(0x42, 0x00, &payload);
    assert!(decode_ubx_frame(&raw).is_ok());
    let Ok(limits) = Limits::default().with_max_ubx_payload(32) else {
        return Err("32 is a valid UBX payload limit".to_string());
    };
    let expected = Error::LimitExceeded {
        limit: LimitKind::MaxUbxPayload,
        value: 33,
        maximum: 32,
    };
    assert_eq!(decode_ubx_frame(&raw).err(), None);
    assert_eq!(decode_frame_with(&raw, &limits).err(), Some(expected));
    let config = ParserConfig::new().with_limits(limits);
    assert_eq!(decode_ubx_with_config(&raw, &config).err(), Some(expected));
    assert_eq!(
        decode_frame_with_config(&raw, &config).err(),
        Some(expected)
    );

    // The limit applies to the declared payload length for known messages too.
    let raw = build(0x01, 0x07, &nav_pvt_payload(84));
    assert!(decode_ubx_frame(&raw).is_ok());
    let Ok(tight) = Limits::default().with_max_ubx_payload(83) else {
        return Err("83 is a valid UBX payload limit".to_string());
    };
    assert_eq!(
        decode_frame_with(&raw, &tight).err(),
        Some(Error::LimitExceeded {
            limit: LimitKind::MaxUbxPayload,
            value: 84,
            maximum: 83,
        })
    );
    Ok(())
}

#[test]
fn every_typed_message_preserves_raw_bytes_and_frame_view() -> TestResult {
    // (class, ID, minimal valid payload length).
    let typed: [(u8, u8, usize); 30] = [
        (0x01, 0x01, 20),
        (0x01, 0x02, 28),
        (0x01, 0x03, 16),
        (0x01, 0x04, 18),
        (0x01, 0x07, 84),
        (0x01, 0x11, 20),
        (0x01, 0x12, 36),
        (0x01, 0x20, 16),
        (0x01, 0x21, 20),
        (0x01, 0x22, 20),
        (0x01, 0x26, 24),
        (0x01, 0x30, 8),
        (0x01, 0x35, 8),
        (0x01, 0x3b, 40),
        (0x01, 0x3c, 64),
        (0x01, 0x43, 8),
        (0x02, 0x13, 8),
        (0x02, 0x14, 44),
        (0x02, 0x15, 16),
        (0x02, 0x32, 8),
        (0x05, 0x00, 2),
        (0x05, 0x01, 2),
        (0x0a, 0x02, 0),
        (0x0a, 0x04, 40),
        (0x0a, 0x06, 120),
        (0x0a, 0x09, 60),
        (0x0d, 0x01, 16),
        (0x0d, 0x03, 28),
        (0x0d, 0x04, 28),
        (0x28, 0x00, 72),
    ];
    for (class, id, size) in typed {
        let payload = vec![0u8; size];
        let raw = build(class, id, &payload);
        let message = decode(&raw)?;
        assert!(
            !matches!(message, UbxMessage::Unknown(_)),
            "class {class:#04x} id {id:#04x} should be typed"
        );
        check_views(&message, &raw, class, id, &payload)?;
        let top = decode_frame(&raw).map_err(|error| format!("{error:?}"))?;
        let Message::Ubx(inner) = top else {
            return Err(format!("expected top-level UBX for class {class:#04x}"));
        };
        assert_eq!(inner.raw(), raw);
    }

    // Generic frames keep their raw bytes too.
    let payload = [1u8, 2, 3, 4];
    let raw = build(0x99, 0x01, &payload);
    let message = decode(&raw)?;
    assert!(matches!(message, UbxMessage::Unknown(_)));
    check_views(&message, &raw, 0x99, 0x01, &payload)?;
    Ok(())
}

#[test]
fn top_level_decode_frame_routes_ubx_and_reports_sync_errors() -> TestResult {
    let raw = build(0x05, 0x01, &[0x06, 0x01]);
    let message = decode_frame(&raw).map_err(|error| format!("{error:?}"))?;
    let Message::Ubx(UbxMessage::AckAck(ack)) = message else {
        return Err("expected top-level UBX ACK-ACK".to_string());
    };
    assert_eq!((ack.cls_id, ack.msg_id), (0x06, 0x01));
    assert_eq!(ack.raw, raw);

    assert_eq!(
        decode_frame(&[0xB5]).err(),
        Some(Error::Truncated {
            protocol: Protocol::Ubx,
            needed: 8,
            available: 1,
        })
    );
    assert_eq!(
        decode_frame(&[0xB5, 0x00]).err(),
        Some(Error::MalformedFrame {
            protocol: Protocol::Ubx,
            offset: 1,
        })
    );
    assert_eq!(
        decode_frame(&[0x00, 0xB5, 0x62]).err(),
        Some(Error::UnknownProtocol { offset: 0 })
    );
    Ok(())
}
