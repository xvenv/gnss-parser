//! UBX payload decoding.
//!
//! Each decoder validates the payload length first, then reads documented
//! fields at their specification offsets. Exact field layouts follow the
//! u-blox F9 HPG 1.51 interface description (protocol 27.50), the u-blox 8/M8
//! receiver description for legacy messages, and the u-blox F10 TIM 3.01
//! interface description for TIM-SVIN; see the research assessment.

use crate::error::{Error, Protocol};
use crate::ubx::message::{
    AckAck, AckNak, HnrPvt, MonHw, MonIo, MonMsgpp, MonVer, NavClock, NavDop, NavPosecef,
    NavPosllh, NavPvt, NavRelposned, NavSat, NavSig, NavStatus, NavSvin, NavSvinfo, NavTimegps,
    NavTimels, NavTimeutc, NavVelecef, NavVelned, RxmMeasx, RxmRawx, RxmRtcm, RxmSfrbx, TimSvin,
    TimTm2, TimTp, UbxFixType, UbxFrame, UbxMessage,
};

const DEG_1E7_PER_DEGREE: f64 = 1e-7;
const DEG_1E5_PER_DEGREE: f64 = 1e-5;
const DEG_1E2_PER_DEGREE: f64 = 1e-2;
const DOP_SCALE: f64 = 0.01;
const TENTH_MILLIMETERS: f64 = 0.1;
const MEASX_TOW_ACC_MS: f64 = 0.0625;

fn read_error(offset: usize) -> Error {
    Error::MalformedFrame {
        protocol: Protocol::Ubx,
        offset,
    }
}

fn u8_at(payload: &[u8], offset: usize) -> Result<u8, Error> {
    crate::ubx::read::u8_at(payload, offset).ok_or_else(|| read_error(offset))
}

fn i8_at(payload: &[u8], offset: usize) -> Result<i8, Error> {
    crate::ubx::read::i8_at(payload, offset).ok_or_else(|| read_error(offset))
}

fn u16_at(payload: &[u8], offset: usize) -> Result<u16, Error> {
    crate::ubx::read::u16_at(payload, offset).ok_or_else(|| read_error(offset))
}

fn i16_at(payload: &[u8], offset: usize) -> Result<i16, Error> {
    crate::ubx::read::i16_at(payload, offset).ok_or_else(|| read_error(offset))
}

fn u32_at(payload: &[u8], offset: usize) -> Result<u32, Error> {
    crate::ubx::read::u32_at(payload, offset).ok_or_else(|| read_error(offset))
}

fn i32_at(payload: &[u8], offset: usize) -> Result<i32, Error> {
    crate::ubx::read::i32_at(payload, offset).ok_or_else(|| read_error(offset))
}

fn f64_at(payload: &[u8], offset: usize) -> Result<f64, Error> {
    crate::ubx::read::f64_at(payload, offset).ok_or_else(|| read_error(offset))
}

fn slice_at(payload: &[u8], offset: usize, length: usize) -> Result<&[u8], Error> {
    crate::ubx::read::slice_at(payload, offset, length).ok_or_else(|| read_error(offset))
}

fn expect_len(payload: &[u8], expected: usize) -> Result<(), Error> {
    if payload.len() == expected {
        Ok(())
    } else {
        Err(Error::LengthMismatch {
            protocol: Protocol::Ubx,
            expected,
            actual: payload.len(),
        })
    }
}

fn expect_record_count(
    payload: &[u8],
    base: usize,
    record_size: usize,
    count: usize,
) -> Result<(), Error> {
    let expected = base.saturating_add(record_size.saturating_mul(count));
    if payload.len() == expected {
        Ok(())
    } else {
        Err(Error::LengthMismatch {
            protocol: Protocol::Ubx,
            expected,
            actual: payload.len(),
        })
    }
}

fn record_length_error(base: usize, record_size: usize, actual: usize) -> Error {
    let max_payload = usize::from(u16::MAX);
    let expected = if actual <= base {
        base
    } else {
        let excess = actual.saturating_sub(base);
        let records = excess
            .saturating_add(record_size.saturating_sub(1))
            .checked_div(record_size)
            .unwrap_or(1);
        let next = base.saturating_add(record_size.saturating_mul(records));
        if next <= max_payload {
            next
        } else {
            // The next aligned boundary cannot be expressed by a 16-bit
            // payload length; report the previous aligned boundary instead.
            let lower = excess.checked_div(record_size).unwrap_or(0);
            base.saturating_add(record_size.saturating_mul(lower))
        }
    };
    Error::LengthMismatch {
        protocol: Protocol::Ubx,
        expected,
        actual,
    }
}

/// Dispatches a well-formed frame to its typed decoder.
///
/// A class/ID combination without a typed decoder becomes
/// [`UbxMessage::Unknown`] with the frame preserved.
pub(crate) fn decode_standard<'a>(
    raw: &'a [u8],
    class: u8,
    id: u8,
    payload: &'a [u8],
) -> Result<UbxMessage<'a>, Error> {
    let message = match (class, id) {
        (0x01, 0x01) => UbxMessage::NavPosecef(decode_nav_posecef(raw, payload)?),
        (0x01, 0x02) => UbxMessage::NavPosllh(decode_nav_posllh(raw, payload)?),
        (0x01, 0x03) => UbxMessage::NavStatus(decode_nav_status(raw, payload)?),
        (0x01, 0x04) => UbxMessage::NavDop(decode_nav_dop(raw, payload)?),
        (0x01, 0x07) => UbxMessage::NavPvt(decode_nav_pvt(raw, payload)?),
        (0x01, 0x11) => UbxMessage::NavVelecef(decode_nav_velecef(raw, payload)?),
        (0x01, 0x12) => UbxMessage::NavVelned(decode_nav_velned(raw, payload)?),
        (0x01, 0x20) => UbxMessage::NavTimegps(decode_nav_timegps(raw, payload)?),
        (0x01, 0x21) => UbxMessage::NavTimeutc(decode_nav_timeutc(raw, payload)?),
        (0x01, 0x22) => UbxMessage::NavClock(decode_nav_clock(raw, payload)?),
        (0x01, 0x26) => UbxMessage::NavTimels(decode_nav_timels(raw, payload)?),
        (0x01, 0x30) => UbxMessage::NavSvinfo(decode_nav_svinfo(raw, payload)?),
        (0x01, 0x35) => UbxMessage::NavSat(decode_nav_sat(raw, payload)?),
        (0x01, 0x3b) => UbxMessage::NavSvin(decode_nav_svin(raw, payload)?),
        (0x01, 0x3c) => UbxMessage::NavRelposned(decode_nav_relposned(raw, payload)?),
        (0x01, 0x43) => UbxMessage::NavSig(decode_nav_sig(raw, payload)?),
        (0x02, 0x13) => UbxMessage::RxmSfrbx(decode_rxm_sfrbx(raw, payload)?),
        (0x02, 0x14) => UbxMessage::RxmMeasx(decode_rxm_measx(raw, payload)?),
        (0x02, 0x15) => UbxMessage::RxmRawx(decode_rxm_rawx(raw, payload)?),
        (0x02, 0x32) => UbxMessage::RxmRtcm(decode_rxm_rtcm(raw, payload)?),
        (0x05, 0x00) => UbxMessage::AckNak(decode_ack_nak(raw, payload)?),
        (0x05, 0x01) => UbxMessage::AckAck(decode_ack_ack(raw, payload)?),
        (0x0a, 0x02) => UbxMessage::MonIo(decode_mon_io(raw, payload)?),
        (0x0a, 0x04) => UbxMessage::MonVer(decode_mon_ver(raw, payload)?),
        (0x0a, 0x06) => UbxMessage::MonMsgpp(decode_mon_msgpp(raw, payload)?),
        (0x0a, 0x09) => UbxMessage::MonHw(decode_mon_hw(raw, payload)?),
        (0x0d, 0x01) => UbxMessage::TimTp(decode_tim_tp(raw, payload)?),
        (0x0d, 0x03) => UbxMessage::TimTm2(decode_tim_tm2(raw, payload)?),
        (0x0d, 0x04) => UbxMessage::TimSvin(decode_tim_svin(raw, payload)?),
        (0x28, 0x00) => UbxMessage::HnrPvt(decode_hnr_pvt(raw, payload)?),
        _ => UbxMessage::Unknown(UbxFrame {
            raw,
            class,
            id,
            payload,
        }),
    };
    Ok(message)
}

fn decode_ack_ack<'a>(raw: &'a [u8], payload: &'a [u8]) -> Result<AckAck<'a>, Error> {
    expect_len(payload, 2)?;
    Ok(AckAck {
        raw,
        cls_id: u8_at(payload, 0)?,
        msg_id: u8_at(payload, 1)?,
    })
}

fn decode_ack_nak<'a>(raw: &'a [u8], payload: &'a [u8]) -> Result<AckNak<'a>, Error> {
    expect_len(payload, 2)?;
    Ok(AckNak {
        raw,
        cls_id: u8_at(payload, 0)?,
        msg_id: u8_at(payload, 1)?,
    })
}

fn decode_nav_posecef<'a>(raw: &'a [u8], payload: &'a [u8]) -> Result<NavPosecef<'a>, Error> {
    expect_len(payload, 20)?;
    Ok(NavPosecef {
        raw,
        i_tow_ms: u32_at(payload, 0)?,
        ecef_x_cm: i32_at(payload, 4)?,
        ecef_y_cm: i32_at(payload, 8)?,
        ecef_z_cm: i32_at(payload, 12)?,
        p_acc_cm: u32_at(payload, 16)?,
    })
}

fn decode_nav_posllh<'a>(raw: &'a [u8], payload: &'a [u8]) -> Result<NavPosllh<'a>, Error> {
    expect_len(payload, 28)?;
    let lon_raw = i32_at(payload, 4)?;
    let lat_raw = i32_at(payload, 8)?;
    Ok(NavPosllh {
        raw,
        i_tow_ms: u32_at(payload, 0)?,
        lon_raw,
        lon_deg: f64::from(lon_raw) * DEG_1E7_PER_DEGREE,
        lat_raw,
        lat_deg: f64::from(lat_raw) * DEG_1E7_PER_DEGREE,
        height_mm: i32_at(payload, 12)?,
        height_msl_mm: i32_at(payload, 16)?,
        h_acc_mm: u32_at(payload, 20)?,
        v_acc_mm: u32_at(payload, 24)?,
    })
}

fn decode_nav_status<'a>(raw: &'a [u8], payload: &'a [u8]) -> Result<NavStatus<'a>, Error> {
    expect_len(payload, 16)?;
    Ok(NavStatus {
        raw,
        i_tow_ms: u32_at(payload, 0)?,
        gps_fix: UbxFixType::from_raw(u8_at(payload, 4)?),
        flags: u8_at(payload, 5)?,
        fix_stat: u8_at(payload, 6)?,
        flags2: u8_at(payload, 7)?,
        ttff_ms: u32_at(payload, 8)?,
        msss_ms: u32_at(payload, 12)?,
    })
}

fn decode_nav_dop<'a>(raw: &'a [u8], payload: &'a [u8]) -> Result<NavDop<'a>, Error> {
    expect_len(payload, 18)?;
    let g_dop_raw = u16_at(payload, 4)?;
    let p_dop_raw = u16_at(payload, 6)?;
    let t_dop_raw = u16_at(payload, 8)?;
    let v_dop_raw = u16_at(payload, 10)?;
    let h_dop_raw = u16_at(payload, 12)?;
    let n_dop_raw = u16_at(payload, 14)?;
    let e_dop_raw = u16_at(payload, 16)?;
    Ok(NavDop {
        raw,
        i_tow_ms: u32_at(payload, 0)?,
        g_dop_raw,
        g_dop: f64::from(g_dop_raw) * DOP_SCALE,
        p_dop_raw,
        p_dop: f64::from(p_dop_raw) * DOP_SCALE,
        t_dop_raw,
        t_dop: f64::from(t_dop_raw) * DOP_SCALE,
        v_dop_raw,
        v_dop: f64::from(v_dop_raw) * DOP_SCALE,
        h_dop_raw,
        h_dop: f64::from(h_dop_raw) * DOP_SCALE,
        n_dop_raw,
        n_dop: f64::from(n_dop_raw) * DOP_SCALE,
        e_dop_raw,
        e_dop: f64::from(e_dop_raw) * DOP_SCALE,
    })
}

fn decode_nav_pvt<'a>(raw: &'a [u8], payload: &'a [u8]) -> Result<NavPvt<'a>, Error> {
    let len = payload.len();
    if len != 84 && len != 88 && len != 92 {
        let expected = if len < 84 {
            84
        } else if len < 88 {
            88
        } else {
            92
        };
        return Err(Error::LengthMismatch {
            protocol: Protocol::Ubx,
            expected,
            actual: len,
        });
    }
    let lon_raw = i32_at(payload, 24)?;
    let lat_raw = i32_at(payload, 28)?;
    let head_mot_raw = i32_at(payload, 64)?;
    let head_acc_raw = u32_at(payload, 72)?;
    let p_dop_raw = u16_at(payload, 76)?;
    let (head_veh_raw, mag_dec_raw, mag_acc_raw) = match len {
        84 => (None, None, None),
        88 => (Some(i32_at(payload, 84)?), None, None),
        _ => (
            Some(i32_at(payload, 84)?),
            Some(i16_at(payload, 88)?),
            Some(u16_at(payload, 90)?),
        ),
    };
    Ok(NavPvt {
        raw,
        i_tow_ms: u32_at(payload, 0)?,
        year: u16_at(payload, 4)?,
        month: u8_at(payload, 6)?,
        day: u8_at(payload, 7)?,
        hour: u8_at(payload, 8)?,
        min: u8_at(payload, 9)?,
        sec: u8_at(payload, 10)?,
        valid: u8_at(payload, 11)?,
        t_acc_ns: u32_at(payload, 12)?,
        nano_ns: i32_at(payload, 16)?,
        fix_type: UbxFixType::from_raw(u8_at(payload, 20)?),
        flags: u8_at(payload, 21)?,
        flags2: u8_at(payload, 22)?,
        num_sv: u8_at(payload, 23)?,
        lon_raw,
        lon_deg: f64::from(lon_raw) * DEG_1E7_PER_DEGREE,
        lat_raw,
        lat_deg: f64::from(lat_raw) * DEG_1E7_PER_DEGREE,
        height_mm: i32_at(payload, 32)?,
        height_msl_mm: i32_at(payload, 36)?,
        h_acc_mm: u32_at(payload, 40)?,
        v_acc_mm: u32_at(payload, 44)?,
        vel_n_mm_s: i32_at(payload, 48)?,
        vel_e_mm_s: i32_at(payload, 52)?,
        vel_d_mm_s: i32_at(payload, 56)?,
        g_speed_mm_s: i32_at(payload, 60)?,
        head_mot_raw,
        head_mot_deg: f64::from(head_mot_raw) * DEG_1E5_PER_DEGREE,
        s_acc_mm_s: u32_at(payload, 68)?,
        head_acc_raw,
        head_acc_deg: f64::from(head_acc_raw) * DEG_1E5_PER_DEGREE,
        p_dop_raw,
        p_dop: f64::from(p_dop_raw) * DOP_SCALE,
        flags3: u16_at(payload, 78)?,
        head_veh_raw,
        head_veh_deg: head_veh_raw.map(|value| f64::from(value) * DEG_1E5_PER_DEGREE),
        mag_dec_raw,
        mag_dec_deg: mag_dec_raw.map(|value| f64::from(value) * DEG_1E2_PER_DEGREE),
        mag_acc_raw,
        mag_acc_deg: mag_acc_raw.map(|value| f64::from(value) * DEG_1E2_PER_DEGREE),
    })
}

fn decode_nav_sat<'a>(raw: &'a [u8], payload: &'a [u8]) -> Result<NavSat<'a>, Error> {
    if payload.len() < 8 {
        return Err(record_length_error(8, 12, payload.len()));
    }
    let num_svs = u8_at(payload, 5)?;
    expect_record_count(payload, 8, 12, usize::from(num_svs))?;
    Ok(NavSat {
        raw,
        i_tow_ms: u32_at(payload, 0)?,
        version: u8_at(payload, 4)?,
        num_svs,
        satellites: slice_at(payload, 8, payload.len().saturating_sub(8))?,
    })
}

fn decode_nav_sig<'a>(raw: &'a [u8], payload: &'a [u8]) -> Result<NavSig<'a>, Error> {
    if payload.len() < 8 {
        return Err(record_length_error(8, 16, payload.len()));
    }
    let num_sigs = u8_at(payload, 5)?;
    expect_record_count(payload, 8, 16, usize::from(num_sigs))?;
    Ok(NavSig {
        raw,
        i_tow_ms: u32_at(payload, 0)?,
        version: u8_at(payload, 4)?,
        num_sigs,
        signals: slice_at(payload, 8, payload.len().saturating_sub(8))?,
    })
}

fn decode_nav_svinfo<'a>(raw: &'a [u8], payload: &'a [u8]) -> Result<NavSvinfo<'a>, Error> {
    if payload.len() < 8 {
        return Err(record_length_error(8, 12, payload.len()));
    }
    let num_ch = u8_at(payload, 4)?;
    expect_record_count(payload, 8, 12, usize::from(num_ch))?;
    Ok(NavSvinfo {
        raw,
        i_tow_ms: u32_at(payload, 0)?,
        num_ch,
        global_flags: u8_at(payload, 5)?,
        channels: slice_at(payload, 8, payload.len().saturating_sub(8))?,
    })
}

fn decode_nav_velned<'a>(raw: &'a [u8], payload: &'a [u8]) -> Result<NavVelned<'a>, Error> {
    expect_len(payload, 36)?;
    let heading_raw = i32_at(payload, 24)?;
    let c_acc_raw = u32_at(payload, 32)?;
    Ok(NavVelned {
        raw,
        i_tow_ms: u32_at(payload, 0)?,
        vel_n_cm_s: i32_at(payload, 4)?,
        vel_e_cm_s: i32_at(payload, 8)?,
        vel_d_cm_s: i32_at(payload, 12)?,
        speed_cm_s: u32_at(payload, 16)?,
        g_speed_cm_s: u32_at(payload, 20)?,
        heading_raw,
        heading_deg: f64::from(heading_raw) * DEG_1E5_PER_DEGREE,
        s_acc_cm_s: u32_at(payload, 28)?,
        c_acc_raw,
        c_acc_deg: f64::from(c_acc_raw) * DEG_1E5_PER_DEGREE,
    })
}

fn decode_nav_velecef<'a>(raw: &'a [u8], payload: &'a [u8]) -> Result<NavVelecef<'a>, Error> {
    expect_len(payload, 20)?;
    Ok(NavVelecef {
        raw,
        i_tow_ms: u32_at(payload, 0)?,
        ecef_vx_cm_s: i32_at(payload, 4)?,
        ecef_vy_cm_s: i32_at(payload, 8)?,
        ecef_vz_cm_s: i32_at(payload, 12)?,
        s_acc_cm_s: u32_at(payload, 16)?,
    })
}

fn decode_nav_timeutc<'a>(raw: &'a [u8], payload: &'a [u8]) -> Result<NavTimeutc<'a>, Error> {
    expect_len(payload, 20)?;
    Ok(NavTimeutc {
        raw,
        i_tow_ms: u32_at(payload, 0)?,
        t_acc_ns: u32_at(payload, 4)?,
        nano_ns: i32_at(payload, 8)?,
        year: u16_at(payload, 12)?,
        month: u8_at(payload, 14)?,
        day: u8_at(payload, 15)?,
        hour: u8_at(payload, 16)?,
        min: u8_at(payload, 17)?,
        sec: u8_at(payload, 18)?,
        valid: u8_at(payload, 19)?,
    })
}

fn decode_nav_timegps<'a>(raw: &'a [u8], payload: &'a [u8]) -> Result<NavTimegps<'a>, Error> {
    expect_len(payload, 16)?;
    Ok(NavTimegps {
        raw,
        i_tow_ms: u32_at(payload, 0)?,
        f_tow_ns: i32_at(payload, 4)?,
        week: i16_at(payload, 8)?,
        leap_s: i8_at(payload, 10)?,
        valid: u8_at(payload, 11)?,
        t_acc_ns: u32_at(payload, 12)?,
    })
}

fn decode_nav_timels<'a>(raw: &'a [u8], payload: &'a [u8]) -> Result<NavTimels<'a>, Error> {
    expect_len(payload, 24)?;
    Ok(NavTimels {
        raw,
        i_tow_ms: u32_at(payload, 0)?,
        version: u8_at(payload, 4)?,
        src_of_curr_ls: u8_at(payload, 8)?,
        curr_ls: i8_at(payload, 9)?,
        src_of_ls_change: u8_at(payload, 10)?,
        ls_change: i8_at(payload, 11)?,
        time_to_ls_event_s: i32_at(payload, 12)?,
        date_of_ls_gps_week: u16_at(payload, 16)?,
        date_of_ls_gps_day: u16_at(payload, 18)?,
        valid: u8_at(payload, 23)?,
    })
}

fn decode_nav_clock<'a>(raw: &'a [u8], payload: &'a [u8]) -> Result<NavClock<'a>, Error> {
    expect_len(payload, 20)?;
    Ok(NavClock {
        raw,
        i_tow_ms: u32_at(payload, 0)?,
        clk_b_ns: i32_at(payload, 4)?,
        clk_d_ns_s: i32_at(payload, 8)?,
        t_acc_ns: u32_at(payload, 12)?,
        f_acc_ps_s: u32_at(payload, 16)?,
    })
}

fn decode_hnr_pvt<'a>(raw: &'a [u8], payload: &'a [u8]) -> Result<HnrPvt<'a>, Error> {
    expect_len(payload, 72)?;
    let lon_raw = i32_at(payload, 20)?;
    let lat_raw = i32_at(payload, 24)?;
    let head_mot_raw = i32_at(payload, 44)?;
    let head_veh_raw = i32_at(payload, 48)?;
    let head_acc_raw = u32_at(payload, 64)?;
    Ok(HnrPvt {
        raw,
        i_tow_ms: u32_at(payload, 0)?,
        year: u16_at(payload, 4)?,
        month: u8_at(payload, 6)?,
        day: u8_at(payload, 7)?,
        hour: u8_at(payload, 8)?,
        min: u8_at(payload, 9)?,
        sec: u8_at(payload, 10)?,
        valid: u8_at(payload, 11)?,
        nano_ns: i32_at(payload, 12)?,
        gps_fix: UbxFixType::from_raw(u8_at(payload, 16)?),
        flags: u8_at(payload, 17)?,
        lon_raw,
        lon_deg: f64::from(lon_raw) * DEG_1E7_PER_DEGREE,
        lat_raw,
        lat_deg: f64::from(lat_raw) * DEG_1E7_PER_DEGREE,
        height_mm: i32_at(payload, 28)?,
        height_msl_mm: i32_at(payload, 32)?,
        g_speed_mm_s: i32_at(payload, 36)?,
        speed_mm_s: i32_at(payload, 40)?,
        head_mot_raw,
        head_mot_deg: f64::from(head_mot_raw) * DEG_1E5_PER_DEGREE,
        head_veh_raw,
        head_veh_deg: f64::from(head_veh_raw) * DEG_1E5_PER_DEGREE,
        h_acc_mm: u32_at(payload, 52)?,
        v_acc_mm: u32_at(payload, 56)?,
        s_acc_mm_s: u32_at(payload, 60)?,
        head_acc_raw,
        head_acc_deg: f64::from(head_acc_raw) * DEG_1E5_PER_DEGREE,
    })
}

fn decode_nav_relposned<'a>(raw: &'a [u8], payload: &'a [u8]) -> Result<NavRelposned<'a>, Error> {
    expect_len(payload, 64)?;
    let rel_pos_heading_raw = i32_at(payload, 24)?;
    let hp_n = i8_at(payload, 32)?;
    let hp_e = i8_at(payload, 33)?;
    let hp_d = i8_at(payload, 34)?;
    let hp_length = i8_at(payload, 35)?;
    let acc_n_raw = u32_at(payload, 36)?;
    let acc_e_raw = u32_at(payload, 40)?;
    let acc_d_raw = u32_at(payload, 44)?;
    let acc_length_raw = u32_at(payload, 48)?;
    let acc_heading_raw = u32_at(payload, 52)?;
    Ok(NavRelposned {
        raw,
        version: u8_at(payload, 0)?,
        ref_station_id: u16_at(payload, 2)?,
        i_tow_ms: u32_at(payload, 4)?,
        rel_pos_n_cm: i32_at(payload, 8)?,
        rel_pos_e_cm: i32_at(payload, 12)?,
        rel_pos_d_cm: i32_at(payload, 16)?,
        rel_pos_length_cm: i32_at(payload, 20)?,
        rel_pos_heading_raw,
        rel_pos_heading_deg: f64::from(rel_pos_heading_raw) * DEG_1E5_PER_DEGREE,
        rel_pos_hp_n_raw: hp_n,
        rel_pos_hp_n_mm: f64::from(hp_n) * TENTH_MILLIMETERS,
        rel_pos_hp_e_raw: hp_e,
        rel_pos_hp_e_mm: f64::from(hp_e) * TENTH_MILLIMETERS,
        rel_pos_hp_d_raw: hp_d,
        rel_pos_hp_d_mm: f64::from(hp_d) * TENTH_MILLIMETERS,
        rel_pos_hp_length_raw: hp_length,
        rel_pos_hp_length_mm: f64::from(hp_length) * TENTH_MILLIMETERS,
        acc_n_raw,
        acc_n_mm: f64::from(acc_n_raw) * TENTH_MILLIMETERS,
        acc_e_raw,
        acc_e_mm: f64::from(acc_e_raw) * TENTH_MILLIMETERS,
        acc_d_raw,
        acc_d_mm: f64::from(acc_d_raw) * TENTH_MILLIMETERS,
        acc_length_raw,
        acc_length_mm: f64::from(acc_length_raw) * TENTH_MILLIMETERS,
        acc_heading_raw,
        acc_heading_deg: f64::from(acc_heading_raw) * DEG_1E5_PER_DEGREE,
        flags: u32_at(payload, 60)?,
    })
}

fn decode_nav_svin<'a>(raw: &'a [u8], payload: &'a [u8]) -> Result<NavSvin<'a>, Error> {
    expect_len(payload, 40)?;
    let mean_x_hp_raw = i8_at(payload, 24)?;
    let mean_y_hp_raw = i8_at(payload, 25)?;
    let mean_z_hp_raw = i8_at(payload, 26)?;
    let mean_acc_raw = u32_at(payload, 28)?;
    Ok(NavSvin {
        raw,
        version: u8_at(payload, 0)?,
        i_tow_ms: u32_at(payload, 4)?,
        dur_s: u32_at(payload, 8)?,
        mean_x_cm: i32_at(payload, 12)?,
        mean_y_cm: i32_at(payload, 16)?,
        mean_z_cm: i32_at(payload, 20)?,
        mean_x_hp_raw,
        mean_x_hp_mm: f64::from(mean_x_hp_raw) * TENTH_MILLIMETERS,
        mean_y_hp_raw,
        mean_y_hp_mm: f64::from(mean_y_hp_raw) * TENTH_MILLIMETERS,
        mean_z_hp_raw,
        mean_z_hp_mm: f64::from(mean_z_hp_raw) * TENTH_MILLIMETERS,
        mean_acc_raw,
        mean_acc_mm: f64::from(mean_acc_raw) * TENTH_MILLIMETERS,
        obs: u32_at(payload, 32)?,
        valid: u8_at(payload, 36)?,
        active: u8_at(payload, 37)?,
    })
}

fn trim_nul(bytes: &[u8]) -> &[u8] {
    match bytes.iter().position(|&byte| byte == 0) {
        Some(position) => bytes.get(..position).unwrap_or(&[]),
        None => bytes,
    }
}

fn decode_mon_ver<'a>(raw: &'a [u8], payload: &'a [u8]) -> Result<MonVer<'a>, Error> {
    if payload.len() < 40 {
        return Err(record_length_error(40, 30, payload.len()));
    }
    let excess = payload.len().saturating_sub(40);
    if excess.checked_rem(30) != Some(0) {
        return Err(record_length_error(40, 30, payload.len()));
    }
    Ok(MonVer {
        raw,
        sw_version: trim_nul(slice_at(payload, 0, 30)?),
        hw_version: trim_nul(slice_at(payload, 30, 10)?),
        extensions: slice_at(payload, 40, excess)?,
    })
}

fn decode_mon_hw<'a>(raw: &'a [u8], payload: &'a [u8]) -> Result<MonHw<'a>, Error> {
    expect_len(payload, 60)?;
    Ok(MonHw {
        raw,
        pin_sel: u32_at(payload, 0)?,
        pin_bank: u32_at(payload, 4)?,
        pin_dir: u32_at(payload, 8)?,
        pin_val: u32_at(payload, 12)?,
        noise_per_ms: u16_at(payload, 16)?,
        agc_cnt: u16_at(payload, 18)?,
        a_status: u8_at(payload, 20)?,
        a_power: u8_at(payload, 21)?,
        flags: u8_at(payload, 22)?,
        used_mask: u32_at(payload, 24)?,
        vp: slice_at(payload, 28, 17)?,
        cw_suppression: u8_at(payload, 45)?,
        pin_irq: u32_at(payload, 48)?,
        pull_h: u32_at(payload, 52)?,
        pull_l: u32_at(payload, 56)?,
    })
}

fn decode_mon_io<'a>(raw: &'a [u8], payload: &'a [u8]) -> Result<MonIo<'a>, Error> {
    if payload.len().checked_rem(20) != Some(0) {
        return Err(record_length_error(0, 20, payload.len()));
    }
    Ok(MonIo {
        raw,
        ports: payload,
    })
}

fn decode_mon_msgpp<'a>(raw: &'a [u8], payload: &'a [u8]) -> Result<MonMsgpp<'a>, Error> {
    expect_len(payload, 120)?;
    let mut msg = [[0u16; 8]; 6];
    if let Some(region) = payload.get(..96) {
        for (port_index, port) in region.as_chunks::<16>().0.iter().enumerate() {
            let Some(slots) = msg.get_mut(port_index) else {
                break;
            };
            for (slot_index, pair) in port.as_chunks::<2>().0.iter().enumerate() {
                if let Some(slot) = slots.get_mut(slot_index) {
                    *slot = u16::from_le_bytes(*pair);
                }
            }
        }
    }
    let mut skipped = [0u32; 6];
    if let Some(region) = payload.get(96..120) {
        for (port_index, group) in region.as_chunks::<4>().0.iter().enumerate() {
            if let Some(slot) = skipped.get_mut(port_index) {
                *slot = u32::from_le_bytes(*group);
            }
        }
    }
    Ok(MonMsgpp { raw, msg, skipped })
}

fn decode_rxm_rawx<'a>(raw: &'a [u8], payload: &'a [u8]) -> Result<RxmRawx<'a>, Error> {
    if payload.len() < 16 {
        return Err(record_length_error(16, 32, payload.len()));
    }
    let num_meas = u8_at(payload, 11)?;
    expect_record_count(payload, 16, 32, usize::from(num_meas))?;
    Ok(RxmRawx {
        raw,
        rcv_tow_s: f64_at(payload, 0)?,
        week: u16_at(payload, 8)?,
        leap_s: i8_at(payload, 10)?,
        num_meas,
        rec_stat: u8_at(payload, 12)?,
        version: u8_at(payload, 13)?,
        measurements: slice_at(payload, 16, payload.len().saturating_sub(16))?,
    })
}

fn decode_rxm_sfrbx<'a>(raw: &'a [u8], payload: &'a [u8]) -> Result<RxmSfrbx<'a>, Error> {
    if payload.len() < 8 {
        return Err(record_length_error(8, 4, payload.len()));
    }
    let num_words = u8_at(payload, 4)?;
    expect_record_count(payload, 8, 4, usize::from(num_words))?;
    Ok(RxmSfrbx {
        raw,
        gnss_id: u8_at(payload, 0)?,
        sv_id: u8_at(payload, 1)?,
        sig_id: u8_at(payload, 2)?,
        freq_id: u8_at(payload, 3)?,
        num_words,
        chn: u8_at(payload, 5)?,
        version: u8_at(payload, 6)?,
        words: slice_at(payload, 8, payload.len().saturating_sub(8))?,
    })
}

fn decode_rxm_rtcm<'a>(raw: &'a [u8], payload: &'a [u8]) -> Result<RxmRtcm<'a>, Error> {
    expect_len(payload, 8)?;
    Ok(RxmRtcm {
        raw,
        version: u8_at(payload, 0)?,
        flags: u8_at(payload, 1)?,
        sub_type: u16_at(payload, 2)?,
        ref_station: u16_at(payload, 4)?,
        msg_type: u16_at(payload, 6)?,
    })
}

fn decode_rxm_measx<'a>(raw: &'a [u8], payload: &'a [u8]) -> Result<RxmMeasx<'a>, Error> {
    if payload.len() < 44 {
        return Err(record_length_error(44, 24, payload.len()));
    }
    let num_sv = u8_at(payload, 34)?;
    expect_record_count(payload, 44, 24, usize::from(num_sv))?;
    let gps_tow_acc_raw = u16_at(payload, 24)?;
    let glo_tow_acc_raw = u16_at(payload, 26)?;
    let bds_tow_acc_raw = u16_at(payload, 28)?;
    let qzss_tow_acc_raw = u16_at(payload, 32)?;
    Ok(RxmMeasx {
        raw,
        version: u8_at(payload, 0)?,
        gps_tow_ms: u32_at(payload, 4)?,
        glo_tow_ms: u32_at(payload, 8)?,
        bds_tow_ms: u32_at(payload, 12)?,
        qzss_tow_ms: u32_at(payload, 20)?,
        gps_tow_acc_raw,
        gps_tow_acc_ms: f64::from(gps_tow_acc_raw) * MEASX_TOW_ACC_MS,
        glo_tow_acc_raw,
        glo_tow_acc_ms: f64::from(glo_tow_acc_raw) * MEASX_TOW_ACC_MS,
        bds_tow_acc_raw,
        bds_tow_acc_ms: f64::from(bds_tow_acc_raw) * MEASX_TOW_ACC_MS,
        qzss_tow_acc_raw,
        qzss_tow_acc_ms: f64::from(qzss_tow_acc_raw) * MEASX_TOW_ACC_MS,
        num_sv,
        flags: u8_at(payload, 35)?,
        measurements: slice_at(payload, 44, payload.len().saturating_sub(44))?,
    })
}

fn decode_tim_tp<'a>(raw: &'a [u8], payload: &'a [u8]) -> Result<TimTp<'a>, Error> {
    expect_len(payload, 16)?;
    let tow_sub_ms_raw = u32_at(payload, 4)?;
    Ok(TimTp {
        raw,
        tow_ms: u32_at(payload, 0)?,
        tow_sub_ms_raw,
        tow_sub_ms_ms: crate::ubx::message::tow_sub_ms_to_ms(tow_sub_ms_raw),
        q_err_ps: i32_at(payload, 8)?,
        week: u16_at(payload, 12)?,
        flags: u8_at(payload, 14)?,
        ref_info: u8_at(payload, 15)?,
    })
}

fn decode_tim_tm2<'a>(raw: &'a [u8], payload: &'a [u8]) -> Result<TimTm2<'a>, Error> {
    expect_len(payload, 28)?;
    Ok(TimTm2 {
        raw,
        ch: u8_at(payload, 0)?,
        flags: u8_at(payload, 1)?,
        count: u16_at(payload, 2)?,
        wn_r: u16_at(payload, 4)?,
        wn_f: u16_at(payload, 6)?,
        tow_ms_r: u32_at(payload, 8)?,
        tow_sub_ms_r_ns: u32_at(payload, 12)?,
        tow_ms_f: u32_at(payload, 16)?,
        tow_sub_ms_f_ns: u32_at(payload, 20)?,
        acc_est_ns: u32_at(payload, 24)?,
    })
}

fn decode_tim_svin<'a>(raw: &'a [u8], payload: &'a [u8]) -> Result<TimSvin<'a>, Error> {
    expect_len(payload, 28)?;
    Ok(TimSvin {
        raw,
        dur_s: u32_at(payload, 0)?,
        mean_x_cm: i32_at(payload, 4)?,
        mean_y_cm: i32_at(payload, 8)?,
        mean_z_cm: i32_at(payload, 12)?,
        mean_v_mm2: u32_at(payload, 16)?,
        obs: u32_at(payload, 20)?,
        valid: u8_at(payload, 24)?,
        active: u8_at(payload, 25)?,
    })
}
