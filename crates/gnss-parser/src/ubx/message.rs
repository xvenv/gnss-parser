//! Typed u-blox UBX message data model.
//!
//! Every message struct borrows its raw frame bytes in `raw` and exposes the
//! payload fields. Wire integers keep their unit in the field name (`_mm`,
//! `_cm`, `_mm_s`, `_cm_s`, `_ms`, `_ns`, `_hz`); fields whose wire scale is
//! not a unit keep the raw integer in a `_raw` field and the converted value
//! in a unit-bearing field (`_deg`, `_m`, `_mm`) or in a dimensionless field
//! for DOP values. Flag bytes and reserved fields remain in raw integer fields
//! or in `raw`; their documented bit layouts are recorded on each field.
//! Repeated blocks remain borrowed slices; per-record accessors decode one
//! record at a time.
//!
//! Range statements in field documentation describe the u-blox wire meaning
//! and are not enforced unless the field documentation says so: raw integers
//! and bit patterns are preserved as received. Layout and count fields that
//! determine payload lengths are validated by the decoder.

use crate::ubx::read;

/// One well-formed UBX frame without typed payload decoding.
///
/// Used for messages that have no typed decoder in this crate, including the
/// `CFG-*` class and unknown classes and IDs. The raw frame, class, ID, and
/// payload are preserved.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct UbxFrame<'a> {
    /// Raw frame bytes, including sync, header, payload, and checksum.
    pub raw: &'a [u8],
    /// Message class byte.
    pub class: u8,
    /// Message ID byte.
    pub id: u8,
    /// Payload bytes, excluding sync, header, and checksum.
    pub payload: &'a [u8],
}

/// UBX navigation fix type (`fixType` / `gpsFix`).
///
/// Values outside the documented `0..=5` range are preserved as `Other`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum UbxFixType {
    /// `0`, no fix.
    NoFix,
    /// `1`, dead reckoning only.
    DeadReckoningOnly,
    /// `2`, 2D fix.
    TwoD,
    /// `3`, 3D fix.
    ThreeD,
    /// `4`, GNSS combined with dead reckoning.
    GnssDeadReckoning,
    /// `5`, time-only fix.
    TimeOnly,
    /// Any other raw value, preserved.
    Other(u8),
}

impl UbxFixType {
    pub(crate) const fn from_raw(value: u8) -> Self {
        match value {
            0 => Self::NoFix,
            1 => Self::DeadReckoningOnly,
            2 => Self::TwoD,
            3 => Self::ThreeD,
            4 => Self::GnssDeadReckoning,
            5 => Self::TimeOnly,
            other => Self::Other(other),
        }
    }
}

/// UBX-NAV-POSECEF: position solution in ECEF.
#[derive(Debug, Clone, Copy, PartialEq)]
#[non_exhaustive]
pub struct NavPosecef<'a> {
    /// Raw frame bytes.
    pub raw: &'a [u8],
    /// GPS time of week in milliseconds.
    pub i_tow_ms: u32,
    /// ECEF X coordinate in centimeters.
    pub ecef_x_cm: i32,
    /// ECEF Y coordinate in centimeters.
    pub ecef_y_cm: i32,
    /// ECEF Z coordinate in centimeters.
    pub ecef_z_cm: i32,
    /// Position accuracy estimate in centimeters.
    pub p_acc_cm: u32,
}

/// UBX-NAV-POSLLH: geodetic position solution.
#[derive(Debug, Clone, Copy, PartialEq)]
#[non_exhaustive]
pub struct NavPosllh<'a> {
    /// Raw frame bytes.
    pub raw: &'a [u8],
    /// GPS time of week in milliseconds.
    pub i_tow_ms: u32,
    /// Longitude wire integer in units of `1e-7` degrees.
    pub lon_raw: i32,
    /// Longitude in decimal degrees.
    pub lon_deg: f64,
    /// Latitude wire integer in units of `1e-7` degrees.
    pub lat_raw: i32,
    /// Latitude in decimal degrees.
    pub lat_deg: f64,
    /// Height above the ellipsoid in millimeters.
    pub height_mm: i32,
    /// Height above mean sea level in millimeters.
    pub height_msl_mm: i32,
    /// Horizontal accuracy estimate in millimeters.
    pub h_acc_mm: u32,
    /// Vertical accuracy estimate in millimeters.
    pub v_acc_mm: u32,
}

/// UBX-NAV-STATUS: receiver navigation status.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct NavStatus<'a> {
    /// Raw frame bytes.
    pub raw: &'a [u8],
    /// GPS time of week in milliseconds.
    pub i_tow_ms: u32,
    /// GPS fix type.
    pub gps_fix: UbxFixType,
    /// Bit 0: `gpsFixOk`; bit 1: `diffSoln`; bit 2: `wknSet`; bit 3: `towSet`.
    pub flags: u8,
    /// Bit 0: `diffCorr`; bit 1: `carrSolnValid`; bits 7..=6: `mapMatching`.
    pub fix_stat: u8,
    /// Bits 1..=0: `psmState`; bits 4..=3: `spoofDetState`; bits 7..=6:
    /// `carrSoln` (0 none, 1 float, 2 fixed).
    pub flags2: u8,
    /// Time to first fix in milliseconds.
    pub ttff_ms: u32,
    /// Milliseconds since startup or reset.
    pub msss_ms: u32,
}

/// UBX-NAV-DOP: dilution of precision.
#[derive(Debug, Clone, Copy, PartialEq)]
#[non_exhaustive]
pub struct NavDop<'a> {
    /// Raw frame bytes.
    pub raw: &'a [u8],
    /// GPS time of week in milliseconds.
    pub i_tow_ms: u32,
    /// Geometric DOP wire integer (scale `0.01`).
    pub g_dop_raw: u16,
    /// Geometric DOP.
    pub g_dop: f64,
    /// Position DOP wire integer (scale `0.01`).
    pub p_dop_raw: u16,
    /// Position DOP.
    pub p_dop: f64,
    /// Time DOP wire integer (scale `0.01`).
    pub t_dop_raw: u16,
    /// Time DOP.
    pub t_dop: f64,
    /// Vertical DOP wire integer (scale `0.01`).
    pub v_dop_raw: u16,
    /// Vertical DOP.
    pub v_dop: f64,
    /// Horizontal DOP wire integer (scale `0.01`).
    pub h_dop_raw: u16,
    /// Horizontal DOP.
    pub h_dop: f64,
    /// Northing DOP wire integer (scale `0.01`).
    pub n_dop_raw: u16,
    /// Northing DOP.
    pub n_dop: f64,
    /// Easting DOP wire integer (scale `0.01`).
    pub e_dop_raw: u16,
    /// Easting DOP.
    pub e_dop: f64,
}

/// UBX-NAV-PVT: navigation position, velocity, and time solution.
///
/// Accepts the 84-byte u-blox M8 layout, an 88-byte layout with the vehicle
/// heading, and the 92-byte F9 HPG layout that adds magnetic declination
/// fields. Missing trailing fields are `None`.
#[derive(Debug, Clone, Copy, PartialEq)]
#[non_exhaustive]
pub struct NavPvt<'a> {
    /// Raw frame bytes.
    pub raw: &'a [u8],
    /// GPS time of week in milliseconds.
    pub i_tow_ms: u32,
    /// UTC year.
    pub year: u16,
    /// UTC month, `1..=12`.
    pub month: u8,
    /// UTC day of month, `1..=31`.
    pub day: u8,
    /// UTC hour, `0..=23`.
    pub hour: u8,
    /// UTC minute, `0..=59`.
    pub min: u8,
    /// UTC second, `0..=60`.
    pub sec: u8,
    /// Bit 0: `validDate`; bit 1: `validTime`; bit 2: `fullyResolved`;
    /// bit 3: `validMag`.
    pub valid: u8,
    /// Time accuracy estimate in nanoseconds.
    pub t_acc_ns: u32,
    /// Fraction of a second in nanoseconds, `-1e9..=1e9`.
    pub nano_ns: i32,
    /// GNSS fix type.
    pub fix_type: UbxFixType,
    /// Bit 0: `gnssFixOK`; bit 1: `diffSoln`; bits 4..=2: `psmState`;
    /// bit 5: `headVehValid`; bits 7..=6: `carrSoln`.
    pub flags: u8,
    /// Bit 5: `confirmedAvai`; bit 6: `confirmedDate`; bit 7: `confirmedTime`.
    pub flags2: u8,
    /// Number of satellites used in the navigation solution.
    pub num_sv: u8,
    /// Longitude wire integer in units of `1e-7` degrees.
    pub lon_raw: i32,
    /// Longitude in decimal degrees.
    pub lon_deg: f64,
    /// Latitude wire integer in units of `1e-7` degrees.
    pub lat_raw: i32,
    /// Latitude in decimal degrees.
    pub lat_deg: f64,
    /// Height above the ellipsoid in millimeters.
    pub height_mm: i32,
    /// Height above mean sea level in millimeters.
    pub height_msl_mm: i32,
    /// Horizontal accuracy estimate in millimeters.
    pub h_acc_mm: u32,
    /// Vertical accuracy estimate in millimeters.
    pub v_acc_mm: u32,
    /// NED north velocity in millimeters per second.
    pub vel_n_mm_s: i32,
    /// NED east velocity in millimeters per second.
    pub vel_e_mm_s: i32,
    /// NED down velocity in millimeters per second.
    pub vel_d_mm_s: i32,
    /// Ground speed (2D) in millimeters per second.
    pub g_speed_mm_s: i32,
    /// Heading of motion (2D) wire integer in units of `1e-5` degrees.
    pub head_mot_raw: i32,
    /// Heading of motion (2D) in decimal degrees.
    pub head_mot_deg: f64,
    /// Speed accuracy estimate in millimeters per second.
    pub s_acc_mm_s: u32,
    /// Heading accuracy estimate wire integer in units of `1e-5` degrees.
    pub head_acc_raw: u32,
    /// Heading accuracy estimate in decimal degrees.
    pub head_acc_deg: f64,
    /// Position DOP wire integer (scale `0.01`).
    pub p_dop_raw: u16,
    /// Position DOP.
    pub p_dop: f64,
    /// Bit 0: `invalidLlh`; bits 4..=1: `lastCorrection`; bit 13: `authTime`;
    /// bit 14: `nmaFixStatus`.
    pub flags3: u16,
    /// Heading of vehicle (2D) wire integer in units of `1e-5` degrees, when
    /// the payload includes field 84.
    pub head_veh_raw: Option<i32>,
    /// Heading of vehicle (2D) in decimal degrees, when available.
    pub head_veh_deg: Option<f64>,
    /// Magnetic declination wire integer in units of `1e-2` degrees, when the
    /// payload includes field 88.
    pub mag_dec_raw: Option<i16>,
    /// Magnetic declination in decimal degrees, when available.
    pub mag_dec_deg: Option<f64>,
    /// Magnetic declination accuracy wire integer in units of `1e-2` degrees,
    /// when available.
    pub mag_acc_raw: Option<u16>,
    /// Magnetic declination accuracy in decimal degrees, when available.
    pub mag_acc_deg: Option<f64>,
}

/// One satellite entry of UBX-NAV-SAT.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct NavSatSv {
    /// GNSS identifier.
    pub gnss_id: u8,
    /// Satellite identifier within the GNSS.
    pub sv_id: u8,
    /// Carrier-to-noise ratio in dB-Hz.
    pub cno_db_hz: u8,
    /// Elevation in integer degrees (unknown when out of range).
    pub elevation_deg: i8,
    /// Azimuth in integer degrees (unknown when elevation is out of range).
    pub azimuth_deg: i16,
    /// Pseudorange residual wire integer (scale `0.1` m).
    pub pr_res_raw: i16,
    /// Pseudorange residual in meters.
    pub pr_res_m: f64,
    /// Bits 2..=0: `qualityInd`; bit 3: `svUsed`; bits 5..=4: `health`;
    /// bit 6: `diffCorr`; bit 7: `smoothed`; bits 10..=8: `orbitSource`;
    /// bit 11: `ephAvail`; bit 12: `almAvail`; bit 13: `anoAvail`;
    /// bit 14: `aopAvail`; bit 16: `sbasCorrUsed`; bit 17: `rtcmCorrUsed`;
    /// bit 18: `slasCorrUsed`; bit 19: `spartnCorrUsed`; bit 20: `prCorrUsed`;
    /// bit 21: `crCorrUsed`; bit 22: `doCorrUsed`; bit 23: `clasCorrUsed`.
    pub flags: u32,
}

/// UBX-NAV-SAT: satellite information.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct NavSat<'a> {
    /// Raw frame bytes.
    pub raw: &'a [u8],
    /// GPS time of week in milliseconds.
    pub i_tow_ms: u32,
    /// Message version.
    pub version: u8,
    /// Number of satellites in the repeated block.
    pub num_svs: u8,
    /// Raw repeated block of 12-byte satellite records.
    pub satellites: &'a [u8],
}

impl NavSat<'_> {
    /// Decodes the satellite record at `index`, or returns `None` when the
    /// index is out of range.
    #[must_use]
    pub fn satellite(&self, index: usize) -> Option<NavSatSv> {
        let start = index.checked_mul(12)?;
        let record = read::slice_at(self.satellites, start, 12)?;
        let pr_res_raw = read::i16_at(record, 6)?;
        Some(NavSatSv {
            gnss_id: read::u8_at(record, 0)?,
            sv_id: read::u8_at(record, 1)?,
            cno_db_hz: read::u8_at(record, 2)?,
            elevation_deg: read::i8_at(record, 3)?,
            azimuth_deg: read::i16_at(record, 4)?,
            pr_res_raw,
            pr_res_m: f64::from(pr_res_raw) * 0.1,
            flags: read::u32_at(record, 8)?,
        })
    }
}

/// One signal entry of UBX-NAV-SIG.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct NavSigSignal {
    /// GNSS identifier.
    pub gnss_id: u8,
    /// Satellite identifier within the GNSS.
    pub sv_id: u8,
    /// Signal identifier.
    pub sig_id: u8,
    /// GLONASS frequency slot plus 7.
    pub freq_id: u8,
    /// Pseudorange residual wire integer (scale `0.1` m).
    pub pr_res_raw: i16,
    /// Pseudorange residual in meters.
    pub pr_res_m: f64,
    /// Carrier-to-noise density ratio in dB-Hz.
    pub cno_db_hz: u8,
    /// Signal quality indicator, `0..=7`.
    pub quality_ind: u8,
    /// Correction source code.
    pub corr_source: u8,
    /// Ionospheric model code.
    pub iono_model: u8,
    /// Bits 1..=0: `health`; bit 2: `prSmoothed`; bit 3: `prUsed`;
    /// bit 4: `crUsed`; bit 5: `doUsed`; bit 6: `prCorrUsed`;
    /// bit 7: `crCorrUsed`; bit 8: `doCorrUsed`; bit 9: `authStatus`.
    pub sig_flags: u16,
}

/// UBX-NAV-SIG: signal information.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct NavSig<'a> {
    /// Raw frame bytes.
    pub raw: &'a [u8],
    /// GPS time of week in milliseconds.
    pub i_tow_ms: u32,
    /// Message version.
    pub version: u8,
    /// Number of signals in the repeated block.
    pub num_sigs: u8,
    /// Raw repeated block of 16-byte signal records.
    pub signals: &'a [u8],
}

impl NavSig<'_> {
    /// Decodes the signal record at `index`, or returns `None` when the index
    /// is out of range.
    #[must_use]
    pub fn signal(&self, index: usize) -> Option<NavSigSignal> {
        let start = index.checked_mul(16)?;
        let record = read::slice_at(self.signals, start, 16)?;
        let pr_res_raw = read::i16_at(record, 4)?;
        Some(NavSigSignal {
            gnss_id: read::u8_at(record, 0)?,
            sv_id: read::u8_at(record, 1)?,
            sig_id: read::u8_at(record, 2)?,
            freq_id: read::u8_at(record, 3)?,
            pr_res_raw,
            pr_res_m: f64::from(pr_res_raw) * 0.1,
            cno_db_hz: read::u8_at(record, 6)?,
            quality_ind: read::u8_at(record, 7)?,
            corr_source: read::u8_at(record, 8)?,
            iono_model: read::u8_at(record, 9)?,
            sig_flags: read::u16_at(record, 10)?,
        })
    }
}

/// One channel entry of UBX-NAV-SVINFO.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NavSvInfoChannel {
    /// Channel number, `255` for SVs not assigned to a channel.
    pub chn: u8,
    /// Satellite ID (single `svid` numbering).
    pub svid: u8,
    /// Bit 0: `svUsed`; bit 1: `diffCorr`; bit 2: `orbitAvail`; bit 3:
    /// `orbitEph`; bit 4: `unhealthy`; bit 5: `orbitAlm`; bit 6: `orbitAop`;
    /// bit 7: `smoothed`.
    pub flags: u8,
    /// Bits 3..=0: `qualityInd`.
    pub quality: u8,
    /// Carrier-to-noise ratio in dB-Hz.
    pub cno_db_hz: u8,
    /// Elevation in integer degrees.
    pub elevation_deg: i8,
    /// Azimuth in integer degrees.
    pub azimuth_deg: i16,
    /// Pseudorange residual in centimeters.
    pub pr_res_cm: i32,
}

/// UBX-NAV-SVINFO: space vehicle information (legacy).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct NavSvinfo<'a> {
    /// Raw frame bytes.
    pub raw: &'a [u8],
    /// GPS time of week in milliseconds.
    pub i_tow_ms: u32,
    /// Number of channels in the repeated block.
    pub num_ch: u8,
    /// Bits 2..=0: `chipGen` hardware generation.
    pub global_flags: u8,
    /// Raw repeated block of 12-byte channel records.
    pub channels: &'a [u8],
}

impl NavSvinfo<'_> {
    /// Decodes the channel record at `index`, or returns `None` when the index
    /// is out of range.
    #[must_use]
    pub fn channel(&self, index: usize) -> Option<NavSvInfoChannel> {
        let start = index.checked_mul(12)?;
        let record = read::slice_at(self.channels, start, 12)?;
        Some(NavSvInfoChannel {
            chn: read::u8_at(record, 0)?,
            svid: read::u8_at(record, 1)?,
            flags: read::u8_at(record, 2)?,
            quality: read::u8_at(record, 3)?,
            cno_db_hz: read::u8_at(record, 4)?,
            elevation_deg: read::i8_at(record, 5)?,
            azimuth_deg: read::i16_at(record, 6)?,
            pr_res_cm: read::i32_at(record, 8)?,
        })
    }
}

/// UBX-NAV-VELNED: velocity solution in NED.
#[derive(Debug, Clone, Copy, PartialEq)]
#[non_exhaustive]
pub struct NavVelned<'a> {
    /// Raw frame bytes.
    pub raw: &'a [u8],
    /// GPS time of week in milliseconds.
    pub i_tow_ms: u32,
    /// North velocity in centimeters per second.
    pub vel_n_cm_s: i32,
    /// East velocity in centimeters per second.
    pub vel_e_cm_s: i32,
    /// Down velocity in centimeters per second.
    pub vel_d_cm_s: i32,
    /// Speed (3D) in centimeters per second.
    pub speed_cm_s: u32,
    /// Ground speed (2D) in centimeters per second.
    pub g_speed_cm_s: u32,
    /// Heading of motion (2D) wire integer in units of `1e-5` degrees.
    pub heading_raw: i32,
    /// Heading of motion (2D) in decimal degrees.
    pub heading_deg: f64,
    /// Speed accuracy estimate in centimeters per second.
    pub s_acc_cm_s: u32,
    /// Course/heading accuracy wire integer in units of `1e-5` degrees.
    pub c_acc_raw: u32,
    /// Course/heading accuracy in decimal degrees.
    pub c_acc_deg: f64,
}

/// UBX-NAV-VELECEF: velocity solution in ECEF.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct NavVelecef<'a> {
    /// Raw frame bytes.
    pub raw: &'a [u8],
    /// GPS time of week in milliseconds.
    pub i_tow_ms: u32,
    /// ECEF X velocity in centimeters per second.
    pub ecef_vx_cm_s: i32,
    /// ECEF Y velocity in centimeters per second.
    pub ecef_vy_cm_s: i32,
    /// ECEF Z velocity in centimeters per second.
    pub ecef_vz_cm_s: i32,
    /// Speed accuracy estimate in centimeters per second.
    pub s_acc_cm_s: u32,
}

/// UBX-NAV-TIMEUTC: UTC time solution.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct NavTimeutc<'a> {
    /// Raw frame bytes.
    pub raw: &'a [u8],
    /// GPS time of week in milliseconds.
    pub i_tow_ms: u32,
    /// Time accuracy estimate in nanoseconds.
    pub t_acc_ns: u32,
    /// Fraction of a second in nanoseconds, `-1e9..=1e9`.
    pub nano_ns: i32,
    /// UTC year.
    pub year: u16,
    /// UTC month, `1..=12`.
    pub month: u8,
    /// UTC day of month, `1..=31`.
    pub day: u8,
    /// UTC hour, `0..=23`.
    pub hour: u8,
    /// UTC minute, `0..=59`.
    pub min: u8,
    /// UTC second, `0..=60`.
    pub sec: u8,
    /// Bit 0: `validTOW`; bit 1: `validWKN`; bit 2: `validUTC`;
    /// bit 3: `authStatus`; bits 7..=4: `utcStandard`.
    pub valid: u8,
}

/// UBX-NAV-TIMEGPS: GPS time solution.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct NavTimegps<'a> {
    /// Raw frame bytes.
    pub raw: &'a [u8],
    /// GPS time of week in milliseconds.
    pub i_tow_ms: u32,
    /// Fractional part of `i_tow_ms` in nanoseconds, within `-500000..=500000`.
    pub f_tow_ns: i32,
    /// GPS week number.
    pub week: i16,
    /// GPS leap seconds (GPS minus UTC).
    pub leap_s: i8,
    /// Bit 0: `towValid`; bit 1: `weekValid`; bit 2: `leapSValid`.
    pub valid: u8,
    /// Time accuracy estimate in nanoseconds.
    pub t_acc_ns: u32,
}

/// UBX-NAV-TIMELS: leap second event information.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct NavTimels<'a> {
    /// Raw frame bytes.
    pub raw: &'a [u8],
    /// GPS time of week in milliseconds.
    pub i_tow_ms: u32,
    /// Message version.
    pub version: u8,
    /// Current leap second source code.
    pub src_of_curr_ls: u8,
    /// Current number of leap seconds in seconds.
    pub curr_ls: i8,
    /// Future leap second event source code.
    pub src_of_ls_change: u8,
    /// Future leap second change in seconds: `+1`, `-1`, or `0`.
    pub ls_change: i8,
    /// Seconds to the next leap second event, or from the last event when
    /// negative.
    pub time_to_ls_event_s: i32,
    /// GPS week number of the leap second event.
    pub date_of_ls_gps_week: u16,
    /// GPS day of week of the leap second event.
    pub date_of_ls_gps_day: u16,
    /// Bit 0: current leap seconds valid; bit 1: time to event valid.
    pub valid: u8,
}

/// UBX-NAV-CLOCK: clock solution.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct NavClock<'a> {
    /// Raw frame bytes.
    pub raw: &'a [u8],
    /// GPS time of week in milliseconds.
    pub i_tow_ms: u32,
    /// Clock bias in nanoseconds.
    pub clk_b_ns: i32,
    /// Clock drift in nanoseconds per second.
    pub clk_d_ns_s: i32,
    /// Time accuracy estimate in nanoseconds.
    pub t_acc_ns: u32,
    /// Frequency accuracy estimate in picoseconds per second.
    pub f_acc_ps_s: u32,
}

/// UBX-HNR-PVT: high-rate position, velocity, and time solution.
#[derive(Debug, Clone, Copy, PartialEq)]
#[non_exhaustive]
pub struct HnrPvt<'a> {
    /// Raw frame bytes.
    pub raw: &'a [u8],
    /// GPS time of week in milliseconds.
    pub i_tow_ms: u32,
    /// UTC year.
    pub year: u16,
    /// UTC month, `1..=12`.
    pub month: u8,
    /// UTC day of month, `1..=31`.
    pub day: u8,
    /// UTC hour, `0..=23`.
    pub hour: u8,
    /// UTC minute, `0..=59`.
    pub min: u8,
    /// UTC second, `0..=60`.
    pub sec: u8,
    /// Bit 0: `validDate`; bit 1: `validTime`; bit 2: `fullyResolved`.
    pub valid: u8,
    /// Fraction of a second in nanoseconds, `-1e9..=1e9`.
    pub nano_ns: i32,
    /// GPS fix type.
    pub gps_fix: UbxFixType,
    /// Bit 0: `gpsFixOK`; bit 1: `diffSoln`; bit 2: `wknSet`; bit 3: `towSet`;
    /// bit 4: `headVehValid`.
    pub flags: u8,
    /// Longitude wire integer in units of `1e-7` degrees.
    pub lon_raw: i32,
    /// Longitude in decimal degrees.
    pub lon_deg: f64,
    /// Latitude wire integer in units of `1e-7` degrees.
    pub lat_raw: i32,
    /// Latitude in decimal degrees.
    pub lat_deg: f64,
    /// Height above the ellipsoid in millimeters.
    pub height_mm: i32,
    /// Height above mean sea level in millimeters.
    pub height_msl_mm: i32,
    /// Ground speed (2D) in millimeters per second.
    pub g_speed_mm_s: i32,
    /// Speed (3D) in millimeters per second.
    pub speed_mm_s: i32,
    /// Heading of motion (2D) wire integer in units of `1e-5` degrees.
    pub head_mot_raw: i32,
    /// Heading of motion (2D) in decimal degrees.
    pub head_mot_deg: f64,
    /// Heading of vehicle (2D) wire integer in units of `1e-5` degrees.
    pub head_veh_raw: i32,
    /// Heading of vehicle (2D) in decimal degrees.
    pub head_veh_deg: f64,
    /// Horizontal accuracy estimate in millimeters.
    pub h_acc_mm: u32,
    /// Vertical accuracy estimate in millimeters.
    pub v_acc_mm: u32,
    /// Speed accuracy estimate in millimeters per second.
    pub s_acc_mm_s: u32,
    /// Heading accuracy wire integer in units of `1e-5` degrees.
    pub head_acc_raw: u32,
    /// Heading accuracy in decimal degrees.
    pub head_acc_deg: f64,
}

/// UBX-NAV-RELPOSNED: relative positioning information in the NED frame.
#[derive(Debug, Clone, Copy, PartialEq)]
#[non_exhaustive]
pub struct NavRelposned<'a> {
    /// Raw frame bytes.
    pub raw: &'a [u8],
    /// Message version (`0x01`).
    pub version: u8,
    /// Reference station ID, `0..=4095`.
    pub ref_station_id: u16,
    /// GPS time of week in milliseconds.
    pub i_tow_ms: u32,
    /// North relative position component in centimeters.
    pub rel_pos_n_cm: i32,
    /// East relative position component in centimeters.
    pub rel_pos_e_cm: i32,
    /// Down relative position component in centimeters.
    pub rel_pos_d_cm: i32,
    /// Length of the relative position vector in centimeters.
    pub rel_pos_length_cm: i32,
    /// Heading of the relative position vector wire integer in units of
    /// `1e-5` degrees.
    pub rel_pos_heading_raw: i32,
    /// Heading of the relative position vector in decimal degrees.
    pub rel_pos_heading_deg: f64,
    /// High-precision north component wire integer (scale `0.1` mm).
    pub rel_pos_hp_n_raw: i8,
    /// High-precision north component in millimeters.
    pub rel_pos_hp_n_mm: f64,
    /// High-precision east component wire integer (scale `0.1` mm).
    pub rel_pos_hp_e_raw: i8,
    /// High-precision east component in millimeters.
    pub rel_pos_hp_e_mm: f64,
    /// High-precision down component wire integer (scale `0.1` mm).
    pub rel_pos_hp_d_raw: i8,
    /// High-precision down component in millimeters.
    pub rel_pos_hp_d_mm: f64,
    /// High-precision length component wire integer (scale `0.1` mm).
    pub rel_pos_hp_length_raw: i8,
    /// High-precision length component in millimeters.
    pub rel_pos_hp_length_mm: f64,
    /// North accuracy wire integer (scale `0.1` mm).
    pub acc_n_raw: u32,
    /// North accuracy in millimeters.
    pub acc_n_mm: f64,
    /// East accuracy wire integer (scale `0.1` mm).
    pub acc_e_raw: u32,
    /// East accuracy in millimeters.
    pub acc_e_mm: f64,
    /// Down accuracy wire integer (scale `0.1` mm).
    pub acc_d_raw: u32,
    /// Down accuracy in millimeters.
    pub acc_d_mm: f64,
    /// Length accuracy wire integer (scale `0.1` mm).
    pub acc_length_raw: u32,
    /// Length accuracy in millimeters.
    pub acc_length_mm: f64,
    /// Heading accuracy wire integer in units of `1e-5` degrees.
    pub acc_heading_raw: u32,
    /// Heading accuracy in decimal degrees.
    pub acc_heading_deg: f64,
    /// Bit 0: `gnssFixOK`; bit 1: `diffSoln`; bit 2: `relPosValid`;
    /// bits 4..=3: `carrSoln`; bit 5: `isMoving`; bit 6: `refPosMiss`;
    /// bit 7: `refObsMiss`; bit 8: `relPosHeadingValid`; bit 9:
    /// `relPosNormalized`.
    pub flags: u32,
}

/// UBX-NAV-SVIN: survey-in data.
#[derive(Debug, Clone, Copy, PartialEq)]
#[non_exhaustive]
pub struct NavSvin<'a> {
    /// Raw frame bytes.
    pub raw: &'a [u8],
    /// Message version (`0x00`).
    pub version: u8,
    /// GPS time of week in milliseconds.
    pub i_tow_ms: u32,
    /// Passed survey-in observation time in seconds.
    pub dur_s: u32,
    /// Mean position ECEF X in centimeters.
    pub mean_x_cm: i32,
    /// Mean position ECEF Y in centimeters.
    pub mean_y_cm: i32,
    /// Mean position ECEF Z in centimeters.
    pub mean_z_cm: i32,
    /// High-precision mean X wire integer (scale `0.1` mm).
    pub mean_x_hp_raw: i8,
    /// High-precision mean X in millimeters.
    pub mean_x_hp_mm: f64,
    /// High-precision mean Y wire integer (scale `0.1` mm).
    pub mean_y_hp_raw: i8,
    /// High-precision mean Y in millimeters.
    pub mean_y_hp_mm: f64,
    /// High-precision mean Z wire integer (scale `0.1` mm).
    pub mean_z_hp_raw: i8,
    /// High-precision mean Z in millimeters.
    pub mean_z_hp_mm: f64,
    /// Mean position accuracy wire integer (scale `0.1` mm).
    pub mean_acc_raw: u32,
    /// Mean position accuracy in millimeters.
    pub mean_acc_mm: f64,
    /// Number of position observations used.
    pub obs: u32,
    /// Survey-in position validity flag.
    pub valid: u8,
    /// Survey-in progress flag.
    pub active: u8,
}

/// UBX-MON-VER: receiver and software version.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct MonVer<'a> {
    /// Raw frame bytes.
    pub raw: &'a [u8],
    /// Software version string, trimmed at the first NUL.
    pub sw_version: &'a [u8],
    /// Hardware version string, trimmed at the first NUL.
    pub hw_version: &'a [u8],
    /// Raw extension block; a multiple of 30 bytes.
    pub extensions: &'a [u8],
}

impl MonVer<'_> {
    /// Returns the number of 30-byte extension slots.
    #[must_use]
    pub fn extension_count(&self) -> usize {
        self.extensions.len().checked_div(30).unwrap_or(0)
    }

    /// Returns the extension string at `index`, trimmed at the first NUL, or
    /// `None` when the index is out of range.
    #[must_use]
    pub fn extension(&self, index: usize) -> Option<&[u8]> {
        let start = index.checked_mul(30)?;
        let slot = read::slice_at(self.extensions, start, 30)?;
        Some(trim_nul(slot))
    }
}

/// UBX-MON-HW: hardware status.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct MonHw<'a> {
    /// Raw frame bytes.
    pub raw: &'a [u8],
    /// Mask of pins set as peripheral/PIO.
    pub pin_sel: u32,
    /// Mask of pins set as bank A/B.
    pub pin_bank: u32,
    /// Mask of pins set as input/output.
    pub pin_dir: u32,
    /// Mask of pins value low/high.
    pub pin_val: u32,
    /// Noise level measured by the GPS core.
    pub noise_per_ms: u16,
    /// AGC monitor, percentage of maximum gain, `0..=8191`.
    pub agc_cnt: u16,
    /// Antenna supervisor state: 0 init, 1 unknown, 2 ok, 3 short, 4 open.
    pub a_status: u8,
    /// Antenna power: 0 off, 1 on, 2 unknown.
    pub a_power: u8,
    /// Bit 0: `rtcCalib`; bit 1: `safeBoot`; bits 3..=2: `jammingState`;
    /// bit 4: `xtalAbsent`.
    pub flags: u8,
    /// Mask of pins used by the virtual pin manager.
    pub used_mask: u32,
    /// Pin mappings for the 17 physical pins.
    pub vp: &'a [u8],
    /// CW interference suppression level, `0..=255`.
    pub cw_suppression: u8,
    /// Mask of pins using the PIO IRQ.
    pub pin_irq: u32,
    /// Mask of pins using the PIO pull-high resistor.
    pub pull_h: u32,
    /// Mask of pins using the PIO pull-low resistor.
    pub pull_l: u32,
}

/// One port record of UBX-MON-IO.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MonIoPort {
    /// Bytes ever received.
    pub rx_bytes: u32,
    /// Bytes ever sent.
    pub tx_bytes: u32,
    /// 100 ms timeslots with parity errors.
    pub parity_errs: u16,
    /// 100 ms timeslots with framing errors.
    pub framing_errs: u16,
    /// 100 ms timeslots with overrun errors.
    pub overrun_errs: u16,
    /// 100 ms timeslots with break conditions.
    pub break_cond: u16,
}

/// UBX-MON-IO: I/O system status.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct MonIo<'a> {
    /// Raw frame bytes.
    pub raw: &'a [u8],
    /// Raw repeated block of 20-byte port records.
    pub ports: &'a [u8],
}

impl MonIo<'_> {
    /// Returns the number of 20-byte port records.
    #[must_use]
    pub fn port_count(&self) -> usize {
        self.ports.len().checked_div(20).unwrap_or(0)
    }

    /// Decodes the port record at `index`, or returns `None` when the index is
    /// out of range.
    #[must_use]
    pub fn port(&self, index: usize) -> Option<MonIoPort> {
        let start = index.checked_mul(20)?;
        let record = read::slice_at(self.ports, start, 20)?;
        Some(MonIoPort {
            rx_bytes: read::u32_at(record, 0)?,
            tx_bytes: read::u32_at(record, 4)?,
            parity_errs: read::u16_at(record, 8)?,
            framing_errs: read::u16_at(record, 10)?,
            overrun_errs: read::u16_at(record, 12)?,
            break_cond: read::u16_at(record, 14)?,
        })
    }
}

/// UBX-MON-MSGPP: message parse and process status.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct MonMsgpp<'a> {
    /// Raw frame bytes.
    pub raw: &'a [u8],
    /// Successfully parsed message counts: six ports, eight protocol slots
    /// each.
    pub msg: [[u16; 8]; 6],
    /// Skipped byte counts for each port.
    pub skipped: [u32; 6],
}

/// UBX-ACK-ACK: message acknowledged.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct AckAck<'a> {
    /// Raw frame bytes.
    pub raw: &'a [u8],
    /// Class ID of the acknowledged message.
    pub cls_id: u8,
    /// Message ID of the acknowledged message.
    pub msg_id: u8,
}

/// UBX-ACK-NAK: message not acknowledged.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct AckNak<'a> {
    /// Raw frame bytes.
    pub raw: &'a [u8],
    /// Class ID of the not-acknowledged message.
    pub cls_id: u8,
    /// Message ID of the not-acknowledged message.
    pub msg_id: u8,
}

/// One measurement record of UBX-RXM-RAWX.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RxmRawxMeasurement {
    /// Pseudorange in meters.
    pub pr_mes_m: f64,
    /// Carrier phase in cycles.
    pub cp_mes_cycles: f64,
    /// Doppler in Hz.
    pub do_mes_hz: f32,
    /// GNSS identifier.
    pub gnss_id: u8,
    /// Satellite identifier.
    pub sv_id: u8,
    /// Signal identifier.
    pub sig_id: u8,
    /// GLONASS frequency slot plus 7.
    pub freq_id: u8,
    /// Carrier phase locktime counter in milliseconds.
    pub lock_time_ms: u16,
    /// Carrier-to-noise density ratio in dB-Hz.
    pub cno_db_hz: u8,
    /// Pseudorange standard deviation code, `0..=15`.
    pub pr_stddev_raw: u8,
    /// Pseudorange standard deviation in meters (`0.01 * 2^n`).
    pub pr_stddev_m: f64,
    /// Carrier phase standard deviation code, `0..=15` (`15` is invalid).
    pub cp_stddev_raw: u8,
    /// Carrier phase standard deviation in cycles (`0.004 * 2^n`), or `None`
    /// when the code is `15`.
    pub cp_stddev_cycles: Option<f64>,
    /// Doppler standard deviation code, `0..=15`.
    pub do_stddev_raw: u8,
    /// Doppler standard deviation in Hz (`0.002 * 2^n`).
    pub do_stddev_hz: f64,
    /// Bit 0: `prValid`; bit 1: `cpValid`; bit 2: `halfCyc`;
    /// bit 3: `subHalfCyc`.
    pub trk_stat: u8,
}

/// UBX-RXM-RAWX: multi-GNSS raw measurements.
#[derive(Debug, Clone, Copy, PartialEq)]
#[non_exhaustive]
pub struct RxmRawx<'a> {
    /// Raw frame bytes.
    pub raw: &'a [u8],
    /// Measurement time of week in receiver local time, in seconds.
    pub rcv_tow_s: f64,
    /// GPS week number in receiver local time.
    pub week: u16,
    /// GPS leap seconds (GPS minus UTC).
    pub leap_s: i8,
    /// Number of measurement records.
    pub num_meas: u8,
    /// Bit 0: `leapSec`; bit 1: `clkReset`.
    pub rec_stat: u8,
    /// Message version.
    pub version: u8,
    /// Raw repeated block of 32-byte measurement records.
    pub measurements: &'a [u8],
}

impl RxmRawx<'_> {
    /// Decodes the measurement record at `index`, or returns `None` when the
    /// index is out of range.
    #[must_use]
    pub fn measurement(&self, index: usize) -> Option<RxmRawxMeasurement> {
        let start = index.checked_mul(32)?;
        let record = read::slice_at(self.measurements, start, 32)?;
        let pr_stddev_raw = read::u8_at(record, 27)? & 0x0F;
        let cp_stddev_raw = read::u8_at(record, 28)? & 0x0F;
        let do_stddev_raw = read::u8_at(record, 29)? & 0x0F;
        Some(RxmRawxMeasurement {
            pr_mes_m: read::f64_at(record, 0)?,
            cp_mes_cycles: read::f64_at(record, 8)?,
            do_mes_hz: read::f32_at(record, 16)?,
            gnss_id: read::u8_at(record, 20)?,
            sv_id: read::u8_at(record, 21)?,
            sig_id: read::u8_at(record, 22)?,
            freq_id: read::u8_at(record, 23)?,
            lock_time_ms: read::u16_at(record, 24)?,
            cno_db_hz: read::u8_at(record, 26)?,
            pr_stddev_raw,
            pr_stddev_m: 0.01 * power_of_two(pr_stddev_raw),
            cp_stddev_raw,
            cp_stddev_cycles: if cp_stddev_raw == 0x0F {
                None
            } else {
                Some(0.004 * power_of_two(cp_stddev_raw))
            },
            do_stddev_raw,
            do_stddev_hz: 0.002 * power_of_two(do_stddev_raw),
            trk_stat: read::u8_at(record, 30)?,
        })
    }
}

/// UBX-RXM-SFRBX: broadcast navigation data subframe.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct RxmSfrbx<'a> {
    /// Raw frame bytes.
    pub raw: &'a [u8],
    /// GNSS identifier.
    pub gnss_id: u8,
    /// Satellite identifier.
    pub sv_id: u8,
    /// Signal identifier.
    pub sig_id: u8,
    /// GLONASS frequency slot plus 7.
    pub freq_id: u8,
    /// Number of 32-bit data words.
    pub num_words: u8,
    /// Tracking channel number.
    pub chn: u8,
    /// Message version.
    pub version: u8,
    /// Raw repeated block of little-endian 32-bit words.
    pub words: &'a [u8],
}

impl RxmSfrbx<'_> {
    /// Returns the data word at `index`, or `None` when the index is out of
    /// range.
    #[must_use]
    pub fn word(&self, index: usize) -> Option<u32> {
        let start = index.checked_mul(4)?;
        read::u32_at(self.words, start)
    }
}

/// UBX-RXM-RTCM: RTCM input status.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct RxmRtcm<'a> {
    /// Raw frame bytes.
    pub raw: &'a [u8],
    /// Message version.
    pub version: u8,
    /// Bit 0: `crcFailed`; bits 2..=1: `msgUsed` (0 do not know, 1 not used,
    /// 2 used successfully).
    pub flags: u8,
    /// Message subtype (u-blox proprietary RTCM 4072).
    pub sub_type: u16,
    /// Reference station ID.
    pub ref_station: u16,
    /// RTCM message type.
    pub msg_type: u16,
}

/// One measurement record of UBX-RXM-MEASX.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RxmMeasxMeasurement {
    /// GNSS identifier.
    pub gnss_id: u8,
    /// Satellite identifier.
    pub sv_id: u8,
    /// Carrier-to-noise ratio, `0..=63`.
    pub cno_db_hz: u8,
    /// Multipath index, `0..=3`.
    pub mpath_indic: u8,
    /// Doppler measurement wire integer (scale `0.04` m/s).
    pub doppler_ms_raw: i32,
    /// Doppler measurement in meters per second.
    pub doppler_mps: f64,
    /// Doppler measurement wire integer (scale `0.2` Hz).
    pub doppler_hz_raw: i32,
    /// Doppler measurement in Hz.
    pub doppler_hz: f64,
    /// Whole value of the code phase measurement.
    pub whole_chips: u16,
    /// Fractional value of the code phase measurement.
    pub frac_chips: u16,
    /// Code phase wire integer (scale `2^-21` ms).
    pub code_phase_raw: u32,
    /// Code phase in milliseconds.
    pub code_phase_ms: f64,
    /// Integer part of the code phase in milliseconds.
    pub int_code_phase: u8,
    /// Pseudorange RMS error index, `0..=63`.
    pub pseu_range_rms_err: u8,
}

/// UBX-RXM-MEASX: satellite measurements for RRLP.
#[derive(Debug, Clone, Copy, PartialEq)]
#[non_exhaustive]
pub struct RxmMeasx<'a> {
    /// Raw frame bytes.
    pub raw: &'a [u8],
    /// Message version.
    pub version: u8,
    /// GPS measurement reference time in milliseconds.
    pub gps_tow_ms: u32,
    /// GLONASS measurement reference time in milliseconds.
    pub glo_tow_ms: u32,
    /// BeiDou measurement reference time in milliseconds.
    pub bds_tow_ms: u32,
    /// QZSS measurement reference time in milliseconds.
    pub qzss_tow_ms: u32,
    /// GPS time accuracy wire integer (scale `2^-4` ms).
    pub gps_tow_acc_raw: u16,
    /// GPS time accuracy in milliseconds.
    pub gps_tow_acc_ms: f64,
    /// GLONASS time accuracy wire integer (scale `2^-4` ms).
    pub glo_tow_acc_raw: u16,
    /// GLONASS time accuracy in milliseconds.
    pub glo_tow_acc_ms: f64,
    /// BeiDou time accuracy wire integer (scale `2^-4` ms).
    pub bds_tow_acc_raw: u16,
    /// BeiDou time accuracy in milliseconds.
    pub bds_tow_acc_ms: f64,
    /// QZSS time accuracy wire integer (scale `2^-4` ms).
    pub qzss_tow_acc_raw: u16,
    /// QZSS time accuracy in milliseconds.
    pub qzss_tow_acc_ms: f64,
    /// Number of satellite records.
    pub num_sv: u8,
    /// Bits 1..=0: `towSet`.
    pub flags: u8,
    /// Raw repeated block of 24-byte measurement records.
    pub measurements: &'a [u8],
}

impl RxmMeasx<'_> {
    /// Decodes the measurement record at `index`, or returns `None` when the
    /// index is out of range.
    #[must_use]
    pub fn measurement(&self, index: usize) -> Option<RxmMeasxMeasurement> {
        let start = index.checked_mul(24)?;
        let record = read::slice_at(self.measurements, start, 24)?;
        let doppler_ms_raw = read::i32_at(record, 4)?;
        let doppler_hz_raw = read::i32_at(record, 8)?;
        let code_phase_raw = read::u32_at(record, 16)?;
        Some(RxmMeasxMeasurement {
            gnss_id: read::u8_at(record, 0)?,
            sv_id: read::u8_at(record, 1)?,
            cno_db_hz: read::u8_at(record, 2)?,
            mpath_indic: read::u8_at(record, 3)?,
            doppler_ms_raw,
            doppler_mps: f64::from(doppler_ms_raw) * 0.04,
            doppler_hz_raw,
            doppler_hz: f64::from(doppler_hz_raw) * 0.2,
            whole_chips: read::u16_at(record, 12)?,
            frac_chips: read::u16_at(record, 14)?,
            code_phase_raw,
            code_phase_ms: f64::from(code_phase_raw) * SCALE_2_MINUS_21,
            int_code_phase: read::u8_at(record, 20)?,
            pseu_range_rms_err: read::u8_at(record, 21)?,
        })
    }
}

/// UBX-TIM-TP: time pulse time data.
#[derive(Debug, Clone, Copy, PartialEq)]
#[non_exhaustive]
pub struct TimTp<'a> {
    /// Raw frame bytes.
    pub raw: &'a [u8],
    /// Time pulse time of week in milliseconds.
    pub tow_ms: u32,
    /// Submillisecond part of `tow_ms` wire integer (scale `2^-32` ms).
    pub tow_sub_ms_raw: u32,
    /// Submillisecond part of `tow_ms` in milliseconds.
    pub tow_sub_ms_ms: f64,
    /// Quantization error of the time pulse in picoseconds.
    pub q_err_ps: i32,
    /// Time pulse week number.
    pub week: u16,
    /// Bit 0: `timeBase` (0 GNSS, 1 UTC); bit 1: `utc`; bits 3..=2: `raim`;
    /// bit 4: `qErrInvalid`; bit 5: `TpNotLocked`.
    pub flags: u8,
    /// Bits 3..=0: `timeRefGnss`; bits 7..=4: `utcStandard`.
    pub ref_info: u8,
}

/// UBX-TIM-TM2: time mark data.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct TimTm2<'a> {
    /// Raw frame bytes.
    pub raw: &'a [u8],
    /// Channel on which the pulse was measured.
    pub ch: u8,
    /// Bit 0: `mode`; bit 1: `run`; bit 2: `newFallingEdge`; bits 4..=3:
    /// `timeBase`; bit 5: `utc`; bit 6: `time`; bit 7: `newRisingEdge`.
    pub flags: u8,
    /// Rising edge counter.
    pub count: u16,
    /// Week number of the last rising edge.
    pub wn_r: u16,
    /// Week number of the last falling edge.
    pub wn_f: u16,
    /// Time of week of the rising edge in milliseconds.
    pub tow_ms_r: u32,
    /// Millisecond fraction of the rising edge in nanoseconds.
    pub tow_sub_ms_r_ns: u32,
    /// Time of week of the falling edge in milliseconds.
    pub tow_ms_f: u32,
    /// Millisecond fraction of the falling edge in nanoseconds.
    pub tow_sub_ms_f_ns: u32,
    /// Accuracy estimate in nanoseconds.
    pub acc_est_ns: u32,
}

/// UBX-TIM-SVIN: survey-in data.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct TimSvin<'a> {
    /// Raw frame bytes.
    pub raw: &'a [u8],
    /// Passed survey-in observation time in seconds.
    pub dur_s: u32,
    /// Mean position ECEF X in centimeters.
    pub mean_x_cm: i32,
    /// Mean position ECEF Y in centimeters.
    pub mean_y_cm: i32,
    /// Mean position ECEF Z in centimeters.
    pub mean_z_cm: i32,
    /// Mean position 3D variance in square millimeters.
    pub mean_v_mm2: u32,
    /// Number of position observations used.
    pub obs: u32,
    /// Survey-in position validity flag.
    pub valid: u8,
    /// Survey-in progress flag.
    pub active: u8,
}

/// One decoded UBX message.
///
/// The enum is `#[non_exhaustive]`. A well-formed frame whose class/ID has no
/// typed decoder becomes [`UbxMessage::Unknown`] with the full frame
/// preserved; use [`UbxMessage::frame`] to obtain a generic [`UbxFrame`] for
/// any message.
#[derive(Debug, Clone, Copy, PartialEq)]
#[non_exhaustive]
pub enum UbxMessage<'a> {
    /// NAV-POSECEF.
    NavPosecef(NavPosecef<'a>),
    /// NAV-POSLLH.
    NavPosllh(NavPosllh<'a>),
    /// NAV-STATUS.
    NavStatus(NavStatus<'a>),
    /// NAV-DOP.
    NavDop(NavDop<'a>),
    /// NAV-PVT.
    NavPvt(NavPvt<'a>),
    /// NAV-SAT.
    NavSat(NavSat<'a>),
    /// NAV-SIG.
    NavSig(NavSig<'a>),
    /// NAV-SVINFO.
    NavSvinfo(NavSvinfo<'a>),
    /// NAV-VELNED.
    NavVelned(NavVelned<'a>),
    /// NAV-VELECEF.
    NavVelecef(NavVelecef<'a>),
    /// NAV-TIMEUTC.
    NavTimeutc(NavTimeutc<'a>),
    /// NAV-TIMEGPS.
    NavTimegps(NavTimegps<'a>),
    /// NAV-TIMELS.
    NavTimels(NavTimels<'a>),
    /// NAV-CLOCK.
    NavClock(NavClock<'a>),
    /// HNR-PVT.
    HnrPvt(HnrPvt<'a>),
    /// NAV-RELPOSNED.
    NavRelposned(NavRelposned<'a>),
    /// NAV-SVIN.
    NavSvin(NavSvin<'a>),
    /// MON-VER.
    MonVer(MonVer<'a>),
    /// MON-HW.
    MonHw(MonHw<'a>),
    /// MON-IO.
    MonIo(MonIo<'a>),
    /// MON-MSGPP.
    MonMsgpp(MonMsgpp<'a>),
    /// ACK-ACK.
    AckAck(AckAck<'a>),
    /// ACK-NAK.
    AckNak(AckNak<'a>),
    /// RXM-RAWX.
    RxmRawx(RxmRawx<'a>),
    /// RXM-SFRBX.
    RxmSfrbx(RxmSfrbx<'a>),
    /// RXM-RTCM.
    RxmRtcm(RxmRtcm<'a>),
    /// RXM-MEASX.
    RxmMeasx(RxmMeasx<'a>),
    /// TIM-TP.
    TimTp(TimTp<'a>),
    /// TIM-TM2.
    TimTm2(TimTm2<'a>),
    /// TIM-SVIN.
    TimSvin(TimSvin<'a>),
    /// A well-formed frame without a typed decoder (including `CFG-*` and
    /// unknown classes and IDs).
    Unknown(UbxFrame<'a>),
}

impl UbxMessage<'_> {
    /// Returns the raw frame bytes of the message.
    #[must_use]
    pub const fn raw(&self) -> &[u8] {
        match self {
            Self::NavPosecef(message) => message.raw,
            Self::NavPosllh(message) => message.raw,
            Self::NavStatus(message) => message.raw,
            Self::NavDop(message) => message.raw,
            Self::NavPvt(message) => message.raw,
            Self::NavSat(message) => message.raw,
            Self::NavSig(message) => message.raw,
            Self::NavSvinfo(message) => message.raw,
            Self::NavVelned(message) => message.raw,
            Self::NavVelecef(message) => message.raw,
            Self::NavTimeutc(message) => message.raw,
            Self::NavTimegps(message) => message.raw,
            Self::NavTimels(message) => message.raw,
            Self::NavClock(message) => message.raw,
            Self::HnrPvt(message) => message.raw,
            Self::NavRelposned(message) => message.raw,
            Self::NavSvin(message) => message.raw,
            Self::MonVer(message) => message.raw,
            Self::MonHw(message) => message.raw,
            Self::MonIo(message) => message.raw,
            Self::MonMsgpp(message) => message.raw,
            Self::AckAck(message) => message.raw,
            Self::AckNak(message) => message.raw,
            Self::RxmRawx(message) => message.raw,
            Self::RxmSfrbx(message) => message.raw,
            Self::RxmRtcm(message) => message.raw,
            Self::RxmMeasx(message) => message.raw,
            Self::TimTp(message) => message.raw,
            Self::TimTm2(message) => message.raw,
            Self::TimSvin(message) => message.raw,
            Self::Unknown(frame) => frame.raw,
        }
    }

    /// Returns a generic frame view of this message.
    ///
    /// The class, ID, and payload are read from the validated raw frame, so
    /// the result is the same for typed and unknown messages.
    #[must_use]
    pub fn frame(&self) -> UbxFrame<'_> {
        let raw = self.raw();
        let class = raw.get(2).copied().unwrap_or_default();
        let id = raw.get(3).copied().unwrap_or_default();
        let payload = raw.get(6..raw.len().saturating_sub(2)).unwrap_or(&[]);
        UbxFrame {
            raw,
            class,
            id,
            payload,
        }
    }
}

const SCALE_2_MINUS_21: f64 = 1.0 / 2_097_152.0;
const SCALE_2_MINUS_32: f64 = 1.0 / 4_294_967_296.0;

fn power_of_two(exponent: u8) -> f64 {
    const POWERS: [f64; 16] = [
        1.0, 2.0, 4.0, 8.0, 16.0, 32.0, 64.0, 128.0, 256.0, 512.0, 1_024.0, 2_048.0, 4_096.0,
        8_192.0, 16_384.0, 32_768.0,
    ];
    POWERS.get(usize::from(exponent)).copied().unwrap_or(1.0)
}

fn trim_nul(bytes: &[u8]) -> &[u8] {
    match bytes.iter().position(|&byte| byte == 0) {
        Some(position) => bytes.get(..position).unwrap_or(&[]),
        None => bytes,
    }
}

/// Converts a `2^-32` millisecond TOW fraction to milliseconds.
pub(crate) fn tow_sub_ms_to_ms(raw: u32) -> f64 {
    f64::from(raw) * SCALE_2_MINUS_32
}
