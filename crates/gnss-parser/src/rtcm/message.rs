//! Typed RTCM 3 message data model.
//!
//! Every message struct borrows its raw frame bytes in `raw` and carries the
//! 12-bit message number in `message_type`. Fields whose wire unit is the
//! reported unit carry that unit in the name (`_m`, `_ms`, `_rad`); fields
//! whose wire scale is not a unit keep the raw integer in a `_raw` field next
//! to the converted value. Flag bits are booleans or raw integers with the
//! documented bit positions; reserved bits are preserved only in `raw`.
//!
//! Repeated MSM blocks stay in the packed payload. The bounded,
//! allocation-free accessors on [`MsmMessage`] decode one satellite or one
//! cell at a time.

use crate::rtcm::bits::BitReader;
use crate::rtcm::frame::payload_of;

/// `2^-4`, used by MSM extended CNR.
const P2_M4: f64 = 0.0625;
/// `2^-10`, used by MSM rough range modulo.
const P2_M10: f64 = 0.0009765625;
/// `2^-24` ms, used by MSM4/MSM5 fine pseudorange.
const P2_M24: f64 = 5.960_464_477_539_063e-8;
/// `2^-29`, used by fine phase ranges and cosine/sine terms.
const P2_M29: f64 = 1.862_645_149_230_957e-9;
/// `2^-31`, used by clock biases and angular terms.
const P2_M31: f64 = 4.656_612_873_077_393e-10;
/// Resolution of MSM fine phase-range rate: `0.0001` m/s.
const MSM_FINE_RATE_SCALE: f64 = 0.0001;
/// Number of bits in the MSM header through the signal mask.
pub(crate) const MSM_HEADER_BITS: usize = 169;
/// Width of the MSM satellite mask (DF394).
const MSM_SATELLITE_MASK_BITS: u32 = 64;
/// Width of the MSM signal mask (DF395).
const MSM_SIGNAL_MASK_BITS: u32 = 32;
/// Largest accepted MSM cell-mask matrix (`Nsat * Nsig`) in bits.
pub(crate) const MSM_MAX_CELL_BITS: usize = 64;

/// One well-formed RTCM 3 frame without typed payload decoding.
///
/// Used for message types that have no typed decoder in this crate. The raw
/// frame, the 12-bit message number, and the payload are preserved.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RtcmFrame<'a> {
    /// Raw frame bytes, including preamble, header, payload, and CRC-24Q.
    pub raw: &'a [u8],
    /// 12-bit RTCM message number (DF002), the first 12 payload bits.
    pub message_type: u16,
    /// Payload bytes, excluding the three-byte header and the three CRC bytes.
    pub payload: &'a [u8],
}

/// GNSS constellation carried by an MSM message.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum RtcmConstellation {
    /// GPS, MSM message family `107x`.
    Gps,
    /// GLONASS, MSM message family `108x`.
    Glonass,
    /// Galileo, MSM message family `109x`.
    Galileo,
    /// SBAS, MSM message family `110x`.
    Sbas,
    /// QZSS, MSM message family `111x`.
    Qzss,
    /// BeiDou, MSM message family `112x`.
    BeiDou,
    /// NavIC (IRNSS), MSM message family `113x`.
    Navic,
}

/// MSM observation layout selected by the last digit of the message number.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum MsmType {
    /// MSM4: full-range pseudorange and phase range, lock time, half-cycle
    /// ambiguity, and CNR.
    Msm4,
    /// MSM5: MSM4 plus extended satellite information and phase-range rate.
    Msm5,
    /// MSM7: high-resolution pseudorange, phase range, lock time, and CNR,
    /// plus extended satellite information and phase-range rate.
    Msm7,
}

/// RTCM message 1005/1006: stationary RTK reference station ARP.
#[derive(Debug, Clone, Copy, PartialEq)]
#[non_exhaustive]
pub struct StationCoordinates<'a> {
    /// Raw frame bytes.
    pub raw: &'a [u8],
    /// Message number: `1005` or `1006`.
    pub message_type: u16,
    /// Reference station ID (DF003, 12 bits).
    pub reference_station_id: u16,
    /// Reserved for ITRF realization year (DF021, 6 bits).
    pub itrf_realization_year: u8,
    /// GPS indicator (DF022, 1 bit).
    pub gps_indicator: bool,
    /// GLONASS indicator (DF023, 1 bit).
    pub glonass_indicator: bool,
    /// Galileo indicator (DF024, 1 bit).
    pub galileo_indicator: bool,
    /// Reference-station indicator (DF141, 1 bit): 0 physical, 1 non-physical
    /// or computed.
    pub reference_station_indicator: bool,
    /// Antenna reference point ECEF-X wire integer (DF025, 38-bit signed,
    /// scale `0.0001` m).
    pub arp_ecef_x_raw: i64,
    /// Antenna reference point ECEF-X in meters.
    pub arp_ecef_x_m: f64,
    /// Single receiver oscillator indicator (DF142, 1 bit).
    pub single_receiver_oscillator: bool,
    /// Antenna reference point ECEF-Y wire integer (DF026, 38-bit signed,
    /// scale `0.0001` m).
    pub arp_ecef_y_raw: i64,
    /// Antenna reference point ECEF-Y in meters.
    pub arp_ecef_y_m: f64,
    /// Quarter-cycle indicator (DF364, 2 bits).
    pub quarter_cycle_indicator: u8,
    /// Antenna reference point ECEF-Z wire integer (DF027, 38-bit signed,
    /// scale `0.0001` m).
    pub arp_ecef_z_raw: i64,
    /// Antenna reference point ECEF-Z in meters.
    pub arp_ecef_z_m: f64,
    /// Antenna height wire integer (DF028, 16 bits, scale `0.0001` m);
    /// `Some` only for message 1006.
    pub antenna_height_raw: Option<u16>,
    /// Antenna height in meters; `Some` only for message 1006.
    pub antenna_height_m: Option<f64>,
}

/// RTCM message 1007/1008: antenna descriptor.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct AntennaDescriptor<'a> {
    /// Raw frame bytes.
    pub raw: &'a [u8],
    /// Message number: `1007` or `1008`.
    pub message_type: u16,
    /// Reference station ID (DF003, 12 bits).
    pub reference_station_id: u16,
    /// Antenna descriptor bytes (DF030), exactly `DF029` bytes, kept as sent.
    pub antenna_descriptor: &'a [u8],
    /// Antenna setup ID (DF031, 8 bits).
    pub antenna_setup_id: u8,
    /// Antenna serial number bytes (DF033); `Some` only for message 1008 and
    /// exactly `DF032` bytes, kept as sent.
    pub antenna_serial_number: Option<&'a [u8]>,
}

/// RTCM message 1033: receiver and antenna descriptors.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct ReceiverAntennaDescriptors<'a> {
    /// Raw frame bytes.
    pub raw: &'a [u8],
    /// Message number (`1033`).
    pub message_type: u16,
    /// Reference station ID (DF003, 12 bits).
    pub reference_station_id: u16,
    /// Antenna descriptor bytes (DF030), exactly `DF029` bytes, kept as sent.
    pub antenna_descriptor: &'a [u8],
    /// Antenna setup ID (DF031, 8 bits).
    pub antenna_setup_id: u8,
    /// Antenna serial number bytes (DF033), exactly `DF032` bytes.
    pub antenna_serial_number: &'a [u8],
    /// Receiver type descriptor bytes (DF228), exactly `DF227` bytes.
    pub receiver_type: &'a [u8],
    /// Receiver firmware version bytes (DF230), exactly `DF229` bytes.
    pub receiver_firmware_version: &'a [u8],
    /// Receiver serial number bytes (DF232), exactly `DF231` bytes.
    pub receiver_serial_number: &'a [u8],
}

/// RTCM message 1230: GLONASS L1 and L2 code-phase biases.
#[derive(Debug, Clone, Copy, PartialEq)]
#[non_exhaustive]
pub struct GlonassCodePhaseBiases<'a> {
    /// Raw frame bytes.
    pub raw: &'a [u8],
    /// Message number (`1230`).
    pub message_type: u16,
    /// Reference station ID (DF003, 12 bits).
    pub reference_station_id: u16,
    /// GLONASS code-phase bias indicator (DF421, 1 bit): 0 code and phase
    /// observations not aligned, 1 aligned.
    pub code_phase_bias_indicator: bool,
    /// GLONASS FDMA signals mask (DF422, 4 bits): bit 3 (`0x8`) L1 C/A,
    /// bit 2 (`0x4`) L1 P, bit 1 (`0x2`) L2 C/A, bit 0 (`0x1`) L2 P.
    pub fdma_signals_mask: u8,
    /// L1 C/A code-phase bias wire integer (DF423, 16-bit signed, scale
    /// `0.02` m); `Some` when the mask selects it, including the unavailable
    /// sentinel `-32768`.
    pub l1_ca_bias_raw: Option<i16>,
    /// L1 C/A code-phase bias in meters; `None` when the field is absent or
    /// carries the unavailable code `-32768`.
    pub l1_ca_bias_m: Option<f64>,
    /// L1 P code-phase bias wire integer (DF424, 16-bit signed, scale `0.02`
    /// m); `Some` when the mask selects it.
    pub l1_p_bias_raw: Option<i16>,
    /// L1 P code-phase bias in meters; `None` when absent or unavailable.
    pub l1_p_bias_m: Option<f64>,
    /// L2 C/A code-phase bias wire integer (DF425, 16-bit signed, scale
    /// `0.02` m); `Some` when the mask selects it.
    pub l2_ca_bias_raw: Option<i16>,
    /// L2 C/A code-phase bias in meters; `None` when absent or unavailable.
    pub l2_ca_bias_m: Option<f64>,
    /// L2 P code-phase bias wire integer (DF426, 16-bit signed, scale `0.02`
    /// m); `Some` when the mask selects it.
    pub l2_p_bias_raw: Option<i16>,
    /// L2 P code-phase bias in meters; `None` when absent or unavailable.
    pub l2_p_bias_m: Option<f64>,
}

/// RTCM message 1019: GPS broadcast ephemeris.
#[derive(Debug, Clone, Copy, PartialEq)]
#[non_exhaustive]
pub struct GpsEphemeris<'a> {
    /// Raw frame bytes.
    pub raw: &'a [u8],
    /// Message number (`1019`).
    pub message_type: u16,
    /// GPS satellite ID (DF009, 6 bits).
    pub satellite_id: u8,
    /// GPS week number (DF076, 10 bits).
    pub week_number: u16,
    /// GPS SV accuracy / URA index (DF077, 4 bits).
    pub sv_accuracy: u8,
    /// GPS code on L2 (DF078, 2 bits).
    pub code_on_l2: u8,
    /// GPS IDOT wire integer (DF079, 14-bit signed, scale `2^-43`
    /// semicircles/s).
    pub idot_raw: i32,
    /// GPS IDOT in radians per second.
    pub idot_rad_s: f64,
    /// GPS IODE, issue of data (ephemeris) (DF071, 8 bits).
    pub iode: u8,
    /// GPS `toc` wire integer (DF081, 16 bits, scale `16` s).
    pub toc_raw: u16,
    /// GPS `toc` (clock reference time) in seconds.
    pub toc_s: f64,
    /// GPS `af2` wire integer (DF082, 8-bit signed, scale `2^-55` s/s^2).
    pub af2_raw: i8,
    /// GPS `af2` clock drift rate in seconds per second squared.
    pub af2_s_s2: f64,
    /// GPS `af1` wire integer (DF083, 16-bit signed, scale `2^-43` s/s).
    pub af1_raw: i16,
    /// GPS `af1` clock drift in seconds per second.
    pub af1_s_s: f64,
    /// GPS `af0` wire integer (DF084, 22-bit signed, scale `2^-31` s).
    pub af0_raw: i32,
    /// GPS `af0` clock bias in seconds.
    pub af0_s: f64,
    /// GPS IODC, issue of data (clock) (DF085, 10 bits).
    pub iodc: u16,
    /// GPS `Crs` wire integer (DF086, 16-bit signed, scale `2^-5` m).
    pub crs_raw: i16,
    /// GPS `Crs` harmonic correction to orbit radius in meters.
    pub crs_m: f64,
    /// GPS `delta n` wire integer (DF087, 16-bit signed, scale `2^-43`
    /// semicircles/s).
    pub delta_n_raw: i16,
    /// GPS mean motion difference in radians per second.
    pub delta_n_rad_s: f64,
    /// GPS `M0` wire integer (DF088, 32-bit signed, scale `2^-31`
    /// semicircles).
    pub m0_raw: i32,
    /// GPS mean anomaly at reference time in radians.
    pub m0_rad: f64,
    /// GPS `Cuc` wire integer (DF089, 16-bit signed, scale `2^-29` rad).
    pub cuc_raw: i16,
    /// GPS `Cuc` cosine harmonic correction to argument of latitude in radians.
    pub cuc_rad: f64,
    /// GPS eccentricity wire integer (DF090, 32 bits, scale `2^-33`).
    pub eccentricity_raw: u32,
    /// GPS eccentricity.
    pub eccentricity: f64,
    /// GPS `Cus` wire integer (DF091, 16-bit signed, scale `2^-29` rad).
    pub cus_raw: i16,
    /// GPS `Cus` sine harmonic correction to argument of latitude in radians.
    pub cus_rad: f64,
    /// GPS square root of semi-major axis wire integer (DF092, 32 bits, scale
    /// `2^-19` sqrt(m)).
    pub sqrt_a_raw: u32,
    /// GPS square root of semi-major axis in sqrt(m).
    pub sqrt_a_sqrt_m: f64,
    /// GPS `toe` wire integer (DF093, 16 bits, scale `16` s).
    pub toe_raw: u16,
    /// GPS `toe` (ephemeris reference time) in seconds.
    pub toe_s: f64,
    /// GPS `Cic` wire integer (DF094, 16-bit signed, scale `2^-29` rad).
    pub cic_raw: i16,
    /// GPS `Cic` cosine harmonic correction to inclination in radians.
    pub cic_rad: f64,
    /// GPS `Omega0` wire integer (DF095, 32-bit signed, scale `2^-31`
    /// semicircles).
    pub omega0_raw: i32,
    /// GPS longitude of ascending node at weekly epoch in radians.
    pub omega0_rad: f64,
    /// GPS `Cis` wire integer (DF096, 16-bit signed, scale `2^-29` rad).
    pub cis_raw: i16,
    /// GPS `Cis` sine harmonic correction to inclination in radians.
    pub cis_rad: f64,
    /// GPS `i0` wire integer (DF097, 32-bit signed, scale `2^-31`
    /// semicircles).
    pub i0_raw: i32,
    /// GPS inclination at reference time in radians.
    pub i0_rad: f64,
    /// GPS `Crc` wire integer (DF098, 16-bit signed, scale `2^-5` m).
    pub crc_raw: i16,
    /// GPS `Crc` cosine harmonic correction to orbit radius in meters.
    pub crc_m: f64,
    /// GPS `omega` wire integer (DF099, 32-bit signed, scale `2^-31`
    /// semicircles).
    pub omega_raw: i32,
    /// GPS argument of perigee in radians.
    pub omega_rad: f64,
    /// GPS `OmegaDot` wire integer (DF100, 24-bit signed, scale `2^-43`
    /// semicircles/s).
    pub omega_dot_raw: i32,
    /// GPS rate of right ascension in radians per second.
    pub omega_dot_rad_s: f64,
    /// GPS `tGD` wire integer (DF101, 8-bit signed, scale `2^-31` s).
    pub tgd_raw: i8,
    /// GPS group delay difference in seconds.
    pub tgd_s: f64,
    /// GPS SV health (DF102, 6 bits).
    pub sv_health: u8,
    /// GPS L2 P data flag (DF103, 1 bit).
    pub l2_p_data_flag: bool,
    /// GPS fit interval (DF137, 1 bit): `false` 4 hours, `true` more than
    /// 4 hours.
    pub fit_interval: bool,
}

/// RTCM message 1020: GLONASS broadcast ephemeris.
///
/// The position, velocity, acceleration, `gamma`, `tau_n`, `delta_tau_n`,
/// `tau_c`, and `tau_gps` fields are sign-magnitude integers on the wire; the
/// `_raw` fields hold the decoded signed values and the unit-bearing fields
/// hold the converted values. A transmitted negative zero decodes as zero.
#[derive(Debug, Clone, Copy, PartialEq)]
#[non_exhaustive]
pub struct GlonassEphemeris<'a> {
    /// Raw frame bytes.
    pub raw: &'a [u8],
    /// Message number (`1020`).
    pub message_type: u16,
    /// GLONASS satellite slot number (DF038, 6 bits).
    pub satellite_id: u8,
    /// GLONASS frequency channel wire value (DF040, 5 bits).
    pub frequency_channel_raw: u8,
    /// GLONASS frequency channel number, `DF040 - 7`.
    pub frequency_channel: i8,
    /// GLONASS almanac health, `C_n` word (DF104, 1 bit).
    pub almanac_health: bool,
    /// GLONASS almanac health availability indicator (DF105, 1 bit).
    pub almanac_health_available: bool,
    /// GLONASS P1 flag (DF106, 2 bits).
    pub p1: u8,
    /// GLONASS `tk` (DF107, 12 bits: 5-bit hours, 6-bit minutes, 1-bit
    /// half-minute).
    pub tk_raw: u16,
    /// GLONASS `tk` as seconds since the start of the GLONASS day.
    pub tk_s: u32,
    /// MSB of the `Bn` word (DF108, 1 bit).
    pub bn_msb: bool,
    /// GLONASS P2 flag (DF109, 1 bit).
    pub p2: bool,
    /// Ephemeris reference time `tb` (DF110, 7 bits, `15` minutes resolution).
    pub tb_raw: u8,
    /// Ephemeris reference time `tb` in seconds.
    pub tb_s: u32,
    /// GLONASS `x` velocity wire integer (DF111, sign-magnitude 24 bits,
    /// scale `2^-20` km/s).
    pub x_velocity_raw: i32,
    /// GLONASS `x` velocity in meters per second.
    pub x_velocity_m_s: f64,
    /// GLONASS `x` position wire integer (DF112, sign-magnitude 27 bits,
    /// scale `2^-11` km).
    pub x_raw: i32,
    /// GLONASS `x` position in meters.
    pub x_m: f64,
    /// GLONASS `x` acceleration wire integer (DF113, sign-magnitude 5 bits,
    /// scale `2^-30` km/s^2).
    pub x_acceleration_raw: i32,
    /// GLONASS `x` acceleration in meters per second squared.
    pub x_acceleration_m_s2: f64,
    /// GLONASS `y` velocity wire integer (DF114, sign-magnitude 24 bits,
    /// scale `2^-20` km/s).
    pub y_velocity_raw: i32,
    /// GLONASS `y` velocity in meters per second.
    pub y_velocity_m_s: f64,
    /// GLONASS `y` position wire integer (DF115, sign-magnitude 27 bits,
    /// scale `2^-11` km).
    pub y_raw: i32,
    /// GLONASS `y` position in meters.
    pub y_m: f64,
    /// GLONASS `y` acceleration wire integer (DF116, sign-magnitude 5 bits,
    /// scale `2^-30` km/s^2).
    pub y_acceleration_raw: i32,
    /// GLONASS `y` acceleration in meters per second squared.
    pub y_acceleration_m_s2: f64,
    /// GLONASS `z` velocity wire integer (DF117, sign-magnitude 24 bits,
    /// scale `2^-20` km/s).
    pub z_velocity_raw: i32,
    /// GLONASS `z` velocity in meters per second.
    pub z_velocity_m_s: f64,
    /// GLONASS `z` position wire integer (DF118, sign-magnitude 27 bits,
    /// scale `2^-11` km).
    pub z_raw: i32,
    /// GLONASS `z` position in meters.
    pub z_m: f64,
    /// GLONASS `z` acceleration wire integer (DF119, sign-magnitude 5 bits,
    /// scale `2^-30` km/s^2).
    pub z_acceleration_raw: i32,
    /// GLONASS `z` acceleration in meters per second squared.
    pub z_acceleration_m_s2: f64,
    /// GLONASS P3 flag (DF120, 1 bit).
    pub p3: bool,
    /// GLONASS `gamma` wire integer (DF121, sign-magnitude 11 bits, scale
    /// `2^-40`).
    pub gamma_raw: i16,
    /// GLONASS relative carrier-frequency offset `gamma`.
    pub gamma: f64,
    /// GLONASS-M `P` flag (DF122, 2 bits).
    pub p: u8,
    /// GLONASS-M `l_n` from the third string (DF123, 1 bit).
    pub ln_third: bool,
    /// GLONASS `tau_n` wire integer (DF124, sign-magnitude 22 bits, scale
    /// `2^-30` s).
    pub tau_n_raw: i32,
    /// GLONASS satellite clock correction `tau_n` in seconds.
    pub tau_n_s: f64,
    /// GLONASS-M `delta tau_n` wire integer (DF125, sign-magnitude 5 bits,
    /// scale `2^-30` s).
    pub delta_tau_n_raw: i8,
    /// GLONASS-M inter-frequency time offset in seconds.
    pub delta_tau_n_s: f64,
    /// GLONASS `E_n` age of operation in days (DF126, 5 bits).
    pub en: u8,
    /// GLONASS-M `P4` flag (DF127, 1 bit).
    pub p4: bool,
    /// GLONASS-M `F_t` accuracy index (DF128, 4 bits).
    pub ft: u8,
    /// GLONASS-M `N_t` calendar day number (DF129, 11 bits).
    pub nt: u16,
    /// GLONASS-M `M` satellite type (DF130, 2 bits).
    pub m: u8,
    /// Additional data availability flag (DF131, 1 bit).
    pub additional_data_available: bool,
    /// GLONASS `N_A` almanac reference day (DF132, 11 bits).
    pub na: u16,
    /// GLONASS `tau_c` wire integer (DF133, sign-magnitude 32 bits, scale
    /// `2^-31` s).
    pub tau_c_raw: i32,
    /// GLONASS system time scale offset `tau_c` in seconds.
    pub tau_c_s: f64,
    /// GLONASS-M `N4` four-year interval number (DF134, 5 bits).
    pub n4: u8,
    /// GLONASS-M `tau_gps` wire integer (DF135, sign-magnitude 22 bits,
    /// scale `2^-30` s).
    pub tau_gps_raw: i32,
    /// GLONASS-M GPS time offset `tau_gps` in seconds.
    pub tau_gps_s: f64,
    /// GLONASS-M `l_n` from the fifth string (DF136, 1 bit).
    pub ln_fifth: bool,
}

/// RTCM message 1042: BeiDou broadcast ephemeris.
#[derive(Debug, Clone, Copy, PartialEq)]
#[non_exhaustive]
pub struct BeidouEphemeris<'a> {
    /// Raw frame bytes.
    pub raw: &'a [u8],
    /// Message number (`1042`).
    pub message_type: u16,
    /// BeiDou satellite ID (DF488, 6 bits).
    pub satellite_id: u8,
    /// BeiDou week number (DF489, 13 bits).
    pub week_number: u16,
    /// BeiDou user range accuracy index (DF490, 4 bits).
    pub urai: u8,
    /// BeiDou `IDOT` wire integer (DF491, 14-bit signed, scale `2^-43`
    /// semicircles/s).
    pub idot_raw: i32,
    /// BeiDou `IDOT` in radians per second.
    pub idot_rad_s: f64,
    /// BeiDou `AODE`, age of data (ephemeris) (DF492, 5 bits).
    pub aode: u8,
    /// BeiDou `toc` wire integer (DF493, 17 bits, scale `8` s).
    pub toc_raw: u32,
    /// BeiDou `toc` (clock reference time) in seconds.
    pub toc_s: f64,
    /// BeiDou `a2` wire integer (DF494, 11-bit signed, scale `2^-66`
    /// s/s^2).
    pub a2_raw: i16,
    /// BeiDou `a2` clock drift rate in seconds per second squared.
    pub a2_s_s2: f64,
    /// BeiDou `a1` wire integer (DF495, 22-bit signed, scale `2^-50` s/s).
    pub a1_raw: i32,
    /// BeiDou `a1` clock drift in seconds per second.
    pub a1_s_s: f64,
    /// BeiDou `a0` wire integer (DF496, 24-bit signed, scale `2^-33` s).
    pub a0_raw: i32,
    /// BeiDou `a0` clock bias in seconds.
    pub a0_s: f64,
    /// BeiDou `AODC`, age of data (clock) (DF497, 5 bits).
    pub aodc: u8,
    /// BeiDou `Crs` wire integer (DF498, 18-bit signed, scale `2^-6` m).
    pub crs_raw: i32,
    /// BeiDou `Crs` harmonic correction to orbit radius in meters.
    pub crs_m: f64,
    /// BeiDou `delta n` wire integer (DF499, 16-bit signed, scale `2^-43`
    /// semicircles/s).
    pub delta_n_raw: i16,
    /// BeiDou mean motion difference in radians per second.
    pub delta_n_rad_s: f64,
    /// BeiDou `M0` wire integer (DF500, 32-bit signed, scale `2^-31`
    /// semicircles).
    pub m0_raw: i32,
    /// BeiDou mean anomaly at reference time in radians.
    pub m0_rad: f64,
    /// BeiDou `Cuc` wire integer (DF501, 18-bit signed, scale `2^-31` rad).
    pub cuc_raw: i32,
    /// BeiDou `Cuc` cosine harmonic correction to argument of latitude in
    /// radians.
    pub cuc_rad: f64,
    /// BeiDou eccentricity wire integer (DF502, 32 bits, scale `2^-33`).
    pub eccentricity_raw: u32,
    /// BeiDou eccentricity.
    pub eccentricity: f64,
    /// BeiDou `Cus` wire integer (DF503, 18-bit signed, scale `2^-31` rad).
    pub cus_raw: i32,
    /// BeiDou `Cus` sine harmonic correction to argument of latitude in
    /// radians.
    pub cus_rad: f64,
    /// BeiDou square root of semi-major axis wire integer (DF504, 32 bits,
    /// scale `2^-19` sqrt(m)).
    pub sqrt_a_raw: u32,
    /// BeiDou square root of semi-major axis in sqrt(m).
    pub sqrt_a_sqrt_m: f64,
    /// BeiDou `toe` wire integer (DF505, 17 bits, scale `8` s).
    pub toe_raw: u32,
    /// BeiDou `toe` (ephemeris reference time) in seconds.
    pub toe_s: f64,
    /// BeiDou `Cic` wire integer (DF506, 18-bit signed, scale `2^-31` rad).
    pub cic_raw: i32,
    /// BeiDou `Cic` cosine harmonic correction to inclination in radians.
    pub cic_rad: f64,
    /// BeiDou `Omega0` wire integer (DF507, 32-bit signed, scale `2^-31`
    /// semicircles).
    pub omega0_raw: i32,
    /// BeiDou longitude of ascending node at weekly epoch in radians.
    pub omega0_rad: f64,
    /// BeiDou `Cis` wire integer (DF508, 18-bit signed, scale `2^-31` rad).
    pub cis_raw: i32,
    /// BeiDou `Cis` sine harmonic correction to inclination in radians.
    pub cis_rad: f64,
    /// BeiDou `i0` wire integer (DF509, 32-bit signed, scale `2^-31`
    /// semicircles).
    pub i0_raw: i32,
    /// BeiDou inclination at reference time in radians.
    pub i0_rad: f64,
    /// BeiDou `Crc` wire integer (DF510, 18-bit signed, scale `2^-6` m).
    pub crc_raw: i32,
    /// BeiDou `Crc` cosine harmonic correction to orbit radius in meters.
    pub crc_m: f64,
    /// BeiDou `omega` wire integer (DF511, 32-bit signed, scale `2^-31`
    /// semicircles).
    pub omega_raw: i32,
    /// BeiDou argument of perigee in radians.
    pub omega_rad: f64,
    /// BeiDou `OmegaDot` wire integer (DF512, 24-bit signed, scale `2^-43`
    /// semicircles/s).
    pub omega_dot_raw: i32,
    /// BeiDou rate of right ascension in radians per second.
    pub omega_dot_rad_s: f64,
    /// BeiDou `TGD1` wire integer (DF513, 10-bit signed, scale `0.1` ns).
    pub tgd1_raw: i16,
    /// BeiDou `TGD1` in seconds.
    pub tgd1_s: f64,
    /// BeiDou `TGD2` wire integer (DF514, 10-bit signed, scale `0.1` ns).
    pub tgd2_raw: i16,
    /// BeiDou `TGD2` in seconds.
    pub tgd2_s: f64,
    /// BeiDou SV health (DF515, 1 bit).
    pub sv_health: u8,
}

/// RTCM message 1044: QZSS broadcast ephemeris.
#[derive(Debug, Clone, Copy, PartialEq)]
#[non_exhaustive]
pub struct QzssEphemeris<'a> {
    /// Raw frame bytes.
    pub raw: &'a [u8],
    /// Message number (`1044`).
    pub message_type: u16,
    /// QZSS satellite ID wire value (DF429, 4 bits).
    pub satellite_id: u8,
    /// QZSS PRN, `DF429 + 192`.
    pub prn: u16,
    /// QZSS `toc` wire integer (DF430, 16 bits, scale `16` s).
    pub toc_raw: u16,
    /// QZSS `toc` (clock reference time) in seconds.
    pub toc_s: f64,
    /// QZSS `af2` wire integer (DF431, 8-bit signed, scale `2^-55` s/s^2).
    pub af2_raw: i8,
    /// QZSS `af2` clock drift rate in seconds per second squared.
    pub af2_s_s2: f64,
    /// QZSS `af1` wire integer (DF432, 16-bit signed, scale `2^-43` s/s).
    pub af1_raw: i16,
    /// QZSS `af1` clock drift in seconds per second.
    pub af1_s_s: f64,
    /// QZSS `af0` wire integer (DF433, 22-bit signed, scale `2^-31` s).
    pub af0_raw: i32,
    /// QZSS `af0` clock bias in seconds.
    pub af0_s: f64,
    /// QZSS IODE (DF434, 8 bits).
    pub iode: u8,
    /// QZSS `Crs` wire integer (DF435, 16-bit signed, scale `2^-5` m).
    pub crs_raw: i16,
    /// QZSS `Crs` harmonic correction to orbit radius in meters.
    pub crs_m: f64,
    /// QZSS `delta n` wire integer (DF436, 16-bit signed, scale `2^-43`
    /// semicircles/s).
    pub delta_n_raw: i16,
    /// QZSS mean motion difference in radians per second.
    pub delta_n_rad_s: f64,
    /// QZSS `M0` wire integer (DF437, 32-bit signed, scale `2^-31`
    /// semicircles).
    pub m0_raw: i32,
    /// QZSS mean anomaly at reference time in radians.
    pub m0_rad: f64,
    /// QZSS `Cuc` wire integer (DF438, 16-bit signed, scale `2^-29` rad).
    pub cuc_raw: i16,
    /// QZSS `Cuc` cosine harmonic correction to argument of latitude in
    /// radians.
    pub cuc_rad: f64,
    /// QZSS eccentricity wire integer (DF439, 32 bits, scale `2^-33`).
    pub eccentricity_raw: u32,
    /// QZSS eccentricity.
    pub eccentricity: f64,
    /// QZSS `Cus` wire integer (DF440, 16-bit signed, scale `2^-29` rad).
    pub cus_raw: i16,
    /// QZSS `Cus` sine harmonic correction to argument of latitude in radians.
    pub cus_rad: f64,
    /// QZSS square root of semi-major axis wire integer (DF441, 32 bits,
    /// scale `2^-19` sqrt(m)).
    pub sqrt_a_raw: u32,
    /// QZSS square root of semi-major axis in sqrt(m).
    pub sqrt_a_sqrt_m: f64,
    /// QZSS `toe` wire integer (DF442, 16 bits, scale `16` s).
    pub toe_raw: u16,
    /// QZSS `toe` (ephemeris reference time) in seconds.
    pub toe_s: f64,
    /// QZSS `Cic` wire integer (DF443, 16-bit signed, scale `2^-29` rad).
    pub cic_raw: i16,
    /// QZSS `Cic` cosine harmonic correction to inclination in radians.
    pub cic_rad: f64,
    /// QZSS `Omega0` wire integer (DF444, 32-bit signed, scale `2^-31`
    /// semicircles).
    pub omega0_raw: i32,
    /// QZSS longitude of ascending node at weekly epoch in radians.
    pub omega0_rad: f64,
    /// QZSS `Cis` wire integer (DF445, 16-bit signed, scale `2^-29` rad).
    pub cis_raw: i16,
    /// QZSS `Cis` sine harmonic correction to inclination in radians.
    pub cis_rad: f64,
    /// QZSS `i0` wire integer (DF446, 32-bit signed, scale `2^-31`
    /// semicircles).
    pub i0_raw: i32,
    /// QZSS inclination at reference time in radians.
    pub i0_rad: f64,
    /// QZSS `Crc` wire integer (DF447, 16-bit signed, scale `2^-5` m).
    pub crc_raw: i16,
    /// QZSS `Crc` harmonic correction to orbit radius in meters.
    pub crc_m: f64,
    /// QZSS `omega` wire integer (DF448, 32-bit signed, scale `2^-31`
    /// semicircles).
    pub omega_raw: i32,
    /// QZSS argument of perigee in radians.
    pub omega_rad: f64,
    /// QZSS `OmegaDot` wire integer (DF449, 24-bit signed, scale `2^-43`
    /// semicircles/s).
    pub omega_dot_raw: i32,
    /// QZSS rate of right ascension in radians per second.
    pub omega_dot_rad_s: f64,
    /// QZSS `IDOT` wire integer (DF450, 14-bit signed, scale `2^-43`
    /// semicircles/s).
    pub idot_raw: i32,
    /// QZSS `IDOT` in radians per second.
    pub idot_rad_s: f64,
    /// QZSS codes on L2 channel (DF451, 2 bits).
    pub code_on_l2: u8,
    /// QZSS week number (DF452, 10 bits).
    pub week_number: u16,
    /// QZSS URA index (DF453, 4 bits).
    pub ura: u8,
    /// QZSS SV health (DF454, 6 bits).
    pub sv_health: u8,
    /// QZSS `TGD` wire integer (DF455, 8-bit signed, scale `2^-31` s).
    pub tgd_raw: i8,
    /// QZSS group delay difference in seconds.
    pub tgd_s: f64,
    /// QZSS IODC (DF456, 10 bits).
    pub iodc: u16,
    /// QZSS fit interval (DF457, 1 bit): `false` 2 hours, `true` more than
    /// 2 hours.
    pub fit_interval: bool,
}

/// RTCM message 1045: Galileo F/NAV broadcast ephemeris.
#[derive(Debug, Clone, Copy, PartialEq)]
#[non_exhaustive]
pub struct GalileoFnavEphemeris<'a> {
    /// Raw frame bytes.
    pub raw: &'a [u8],
    /// Message number (`1045`).
    pub message_type: u16,
    /// Galileo satellite ID (DF252, 6 bits).
    pub satellite_id: u8,
    /// Galileo week number (DF289, 12 bits).
    pub week_number: u16,
    /// Galileo `IODnav` (DF290, 10 bits).
    pub iod_nav: u16,
    /// Galileo SV SISA (DF291, 8 bits).
    pub sisa: u8,
    /// Galileo `IDOT` wire integer (DF292, 14-bit signed, scale `2^-43`
    /// semicircles/s).
    pub idot_raw: i32,
    /// Galileo `IDOT` in radians per second.
    pub idot_rad_s: f64,
    /// Galileo `toc` wire integer (DF293, 14 bits, scale `60` s).
    pub toc_raw: u16,
    /// Galileo `toc` (clock reference time) in seconds.
    pub toc_s: f64,
    /// Galileo `af2` wire integer (DF294, 6-bit signed, scale `2^-59`
    /// s/s^2).
    pub af2_raw: i8,
    /// Galileo `af2` clock drift rate in seconds per second squared.
    pub af2_s_s2: f64,
    /// Galileo `af1` wire integer (DF295, 21-bit signed, scale `2^-46` s/s).
    pub af1_raw: i32,
    /// Galileo `af1` clock drift in seconds per second.
    pub af1_s_s: f64,
    /// Galileo `af0` wire integer (DF296, 31-bit signed, scale `2^-34` s).
    pub af0_raw: i32,
    /// Galileo `af0` clock bias in seconds.
    pub af0_s: f64,
    /// Galileo `Crs` wire integer (DF297, 16-bit signed, scale `2^-5` m).
    pub crs_raw: i16,
    /// Galileo `Crs` harmonic correction to orbit radius in meters.
    pub crs_m: f64,
    /// Galileo `delta n` wire integer (DF298, 16-bit signed, scale `2^-43`
    /// semicircles/s).
    pub delta_n_raw: i16,
    /// Galileo mean motion difference in radians per second.
    pub delta_n_rad_s: f64,
    /// Galileo `M0` wire integer (DF299, 32-bit signed, scale `2^-31`
    /// semicircles).
    pub m0_raw: i32,
    /// Galileo mean anomaly at reference time in radians.
    pub m0_rad: f64,
    /// Galileo `Cuc` wire integer (DF300, 16-bit signed, scale `2^-29` rad).
    pub cuc_raw: i16,
    /// Galileo `Cuc` cosine harmonic correction to argument of latitude in
    /// radians.
    pub cuc_rad: f64,
    /// Galileo eccentricity wire integer (DF301, 32 bits, scale `2^-33`).
    pub eccentricity_raw: u32,
    /// Galileo eccentricity.
    pub eccentricity: f64,
    /// Galileo `Cus` wire integer (DF302, 16-bit signed, scale `2^-29` rad).
    pub cus_raw: i16,
    /// Galileo `Cus` sine harmonic correction to argument of latitude in
    /// radians.
    pub cus_rad: f64,
    /// Galileo square root of semi-major axis wire integer (DF303, 32 bits,
    /// scale `2^-19` sqrt(m)).
    pub sqrt_a_raw: u32,
    /// Galileo square root of semi-major axis in sqrt(m).
    pub sqrt_a_sqrt_m: f64,
    /// Galileo `toe` wire integer (DF304, 14 bits, scale `60` s).
    pub toe_raw: u16,
    /// Galileo `toe` (ephemeris reference time) in seconds.
    pub toe_s: f64,
    /// Galileo `Cic` wire integer (DF305, 16-bit signed, scale `2^-29` rad).
    pub cic_raw: i16,
    /// Galileo `Cic` cosine harmonic correction to inclination in radians.
    pub cic_rad: f64,
    /// Galileo `Omega0` wire integer (DF306, 32-bit signed, scale `2^-31`
    /// semicircles).
    pub omega0_raw: i32,
    /// Galileo longitude of ascending node at weekly epoch in radians.
    pub omega0_rad: f64,
    /// Galileo `Cis` wire integer (DF307, 16-bit signed, scale `2^-29` rad).
    pub cis_raw: i16,
    /// Galileo `Cis` sine harmonic correction to inclination in radians.
    pub cis_rad: f64,
    /// Galileo `i0` wire integer (DF308, 32-bit signed, scale `2^-31`
    /// semicircles).
    pub i0_raw: i32,
    /// Galileo inclination at reference time in radians.
    pub i0_rad: f64,
    /// Galileo `Crc` wire integer (DF309, 16-bit signed, scale `2^-5` m).
    pub crc_raw: i16,
    /// Galileo `Crc` harmonic correction to orbit radius in meters.
    pub crc_m: f64,
    /// Galileo `omega` wire integer (DF310, 32-bit signed, scale `2^-31`
    /// semicircles).
    pub omega_raw: i32,
    /// Galileo argument of perigee in radians.
    pub omega_rad: f64,
    /// Galileo `OmegaDot` wire integer (DF311, 24-bit signed, scale `2^-43`
    /// semicircles/s).
    pub omega_dot_raw: i32,
    /// Galileo rate of right ascension in radians per second.
    pub omega_dot_rad_s: f64,
    /// Galileo broadcast group delay `BGD(E1/E5a)` wire integer (DF312,
    /// 10-bit signed, scale `2^-32` s).
    pub bgd_e1_e5a_raw: i16,
    /// Galileo `BGD(E1/E5a)` in seconds.
    pub bgd_e1_e5a_s: f64,
    /// Galileo E5a signal health status (DF314, 2 bits).
    pub e5a_signal_health: u8,
    /// Galileo E5a data validity status (DF315, 1 bit).
    pub e5a_data_validity: u8,
}

/// RTCM message 1046: Galileo I/NAV broadcast ephemeris.
#[derive(Debug, Clone, Copy, PartialEq)]
#[non_exhaustive]
pub struct GalileoInavEphemeris<'a> {
    /// Raw frame bytes.
    pub raw: &'a [u8],
    /// Message number (`1046`).
    pub message_type: u16,
    /// Galileo satellite ID (DF252, 6 bits).
    pub satellite_id: u8,
    /// Galileo week number (DF289, 12 bits).
    pub week_number: u16,
    /// Galileo `IODnav` (DF290, 10 bits).
    pub iod_nav: u16,
    /// Galileo SISA index for E1/E5b (DF286, 8 bits).
    pub sisa: u8,
    /// Galileo `IDOT` wire integer (DF292, 14-bit signed, scale `2^-43`
    /// semicircles/s).
    pub idot_raw: i32,
    /// Galileo `IDOT` in radians per second.
    pub idot_rad_s: f64,
    /// Galileo `toc` wire integer (DF293, 14 bits, scale `60` s).
    pub toc_raw: u16,
    /// Galileo `toc` (clock reference time) in seconds.
    pub toc_s: f64,
    /// Galileo `af2` wire integer (DF294, 6-bit signed, scale `2^-59`
    /// s/s^2).
    pub af2_raw: i8,
    /// Galileo `af2` clock drift rate in seconds per second squared.
    pub af2_s_s2: f64,
    /// Galileo `af1` wire integer (DF295, 21-bit signed, scale `2^-46` s/s).
    pub af1_raw: i32,
    /// Galileo `af1` clock drift in seconds per second.
    pub af1_s_s: f64,
    /// Galileo `af0` wire integer (DF296, 31-bit signed, scale `2^-34` s).
    pub af0_raw: i32,
    /// Galileo `af0` clock bias in seconds.
    pub af0_s: f64,
    /// Galileo `Crs` wire integer (DF297, 16-bit signed, scale `2^-5` m).
    pub crs_raw: i16,
    /// Galileo `Crs` harmonic correction to orbit radius in meters.
    pub crs_m: f64,
    /// Galileo `delta n` wire integer (DF298, 16-bit signed, scale `2^-43`
    /// semicircles/s).
    pub delta_n_raw: i16,
    /// Galileo mean motion difference in radians per second.
    pub delta_n_rad_s: f64,
    /// Galileo `M0` wire integer (DF299, 32-bit signed, scale `2^-31`
    /// semicircles).
    pub m0_raw: i32,
    /// Galileo mean anomaly at reference time in radians.
    pub m0_rad: f64,
    /// Galileo `Cuc` wire integer (DF300, 16-bit signed, scale `2^-29` rad).
    pub cuc_raw: i16,
    /// Galileo `Cuc` cosine harmonic correction to argument of latitude in
    /// radians.
    pub cuc_rad: f64,
    /// Galileo eccentricity wire integer (DF301, 32 bits, scale `2^-33`).
    pub eccentricity_raw: u32,
    /// Galileo eccentricity.
    pub eccentricity: f64,
    /// Galileo `Cus` wire integer (DF302, 16-bit signed, scale `2^-29` rad).
    pub cus_raw: i16,
    /// Galileo `Cus` sine harmonic correction to argument of latitude in
    /// radians.
    pub cus_rad: f64,
    /// Galileo square root of semi-major axis wire integer (DF303, 32 bits,
    /// scale `2^-19` sqrt(m)).
    pub sqrt_a_raw: u32,
    /// Galileo square root of semi-major axis in sqrt(m).
    pub sqrt_a_sqrt_m: f64,
    /// Galileo `toe` wire integer (DF304, 14 bits, scale `60` s).
    pub toe_raw: u16,
    /// Galileo `toe` (ephemeris reference time) in seconds.
    pub toe_s: f64,
    /// Galileo `Cic` wire integer (DF305, 16-bit signed, scale `2^-29` rad).
    pub cic_raw: i16,
    /// Galileo `Cic` cosine harmonic correction to inclination in radians.
    pub cic_rad: f64,
    /// Galileo `Omega0` wire integer (DF306, 32-bit signed, scale `2^-31`
    /// semicircles).
    pub omega0_raw: i32,
    /// Galileo longitude of ascending node at weekly epoch in radians.
    pub omega0_rad: f64,
    /// Galileo `Cis` wire integer (DF307, 16-bit signed, scale `2^-29` rad).
    pub cis_raw: i16,
    /// Galileo `Cis` sine harmonic correction to inclination in radians.
    pub cis_rad: f64,
    /// Galileo `i0` wire integer (DF308, 32-bit signed, scale `2^-31`
    /// semicircles).
    pub i0_raw: i32,
    /// Galileo inclination at reference time in radians.
    pub i0_rad: f64,
    /// Galileo `Crc` wire integer (DF309, 16-bit signed, scale `2^-5` m).
    pub crc_raw: i16,
    /// Galileo `Crc` harmonic correction to orbit radius in meters.
    pub crc_m: f64,
    /// Galileo `omega` wire integer (DF310, 32-bit signed, scale `2^-31`
    /// semicircles).
    pub omega_raw: i32,
    /// Galileo argument of perigee in radians.
    pub omega_rad: f64,
    /// Galileo `OmegaDot` wire integer (DF311, 24-bit signed, scale `2^-43`
    /// semicircles/s).
    pub omega_dot_raw: i32,
    /// Galileo rate of right ascension in radians per second.
    pub omega_dot_rad_s: f64,
    /// Galileo broadcast group delay `BGD(E1/E5a)` wire integer (DF312,
    /// 10-bit signed, scale `2^-32` s).
    pub bgd_e1_e5a_raw: i16,
    /// Galileo `BGD(E1/E5a)` in seconds.
    pub bgd_e1_e5a_s: f64,
    /// Galileo broadcast group delay `BGD(E5b/E1)` wire integer (DF313,
    /// 10-bit signed, scale `2^-32` s).
    pub bgd_e5b_e1_raw: i16,
    /// Galileo `BGD(E5b/E1)` in seconds.
    pub bgd_e5b_e1_s: f64,
    /// Galileo E5b signal health status (DF316, 2 bits).
    pub e5b_signal_health: u8,
    /// Galileo E5b data validity status (DF317, 1 bit).
    pub e5b_data_validity: u8,
    /// Galileo E1-B signal health status (DF287, 2 bits).
    pub e1b_signal_health: u8,
    /// Galileo E1-B data validity status (DF288, 1 bit).
    pub e1b_data_validity: u8,
}

/// One active satellite entry of an MSM message.
#[derive(Debug, Clone, Copy, PartialEq)]
#[non_exhaustive]
pub struct MsmSatellite {
    /// One-based satellite ID from the satellite mask (DF394).
    pub satellite_id: u8,
    /// Rough range integer in milliseconds (DF397, 8 bits); `255` means
    /// unavailable.
    pub rough_range_integer_ms: u8,
    /// Rough range modulo 1 ms wire integer (DF398, 10 bits, scale `2^-10`
    /// ms).
    pub rough_range_modulo_raw: u16,
    /// Rough range modulo 1 ms in milliseconds.
    pub rough_range_modulo_ms: f64,
    /// Combined rough range in milliseconds, or `None` when DF397 is the
    /// unavailable code `255`.
    pub rough_range_ms: Option<f64>,
    /// Extended satellite information (4 bits); `Some` for MSM5 and MSM7,
    /// `None` for MSM4. For GLONASS this carries the frequency channel.
    pub extended_info: Option<u8>,
    /// Rough phase-range rate in meters per second (DF399, 14-bit signed,
    /// scale `1` m/s); `Some` for MSM5 and MSM7, `None` for MSM4. The
    /// unavailable code is `-8192`.
    pub rough_phase_range_rate_mps: Option<i16>,
}

/// One active signal cell entry of an MSM message.
#[derive(Debug, Clone, Copy, PartialEq)]
#[non_exhaustive]
pub struct MsmCell {
    /// Zero-based index of the satellite in active satellite order.
    pub satellite_index: usize,
    /// Zero-based index of the signal in active signal order.
    pub signal_index: usize,
    /// One-based satellite ID from the satellite mask (DF394).
    pub satellite_id: u8,
    /// One-based signal ID from the signal mask (DF395).
    pub signal_id: u8,
    /// Fine pseudorange wire integer (DF400 for MSM4/MSM5, DF405 for MSM7).
    /// The unavailable code is `-16384` (DF400) or `-524288` (DF405); it is
    /// preserved as the raw integer.
    pub fine_pseudorange_raw: i32,
    /// Fine pseudorange in milliseconds (scale `2^-24` ms for MSM4/MSM5,
    /// `2^-29` ms for MSM7). When `fine_pseudorange_raw` holds the
    /// unavailable code, this is its scaled value; check the raw field first.
    pub fine_pseudorange_ms: f64,
    /// Fine phase-range wire integer (DF401 for MSM4/MSM5, DF406 for MSM7).
    /// The unavailable code is `-2097152` (DF401) or `-8388608` (DF406); it
    /// is preserved as the raw integer.
    pub fine_phase_range_raw: i32,
    /// Fine phase range in milliseconds (scale `2^-29` ms for MSM4/MSM5,
    /// `2^-31` ms for MSM7). When `fine_phase_range_raw` holds the
    /// unavailable code, this is its scaled value; check the raw field first.
    pub fine_phase_range_ms: f64,
    /// Lock time indicator (DF402, 4 bits, for MSM4/MSM5; DF407, 10 bits,
    /// for MSM7).
    pub lock_time_indicator: u16,
    /// Half-cycle ambiguity indicator (DF420, 1 bit).
    pub half_cycle_ambiguity: bool,
    /// CNR wire integer (DF403, 6 bits, for MSM4/MSM5; DF408, 10 bits, for
    /// MSM7). `0` means CNR is unavailable.
    pub cnr_raw: u16,
    /// CNR in dB-Hz (scale `1` for MSM4/MSM5, `2^-4` for MSM7). Zero means
    /// CNR is unavailable.
    pub cnr_db_hz: f64,
    /// Fine phase-range rate wire integer (DF404, 15-bit signed, scale
    /// `0.0001` m/s); `Some` for MSM5 and MSM7, `None` for MSM4. The
    /// unavailable code is `-16384`.
    pub fine_phase_range_rate_raw: Option<i16>,
    /// Fine phase-range rate in meters per second; `Some` for MSM5 and
    /// MSM7, `None` for MSM4. When the raw value is the unavailable code
    /// `-16384`, this is its scaled value; check the raw field first.
    pub fine_phase_range_rate_mps: Option<f64>,
}

/// RTCM MSM4/MSM5/MSM7 observation message, shared by every constellation
/// and MSM layout in the catalog.
#[derive(Debug, Clone, Copy, PartialEq)]
#[non_exhaustive]
pub struct MsmMessage<'a> {
    /// Raw frame bytes.
    pub raw: &'a [u8],
    /// Message number, one of the 21 MSM4/MSM5/MSM7 types decoded by this
    /// crate.
    pub message_type: u16,
    /// Constellation selected by the message number.
    pub constellation: RtcmConstellation,
    /// MSM layout selected by the last digit of the message number.
    pub msm_type: MsmType,
    /// Reference station ID (DF003, 12 bits).
    pub reference_station_id: u16,
    /// 30-bit epoch time field exactly as transmitted, in the constellation's
    /// own time scale: DF004 (GPS/SBAS), DF416 followed by DF034 (GLONASS),
    /// DF248 (Galileo), DF428 (QZSS), DF427 (BeiDou), or DF546 (NavIC).
    pub epoch_time_raw: u32,
    /// Epoch time in milliseconds: `epoch_time_raw` for every constellation
    /// except GLONASS; for GLONASS the 30-bit slot is a 3-bit day number
    /// (DF416) followed by 27-bit milliseconds of day (DF034), converted to
    /// `day * 86_400_000 + milliseconds_of_day`.
    pub epoch_time_ms: u64,
    /// Multiple-message bit (DF393, 1 bit): `true` when more MSM messages
    /// follow for the same epoch.
    pub multiple_message: bool,
    /// Issue of data station (DF409, 3 bits).
    pub issue_of_data_station: u8,
    /// Clock steering indicator (DF411, 2 bits).
    pub clock_steering_indicator: u8,
    /// External clock indicator (DF412, 2 bits).
    pub external_clock_indicator: u8,
    /// Divergence-free smoothing indicator (DF417, 1 bit).
    pub divergence_free_smoothing: bool,
    /// Smoothing interval indicator (DF418, 3 bits).
    pub smoothing_interval: u8,
    /// Satellite mask (DF394, 64 bits); bit 63 is satellite ID 1.
    pub satellite_mask: u64,
    /// Signal mask (DF395, 32 bits); bit 31 is signal ID 1.
    pub signal_mask: u32,
    /// Cell mask (DF396) right-aligned: the first cell bit is at bit
    /// `cell_mask_bits() - 1` and the last at bit 0. Zero when there are no
    /// satellites or no signals.
    pub cell_mask: u64,
}

/// Returns the number of satellite field bits per satellite for `msm_type`.
const fn satellite_bits_per(msm_type: MsmType) -> usize {
    match msm_type {
        MsmType::Msm4 => 18,
        MsmType::Msm5 | MsmType::Msm7 => 36,
    }
}

impl<'a> MsmMessage<'a> {
    fn payload(&self) -> Option<&'a [u8]> {
        payload_of(self.raw)
    }

    /// Returns the number of active satellites (set bits in DF394).
    #[must_use]
    pub fn satellite_count(&self) -> usize {
        usize::try_from(self.satellite_mask.count_ones()).unwrap_or(usize::MAX)
    }

    /// Returns the number of active signals (set bits in DF395).
    #[must_use]
    pub fn signal_count(&self) -> usize {
        usize::try_from(self.signal_mask.count_ones()).unwrap_or(usize::MAX)
    }

    /// Returns the number of active cells (set bits in DF396).
    #[must_use]
    pub fn cell_count(&self) -> usize {
        usize::try_from(self.cell_mask.count_ones()).unwrap_or(usize::MAX)
    }

    /// Returns the number of cell-mask bits, `satellite_count * signal_count`.
    #[must_use]
    pub fn cell_mask_bits(&self) -> usize {
        self.satellite_count().saturating_mul(self.signal_count())
    }

    /// Returns the one-based satellite ID of the active satellite at `index`
    /// (ascending satellite-ID order), or `None` when the index is out of
    /// range.
    #[must_use]
    pub fn satellite_id(&self, index: usize) -> Option<u8> {
        let mut seen = 0usize;
        let mut bit = 0u32;
        while bit < MSM_SATELLITE_MASK_BITS {
            let shift = MSM_SATELLITE_MASK_BITS.saturating_sub(1).checked_sub(bit)?;
            if (self.satellite_mask >> shift) & 1 == 1 {
                if seen == index {
                    return u8::try_from(bit.checked_add(1)?).ok();
                }
                seen = seen.saturating_add(1);
            }
            bit = bit.saturating_add(1);
        }
        None
    }

    /// Returns the one-based signal ID of the active signal at `index`
    /// (ascending signal-ID order), or `None` when the index is out of range.
    #[must_use]
    pub fn signal_id(&self, index: usize) -> Option<u8> {
        let mut seen = 0usize;
        let mut bit = 0u32;
        while bit < MSM_SIGNAL_MASK_BITS {
            let shift = MSM_SIGNAL_MASK_BITS.saturating_sub(1).checked_sub(bit)?;
            if (self.signal_mask >> shift) & 1 == 1 {
                if seen == index {
                    return u8::try_from(bit.checked_add(1)?).ok();
                }
                seen = seen.saturating_add(1);
            }
            bit = bit.saturating_add(1);
        }
        None
    }

    /// Returns the GLONASS day of week (DF416) for GLONASS MSM messages, or
    /// `None` for other constellations.
    #[must_use]
    pub fn glonass_day_of_week(&self) -> Option<u8> {
        if self.constellation == RtcmConstellation::Glonass {
            u8::try_from((self.epoch_time_raw >> 27) & 0x07).ok()
        } else {
            None
        }
    }

    /// Returns the GLONASS milliseconds of day (DF034) for GLONASS MSM
    /// messages, or `None` for other constellations.
    #[must_use]
    pub fn glonass_ms_of_day(&self) -> Option<u32> {
        if self.constellation == RtcmConstellation::Glonass {
            Some(self.epoch_time_raw & 0x07FF_FFFF)
        } else {
            None
        }
    }

    /// Decodes the active satellite at `index` (ascending satellite-ID order),
    /// or returns `None` when the index is out of range.
    #[must_use]
    pub fn satellite(&self, index: usize) -> Option<MsmSatellite> {
        let satellite_id = self.satellite_id(index)?;
        let payload = self.payload()?;
        let satellite_count = self.satellite_count();
        let cell_bits = self.cell_mask_bits();
        let base = MSM_HEADER_BITS.checked_add(cell_bits)?;
        let integer_offset = base.checked_add(index.checked_mul(8)?)?;
        let rough_range_integer_ms = BitReader::at(payload, integer_offset)?.read_u8(8)?;

        let (modulo_offset, extended_info, rate_offset) = match self.msm_type {
            MsmType::Msm4 => {
                let modulo_offset = base
                    .checked_add(satellite_count.checked_mul(8)?)?
                    .checked_add(index.checked_mul(10)?)?;
                (modulo_offset, None, None)
            }
            MsmType::Msm5 | MsmType::Msm7 => {
                let extended_offset = base
                    .checked_add(satellite_count.checked_mul(8)?)?
                    .checked_add(index.checked_mul(4)?)?;
                let extended_info = Some(BitReader::at(payload, extended_offset)?.read_u8(4)?);
                let modulo_offset = base
                    .checked_add(satellite_count.checked_mul(12)?)?
                    .checked_add(index.checked_mul(10)?)?;
                let rate_offset = base
                    .checked_add(satellite_count.checked_mul(22)?)?
                    .checked_add(index.checked_mul(14)?)?;
                (modulo_offset, extended_info, Some(rate_offset))
            }
        };
        let rough_range_modulo_raw = BitReader::at(payload, modulo_offset)?.read_u16(10)?;
        let rough_phase_range_rate_mps = match rate_offset {
            Some(offset) => Some(BitReader::at(payload, offset)?.read_i16(14)?),
            None => None,
        };
        let rough_range_modulo_ms = f64::from(rough_range_modulo_raw) * P2_M10;
        let rough_range_ms = if rough_range_integer_ms == 255 {
            None
        } else {
            Some(f64::from(rough_range_integer_ms) + rough_range_modulo_ms)
        };
        Some(MsmSatellite {
            satellite_id,
            rough_range_integer_ms,
            rough_range_modulo_raw,
            rough_range_modulo_ms,
            rough_range_ms,
            extended_info,
            rough_phase_range_rate_mps,
        })
    }

    /// Resolves the active cell at `index` into its satellite and signal
    /// indices (satellite-major, then signal).
    fn cell_indices(&self, index: usize) -> Option<(usize, usize)> {
        if index >= self.cell_count() {
            return None;
        }
        let cell_bits = self.cell_mask_bits();
        let satellite_count = self.satellite_count();
        let signal_count = self.signal_count();
        let mut cell_index = 0usize;
        let mut satellite_index = 0usize;
        while satellite_index < satellite_count {
            let mut signal_index = 0usize;
            while signal_index < signal_count {
                let position = satellite_index
                    .checked_mul(signal_count)?
                    .checked_add(signal_index)?;
                if position >= cell_bits {
                    return None;
                }
                let shift = cell_bits.checked_sub(1)?.checked_sub(position)?;
                let shift = u32::try_from(shift).ok()?;
                let bit = self.cell_mask.checked_shr(shift)? & 1;
                if bit == 1 {
                    if cell_index == index {
                        return Some((satellite_index, signal_index));
                    }
                    cell_index = cell_index.saturating_add(1);
                }
                signal_index = signal_index.saturating_add(1);
            }
            satellite_index = satellite_index.saturating_add(1);
        }
        None
    }

    /// Decodes the active cell at `index` (satellite-major, then signal
    /// order), or returns `None` when the index is out of range.
    #[must_use]
    pub fn cell(&self, index: usize) -> Option<MsmCell> {
        let payload = self.payload()?;
        let cell_bits = self.cell_mask_bits();
        let (satellite_index, signal_index) = self.cell_indices(index)?;
        let satellite_id = self.satellite_id(satellite_index)?;
        let signal_id = self.signal_id(signal_index)?;
        let satellite_count = self.satellite_count();
        let cell_count = self.cell_count();
        let sat_bits = satellite_bits_per(self.msm_type);
        let cell_base = MSM_HEADER_BITS
            .checked_add(cell_bits)?
            .checked_add(sat_bits.checked_mul(satellite_count)?)?;

        match self.msm_type {
            MsmType::Msm4 | MsmType::Msm5 => {
                let pr_offset = cell_base.checked_add(index.checked_mul(15)?)?;
                let phase_offset = cell_base
                    .checked_add(cell_count.checked_mul(15)?)?
                    .checked_add(index.checked_mul(22)?)?;
                let lock_offset = cell_base
                    .checked_add(cell_count.checked_mul(37)?)?
                    .checked_add(index.checked_mul(4)?)?;
                let half_offset = cell_base
                    .checked_add(cell_count.checked_mul(41)?)?
                    .checked_add(index)?;
                let cnr_offset = cell_base
                    .checked_add(cell_count.checked_mul(42)?)?
                    .checked_add(index.checked_mul(6)?)?;
                let fine_pseudorange_raw = BitReader::at(payload, pr_offset)?.read_i32(15)?;
                let fine_phase_range_raw = BitReader::at(payload, phase_offset)?.read_i32(22)?;
                let lock_time_indicator = BitReader::at(payload, lock_offset)?.read_u16(4)?;
                let half_cycle_ambiguity = BitReader::at(payload, half_offset)?.read_u64(1)? != 0;
                let cnr_raw = BitReader::at(payload, cnr_offset)?.read_u16(6)?;
                let fine_phase_range_rate_raw = if self.msm_type == MsmType::Msm5 {
                    let rate_offset = cell_base
                        .checked_add(cell_count.checked_mul(48)?)?
                        .checked_add(index.checked_mul(15)?)?;
                    Some(BitReader::at(payload, rate_offset)?.read_i16(15)?)
                } else {
                    None
                };
                let fine_pseudorange_ms = f64::from(fine_pseudorange_raw) * P2_M24;
                let fine_phase_range_ms = f64::from(fine_phase_range_raw) * P2_M29;
                let fine_phase_range_rate_mps =
                    fine_phase_range_rate_raw.map(|raw| f64::from(raw) * MSM_FINE_RATE_SCALE);
                Some(MsmCell {
                    satellite_index,
                    signal_index,
                    satellite_id,
                    signal_id,
                    fine_pseudorange_raw,
                    fine_pseudorange_ms,
                    fine_phase_range_raw,
                    fine_phase_range_ms,
                    lock_time_indicator,
                    half_cycle_ambiguity,
                    cnr_raw,
                    cnr_db_hz: f64::from(cnr_raw),
                    fine_phase_range_rate_raw,
                    fine_phase_range_rate_mps,
                })
            }
            MsmType::Msm7 => {
                let pr_offset = cell_base.checked_add(index.checked_mul(20)?)?;
                let phase_offset = cell_base
                    .checked_add(cell_count.checked_mul(20)?)?
                    .checked_add(index.checked_mul(24)?)?;
                let lock_offset = cell_base
                    .checked_add(cell_count.checked_mul(44)?)?
                    .checked_add(index.checked_mul(10)?)?;
                let half_offset = cell_base
                    .checked_add(cell_count.checked_mul(54)?)?
                    .checked_add(index)?;
                let cnr_offset = cell_base
                    .checked_add(cell_count.checked_mul(55)?)?
                    .checked_add(index.checked_mul(10)?)?;
                let rate_offset = cell_base
                    .checked_add(cell_count.checked_mul(65)?)?
                    .checked_add(index.checked_mul(15)?)?;
                let fine_pseudorange_raw = BitReader::at(payload, pr_offset)?.read_i32(20)?;
                let fine_phase_range_raw = BitReader::at(payload, phase_offset)?.read_i32(24)?;
                let lock_time_indicator = BitReader::at(payload, lock_offset)?.read_u16(10)?;
                let half_cycle_ambiguity = BitReader::at(payload, half_offset)?.read_u64(1)? != 0;
                let cnr_raw = BitReader::at(payload, cnr_offset)?.read_u16(10)?;
                let fine_phase_range_rate_raw =
                    BitReader::at(payload, rate_offset)?.read_i16(15)?;
                Some(MsmCell {
                    satellite_index,
                    signal_index,
                    satellite_id,
                    signal_id,
                    fine_pseudorange_raw,
                    fine_pseudorange_ms: f64::from(fine_pseudorange_raw) * P2_M29,
                    fine_phase_range_raw,
                    fine_phase_range_ms: f64::from(fine_phase_range_raw) * P2_M31,
                    lock_time_indicator,
                    half_cycle_ambiguity,
                    cnr_raw,
                    cnr_db_hz: f64::from(cnr_raw) * P2_M4,
                    fine_phase_range_rate_raw: Some(fine_phase_range_rate_raw),
                    fine_phase_range_rate_mps: Some(
                        f64::from(fine_phase_range_rate_raw) * MSM_FINE_RATE_SCALE,
                    ),
                })
            }
        }
    }
}

/// One decoded RTCM 3 message.
#[derive(Debug, Clone, Copy, PartialEq)]
#[non_exhaustive]
pub enum RtcmMessage<'a> {
    /// Message 1005 or 1006: station coordinates (ARP).
    StationCoordinates(StationCoordinates<'a>),
    /// Message 1007 or 1008: antenna descriptor.
    AntennaDescriptor(AntennaDescriptor<'a>),
    /// Message 1033: receiver and antenna descriptors.
    ReceiverAntennaDescriptors(ReceiverAntennaDescriptors<'a>),
    /// Message 1230: GLONASS code-phase biases.
    GlonassCodePhaseBiases(GlonassCodePhaseBiases<'a>),
    /// Message 1019: GPS broadcast ephemeris.
    GpsEphemeris(GpsEphemeris<'a>),
    /// Message 1020: GLONASS broadcast ephemeris.
    GlonassEphemeris(GlonassEphemeris<'a>),
    /// Message 1042: BeiDou broadcast ephemeris.
    BeidouEphemeris(BeidouEphemeris<'a>),
    /// Message 1044: QZSS broadcast ephemeris.
    QzssEphemeris(QzssEphemeris<'a>),
    /// Message 1045: Galileo F/NAV broadcast ephemeris.
    GalileoFnavEphemeris(GalileoFnavEphemeris<'a>),
    /// Message 1046: Galileo I/NAV broadcast ephemeris.
    GalileoInavEphemeris(GalileoInavEphemeris<'a>),
    /// One of the 21 MSM4/MSM5/MSM7 observation messages.
    Msm(MsmMessage<'a>),
    /// A well-formed message whose type has no typed decoder in this crate.
    Unknown(RtcmFrame<'a>),
}

impl<'a> RtcmMessage<'a> {
    /// Returns the full raw frame bytes.
    #[must_use]
    pub fn raw(&self) -> &'a [u8] {
        match self {
            Self::StationCoordinates(message) => message.raw,
            Self::AntennaDescriptor(message) => message.raw,
            Self::ReceiverAntennaDescriptors(message) => message.raw,
            Self::GlonassCodePhaseBiases(message) => message.raw,
            Self::GpsEphemeris(message) => message.raw,
            Self::GlonassEphemeris(message) => message.raw,
            Self::BeidouEphemeris(message) => message.raw,
            Self::QzssEphemeris(message) => message.raw,
            Self::GalileoFnavEphemeris(message) => message.raw,
            Self::GalileoInavEphemeris(message) => message.raw,
            Self::Msm(message) => message.raw,
            Self::Unknown(frame) => frame.raw,
        }
    }

    /// Returns the 12-bit RTCM message number (DF002).
    #[must_use]
    pub fn message_type(&self) -> u16 {
        match self {
            Self::StationCoordinates(message) => message.message_type,
            Self::AntennaDescriptor(message) => message.message_type,
            Self::ReceiverAntennaDescriptors(message) => message.message_type,
            Self::GlonassCodePhaseBiases(message) => message.message_type,
            Self::GpsEphemeris(message) => message.message_type,
            Self::GlonassEphemeris(message) => message.message_type,
            Self::BeidouEphemeris(message) => message.message_type,
            Self::QzssEphemeris(message) => message.message_type,
            Self::GalileoFnavEphemeris(message) => message.message_type,
            Self::GalileoInavEphemeris(message) => message.message_type,
            Self::Msm(message) => message.message_type,
            Self::Unknown(frame) => frame.message_type,
        }
    }

    /// Returns a generic [`RtcmFrame`] view derived from the validated raw
    /// frame.
    #[must_use]
    pub fn frame(&self) -> RtcmFrame<'a> {
        let raw = self.raw();
        let payload = payload_of(raw).unwrap_or(&[]);
        RtcmFrame {
            raw,
            message_type: self.message_type(),
            payload,
        }
    }

    /// Returns `true` when the message type has no typed decoder in this
    /// crate.
    #[must_use]
    pub fn is_unknown(&self) -> bool {
        matches!(self, Self::Unknown(_))
    }
}
