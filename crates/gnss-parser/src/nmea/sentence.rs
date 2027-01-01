//! Typed NMEA 0183 GNSS sentence data model.
//!
//! Each sentence struct carries the raw frame bytes in `raw` and the decoded
//! fields. Numeric fields that can be empty in the wire format are `Option`;
//! an empty field is never treated as zero. Field names carry units, and
//! native NMEA units remain explicit (`*_knots`, `*_deg`), with converted
//! values added only where the conversion is unambiguous.

use crate::coordinate::{Latitude, Longitude};
use crate::nmea::pubx::PubxMessage;
use crate::time::{UtcDate, UtcTime};

/// Two-character NMEA talker identifier.
///
/// Known identifiers have dedicated variants and every other two-character
/// identifier is preserved in [`TalkerId::Other`]. The original bytes are
/// returned by [`TalkerId::to_bytes`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum TalkerId {
    /// `GP`, GPS.
    Gps,
    /// `GL`, GLONASS.
    Glonass,
    /// `GA`, Galileo.
    Galileo,
    /// `GB`, BeiDou (NMEA 4.11).
    BeiDou,
    /// `BD`, BeiDou legacy talker.
    BeiDouLegacy,
    /// `QZ`, QZSS.
    Qzss,
    /// `GN`, multi-constellation.
    Multi,
    /// Any other two-character talker identifier, preserved as received.
    Other([u8; 2]),
}

impl TalkerId {
    /// Maps the two address bytes to a talker identifier.
    #[must_use]
    pub const fn from_bytes(bytes: [u8; 2]) -> Self {
        match bytes {
            [b'G', b'P'] => Self::Gps,
            [b'G', b'L'] => Self::Glonass,
            [b'G', b'A'] => Self::Galileo,
            [b'G', b'B'] => Self::BeiDou,
            [b'B', b'D'] => Self::BeiDouLegacy,
            [b'Q', b'Z'] => Self::Qzss,
            [b'G', b'N'] => Self::Multi,
            other => Self::Other(other),
        }
    }

    /// Returns the two wire bytes of this talker identifier.
    #[must_use]
    pub const fn to_bytes(self) -> [u8; 2] {
        match self {
            Self::Gps => *b"GP",
            Self::Glonass => *b"GL",
            Self::Galileo => *b"GA",
            Self::BeiDou => *b"GB",
            Self::BeiDouLegacy => *b"BD",
            Self::Qzss => *b"QZ",
            Self::Multi => *b"GN",
            Self::Other(bytes) => bytes,
        }
    }
}

/// GGA GPS quality indicator.
///
/// Values outside the documented `0..=8` set are preserved as `Other`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum FixQuality {
    /// `0`, fix not available.
    NoFix,
    /// `1`, GPS fix.
    Gps,
    /// `2`, differential GPS or SBAS fix.
    Differential,
    /// `3`, PPS fix.
    Pps,
    /// `4`, real-time kinematic fixed solution.
    Rtk,
    /// `5`, real-time kinematic float solution.
    FloatRtk,
    /// `6`, estimated (dead-reckoning) fix.
    Estimated,
    /// `7`, manual input mode.
    Manual,
    /// `8`, simulation mode.
    Simulation,
    /// Any other digit, preserved raw.
    Other(u8),
}

/// Validity status carried by GLL and RMC.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum FixStatus {
    /// `A`, data valid.
    Valid,
    /// `V`, data invalid or below an internal quality threshold.
    Invalid,
    /// Any other single uppercase letter, preserved raw.
    Other(u8),
}

/// FAA mode indicator carried by GLL, RMC, and VTG.
///
/// The same letters are used for the per-system characters of the GNS mode
/// string. Values outside the documented set are preserved as `Other`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum ModeIndicator {
    /// `A`, autonomous.
    Autonomous,
    /// `D`, differential.
    Differential,
    /// `E`, estimated (dead reckoning).
    Estimated,
    /// `F`, RTK float.
    RtkFloat,
    /// `M`, manual input.
    Manual,
    /// `N`, data not valid.
    NotValid,
    /// `P`, precise.
    Precise,
    /// `R`, RTK integer.
    RtkInteger,
    /// `S`, simulator.
    Simulator,
    /// Any other single uppercase letter, preserved raw.
    Other(u8),
}

/// Navigation status carried by RMC (NMEA 4.10 and later).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum RmcNavStatus {
    /// `A`, autonomous.
    Autonomous,
    /// `D`, differential.
    Differential,
    /// `E`, estimated.
    Estimated,
    /// `M`, manual input mode.
    Manual,
    /// `N`, not valid.
    NotValid,
    /// `S`, simulator.
    Simulator,
    /// `V`, valid.
    Valid,
    /// Any other single uppercase letter, preserved raw.
    Other(u8),
}

/// Navigation status carried by GNS (NMEA 4.10 and later).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum GnsNavStatus {
    /// `S`, safe.
    Safe,
    /// `C`, caution.
    Caution,
    /// `U`, unsafe.
    Unsafe,
    /// `V`, not valid for navigation.
    NotValid,
    /// Any other single uppercase letter, preserved raw.
    Other(u8),
}

/// GSA selection mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum GsaSelectionMode {
    /// `A`, automatic 2D/3D selection.
    Automatic,
    /// `M`, manual, forced to operate in 2D or 3D.
    Manual,
    /// Any other single uppercase letter, preserved raw.
    Other(u8),
}

/// GSA fix mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum GsaFixMode {
    /// `1`, no fix.
    NoFix,
    /// `2`, 2D fix.
    TwoD,
    /// `3`, 3D fix.
    ThreeD,
    /// Any other digit, preserved raw.
    Other(u8),
}

/// GRS residual mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum GrsMode {
    /// `0`, residuals used in the GGA computation.
    UsedInGga,
    /// `1`, residuals calculated after the GGA computation.
    CalculatedAfterGga,
    /// Any other digit, preserved raw.
    Other(u8),
}

/// Per-system mode indicators carried by GNS.
///
/// The GNS mode field is one to four uppercase letters, one per constellation
/// in a fixed order (GPS, GLONASS, and further systems where defined). The
/// raw bytes are not stored separately; the mode indicators preserve the
/// unknown-letter information in [`ModeIndicator::Other`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct GnsModes {
    len: u8,
    modes: [ModeIndicator; 4],
}

impl GnsModes {
    pub(crate) fn new(modes: [ModeIndicator; 4], len: u8) -> Self {
        Self { len, modes }
    }

    /// Returns the populated mode indicators in wire order.
    ///
    /// The slice has between one and four elements.
    #[must_use]
    pub fn as_slice(&self) -> &[ModeIndicator] {
        self.modes.get(..usize::from(self.len)).unwrap_or(&[])
    }
}

/// One satellite block inside a GSV sentence.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct GsvSatellite {
    /// Satellite ID (PRN) as transmitted, `0..=99`.
    pub prn: u8,
    /// Elevation in degrees, `-90..=90`, or `None` when the field is empty.
    pub elevation_deg: Option<i8>,
    /// Azimuth in degrees true, `0..=359`, or `None` when the field is empty.
    pub azimuth_deg: Option<u16>,
    /// Signal-to-noise ratio in dB-Hz, `0..=99`, or `None` when the field is
    /// empty.
    pub snr_db_hz: Option<u8>,
}

/// GGA: Global Positioning System Fix Data.
#[derive(Debug, Clone, Copy, PartialEq)]
#[non_exhaustive]
pub struct Gga<'a> {
    /// Raw frame bytes, including `$` and any terminator carried by the input.
    pub raw: &'a [u8],
    /// Talker identifier from the address.
    pub talker: TalkerId,
    /// UTC time of the fix, or `None` when the field is empty.
    pub time: Option<UtcTime>,
    /// Antenna latitude, or `None` when empty (permitted for a no-fix
    /// quality).
    pub latitude: Option<Latitude>,
    /// Antenna longitude, or `None` when empty (permitted for a no-fix
    /// quality).
    pub longitude: Option<Longitude>,
    /// GPS quality indicator.
    pub fix_quality: FixQuality,
    /// Number of satellites in use, `0..=99`.
    pub satellites_used: Option<u8>,
    /// Horizontal dilution of precision.
    pub hdop: Option<f64>,
    /// Antenna altitude above mean sea level in meters.
    pub altitude_m: Option<f64>,
    /// Geoidal separation in meters: ellipsoid height minus mean sea level.
    /// Negative when mean sea level is below the ellipsoid.
    pub geoid_separation_m: Option<f64>,
    /// Age of differential corrections in seconds.
    pub age_of_differential_s: Option<f64>,
    /// Differential reference station ID, `0..=4095`.
    pub differential_station_id: Option<u16>,
}

/// RMC: Recommended Minimum Navigation Information.
#[derive(Debug, Clone, Copy, PartialEq)]
#[non_exhaustive]
pub struct Rmc<'a> {
    /// Raw frame bytes, including `$` and any terminator carried by the input.
    pub raw: &'a [u8],
    /// Talker identifier from the address.
    pub talker: TalkerId,
    /// UTC time of position fix, or `None` when the field is empty.
    pub time: Option<UtcTime>,
    /// Data validity status.
    pub status: FixStatus,
    /// Position latitude, or `None` when empty (permitted for invalid status).
    pub latitude: Option<Latitude>,
    /// Position longitude, or `None` when empty (permitted for invalid
    /// status).
    pub longitude: Option<Longitude>,
    /// Speed over ground in knots (non-negative), or `None` when empty.
    pub speed_over_ground_knots: Option<f64>,
    /// Speed over ground in meters per second, derived from the knots field,
    /// or `None` when that field is empty.
    pub speed_over_ground_mps: Option<f64>,
    /// Track made good in degrees true, `0..=360`, or `None` when empty.
    pub course_over_ground_deg: Option<f64>,
    /// UTC date of the fix, or `None` when empty. The wire `ddmmyy` year uses
    /// the `00..=79` to 2000..=2079 and `80..=99` to 1980..=1999 window.
    pub date: Option<UtcDate>,
    /// Magnetic variation in degrees, east positive and west negative,
    /// `-180..=180`, or `None` when empty.
    pub magnetic_variation_deg: Option<f64>,
    /// FAA mode indicator (NMEA 2.3 and later), or `None` when absent or
    /// empty.
    pub mode_indicator: Option<ModeIndicator>,
    /// Navigation status (NMEA 4.10 and later), or `None` when absent or
    /// empty.
    pub nav_status: Option<RmcNavStatus>,
}

/// GSA: GNSS DOP and Active Satellites.
#[derive(Debug, Clone, Copy, PartialEq)]
#[non_exhaustive]
pub struct Gsa<'a> {
    /// Raw frame bytes, including `$` and any terminator carried by the input.
    pub raw: &'a [u8],
    /// Talker identifier from the address.
    pub talker: TalkerId,
    /// Selection mode.
    pub selection_mode: GsaSelectionMode,
    /// Fix mode.
    pub fix_mode: GsaFixMode,
    /// Up to twelve satellite IDs in fix order, each `0..=99`; empty slots
    /// are `None`.
    pub satellite_ids: [Option<u8>; 12],
    /// Position dilution of precision, or `None` when empty.
    pub pdop: Option<f64>,
    /// Horizontal dilution of precision, or `None` when empty.
    pub hdop: Option<f64>,
    /// Vertical dilution of precision, or `None` when empty.
    pub vdop: Option<f64>,
    /// System ID (NMEA 4.10 and later), one or two hexadecimal digits
    /// preserved raw, or `None` when absent or empty.
    pub system_id: Option<u8>,
}

/// GSV: Satellites in View.
///
/// GSV is paginated; this type decodes one page and exposes the page
/// metadata. Assembling the full satellite list is the state layer's job.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct Gsv<'a> {
    /// Raw frame bytes, including `$` and any terminator carried by the input.
    pub raw: &'a [u8],
    /// Talker identifier from the address.
    pub talker: TalkerId,
    /// Total number of GSV sentences in this group, `1..=9`.
    pub total_messages: u8,
    /// Number of this sentence within the group, `1..=total_messages`.
    pub message_number: u8,
    /// Total number of satellites in view, `0..=99`.
    pub satellites_in_view: u8,
    /// Up to four satellite blocks in wire order. A slot is `None` when the
    /// corresponding block was omitted or entirely empty.
    pub satellites: [Option<GsvSatellite>; 4],
    /// GNSS signal ID (NMEA 4.10 and later), one or two hexadecimal digits
    /// preserved raw, or `None` when absent or empty.
    pub signal_id: Option<u8>,
}

/// GLL: Geographic Position, Latitude/Longitude.
#[derive(Debug, Clone, Copy, PartialEq)]
#[non_exhaustive]
pub struct Gll<'a> {
    /// Raw frame bytes, including `$` and any terminator carried by the input.
    pub raw: &'a [u8],
    /// Talker identifier from the address.
    pub talker: TalkerId,
    /// Position latitude, or `None` when empty (permitted for invalid status).
    pub latitude: Option<Latitude>,
    /// Position longitude, or `None` when empty (permitted for invalid
    /// status).
    pub longitude: Option<Longitude>,
    /// UTC time of position, or `None` when the field is empty.
    pub time: Option<UtcTime>,
    /// Data validity status.
    pub status: FixStatus,
    /// FAA mode indicator (NMEA 2.3 and later), or `None` when absent or
    /// empty.
    pub mode_indicator: Option<ModeIndicator>,
}

/// VTG: Course Over Ground and Ground Speed.
#[derive(Debug, Clone, Copy, PartialEq)]
#[non_exhaustive]
pub struct Vtg<'a> {
    /// Raw frame bytes, including `$` and any terminator carried by the input.
    pub raw: &'a [u8],
    /// Talker identifier from the address.
    pub talker: TalkerId,
    /// True course over ground in degrees, `0..=360`, or `None` when empty.
    pub course_true_deg: Option<f64>,
    /// Magnetic course over ground in degrees, `0..=360`, or `None` when
    /// empty.
    pub course_magnetic_deg: Option<f64>,
    /// Speed over ground in knots (non-negative), or `None` when empty.
    pub speed_knots: Option<f64>,
    /// Speed over ground in kilometers per hour (non-negative), or `None`
    /// when empty.
    pub speed_kmh: Option<f64>,
    /// Speed over ground in meters per second, derived from `speed_kmh` when
    /// present and otherwise from `speed_knots`.
    pub speed_mps: Option<f64>,
    /// FAA mode indicator (NMEA 2.3 and later), or `None` when absent or
    /// empty.
    pub mode_indicator: Option<ModeIndicator>,
}

/// ZDA: Time and Date.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct Zda<'a> {
    /// Raw frame bytes, including `$` and any terminator carried by the input.
    pub raw: &'a [u8],
    /// Talker identifier from the address.
    pub talker: TalkerId,
    /// UTC time, or `None` when the field is empty.
    pub time: Option<UtcTime>,
    /// UTC calendar date.
    pub date: UtcDate,
    /// Local zone hours, `-13..=13`, or `None` when absent or empty.
    pub local_zone_hours: Option<i8>,
    /// Local zone minutes magnitude, `0..=59`, or `None` when the field is
    /// absent or empty. The sign follows `local_zone_hours`.
    pub local_zone_minutes: Option<u8>,
}

/// GNS: GNSS Fix Data.
#[derive(Debug, Clone, Copy, PartialEq)]
#[non_exhaustive]
pub struct Gns<'a> {
    /// Raw frame bytes, including `$` and any terminator carried by the input.
    pub raw: &'a [u8],
    /// Talker identifier from the address.
    pub talker: TalkerId,
    /// UTC time of position, or `None` when the field is empty.
    pub time: Option<UtcTime>,
    /// Position latitude, or `None` when empty (permitted when the first
    /// mode indicator is `N`).
    pub latitude: Option<Latitude>,
    /// Position longitude, or `None` when empty (permitted when the first
    /// mode indicator is `N`).
    pub longitude: Option<Longitude>,
    /// Per-system mode indicators, one to four characters.
    pub mode: GnsModes,
    /// Number of satellites in use, `0..=99`.
    pub satellites_used: Option<u8>,
    /// Horizontal dilution of precision.
    pub hdop: Option<f64>,
    /// Antenna altitude in meters.
    pub altitude_m: Option<f64>,
    /// Geoidal separation in meters.
    pub geoid_separation_m: Option<f64>,
    /// Age of differential corrections in seconds.
    pub age_of_differential_s: Option<f64>,
    /// Differential reference station ID, `0..=4095`.
    pub differential_station_id: Option<u16>,
    /// Navigation status (NMEA 4.10 and later), or `None` when absent or
    /// empty.
    pub nav_status: Option<GnsNavStatus>,
}

/// GST: Pseudorange Noise Statistics.
#[derive(Debug, Clone, Copy, PartialEq)]
#[non_exhaustive]
pub struct Gst<'a> {
    /// Raw frame bytes, including `$` and any terminator carried by the input.
    pub raw: &'a [u8],
    /// Talker identifier from the address.
    pub talker: TalkerId,
    /// UTC time of the associated fix, or `None` when the field is empty.
    pub time: Option<UtcTime>,
    /// Total RMS standard deviation of the range inputs in meters.
    pub rms_range_input_stddev_m: Option<f64>,
    /// Standard deviation of the semi-major error-ellipse axis in meters.
    pub semi_major_stddev_m: Option<f64>,
    /// Standard deviation of the semi-minor error-ellipse axis in meters.
    pub semi_minor_stddev_m: Option<f64>,
    /// Orientation of the semi-major axis in degrees true, `0..=360`.
    pub orientation_deg: Option<f64>,
    /// Standard deviation of the latitude error in meters.
    pub latitude_error_stddev_m: Option<f64>,
    /// Standard deviation of the longitude error in meters.
    pub longitude_error_stddev_m: Option<f64>,
    /// Standard deviation of the altitude error in meters.
    pub altitude_error_stddev_m: Option<f64>,
}

/// GBS: Satellite Fault Detection.
#[derive(Debug, Clone, Copy, PartialEq)]
#[non_exhaustive]
pub struct Gbs<'a> {
    /// Raw frame bytes, including `$` and any terminator carried by the input.
    pub raw: &'a [u8],
    /// Talker identifier from the address.
    pub talker: TalkerId,
    /// UTC time of the associated fix, or `None` when the field is empty.
    pub time: Option<UtcTime>,
    /// Expected 1-sigma error in latitude in meters.
    pub expected_latitude_error_m: Option<f64>,
    /// Expected 1-sigma error in longitude in meters.
    pub expected_longitude_error_m: Option<f64>,
    /// Expected 1-sigma error in altitude in meters.
    pub expected_altitude_error_m: Option<f64>,
    /// ID of the most likely failed satellite, `0..=138`.
    pub failed_satellite_id: Option<u16>,
    /// Probability of missed detection for the most likely failed satellite,
    /// `0..=1`.
    pub probability_of_missed_detection: Option<f64>,
    /// Estimated bias on the most likely failed satellite in meters.
    pub bias_estimate_m: Option<f64>,
    /// Standard deviation of the bias estimate in meters.
    pub bias_stddev_m: Option<f64>,
    /// GNSS system ID (NMEA 4.10 and later), one or two hexadecimal digits
    /// preserved raw, or `None` when absent or empty.
    pub system_id: Option<u8>,
    /// GNSS signal ID (NMEA 4.10 and later), one or two hexadecimal digits
    /// preserved raw, or `None` when absent or empty.
    pub signal_id: Option<u8>,
}

/// GRS: GPS Range Residuals.
#[derive(Debug, Clone, Copy, PartialEq)]
#[non_exhaustive]
pub struct Grs<'a> {
    /// Raw frame bytes, including `$` and any terminator carried by the input.
    pub raw: &'a [u8],
    /// Talker identifier from the address.
    pub talker: TalkerId,
    /// UTC time of the associated fix, or `None` when the field is empty.
    pub time: Option<UtcTime>,
    /// Residual mode.
    pub mode: GrsMode,
    /// Residuals in meters in the order of the matching GSA satellite list.
    /// A slot is `None` when its field is empty or absent.
    pub residuals_m: [Option<f64>; 12],
    /// GNSS system ID (NMEA 4.10 and later), one or two hexadecimal digits
    /// preserved raw, or `None` when absent or empty.
    pub system_id: Option<u8>,
    /// GNSS signal ID (NMEA 4.10 and later), one or two hexadecimal digits
    /// preserved raw, or `None` when absent or empty.
    pub signal_id: Option<u8>,
}

/// DTM: Datum Reference.
#[derive(Debug, Clone, Copy, PartialEq)]
#[non_exhaustive]
pub struct Dtm<'a> {
    /// Raw frame bytes, including `$` and any terminator carried by the input.
    pub raw: &'a [u8],
    /// Talker identifier from the address.
    pub talker: TalkerId,
    /// Local datum code, for example `W84`. Non-empty.
    pub datum_code: &'a [u8],
    /// Local datum subcode; may be empty.
    pub datum_subcode: &'a [u8],
    /// Latitude offset in minutes, north positive and south negative. The
    /// value is a plain finite decimal number (not `ddmm.mmmm`); its magnitude
    /// is not range-checked.
    pub latitude_offset_min: Option<f64>,
    /// Longitude offset in minutes, east positive and west negative. The
    /// value is a plain finite decimal number (not `dddmm.mmmm`); its
    /// magnitude is not range-checked.
    pub longitude_offset_min: Option<f64>,
    /// Altitude offset in meters as a plain signed finite decimal number; its
    /// magnitude is not range-checked.
    pub altitude_offset_m: Option<f64>,
    /// Reference datum name, for example `W84`; `None` when absent or empty.
    pub reference_datum: Option<&'a [u8]>,
}

/// TXT: Text Transmission.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct Txt<'a> {
    /// Raw frame bytes, including `$` and any terminator carried by the input.
    pub raw: &'a [u8],
    /// Talker identifier from the address.
    pub talker: TalkerId,
    /// Total number of sentences in the text message, `1..=99`.
    pub total_messages: u8,
    /// Number of this sentence, `1..=total_messages`.
    pub message_number: u8,
    /// Text message identifier, `0..=99`.
    pub message_type: u8,
    /// Text bytes as transmitted. Escape sequences such as `^2C` are
    /// preserved verbatim and are not decoded.
    pub text: &'a [u8],
}

/// A generic proprietary sentence beginning with `$P`.
///
/// The address, manufacturer mnemonic, and raw payload are preserved. u-blox
/// `PUBX,00`, `PUBX,03`, and `PUBX,04` output messages are decoded as
/// [`NmeaMessage::Pubx`] instead; PUBX poll requests, other PUBX message
/// identifiers, and all other proprietary sentences remain generic.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct Proprietary<'a> {
    /// Raw frame bytes, including `$` and any terminator carried by the input.
    pub raw: &'a [u8],
    /// Full address token after `$`, for example `PUBX` or `PGRMZ`.
    pub address: &'a [u8],
    /// Manufacturer mnemonic: up to three address characters after the
    /// leading `P`.
    pub manufacturer: &'a [u8],
    /// Raw field text after the first comma; empty when the sentence has no
    /// comma.
    pub payload: &'a [u8],
}

/// A well-formed standard sentence whose formatter is not in the typed
/// catalog.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct UnknownSentence<'a> {
    /// Raw frame bytes, including `$` and any terminator carried by the input.
    pub raw: &'a [u8],
    /// Talker identifier from the address.
    pub talker: TalkerId,
    /// Three formatter characters from the address, preserved raw.
    pub formatter: &'a [u8],
    /// Raw field text after the first comma; empty when the sentence has no
    /// comma.
    pub payload: &'a [u8],
}

/// A decoded NMEA 0183 sentence.
#[derive(Debug, Clone, Copy, PartialEq)]
#[non_exhaustive]
pub enum NmeaMessage<'a> {
    /// GGA fix data.
    Gga(Gga<'a>),
    /// RMC recommended minimum navigation information.
    Rmc(Rmc<'a>),
    /// GSA DOP and active satellites.
    Gsa(Gsa<'a>),
    /// GSV satellites in view.
    Gsv(Gsv<'a>),
    /// GLL geographic position.
    Gll(Gll<'a>),
    /// VTG course and ground speed.
    Vtg(Vtg<'a>),
    /// ZDA time and date.
    Zda(Zda<'a>),
    /// GNS GNSS fix data.
    Gns(Gns<'a>),
    /// GST pseudorange noise statistics.
    Gst(Gst<'a>),
    /// GBS satellite fault detection.
    Gbs(Gbs<'a>),
    /// GRS range residuals.
    Grs(Grs<'a>),
    /// DTM datum reference.
    Dtm(Dtm<'a>),
    /// TXT text transmission.
    Txt(Txt<'a>),
    /// Typed u-blox proprietary `PUBX` message.
    Pubx(PubxMessage<'a>),
    /// Generic proprietary `$P...` sentence.
    Proprietary(Proprietary<'a>),
    /// Well-formed sentence with an unknown formatter.
    Unknown(UnknownSentence<'a>),
}

impl NmeaMessage<'_> {
    /// Returns the raw frame bytes of the sentence.
    #[must_use]
    pub const fn raw(&self) -> &[u8] {
        match self {
            Self::Gga(message) => message.raw,
            Self::Rmc(message) => message.raw,
            Self::Gsa(message) => message.raw,
            Self::Gsv(message) => message.raw,
            Self::Gll(message) => message.raw,
            Self::Vtg(message) => message.raw,
            Self::Zda(message) => message.raw,
            Self::Gns(message) => message.raw,
            Self::Gst(message) => message.raw,
            Self::Gbs(message) => message.raw,
            Self::Grs(message) => message.raw,
            Self::Dtm(message) => message.raw,
            Self::Txt(message) => message.raw,
            Self::Pubx(message) => message.raw(),
            Self::Proprietary(message) => message.raw,
            Self::Unknown(message) => message.raw,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{GnsModes, GsvSatellite, ModeIndicator, TalkerId};

    #[test]
    fn talker_round_trips_known_and_other_codes() {
        for (bytes, expected) in [
            (*b"GP", TalkerId::Gps),
            (*b"GL", TalkerId::Glonass),
            (*b"GA", TalkerId::Galileo),
            (*b"GB", TalkerId::BeiDou),
            (*b"BD", TalkerId::BeiDouLegacy),
            (*b"QZ", TalkerId::Qzss),
            (*b"GN", TalkerId::Multi),
            (*b"XX", TalkerId::Other(*b"XX")),
        ] {
            assert_eq!(TalkerId::from_bytes(bytes), expected);
            assert_eq!(expected.to_bytes(), bytes);
        }
    }

    #[test]
    fn gns_modes_expose_the_populated_prefix() {
        let modes = GnsModes::new(
            [
                ModeIndicator::Autonomous,
                ModeIndicator::NotValid,
                ModeIndicator::Other(0),
                ModeIndicator::Other(0),
            ],
            2,
        );
        assert_eq!(
            modes.as_slice(),
            [ModeIndicator::Autonomous, ModeIndicator::NotValid].as_slice()
        );
    }

    #[test]
    fn gsv_satellite_is_copy_and_comparable() {
        let satellite = GsvSatellite {
            prn: 3,
            elevation_deg: Some(45),
            azimuth_deg: Some(150),
            snr_db_hz: Some(42),
        };
        assert_eq!(satellite, satellite);
    }
}
