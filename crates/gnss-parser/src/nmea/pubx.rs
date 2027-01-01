//! u-blox proprietary NMEA (`PUBX`) output messages.
//!
//! `PUBX,00` reports a position solution, `PUBX,03` reports tracked-satellite
//! status, and `PUBX,04` reports time of day and clock information. The
//! decoder validates the complete field layout at the boundary and borrows the
//! raw frame; repeated PUBX,03 satellite groups are decoded on demand without
//! allocation.
//!
//! Poll requests (`$PUBX,00*33`, `$PUBX,03*30`, `$PUBX,04*37`), other PUBX
//! message identifiers, and malformed-free generic proprietary sentences stay
//! [`NmeaMessage::Proprietary`]. A PUBX,00/03/04 output with a missing or
//! invalid field is a typed error.
//!
//! The field layouts follow the public u-blox interface descriptions (F9 HPG
//! 1.32, F9 DBD 1.30, M9 SPG 4.04, and the u-blox6 receiver description).
//! u-blox structure diagrams sometimes show a comma before `*cs`; a single
//! empty trailing field is accepted under strict mode.

use crate::config::FieldPolicy;
use crate::coordinate::{Latitude, Longitude};
use crate::error::Error;
use crate::nmea::fields::{
    Fields, Reader, extra_field, malformed, out_of_range, parse_date_ddmmyy, parse_latitude,
    parse_longitude, parse_optional_course_deg, parse_optional_f64,
    parse_optional_non_negative_f64, parse_optional_time, parse_optional_u8_bounded,
    parse_optional_u16_bounded, parse_u8,
};
use crate::nmea::sentence::{NmeaMessage, Proprietary};
use crate::time::{UtcDate, UtcTime};

/// Meters per second in one kilometer per hour.
const MPS_PER_KMH: f64 = 1000.0 / 3600.0;

/// Navigation status reported by PUBX,00 (`navStat`).
///
/// The two-letter codes are documented by u-blox. Any other two-byte value is
/// preserved in [`PubxNavStatus::Other`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum PubxNavStatus {
    /// `NF`, no fix.
    NoFix,
    /// `DR`, dead-reckoning-only solution.
    DeadReckoningOnly,
    /// `G2`, stand-alone 2D solution.
    Standalone2d,
    /// `G3`, stand-alone 3D solution.
    Standalone3d,
    /// `D2`, differential 2D solution.
    Differential2d,
    /// `D3`, differential 3D solution.
    Differential3d,
    /// `RK`, combined GPS and dead-reckoning solution.
    CombinedDeadReckoning,
    /// `TT`, time-only solution.
    TimeOnly,
    /// Any other two-byte code, preserved as sent.
    Other([u8; 2]),
}

/// Satellite status reported for one PUBX,03 group.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum PubxSatelliteState {
    /// `-`, not used.
    NotUsed,
    /// `U`, used in the solution.
    Used,
    /// `e`, ephemeris available but not used for navigation.
    EphemerisOnly,
    /// Any other single byte, preserved as sent.
    Other(u8),
}

/// PUBX,00: lat/long position data.
///
/// Numeric wire fields are optional and become `None` when empty. Fields keep
/// their wire units: meters, km/h, degrees, m/s, and seconds. `altitude_m` is
/// the `altRef` field, altitude above the user datum ellipsoid, not height
/// above mean sea level.
///
/// One trailing empty field before `*cs` is accepted under strict mode,
/// matching the optional comma shown in some u-blox structure diagrams.
///
/// Empty numeric fields are accepted even where a particular u-blox table
/// does not mark them optional; this accommodates no-fix output and is never
/// treated as zero. On u-blox6-era receivers `satellites_used` (`GU`) counts
/// GPS satellites and `reserved` (`RU`) carries the GLONASS satellite count;
/// field 19 is preserved raw rather than rejected as nonzero.
///
/// # Examples
///
/// ```
/// use gnss_parser::nmea::{NmeaMessage, PubxMessage, PubxNavStatus};
///
/// let raw = b"$PUBX,00,081350.00,4717.113210,N,00833.915187,E,546.589,G3,2.1,2.0,0.007,77.52,0.007,,0.92,1.19,0.77,9,0,0*5F\r\n";
/// let message = gnss_parser::nmea::decode_frame(raw)?;
/// let NmeaMessage::Pubx(PubxMessage::Position(position)) = message else {
///     return Err(gnss_parser::Error::MalformedFrame {
///         protocol: gnss_parser::Protocol::Nmea,
///         offset: 0,
///     });
/// };
/// assert_eq!(position.nav_status, PubxNavStatus::Standalone3d);
/// assert_eq!(position.satellites_used, Some(9));
/// assert!(position.speed_over_ground_kmh.is_some());
/// assert!(position.speed_over_ground_mps.is_some());
/// assert_eq!(position.raw, raw.as_slice());
/// # Ok::<(), gnss_parser::Error>(())
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
#[non_exhaustive]
pub struct PubxPosition<'a> {
    /// Raw frame bytes, including `$` and any terminator carried by the input.
    pub raw: &'a [u8],
    /// UTC time of day (`time`, `hhmmss.ss`), or `None` when empty.
    pub time: Option<UtcTime>,
    /// Latitude (`lat`/`NS`), or `None` when both fields are empty.
    pub latitude: Option<Latitude>,
    /// Longitude (`long`/`EW`), or `None` when both fields are empty.
    pub longitude: Option<Longitude>,
    /// Altitude above the user datum ellipsoid in meters (`altRef`).
    pub altitude_m: Option<f64>,
    /// Navigation status (`navStat`). The field is required and must contain
    /// two bytes; unknown codes are preserved.
    pub nav_status: PubxNavStatus,
    /// Horizontal accuracy estimate in meters (`hAcc`).
    pub horizontal_accuracy_m: Option<f64>,
    /// Vertical accuracy estimate in meters (`vAcc`).
    pub vertical_accuracy_m: Option<f64>,
    /// Speed over ground in km/h (`SOG`), as transmitted.
    pub speed_over_ground_kmh: Option<f64>,
    /// Speed over ground in m/s, converted from `speed_over_ground_kmh`.
    pub speed_over_ground_mps: Option<f64>,
    /// Course over ground in degrees (`COG`, `0..=360`).
    pub course_over_ground_deg: Option<f64>,
    /// Vertical velocity in m/s (`vVel`, positive downwards).
    pub vertical_velocity_mps: Option<f64>,
    /// Age of differential corrections in seconds (`diffAge`), empty when
    /// differential corrections are not used.
    pub age_of_differential_s: Option<f64>,
    /// Horizontal dilution of precision (`HDOP`).
    pub hdop: Option<f64>,
    /// Vertical dilution of precision (`VDOP`).
    pub vdop: Option<f64>,
    /// Time dilution of precision (`TDOP`).
    pub tdop: Option<f64>,
    /// Number of satellites used in the navigation solution (`numSvs`),
    /// accepted in `0..=255`.
    pub satellites_used: Option<u8>,
    /// Reserved wire field (`reserved`), preserved as an integer in `0..=255`
    /// and not validated as zero.
    pub reserved: Option<u8>,
    /// Dead-reckoning used indicator (`DR`), preserved as an integer in
    /// `0..=255`.
    pub dead_reckoning_used: Option<u8>,
}

/// PUBX,03: satellite status.
///
/// The repeated satellite groups are validated at decode time and decoded on
/// demand through [`satellite`](Self::satellite) or
/// [`satellites`](Self::satellites), so decoding and iteration allocate
/// nothing. A malformed group is reported as a decode error; a validated
/// message yields exactly [`satellite_count`](Self::satellite_count) entries.
/// One trailing empty field before `*cs` is accepted under strict mode, as for
/// the other PUBX output messages. Empty `az`, `el`, `cno`, and `lck` fields
/// are accepted and become `None`; the u-blox tables mark only `cno` as blank
/// when not tracking.
///
/// The default `Limits::max_nmea_bytes` of 256 bounds a PUBX,03 sentence to
/// roughly 17-24 satellites depending on field widths. A larger multi-GNSS
/// message needs a raised limit (`Limits::with_max_nmea_bytes`) and a stream
/// capacity at least as large.
#[derive(Debug, Clone, Copy, PartialEq)]
#[non_exhaustive]
pub struct PubxSatelliteStatus<'a> {
    /// Raw frame bytes, including `$` and any terminator carried by the input.
    pub raw: &'a [u8],
    /// Number of tracked satellites reported by `n`; each satellite is one
    /// repeated six-field group.
    pub satellite_count: u8,
    /// Encoded satellite groups, starting at the first `sv` field.
    groups: &'a [u8],
}

/// One tracked satellite from a PUBX,03 message.
#[derive(Debug, Clone, Copy, PartialEq)]
#[non_exhaustive]
pub struct PubxSatellite {
    /// Satellite identifier (`sv`), using the UBX svId mapping.
    pub satellite_id: u8,
    /// Satellite status (`s`).
    pub status: PubxSatelliteState,
    /// Azimuth in degrees (`az`, `0..=359`), or `None` when empty.
    pub azimuth_deg: Option<f64>,
    /// Elevation in degrees (`el`, `0..=90`), or `None` when empty. The F9
    /// HPG table states only `<= 90`; the decoder enforces the `0..=90` range
    /// stated by the u-blox6 and other u-blox tables.
    pub elevation_deg: Option<f64>,
    /// Signal strength in dB-Hz (`cno`, `0..=99`), or `None` when empty.
    pub cnr_db_hz: Option<u8>,
    /// Carrier lock time in seconds (`lck`, `0..=64`), or `None` when empty.
    /// `0` means code lock only and `64` means 64 seconds or more.
    pub carrier_lock_time_s: Option<u8>,
}

/// PUBX,04: time of day and clock information.
///
/// The wire structure ends with a comma before `*cs`, so the official example
/// carries a trailing empty field; both that form and the form without the
/// trailing comma are accepted.
///
/// # Examples
///
/// ```
/// use gnss_parser::nmea::{NmeaMessage, PubxMessage};
///
/// let raw = b"$PUBX,04,073731.00,091202,113851.00,1196,15D,1930035,-2660.664,43,*5D\r\n";
/// let message = gnss_parser::nmea::decode_frame(raw)?;
/// let NmeaMessage::Pubx(PubxMessage::Time(time)) = message else {
///     return Err(gnss_parser::Error::MalformedFrame {
///         protocol: gnss_parser::Protocol::Nmea,
///         offset: 0,
///     });
/// };
/// let Some(date) = time.date else {
///     return Err(gnss_parser::Error::MalformedFrame {
///         protocol: gnss_parser::Protocol::Nmea,
///         offset: 0,
///     });
/// };
/// assert_eq!((date.year(), date.month(), date.day()), (2002, 12, 9));
/// assert_eq!(time.utc_week, Some(1196));
/// assert_eq!(time.leap_seconds, Some(15));
/// assert!(time.leap_seconds_is_default);
/// assert_eq!(time.raw, raw.as_slice());
/// # Ok::<(), gnss_parser::Error>(())
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
#[non_exhaustive]
pub struct PubxTime<'a> {
    /// Raw frame bytes, including `$` and any terminator carried by the input.
    pub raw: &'a [u8],
    /// UTC time of day (`time`, `hhmmss.ss`), or `None` when empty.
    pub time: Option<UtcTime>,
    /// UTC date (`date`, `ddmmyy`), or `None` when empty.
    pub date: Option<UtcDate>,
    /// UTC time of week in seconds (`utcTow`), or `None` when empty.
    pub utc_time_of_week_s: Option<f64>,
    /// UTC week number (`utcWk`), accepted in `0..=65535`; it continues beyond
    /// 1023.
    pub utc_week: Option<u16>,
    /// Leap seconds (`leapSec`), or `None` when empty.
    pub leap_seconds: Option<u8>,
    /// Whether `leap_seconds` carried the `D` suffix that marks a firmware
    /// default value rather than a value received from a satellite.
    pub leap_seconds_is_default: bool,
    /// Receiver clock bias in nanoseconds (`clkBias`), as transmitted.
    pub clock_bias_ns: Option<f64>,
    /// Receiver clock drift in nanoseconds per second (`clkDrift`), as
    /// transmitted.
    pub clock_drift_ns_per_s: Option<f64>,
    /// Time-pulse granularity in nanoseconds (`tpGran`), or `None` when empty.
    pub time_pulse_granularity_ns: Option<f64>,
}

/// A decoded u-blox PUBX output message.
///
/// # Examples
///
/// ```
/// use gnss_parser::nmea::{NmeaMessage, PubxMessage};
///
/// let raw = b"$PUBX,03,0*2C\r\n";
/// let message = gnss_parser::nmea::decode_frame(raw)?;
/// let NmeaMessage::Pubx(pubx) = message else {
///     return Err(gnss_parser::Error::MalformedFrame {
///         protocol: gnss_parser::Protocol::Nmea,
///         offset: 0,
///     });
/// };
/// assert!(matches!(pubx, PubxMessage::SatelliteStatus(_)));
/// assert_eq!(pubx.raw(), raw.as_slice());
/// # Ok::<(), gnss_parser::Error>(())
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
#[non_exhaustive]
pub enum PubxMessage<'a> {
    /// PUBX,00 lat/long position data.
    Position(PubxPosition<'a>),
    /// PUBX,03 satellite status.
    SatelliteStatus(PubxSatelliteStatus<'a>),
    /// PUBX,04 time of day and clock information.
    Time(PubxTime<'a>),
}

impl PubxMessage<'_> {
    /// Returns the raw frame bytes of the message.
    #[must_use]
    pub const fn raw(&self) -> &[u8] {
        match self {
            Self::Position(message) => message.raw,
            Self::SatelliteStatus(message) => message.raw,
            Self::Time(message) => message.raw,
        }
    }
}

impl<'a> PubxSatelliteStatus<'a> {
    /// Returns the satellite group at `index`, or `None` when `index` is not
    /// less than [`satellite_count`](Self::satellite_count).
    ///
    /// The group is decoded on demand; reaching this call proves the group was
    /// validated at decode time.
    #[must_use]
    pub fn satellite(&self, index: usize) -> Option<PubxSatellite> {
        self.satellites().nth(index)
    }

    /// Returns an iterator over the satellite groups in wire order.
    ///
    /// # Examples
    ///
    /// ```
    /// use gnss_parser::nmea::{NmeaMessage, PubxMessage, PubxSatelliteState, decode_frame};
    ///
    /// let raw = b"$PUBX,03,11,23,-,,,45,010,29,-,,,46,013,07,-,,,42,015,08,U,067,31,42,025,10,U,195,33,46,026,18,U,326,08,39,026,17,-,,,32,015,26,U,306,66,48,025,27,U,073,10,36,026,28,U,089,61,46,024,15,-,,,39,014*0D\r\n";
    /// let message = decode_frame(raw)?;
    /// let NmeaMessage::Pubx(PubxMessage::SatelliteStatus(status)) = message else {
    ///     return Err(gnss_parser::Error::MalformedFrame {
    ///         protocol: gnss_parser::Protocol::Nmea,
    ///         offset: 0,
    ///     });
    /// };
    /// assert_eq!(status.satellite_count, 11);
    /// let used = status
    ///     .satellites()
    ///     .filter(|satellite| satellite.status == PubxSatelliteState::Used)
    ///     .count();
    /// assert_eq!(used, 6);
    /// assert_eq!(status.satellite(3).map(|satellite| satellite.satellite_id), Some(8));
    /// # Ok::<(), gnss_parser::Error>(())
    /// ```
    #[must_use]
    pub fn satellites(&self) -> PubxSatellites<'a> {
        PubxSatellites {
            fields: Fields::new(self.groups),
            remaining: self.satellite_count,
        }
    }
}

/// An allocation-free iterator over the satellite groups of a PUBX,03 message.
///
/// The iterator yields exactly [`PubxSatelliteStatus::satellite_count`] items
/// for a message returned by the decoder.
#[derive(Debug, Clone)]
pub struct PubxSatellites<'a> {
    fields: Fields<'a>,
    remaining: u8,
}

impl Iterator for PubxSatellites<'_> {
    type Item = PubxSatellite;

    fn next(&mut self) -> Option<Self::Item> {
        if self.remaining == 0 {
            return None;
        }
        let mut reader = Reader::new(self.fields);
        let satellite = parse_satellite(&mut reader).ok();
        self.fields = reader.into_fields();
        match satellite {
            Some(satellite) => {
                self.remaining = self.remaining.saturating_sub(1);
                Some(satellite)
            }
            None => {
                self.remaining = 0;
                None
            }
        }
    }

    fn size_hint(&self) -> (usize, Option<usize>) {
        let remaining = usize::from(self.remaining);
        (remaining, Some(remaining))
    }
}

impl ExactSizeIterator for PubxSatellites<'_> {
    fn len(&self) -> usize {
        usize::from(self.remaining)
    }
}

impl core::iter::FusedIterator for PubxSatellites<'_> {}

/// Decodes a `$PUBX` proprietary sentence after checksum and address parsing.
///
/// Poll requests and message identifiers outside the typed catalog are
/// returned as generic [`NmeaMessage::Proprietary`].
pub(crate) fn decode<'a>(
    raw: &'a [u8],
    address: &'a [u8],
    manufacturer: &'a [u8],
    fields: Fields<'a>,
    payload: &'a [u8],
    policy: FieldPolicy,
) -> Result<NmeaMessage<'a>, Error> {
    // A poll request has only the message identifier, and `$PUBX*..` has no
    // fields; both stay generic so the P1 preservation behavior is unchanged.
    if fields.count_remaining() <= 1 {
        return Ok(generic(raw, address, manufacturer, payload));
    }
    let mut reader = Reader::new(fields);
    let (message_id, _message_index) = reader.required()?;
    match message_id {
        [b'0', b'0'] => decode_position(raw, reader, policy),
        [b'0', b'3'] => decode_satellite_status(raw, reader, policy),
        [b'0', b'4'] => decode_time(raw, reader, policy),
        _ => Ok(generic(raw, address, manufacturer, payload)),
    }
}

fn generic<'a>(
    raw: &'a [u8],
    address: &'a [u8],
    manufacturer: &'a [u8],
    payload: &'a [u8],
) -> NmeaMessage<'a> {
    NmeaMessage::Proprietary(Proprietary {
        raw,
        address,
        manufacturer,
        payload,
    })
}

fn decode_position<'a>(
    raw: &'a [u8],
    mut reader: Reader<'a>,
    policy: FieldPolicy,
) -> Result<NmeaMessage<'a>, Error> {
    let (time_field, time_index) = reader.required()?;
    let time = parse_optional_time(time_field, time_index)?;
    let (lat_field, lat_index) = reader.required()?;
    let (ns_field, ns_index) = reader.required()?;
    let latitude = parse_latitude(lat_field, lat_index, ns_field, ns_index)?;
    let (lon_field, lon_index) = reader.required()?;
    let (ew_field, ew_index) = reader.required()?;
    let longitude = parse_longitude(lon_field, lon_index, ew_field, ew_index)?;
    let (altitude_field, altitude_index) = reader.required()?;
    let altitude_m = parse_optional_f64(altitude_field, altitude_index)?;
    let (nav_field, nav_index) = reader.required()?;
    let nav_status = parse_nav_status(nav_field, nav_index)?;
    let (hacc_field, hacc_index) = reader.required()?;
    let horizontal_accuracy_m = parse_optional_non_negative_f64(hacc_field, hacc_index)?;
    let (vacc_field, vacc_index) = reader.required()?;
    let vertical_accuracy_m = parse_optional_non_negative_f64(vacc_field, vacc_index)?;
    let (sog_field, sog_index) = reader.required()?;
    let speed_over_ground_kmh = parse_optional_non_negative_f64(sog_field, sog_index)?;
    let speed_over_ground_mps = speed_over_ground_kmh.map(|kmh| kmh * MPS_PER_KMH);
    let (cog_field, cog_index) = reader.required()?;
    let course_over_ground_deg = parse_optional_course_deg(cog_field, cog_index)?;
    let (vvel_field, vvel_index) = reader.required()?;
    let vertical_velocity_mps = parse_optional_f64(vvel_field, vvel_index)?;
    let (diff_field, diff_index) = reader.required()?;
    let age_of_differential_s = parse_optional_non_negative_f64(diff_field, diff_index)?;
    let (hdop_field, hdop_index) = reader.required()?;
    let hdop = parse_optional_non_negative_f64(hdop_field, hdop_index)?;
    let (vdop_field, vdop_index) = reader.required()?;
    let vdop = parse_optional_non_negative_f64(vdop_field, vdop_index)?;
    let (tdop_field, tdop_index) = reader.required()?;
    let tdop = parse_optional_non_negative_f64(tdop_field, tdop_index)?;
    let (sats_field, sats_index) = reader.required()?;
    let satellites_used = parse_optional_u8_bounded(sats_field, sats_index, u8::MAX)?;
    let (reserved_field, reserved_index) = reader.required()?;
    let reserved = parse_optional_u8_bounded(reserved_field, reserved_index, u8::MAX)?;
    let (dr_field, dr_index) = reader.required()?;
    let dead_reckoning_used = parse_optional_u8_bounded(dr_field, dr_index, u8::MAX)?;
    expect_pubx_end(reader, policy)?;
    Ok(NmeaMessage::Pubx(PubxMessage::Position(PubxPosition {
        raw,
        time,
        latitude,
        longitude,
        altitude_m,
        nav_status,
        horizontal_accuracy_m,
        vertical_accuracy_m,
        speed_over_ground_kmh,
        speed_over_ground_mps,
        course_over_ground_deg,
        vertical_velocity_mps,
        age_of_differential_s,
        hdop,
        vdop,
        tdop,
        satellites_used,
        reserved,
        dead_reckoning_used,
    })))
}

fn decode_satellite_status<'a>(
    raw: &'a [u8],
    mut reader: Reader<'a>,
    policy: FieldPolicy,
) -> Result<NmeaMessage<'a>, Error> {
    let (count_field, count_index) = reader.required()?;
    let satellite_count = parse_u8(count_field, count_index)?;
    // The bytes of the repeated groups start at the next unread field. They
    // are kept as a borrowed view; each group was validated in the loop below.
    let groups = reader.remaining().unwrap_or(&[]);
    for _ in 0..satellite_count {
        parse_satellite(&mut reader)?;
    }
    expect_pubx_end(reader, policy)?;
    Ok(NmeaMessage::Pubx(PubxMessage::SatelliteStatus(
        PubxSatelliteStatus {
            raw,
            satellite_count,
            groups,
        },
    )))
}

fn decode_time<'a>(
    raw: &'a [u8],
    mut reader: Reader<'a>,
    policy: FieldPolicy,
) -> Result<NmeaMessage<'a>, Error> {
    let (time_field, time_index) = reader.required()?;
    let time = parse_optional_time(time_field, time_index)?;
    let (date_field, date_index) = reader.required()?;
    let date = if date_field.is_empty() {
        None
    } else {
        Some(parse_date_ddmmyy(date_field, date_index)?)
    };
    let (tow_field, tow_index) = reader.required()?;
    let utc_time_of_week_s = parse_optional_non_negative_f64(tow_field, tow_index)?;
    let (week_field, week_index) = reader.required()?;
    let utc_week = parse_optional_u16_bounded(week_field, week_index, u16::MAX)?;
    let (leap_field, leap_index) = reader.required()?;
    let (leap_seconds, leap_seconds_is_default) =
        parse_optional_leap_seconds(leap_field, leap_index)?;
    let (bias_field, bias_index) = reader.required()?;
    let clock_bias_ns = parse_optional_f64(bias_field, bias_index)?;
    let (drift_field, drift_index) = reader.required()?;
    let clock_drift_ns_per_s = parse_optional_f64(drift_field, drift_index)?;
    let (gran_field, gran_index) = reader.required()?;
    let time_pulse_granularity_ns = parse_optional_non_negative_f64(gran_field, gran_index)?;
    expect_pubx_end(reader, policy)?;
    Ok(NmeaMessage::Pubx(PubxMessage::Time(PubxTime {
        raw,
        time,
        date,
        utc_time_of_week_s,
        utc_week,
        leap_seconds,
        leap_seconds_is_default,
        clock_bias_ns,
        clock_drift_ns_per_s,
        time_pulse_granularity_ns,
    })))
}

fn parse_satellite(reader: &mut Reader<'_>) -> Result<PubxSatellite, Error> {
    let (id_field, id_index) = reader.required()?;
    let satellite_id = parse_u8(id_field, id_index)?;
    let (state_field, state_index) = reader.required()?;
    let status = parse_satellite_state(state_field, state_index)?;
    let (azimuth_field, azimuth_index) = reader.required()?;
    let azimuth_deg = parse_optional_azimuth_deg(azimuth_field, azimuth_index)?;
    let (elevation_field, elevation_index) = reader.required()?;
    let elevation_deg = parse_optional_elevation_deg(elevation_field, elevation_index)?;
    let (cnr_field, cnr_index) = reader.required()?;
    let cnr_db_hz = parse_optional_u8_bounded(cnr_field, cnr_index, 99)?;
    let (lock_field, lock_index) = reader.required()?;
    let carrier_lock_time_s = parse_optional_u8_bounded(lock_field, lock_index, 64)?;
    Ok(PubxSatellite {
        satellite_id,
        status,
        azimuth_deg,
        elevation_deg,
        cnr_db_hz,
        carrier_lock_time_s,
    })
}

fn parse_nav_status(field: &[u8], index: usize) -> Result<PubxNavStatus, Error> {
    match field {
        [b'N', b'F'] => Ok(PubxNavStatus::NoFix),
        [b'D', b'R'] => Ok(PubxNavStatus::DeadReckoningOnly),
        [b'G', b'2'] => Ok(PubxNavStatus::Standalone2d),
        [b'G', b'3'] => Ok(PubxNavStatus::Standalone3d),
        [b'D', b'2'] => Ok(PubxNavStatus::Differential2d),
        [b'D', b'3'] => Ok(PubxNavStatus::Differential3d),
        [b'R', b'K'] => Ok(PubxNavStatus::CombinedDeadReckoning),
        [b'T', b'T'] => Ok(PubxNavStatus::TimeOnly),
        [first, second] => Ok(PubxNavStatus::Other([*first, *second])),
        _ => Err(malformed(index)),
    }
}

fn parse_satellite_state(field: &[u8], index: usize) -> Result<PubxSatelliteState, Error> {
    match field {
        [b'-'] => Ok(PubxSatelliteState::NotUsed),
        [b'U'] => Ok(PubxSatelliteState::Used),
        [b'e'] => Ok(PubxSatelliteState::EphemerisOnly),
        [byte] => Ok(PubxSatelliteState::Other(*byte)),
        _ => Err(malformed(index)),
    }
}

fn parse_optional_azimuth_deg(field: &[u8], index: usize) -> Result<Option<f64>, Error> {
    let Some(value) = parse_optional_f64(field, index)? else {
        return Ok(None);
    };
    if !(0.0..=359.0).contains(&value) {
        return Err(out_of_range(index));
    }
    Ok(Some(value))
}

fn parse_optional_elevation_deg(field: &[u8], index: usize) -> Result<Option<f64>, Error> {
    let Some(value) = parse_optional_f64(field, index)? else {
        return Ok(None);
    };
    // F9 HPG states only <= 90; u-blox6 and other tables state 0..=90, which
    // is the stricter documented range enforced here.
    if !(0.0..=90.0).contains(&value) {
        return Err(out_of_range(index));
    }
    Ok(Some(value))
}

fn parse_optional_leap_seconds(field: &[u8], index: usize) -> Result<(Option<u8>, bool), Error> {
    if field.is_empty() {
        return Ok((None, false));
    }
    let is_default = field.last() == Some(&b'D');
    let digits = if is_default {
        field.get(..field.len().saturating_sub(1)).unwrap_or(&[])
    } else {
        field
    };
    let value = parse_u8(digits, index)?;
    Ok((Some(value), is_default))
}

/// Accepts the documented optional trailing comma and applies `policy` to any
/// other extra field after the last known field.
fn expect_pubx_end(mut reader: Reader<'_>, policy: FieldPolicy) -> Result<(), Error> {
    let next_index = reader.next_index();
    let remaining = reader.remaining_count();
    if remaining == 0 {
        return Ok(());
    }
    if policy == FieldPolicy::Lenient {
        return Ok(());
    }
    if remaining == 1
        && let Some((field, _)) = reader.next()
        && field.is_empty()
    {
        return Ok(());
    }
    Err(extra_field(next_index))
}
