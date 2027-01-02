//! Aggregated fact values, provenance, and normalized enumerations.

use gnss_parser::{Latitude, Longitude};

use crate::time::NormalizedTime;

/// Protocol source of an aggregated fact.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum Source {
    /// An NMEA 0183 sentence (including u-blox PUBX).
    Nmea,
    /// A u-blox UBX binary message.
    Ubx,
}

/// The decoded message that contributed a fact.
///
/// The origin identifies the specific message type within its source; the
/// source is also available from [`Origin::source`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum Origin {
    /// NMEA GGA fix data.
    NmeaGga,
    /// NMEA RMC recommended minimum navigation information.
    NmeaRmc,
    /// NMEA GLL geographic position.
    NmeaGll,
    /// NMEA GNS GNSS fix data.
    NmeaGns,
    /// NMEA GSA DOP and active satellites.
    NmeaGsa,
    /// NMEA VTG course and ground speed.
    NmeaVtg,
    /// NMEA ZDA time and date.
    NmeaZda,
    /// NMEA GST GNSS pseudorange noise statistics.
    NmeaGst,
    /// NMEA GBS GNSS satellite fault detection.
    NmeaGbs,
    /// u-blox proprietary PUBX,00 position solution.
    NmeaPubxPosition,
    /// u-blox proprietary PUBX,04 time and clock information.
    NmeaPubxTime,
    /// UBX NAV-PVT navigation position velocity time solution.
    UbxNavPvt,
    /// UBX HNR-PVT high-rate position velocity time solution.
    UbxHnrPvt,
    /// UBX NAV-POSLLH geodetic position solution.
    UbxNavPosllh,
    /// UBX NAV-VELNED velocity solution in NED frame.
    UbxNavVelned,
    /// UBX NAV-DOP dilution of precision.
    UbxNavDop,
    /// UBX NAV-TIMEGPS GPS time solution.
    UbxNavTimegps,
    /// UBX NAV-TIMEUTC UTC time solution.
    UbxNavTimeutc,
    /// UBX NAV-SAT satellite information.
    UbxNavSat,
}

impl Origin {
    /// Returns the protocol source of this origin.
    #[must_use]
    pub const fn source(self) -> Source {
        match self {
            Self::NmeaGga
            | Self::NmeaRmc
            | Self::NmeaGll
            | Self::NmeaGns
            | Self::NmeaGsa
            | Self::NmeaVtg
            | Self::NmeaZda
            | Self::NmeaGst
            | Self::NmeaGbs
            | Self::NmeaPubxPosition
            | Self::NmeaPubxTime => Source::Nmea,
            Self::UbxNavPvt
            | Self::UbxHnrPvt
            | Self::UbxNavPosllh
            | Self::UbxNavVelned
            | Self::UbxNavDop
            | Self::UbxNavTimegps
            | Self::UbxNavTimeutc
            | Self::UbxNavSat => Source::Ubx,
        }
    }
}

/// Provenance of a fact or of the newest retained field of a merged group.
///
/// `observed_at` is the caller-supplied tick of the contributing message;
/// `protocol_time` is its normalized instant when the message carried a
/// complete UTC date/time or GPS week/time-of-week. For scalar groups this is
/// the latest accepted update. For merged groups (altitude, velocity, DOP,
/// accuracy), each field is accepted against its own retained provenance, and
/// this public provenance identifies the newest retained field under the merge
/// rule; individual field provenance is internal.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct Provenance {
    /// Protocol source of the contributing message.
    pub source: Source,
    /// Decoded message that produced the contributing update.
    pub origin: Origin,
    /// Caller-supplied observation tick of that message.
    pub observed_at: u64,
    /// Normalized protocol instant carried by that message, when available.
    pub protocol_time: Option<NormalizedTime>,
}

/// One aggregated fact value with its provenance.
#[derive(Debug, Clone, Copy, PartialEq)]
#[non_exhaustive]
pub struct Fact<T> {
    /// The aggregated value.
    pub value: T,
    /// Provenance of the value, or of the newest retained field for a merged
    /// group.
    pub provenance: Provenance,
}

/// Validated geodetic position.
#[derive(Debug, Clone, Copy, PartialEq)]
#[non_exhaustive]
pub struct Position {
    /// Validated latitude in decimal degrees.
    pub latitude: Latitude,
    /// Validated longitude in decimal degrees.
    pub longitude: Longitude,
}

/// Vertical position facts in meters.
///
/// The three views are merged field-wise across accepted messages. Derived
/// values are computed only from fields supplied by one accepted message:
/// NMEA GGA/GNS derive `ellipsoid_m = msl_m + geoid_separation_m`, while UBX
/// NAV-PVT/HNR-PVT/NAV-POSLLH derive `geoid_separation_m = ellipsoid_m -
/// msl_m`. PUBX,00 supplies the ellipsoid height only.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
#[non_exhaustive]
pub struct Altitude {
    /// Height above mean sea level in meters.
    pub msl_m: Option<f64>,
    /// Height above the ellipsoid in meters.
    pub ellipsoid_m: Option<f64>,
    /// Geoid separation in meters (ellipsoid minus mean sea level).
    pub geoid_separation_m: Option<f64>,
}

/// Ground and vertical velocity facts.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
#[non_exhaustive]
pub struct Velocity {
    /// Ground speed in meters per second (non-negative).
    pub speed_mps: Option<f64>,
    /// Course/heading of motion in degrees true, `0..=360`.
    pub course_deg: Option<f64>,
    /// Vertical velocity in meters per second, positive downwards.
    pub vertical_velocity_mps: Option<f64>,
}

/// Dilution-of-precision facts.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
#[non_exhaustive]
pub struct Dop {
    /// Geometric dilution of precision.
    pub gdop: Option<f64>,
    /// Position dilution of precision.
    pub pdop: Option<f64>,
    /// Horizontal dilution of precision.
    pub hdop: Option<f64>,
    /// Vertical dilution of precision.
    pub vdop: Option<f64>,
    /// Time dilution of precision.
    pub tdop: Option<f64>,
}

/// Position accuracy estimates in meters.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
#[non_exhaustive]
pub struct Accuracy {
    /// Horizontal accuracy estimate in meters (non-negative).
    pub horizontal_m: Option<f64>,
    /// Vertical accuracy estimate in meters (non-negative).
    pub vertical_m: Option<f64>,
}

/// Normalized fix mode.
///
/// This is a cross-protocol summary of the fix quality/type reported by the
/// source messages. Unknown or unrepresentable codes map to
/// [`FixMode::Unknown`]; the original decoded message remains available to
/// callers that need the raw protocol value.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum FixMode {
    /// No fix.
    NoFix,
    /// Autonomous (stand-alone) fix without a 2D/3D distinction in the
    /// normalized model.
    Autonomous,
    /// Differential (including SBAS or code-phase differential) fix.
    Differential,
    /// Precise fix mode without enough information to classify RTK/differential.
    Precise,
    /// RTK fixed/integer solution.
    RtkFixed,
    /// RTK float solution.
    RtkFloat,
    /// Estimated (dead-reckoning) fix.
    Estimated,
    /// Manual input mode.
    Manual,
    /// Simulation mode.
    Simulation,
    /// Dead-reckoning-only solution.
    DeadReckoning,
    /// GNSS combined with dead reckoning.
    CombinedDeadReckoning,
    /// Time-only solution.
    TimeOnly,
    /// Unknown or unrepresentable fix code.
    Unknown,
}
