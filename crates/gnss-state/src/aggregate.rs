//! State aggregator, merge policy, and message mapping.

use core::cmp::Ordering;

use gnss_parser::nmea::{
    FixQuality, FixStatus, Gbs, Gga, Gll, Gns, Gsa, Gst, ModeIndicator, NmeaMessage, PubxMessage,
    PubxNavStatus, PubxPosition, PubxTime, Rmc, Vtg, Zda,
};
use gnss_parser::ubx::{
    HnrPvt, NavDop, NavPosllh, NavPvt, NavSat, NavTimegps, NavTimeutc, NavVelned, UbxFixType,
    UbxMessage,
};
use gnss_parser::{Latitude, Longitude, Message, UtcDate, UtcTime};

use crate::config::{Precedence, StateConfig};
use crate::gsv::{GsvAssembler, GsvSnapshot, is_fresh};
use crate::model::{
    Accuracy, Altitude, Dop, Fact, FixMode, Origin, Position, Provenance, Source, Velocity,
};
use crate::nav_sat::{NavSatSnapshot, NavSatStore, satellites_from_frame};
use crate::time::{
    NANOS_PER_SECOND, NormalizedTime, SECONDS_PER_DAY, SECONDS_PER_HOUR, SECONDS_PER_MINUTE,
};

/// Nanoseconds in one GPS week for NAV-TIMEGPS week carry and borrow.
const GPS_WEEK_NANOSECONDS: i64 = 604_800_000_000_000;
/// Milliseconds in one GPS week; the valid `i_tow_ms` range.
const GPS_WEEK_MILLISECONDS: u32 = 604_800_000;

/// Result of querying an [`Aggregator`] at an observation tick.
///
/// Each fact is `None` when the aggregator has no fresh value for that group.
/// Facts are copied out of the aggregator; later updates do not change a
/// returned snapshot. See the crate documentation for merge, precedence,
/// freshness, and time-base rules.
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub struct StateSnapshot {
    /// Latest normalized absolute instant (UTC and GPS views).
    pub time: Option<Fact<NormalizedTime>>,
    /// Latest UTC time of day from any message that carries one.
    ///
    /// For UBX time fields without a usable absolute date, a signed `nano_ns`
    /// fraction is normalized into the time of day; a negative fraction that
    /// crosses midnight wraps modulo 24 hours while `time` remains `None`.
    pub time_of_day: Option<Fact<UtcTime>>,
    /// Latest valid geodetic position.
    pub position: Option<Fact<Position>>,
    /// Latest vertical position facts (merged field-wise).
    pub altitude: Option<Fact<Altitude>>,
    /// Latest ground/vertical velocity facts (merged field-wise).
    pub velocity: Option<Fact<Velocity>>,
    /// Latest dilution-of-precision facts (merged field-wise).
    pub dop: Option<Fact<Dop>>,
    /// Latest accuracy estimates (merged field-wise).
    pub accuracy: Option<Fact<Accuracy>>,
    /// Latest normalized fix mode.
    pub fix_mode: Option<Fact<FixMode>>,
    /// Latest satellites-used count.
    pub satellites_used: Option<Fact<u8>>,
    /// Assembled multi-page GSV satellite list, when at least one page is fresh.
    pub gsv: Option<GsvSnapshot>,
    /// Latest accepted UBX NAV-SAT satellite frame, when one is fresh.
    pub nav_sat: Option<NavSatSnapshot>,
}

/// Aggregates decoded NMEA and UBX messages into a current state view.
///
/// The aggregator is stateless with respect to the outside world: it has no
/// clock, no I/O, and no global state. Callers supply an explicit
/// `observed_at` tick for each message and a `now` tick when taking a snapshot.
///
/// # Merge and freshness
///
/// For each fact group and field:
///
/// 1. if both the incoming and stored values have a normalized protocol time,
///    the newer instant is accepted and an older instant is rejected
///    regardless of the observation tick;
/// 2. otherwise, or when the protocol instants are equal, the incoming
///    `observed_at` tick must be larger;
/// 3. if the ticks are equal, the incoming source must have higher configured
///    [`Precedence`]; for the same source at the same instant and tick, the
///    incoming update replaces the stored one.
///
/// Altitude, velocity, DOP, and accuracy groups merge field-wise: each field
/// is compared individually, provided fields replace stored fields, and absent
/// fields keep their previous values. A merged group's public provenance is
/// the newest retained field under this rule. Solution facts are not updated
/// from a message whose normalized fix mode is [`FixMode::NoFix`] or
/// [`FixMode::TimeOnly`]; messages that carry no fix mode are not gated.
///
/// # Examples
///
/// ```
/// use gnss_parser::decode_frame;
/// use gnss_state::{Aggregator, FixMode, StateConfig};
///
/// let mut state = Aggregator::new(StateConfig::default());
/// let gga = b"$GPGGA,092725.00,4717.11399,N,00833.91590,E,1,08,1.01,499.6,M,48.0,M,,0000*5B\r\n";
/// let rmc = b"$GPRMC,001031.00,A,4404.13993,N,12118.86023,W,0.146,,100117,,,A*65\r\n";
/// state.update(&decode_frame(gga)?, 10);
/// state.update(&decode_frame(rmc)?, 20);
///
/// let snapshot = state.snapshot(20);
/// let position = snapshot.position.ok_or("expected position")?;
/// assert!((position.value.latitude.degrees() - 44.069).abs() < 0.01);
/// assert_eq!(snapshot.fix_mode.map(|fact| fact.value), Some(FixMode::Autonomous));
/// assert!(snapshot.time.is_some());
/// assert!(snapshot.altitude.is_some());
/// # Ok::<(), Box<dyn core::error::Error>>(())
/// ```
#[derive(Debug, Clone)]
pub struct Aggregator {
    config: StateConfig,
    time: Option<Fact<NormalizedTime>>,
    time_of_day: Option<Fact<UtcTime>>,
    position: Option<Fact<Position>>,
    altitude: Option<MergedAltitude>,
    velocity: Option<MergedVelocity>,
    dop: Option<MergedDop>,
    accuracy: Option<MergedAccuracy>,
    fix_mode: Option<Fact<FixMode>>,
    satellites_used: Option<Fact<u8>>,
    gsv: GsvAssembler,
    nav_sat: NavSatStore,
    next_sequence: u64,
}

/// One field value with the provenance of the update that supplied it.
#[derive(Debug, Clone, Copy)]
struct FieldFact<T> {
    value: T,
    provenance: Provenance,
    sequence: u64,
}

#[derive(Debug, Clone, Copy, Default)]
struct MergedAltitude {
    msl_m: Option<FieldFact<f64>>,
    ellipsoid_m: Option<FieldFact<f64>>,
    geoid_separation_m: Option<FieldFact<f64>>,
}

#[derive(Debug, Clone, Copy, Default)]
struct MergedVelocity {
    speed_mps: Option<FieldFact<f64>>,
    course_deg: Option<FieldFact<f64>>,
    vertical_velocity_mps: Option<FieldFact<f64>>,
}

#[derive(Debug, Clone, Copy, Default)]
struct MergedDop {
    gdop: Option<FieldFact<f64>>,
    pdop: Option<FieldFact<f64>>,
    hdop: Option<FieldFact<f64>>,
    vdop: Option<FieldFact<f64>>,
    tdop: Option<FieldFact<f64>>,
}

#[derive(Debug, Clone, Copy, Default)]
struct MergedAccuracy {
    horizontal_m: Option<FieldFact<f64>>,
    vertical_m: Option<FieldFact<f64>>,
}

impl Aggregator {
    /// Creates an empty aggregator with the given configuration.
    #[must_use]
    pub fn new(config: StateConfig) -> Self {
        Self {
            config,
            time: None,
            time_of_day: None,
            position: None,
            altitude: None,
            velocity: None,
            dop: None,
            accuracy: None,
            fix_mode: None,
            satellites_used: None,
            gsv: GsvAssembler::new(),
            nav_sat: NavSatStore::new(),
            next_sequence: 0,
        }
    }

    /// Returns the active configuration.
    #[must_use]
    pub const fn config(&self) -> StateConfig {
        self.config
    }

    /// Drops all aggregated facts and GSV pages, retaining the configuration.
    pub fn clear(&mut self) {
        self.time = None;
        self.time_of_day = None;
        self.position = None;
        self.altitude = None;
        self.velocity = None;
        self.dop = None;
        self.accuracy = None;
        self.fix_mode = None;
        self.satellites_used = None;
        self.gsv.clear();
        self.nav_sat.clear();
    }

    /// Applies one decoded message observed at the caller-supplied tick.
    ///
    /// `observed_at` is a monotonic value in caller-defined units (for example
    /// milliseconds from the caller's own clock or a stream sequence number).
    /// It is used for freshness ordering and stale-age filtering. Unsupported
    /// messages and unusable values are ignored for the affected facts; this
    /// method never panics and does not return an error.
    ///
    /// # Examples
    ///
    /// ```
    /// use gnss_parser::decode_frame;
    /// use gnss_state::Aggregator;
    ///
    /// let mut state = Aggregator::default();
    /// state.update(&decode_frame(b"$GPGGA,092725.00,4717.11399,N,00833.91590,E,1,08,1.01,499.6,M,48.0,M,,0000*5B\r\n")?, 1);
    /// let snapshot = state.snapshot(1);
    /// assert_eq!(snapshot.satellites_used.map(|fact| fact.value), Some(8));
    /// # Ok::<(), gnss_parser::Error>(())
    /// ```
    pub fn update(&mut self, message: &Message<'_>, observed_at: u64) {
        match message {
            Message::Nmea(message) => self.update_nmea(message, observed_at),
            Message::Ubx(message) => self.update_ubx(message, observed_at),
            _ => {}
        }
    }

    /// Returns the current fresh snapshot at `now`.
    ///
    /// When [`StateConfig::stale_after_ticks`] is `Some(limit)`, facts, merged
    /// fields, and GSV pages with `now.saturating_sub(observed_at) > limit` are
    /// omitted; otherwise all stored facts and pages are included. For a merged
    /// group, freshness is evaluated per field, so a group can return only its
    /// fresh fields; the group is omitted when none remain. A future
    /// `observed_at` relative to `now` is treated as fresh (age zero). `now` is
    /// in the same caller tick units used for `update`.
    #[must_use]
    pub fn snapshot(&self, now: u64) -> StateSnapshot {
        let limit = self.config.stale_after_ticks();
        let precedence = self.config.precedence();
        StateSnapshot {
            time: fresh_fact(&self.time, now, limit),
            time_of_day: fresh_fact(&self.time_of_day, now, limit),
            position: fresh_fact(&self.position, now, limit),
            altitude: fresh_altitude(&self.altitude, now, limit, precedence),
            velocity: fresh_velocity(&self.velocity, now, limit, precedence),
            dop: fresh_dop(&self.dop, now, limit, precedence),
            accuracy: fresh_accuracy(&self.accuracy, now, limit, precedence),
            fix_mode: fresh_fact(&self.fix_mode, now, limit),
            satellites_used: fresh_fact(&self.satellites_used, now, limit),
            gsv: self.gsv.snapshot(now, limit),
            nav_sat: self.nav_sat.snapshot(now, limit),
        }
    }

    fn update_nmea(&mut self, message: &NmeaMessage<'_>, observed_at: u64) {
        match message {
            NmeaMessage::Gga(gga) => self.apply_gga(gga, observed_at),
            NmeaMessage::Rmc(rmc) => self.apply_rmc(rmc, observed_at),
            NmeaMessage::Gll(gll) => self.apply_gll(gll, observed_at),
            NmeaMessage::Gns(gns) => self.apply_gns(gns, observed_at),
            NmeaMessage::Gsa(gsa) => self.apply_gsa(gsa, observed_at),
            NmeaMessage::Vtg(vtg) => self.apply_vtg(vtg, observed_at),
            NmeaMessage::Zda(zda) => self.apply_zda(zda, observed_at),
            NmeaMessage::Gst(gst) => self.apply_gst(gst, observed_at),
            NmeaMessage::Gbs(gbs) => self.apply_gbs(gbs, observed_at),
            NmeaMessage::Gsv(gsv) => {
                let max_groups = self.config.max_gsv_groups();
                let stale_after = self.config.stale_after_ticks();
                self.gsv.update(gsv, observed_at, max_groups, stale_after);
            }
            NmeaMessage::Pubx(PubxMessage::Position(position)) => {
                self.apply_pubx_position(position, observed_at);
            }
            NmeaMessage::Pubx(PubxMessage::Time(time)) => {
                self.apply_pubx_time(time, observed_at);
            }
            _ => {}
        }
    }

    fn update_ubx(&mut self, message: &UbxMessage<'_>, observed_at: u64) {
        match message {
            UbxMessage::NavPvt(pvt) => self.apply_nav_pvt(pvt, observed_at),
            UbxMessage::HnrPvt(pvt) => self.apply_hnr_pvt(pvt, observed_at),
            UbxMessage::NavPosllh(position) => self.apply_nav_posllh(position, observed_at),
            UbxMessage::NavVelned(velocity) => self.apply_nav_velned(velocity, observed_at),
            UbxMessage::NavDop(dop) => self.apply_nav_dop(dop, observed_at),
            UbxMessage::NavTimegps(time) => self.apply_nav_timegps(time, observed_at),
            UbxMessage::NavTimeutc(time) => self.apply_nav_timeutc(time, observed_at),
            UbxMessage::NavSat(sat) => self.apply_nav_sat(sat, observed_at),
            _ => {}
        }
    }

    fn accept_time(&mut self, provenance: Provenance, value: NormalizedTime) {
        let precedence = self.config.precedence();
        accept_plain(&mut self.time, value, provenance, precedence);
    }

    fn accept_time_of_day(&mut self, provenance: Provenance, value: UtcTime) {
        let precedence = self.config.precedence();
        accept_plain(&mut self.time_of_day, value, provenance, precedence);
    }

    fn accept_position(&mut self, provenance: Provenance, value: Position) {
        let precedence = self.config.precedence();
        accept_plain(&mut self.position, value, provenance, precedence);
    }

    fn accept_altitude(&mut self, provenance: Provenance, value: Altitude) {
        if !has_altitude(&value) {
            return;
        }
        let precedence = self.config.precedence();
        let group = self.altitude.get_or_insert_with(MergedAltitude::default);
        accept_field(
            &mut group.msl_m,
            value.msl_m,
            provenance,
            precedence,
            &mut self.next_sequence,
        );
        accept_field(
            &mut group.ellipsoid_m,
            value.ellipsoid_m,
            provenance,
            precedence,
            &mut self.next_sequence,
        );
        accept_field(
            &mut group.geoid_separation_m,
            value.geoid_separation_m,
            provenance,
            precedence,
            &mut self.next_sequence,
        );
    }

    fn accept_velocity(&mut self, provenance: Provenance, value: Velocity) {
        if !has_velocity(&value) {
            return;
        }
        let precedence = self.config.precedence();
        let group = self.velocity.get_or_insert_with(MergedVelocity::default);
        accept_field(
            &mut group.speed_mps,
            value.speed_mps,
            provenance,
            precedence,
            &mut self.next_sequence,
        );
        accept_field(
            &mut group.course_deg,
            value.course_deg,
            provenance,
            precedence,
            &mut self.next_sequence,
        );
        accept_field(
            &mut group.vertical_velocity_mps,
            value.vertical_velocity_mps,
            provenance,
            precedence,
            &mut self.next_sequence,
        );
    }

    fn accept_dop(&mut self, provenance: Provenance, value: Dop) {
        if !has_dop(&value) {
            return;
        }
        let precedence = self.config.precedence();
        let group = self.dop.get_or_insert_with(MergedDop::default);
        accept_field(
            &mut group.gdop,
            value.gdop,
            provenance,
            precedence,
            &mut self.next_sequence,
        );
        accept_field(
            &mut group.pdop,
            value.pdop,
            provenance,
            precedence,
            &mut self.next_sequence,
        );
        accept_field(
            &mut group.hdop,
            value.hdop,
            provenance,
            precedence,
            &mut self.next_sequence,
        );
        accept_field(
            &mut group.vdop,
            value.vdop,
            provenance,
            precedence,
            &mut self.next_sequence,
        );
        accept_field(
            &mut group.tdop,
            value.tdop,
            provenance,
            precedence,
            &mut self.next_sequence,
        );
    }

    fn accept_accuracy(&mut self, provenance: Provenance, value: Accuracy) {
        if !has_accuracy(&value) {
            return;
        }
        let precedence = self.config.precedence();
        let group = self.accuracy.get_or_insert_with(MergedAccuracy::default);
        accept_field(
            &mut group.horizontal_m,
            value.horizontal_m,
            provenance,
            precedence,
            &mut self.next_sequence,
        );
        accept_field(
            &mut group.vertical_m,
            value.vertical_m,
            provenance,
            precedence,
            &mut self.next_sequence,
        );
    }

    fn accept_fix_mode(&mut self, provenance: Provenance, value: FixMode) {
        let precedence = self.config.precedence();
        accept_plain(&mut self.fix_mode, value, provenance, precedence);
    }

    fn accept_satellites(&mut self, provenance: Provenance, value: u8) {
        let precedence = self.config.precedence();
        accept_plain(&mut self.satellites_used, value, provenance, precedence);
    }

    fn apply_gga(&mut self, gga: &Gga<'_>, observed_at: u64) {
        let provenance = provenance(Origin::NmeaGga, observed_at, None);
        if let Some(time) = gga.time {
            self.accept_time_of_day(provenance, time);
        }
        let fix_mode = fix_from_quality(gga.fix_quality);
        self.accept_fix_mode(provenance, fix_mode);
        if let Some(satellites) = gga.satellites_used {
            self.accept_satellites(provenance, satellites);
        }
        let hdop = finite_non_negative(gga.hdop);
        if hdop.is_some() {
            self.accept_dop(
                provenance,
                Dop {
                    hdop,
                    ..Dop::default()
                },
            );
        }
        if !fix_mode_has_solution(fix_mode) {
            return;
        }
        if let (Some(latitude), Some(longitude)) = (gga.latitude, gga.longitude) {
            self.accept_position(
                provenance,
                Position {
                    latitude,
                    longitude,
                },
            );
        }
        let msl = finite(gga.altitude_m);
        let geoid = finite(gga.geoid_separation_m);
        let ellipsoid = match (msl, geoid) {
            (Some(msl), Some(geoid)) => finite(Some(msl + geoid)),
            _ => None,
        };
        self.accept_altitude(
            provenance,
            Altitude {
                msl_m: msl,
                ellipsoid_m: ellipsoid,
                geoid_separation_m: geoid,
            },
        );
    }

    fn apply_rmc(&mut self, rmc: &Rmc<'_>, observed_at: u64) {
        let leap_seconds = self.config.leap_seconds();
        let protocol_time = match (rmc.date, rmc.time) {
            (Some(date), Some(time)) => NormalizedTime::from_utc(date, time, leap_seconds).ok(),
            _ => None,
        };
        let provenance = provenance(Origin::NmeaRmc, observed_at, protocol_time);
        if let Some(time) = rmc.time {
            self.accept_time_of_day(provenance, time);
        }
        if let Some(time) = protocol_time {
            self.accept_time(provenance, time);
        }
        let fix_mode = fix_from_status(rmc.status, rmc.mode_indicator);
        self.accept_fix_mode(provenance, fix_mode);
        if !fix_mode_has_solution(fix_mode) {
            return;
        }
        if let (Some(latitude), Some(longitude)) = (rmc.latitude, rmc.longitude) {
            self.accept_position(
                provenance,
                Position {
                    latitude,
                    longitude,
                },
            );
        }
        self.accept_velocity(
            provenance,
            Velocity {
                speed_mps: finite_non_negative(rmc.speed_over_ground_mps),
                course_deg: finite_course(rmc.course_over_ground_deg),
                vertical_velocity_mps: None,
            },
        );
    }

    fn apply_gll(&mut self, gll: &Gll<'_>, observed_at: u64) {
        let provenance = provenance(Origin::NmeaGll, observed_at, None);
        if let Some(time) = gll.time {
            self.accept_time_of_day(provenance, time);
        }
        let fix_mode = fix_from_status(gll.status, gll.mode_indicator);
        self.accept_fix_mode(provenance, fix_mode);
        if !fix_mode_has_solution(fix_mode) {
            return;
        }
        if let (Some(latitude), Some(longitude)) = (gll.latitude, gll.longitude) {
            self.accept_position(
                provenance,
                Position {
                    latitude,
                    longitude,
                },
            );
        }
    }

    fn apply_gns(&mut self, gns: &Gns<'_>, observed_at: u64) {
        let provenance = provenance(Origin::NmeaGns, observed_at, None);
        if let Some(time) = gns.time {
            self.accept_time_of_day(provenance, time);
        }
        let fix_mode = fix_from_gns_modes(gns.mode.as_slice());
        self.accept_fix_mode(provenance, fix_mode);
        if let Some(satellites) = gns.satellites_used {
            self.accept_satellites(provenance, satellites);
        }
        let hdop = finite_non_negative(gns.hdop);
        if hdop.is_some() {
            self.accept_dop(
                provenance,
                Dop {
                    hdop,
                    ..Dop::default()
                },
            );
        }
        if !fix_mode_has_solution(fix_mode) {
            return;
        }
        if let (Some(latitude), Some(longitude)) = (gns.latitude, gns.longitude) {
            self.accept_position(
                provenance,
                Position {
                    latitude,
                    longitude,
                },
            );
        }
        let msl = finite(gns.altitude_m);
        let geoid = finite(gns.geoid_separation_m);
        let ellipsoid = match (msl, geoid) {
            (Some(msl), Some(geoid)) => finite(Some(msl + geoid)),
            _ => None,
        };
        self.accept_altitude(
            provenance,
            Altitude {
                msl_m: msl,
                ellipsoid_m: ellipsoid,
                geoid_separation_m: geoid,
            },
        );
    }

    fn apply_gsa(&mut self, gsa: &Gsa<'_>, observed_at: u64) {
        let provenance = provenance(Origin::NmeaGsa, observed_at, None);
        self.accept_dop(
            provenance,
            Dop {
                pdop: finite_non_negative(gsa.pdop),
                hdop: finite_non_negative(gsa.hdop),
                vdop: finite_non_negative(gsa.vdop),
                ..Dop::default()
            },
        );
    }

    fn apply_gst(&mut self, gst: &Gst<'_>, observed_at: u64) {
        let provenance = provenance(Origin::NmeaGst, observed_at, None);
        if let Some(time) = gst.time {
            self.accept_time_of_day(provenance, time);
        }
        // Prefer the error-ellipse semi-major axis, falling back to the larger
        // latitude/longitude 1-sigma error when that field is empty.
        let horizontal_m = finite_non_negative(gst.semi_major_stddev_m).or_else(|| {
            max_finite_non_negative(
                finite_non_negative(gst.latitude_error_stddev_m),
                finite_non_negative(gst.longitude_error_stddev_m),
            )
        });
        self.accept_accuracy(
            provenance,
            Accuracy {
                horizontal_m,
                vertical_m: finite_non_negative(gst.altitude_error_stddev_m),
            },
        );
    }

    fn apply_gbs(&mut self, gbs: &Gbs<'_>, observed_at: u64) {
        let provenance = provenance(Origin::NmeaGbs, observed_at, None);
        if let Some(time) = gbs.time {
            self.accept_time_of_day(provenance, time);
        }
        self.accept_accuracy(
            provenance,
            Accuracy {
                // GBS reports expected latitude/longitude errors separately;
                // the larger 1-sigma component is the conservative horizontal
                // bound.
                horizontal_m: max_finite_non_negative(
                    finite_non_negative(gbs.expected_latitude_error_m),
                    finite_non_negative(gbs.expected_longitude_error_m),
                ),
                vertical_m: finite_non_negative(gbs.expected_altitude_error_m),
            },
        );
    }

    fn apply_vtg(&mut self, vtg: &Vtg<'_>, observed_at: u64) {
        let provenance = provenance(Origin::NmeaVtg, observed_at, None);
        self.accept_velocity(
            provenance,
            Velocity {
                speed_mps: finite_non_negative(vtg.speed_mps),
                course_deg: finite_course(vtg.course_true_deg),
                vertical_velocity_mps: None,
            },
        );
    }

    fn apply_zda(&mut self, zda: &Zda<'_>, observed_at: u64) {
        let leap_seconds = self.config.leap_seconds();
        let protocol_time = zda
            .time
            .and_then(|time| NormalizedTime::from_utc(zda.date, time, leap_seconds).ok());
        let provenance = provenance(Origin::NmeaZda, observed_at, protocol_time);
        if let Some(time) = zda.time {
            self.accept_time_of_day(provenance, time);
        }
        if let Some(time) = protocol_time {
            self.accept_time(provenance, time);
        }
    }

    fn apply_pubx_position(&mut self, position: &PubxPosition<'_>, observed_at: u64) {
        let provenance = provenance(Origin::NmeaPubxPosition, observed_at, None);
        if let Some(time) = position.time {
            self.accept_time_of_day(provenance, time);
        }
        let fix_mode = fix_from_pubx(position.nav_status);
        self.accept_fix_mode(provenance, fix_mode);
        if let Some(satellites) = position.satellites_used {
            self.accept_satellites(provenance, satellites);
        }
        self.accept_dop(
            provenance,
            Dop {
                hdop: finite_non_negative(position.hdop),
                vdop: finite_non_negative(position.vdop),
                tdop: finite_non_negative(position.tdop),
                ..Dop::default()
            },
        );
        if !fix_mode_has_solution(fix_mode) {
            return;
        }
        if let (Some(latitude), Some(longitude)) = (position.latitude, position.longitude) {
            self.accept_position(
                provenance,
                Position {
                    latitude,
                    longitude,
                },
            );
        }
        self.accept_altitude(
            provenance,
            Altitude {
                ellipsoid_m: finite(position.altitude_m),
                ..Altitude::default()
            },
        );
        self.accept_accuracy(
            provenance,
            Accuracy {
                horizontal_m: finite_non_negative(position.horizontal_accuracy_m),
                vertical_m: finite_non_negative(position.vertical_accuracy_m),
            },
        );
        self.accept_velocity(
            provenance,
            Velocity {
                speed_mps: finite_non_negative(position.speed_over_ground_mps),
                course_deg: finite_course(position.course_over_ground_deg),
                vertical_velocity_mps: finite(position.vertical_velocity_mps),
            },
        );
    }

    fn apply_pubx_time(&mut self, time: &PubxTime<'_>, observed_at: u64) {
        let leap_seconds = self.config.leap_seconds();
        let protocol_time = match (time.date, time.time) {
            (Some(date), Some(time)) => NormalizedTime::from_utc(date, time, leap_seconds).ok(),
            _ => None,
        };
        let provenance = provenance(Origin::NmeaPubxTime, observed_at, protocol_time);
        if let Some(time_of_day) = time.time {
            self.accept_time_of_day(provenance, time_of_day);
        }
        if let Some(normalized) = protocol_time {
            self.accept_time(provenance, normalized);
        }
    }

    fn apply_nav_pvt(&mut self, pvt: &NavPvt<'_>, observed_at: u64) {
        let leap_seconds = self.config.leap_seconds();
        let date_valid = pvt.valid & 0x01 != 0;
        let time_valid = pvt.valid & 0x02 != 0;
        let (normalized, time_of_day) = normalized_from_ubx_fields(
            UbxUtcFields {
                date_valid,
                time_valid,
                year: pvt.year,
                month: pvt.month,
                day: pvt.day,
                hour: pvt.hour,
                minute: pvt.min,
                second: pvt.sec,
                nano_ns: pvt.nano_ns,
            },
            leap_seconds,
        );
        let provenance = provenance(Origin::UbxNavPvt, observed_at, normalized);
        if let Some(time) = time_of_day {
            self.accept_time_of_day(provenance, time);
        }
        if let Some(time) = normalized {
            self.accept_time(provenance, time);
        }
        let fix_mode = fix_from_ubx(pvt.fix_type, pvt.flags, true);
        self.accept_fix_mode(provenance, fix_mode);
        let pdop = finite_non_negative(Some(pvt.p_dop));
        if pdop.is_some() {
            self.accept_dop(
                provenance,
                Dop {
                    pdop,
                    ..Dop::default()
                },
            );
        }
        self.accept_satellites(provenance, pvt.num_sv);
        if !fix_mode_has_solution(fix_mode) {
            return;
        }
        self.accept_ubx_position_altitude_accuracy(
            provenance,
            UbxPositionFix {
                latitude_deg: pvt.lat_deg,
                longitude_deg: pvt.lon_deg,
                height_mm: pvt.height_mm,
                height_msl_mm: pvt.height_msl_mm,
                h_acc_mm: pvt.h_acc_mm,
                v_acc_mm: pvt.v_acc_mm,
            },
        );
        self.accept_velocity(
            provenance,
            Velocity {
                speed_mps: finite_non_negative(Some(mm_to_m(pvt.g_speed_mm_s))),
                course_deg: finite_course(Some(pvt.head_mot_deg)),
                vertical_velocity_mps: finite(Some(mm_to_m(pvt.vel_d_mm_s))),
            },
        );
    }

    fn apply_hnr_pvt(&mut self, pvt: &HnrPvt<'_>, observed_at: u64) {
        let leap_seconds = self.config.leap_seconds();
        let date_valid = pvt.valid & 0x01 != 0;
        let time_valid = pvt.valid & 0x02 != 0;
        let (normalized, time_of_day) = normalized_from_ubx_fields(
            UbxUtcFields {
                date_valid,
                time_valid,
                year: pvt.year,
                month: pvt.month,
                day: pvt.day,
                hour: pvt.hour,
                minute: pvt.min,
                second: pvt.sec,
                nano_ns: pvt.nano_ns,
            },
            leap_seconds,
        );
        let provenance = provenance(Origin::UbxHnrPvt, observed_at, normalized);
        if let Some(time) = time_of_day {
            self.accept_time_of_day(provenance, time);
        }
        if let Some(time) = normalized {
            self.accept_time(provenance, time);
        }
        let fix_mode = fix_from_ubx(pvt.gps_fix, pvt.flags, false);
        self.accept_fix_mode(provenance, fix_mode);
        if !fix_mode_has_solution(fix_mode) {
            return;
        }
        self.accept_ubx_position_altitude_accuracy(
            provenance,
            UbxPositionFix {
                latitude_deg: pvt.lat_deg,
                longitude_deg: pvt.lon_deg,
                height_mm: pvt.height_mm,
                height_msl_mm: pvt.height_msl_mm,
                h_acc_mm: pvt.h_acc_mm,
                v_acc_mm: pvt.v_acc_mm,
            },
        );
        self.accept_velocity(
            provenance,
            Velocity {
                speed_mps: finite_non_negative(Some(mm_to_m(pvt.g_speed_mm_s))),
                course_deg: finite_course(Some(pvt.head_mot_deg)),
                vertical_velocity_mps: None,
            },
        );
    }

    fn apply_nav_posllh(&mut self, position: &NavPosllh<'_>, observed_at: u64) {
        let provenance = provenance(Origin::UbxNavPosllh, observed_at, None);
        self.accept_ubx_position_altitude_accuracy(
            provenance,
            UbxPositionFix {
                latitude_deg: position.lat_deg,
                longitude_deg: position.lon_deg,
                height_mm: position.height_mm,
                height_msl_mm: position.height_msl_mm,
                h_acc_mm: position.h_acc_mm,
                v_acc_mm: position.v_acc_mm,
            },
        );
    }

    fn accept_ubx_position_altitude_accuracy(
        &mut self,
        provenance: Provenance,
        fix: UbxPositionFix,
    ) {
        let UbxPositionFix {
            latitude_deg,
            longitude_deg,
            height_mm,
            height_msl_mm,
            h_acc_mm,
            v_acc_mm,
        } = fix;
        if let (Ok(latitude), Ok(longitude)) = (
            Latitude::from_degrees(latitude_deg),
            Longitude::from_degrees(longitude_deg),
        ) {
            self.accept_position(
                provenance,
                Position {
                    latitude,
                    longitude,
                },
            );
        }
        let msl = finite(Some(mm_to_m(height_msl_mm)));
        let ellipsoid = finite(Some(mm_to_m(height_mm)));
        let geoid = match (ellipsoid, msl) {
            (Some(ellipsoid), Some(msl)) => finite(Some(ellipsoid - msl)),
            _ => None,
        };
        self.accept_altitude(
            provenance,
            Altitude {
                msl_m: msl,
                ellipsoid_m: ellipsoid,
                geoid_separation_m: geoid,
            },
        );
        self.accept_accuracy(
            provenance,
            Accuracy {
                horizontal_m: finite_non_negative(Some(u32_mm_to_m(h_acc_mm))),
                vertical_m: finite_non_negative(Some(u32_mm_to_m(v_acc_mm))),
            },
        );
    }

    fn apply_nav_velned(&mut self, velocity: &NavVelned<'_>, observed_at: u64) {
        let provenance = provenance(Origin::UbxNavVelned, observed_at, None);
        self.accept_velocity(
            provenance,
            Velocity {
                speed_mps: finite_non_negative(Some(u32_cm_to_m(velocity.g_speed_cm_s))),
                course_deg: finite_course(Some(velocity.heading_deg)),
                vertical_velocity_mps: finite(Some(cm_to_m(velocity.vel_d_cm_s))),
            },
        );
    }

    fn apply_nav_dop(&mut self, dop: &NavDop<'_>, observed_at: u64) {
        let provenance = provenance(Origin::UbxNavDop, observed_at, None);
        self.accept_dop(
            provenance,
            Dop {
                gdop: finite_non_negative(Some(dop.g_dop)),
                pdop: finite_non_negative(Some(dop.p_dop)),
                hdop: finite_non_negative(Some(dop.h_dop)),
                vdop: finite_non_negative(Some(dop.v_dop)),
                tdop: finite_non_negative(Some(dop.t_dop)),
            },
        );
    }

    fn apply_nav_timegps(&mut self, time: &NavTimegps<'_>, observed_at: u64) {
        let tow_valid = time.valid & 0x01 != 0;
        let week_valid = time.valid & 0x02 != 0;
        let mut normalized = None;
        // Combine iTOW milliseconds and the signed nanosecond fraction in i64
        // (their sum fits), then normalize across whole weeks by Euclidean
        // division. iTOW must be within the week; negative input weeks and
        // results before week 0 are rejected.
        if tow_valid
            && week_valid
            && time.week >= 0
            && time.i_tow_ms < GPS_WEEK_MILLISECONDS
            && let Some(total_tow_ns) = i64::from(time.i_tow_ms)
                .checked_mul(1_000_000)
                .and_then(|value| value.checked_add(i64::from(time.f_tow_ns)))
            && let Some(week_delta) = total_tow_ns.checked_div_euclid(GPS_WEEK_NANOSECONDS)
            && let Some(tow_ns) = total_tow_ns.checked_rem_euclid(GPS_WEEK_NANOSECONDS)
            && let Some(week) = i64::from(time.week).checked_add(week_delta)
            && let Ok(week) = u32::try_from(week)
            && let Ok(tow_ns) = u64::try_from(tow_ns)
            && let Ok(value) = NormalizedTime::from_gps(week, tow_ns, self.config.leap_seconds())
        {
            normalized = Some(value);
        }
        let provenance = provenance(Origin::UbxNavTimegps, observed_at, normalized);
        if let Some(value) = normalized {
            self.accept_time(provenance, value);
            self.accept_time_of_day(provenance, value.utc_time());
        }
    }

    fn apply_nav_timeutc(&mut self, time: &NavTimeutc<'_>, observed_at: u64) {
        let utc_valid = time.valid & 0x04 != 0;
        let (normalized, time_of_day) = normalized_from_ubx_fields(
            UbxUtcFields {
                date_valid: utc_valid,
                time_valid: utc_valid,
                year: time.year,
                month: time.month,
                day: time.day,
                hour: time.hour,
                minute: time.min,
                second: time.sec,
                nano_ns: time.nano_ns,
            },
            self.config.leap_seconds(),
        );
        let provenance = provenance(Origin::UbxNavTimeutc, observed_at, normalized);
        if let Some(value) = time_of_day {
            self.accept_time_of_day(provenance, value);
        }
        if let Some(value) = normalized {
            self.accept_time(provenance, value);
        }
    }

    fn apply_nav_sat(&mut self, sat: &NavSat<'_>, observed_at: u64) {
        let max_entries = self.config.max_nav_sat_entries();
        // A frame larger than the ceiling is ignored rather than truncated.
        let Some(satellites) = satellites_from_frame(sat, max_entries) else {
            return;
        };
        let precedence = self.config.precedence();
        let rank = source_rank(Source::Ubx, precedence);
        self.nav_sat
            .update(satellites, observed_at, rank, max_entries);
    }
}

impl Default for Aggregator {
    fn default() -> Self {
        Self::new(StateConfig::default())
    }
}

fn fresh_fact<T: Copy>(
    fact: &Option<Fact<T>>,
    now: u64,
    stale_after: Option<u64>,
) -> Option<Fact<T>> {
    fact.as_ref()
        .filter(|fact| is_fresh(fact.provenance.observed_at, now, stale_after))
        .copied()
}

fn should_accept(
    existing: Option<&Provenance>,
    incoming: &Provenance,
    precedence: Precedence,
) -> bool {
    let Some(existing) = existing else {
        return true;
    };
    if let (Some(new_time), Some(old_time)) = (incoming.protocol_time, existing.protocol_time) {
        match new_time.cmp(&old_time) {
            Ordering::Greater => return true,
            Ordering::Less => return false,
            Ordering::Equal => {}
        }
    }
    match incoming.observed_at.cmp(&existing.observed_at) {
        Ordering::Greater => return true,
        Ordering::Less => return false,
        Ordering::Equal => {}
    }
    if incoming.source == existing.source {
        return true;
    }
    source_rank(incoming.source, precedence) > source_rank(existing.source, precedence)
}

fn source_rank(source: Source, precedence: Precedence) -> u8 {
    match (precedence, source) {
        (Precedence::UbxOverNmea, Source::Ubx) | (Precedence::NmeaOverUbx, Source::Nmea) => 2,
        _ => 1,
    }
}

fn accept_plain<T: Copy>(
    slot: &mut Option<Fact<T>>,
    value: T,
    provenance: Provenance,
    precedence: Precedence,
) {
    if should_accept(
        slot.as_ref().map(|fact| &fact.provenance),
        &provenance,
        precedence,
    ) {
        *slot = Some(Fact { value, provenance });
    }
}

fn accept_field<T: Copy>(
    slot: &mut Option<FieldFact<T>>,
    incoming: Option<T>,
    provenance: Provenance,
    precedence: Precedence,
    next_sequence: &mut u64,
) {
    let Some(value) = incoming else {
        return;
    };
    if should_accept(
        slot.as_ref().map(|field| &field.provenance),
        &provenance,
        precedence,
    ) {
        // The sequence breaks same-source equal-time ties by arrival order;
        // saturation only occurs after 2^64 accepted fields and keeps the
        // fallback deterministic.
        let sequence = *next_sequence;
        *next_sequence = sequence.saturating_add(1);
        *slot = Some(FieldFact {
            value,
            provenance,
            sequence,
        });
    }
}

fn has_altitude(value: &Altitude) -> bool {
    value.msl_m.is_some() || value.ellipsoid_m.is_some() || value.geoid_separation_m.is_some()
}

fn has_velocity(value: &Velocity) -> bool {
    value.speed_mps.is_some() || value.course_deg.is_some() || value.vertical_velocity_mps.is_some()
}

fn has_dop(value: &Dop) -> bool {
    value.gdop.is_some()
        || value.pdop.is_some()
        || value.hdop.is_some()
        || value.vdop.is_some()
        || value.tdop.is_some()
}

fn has_accuracy(value: &Accuracy) -> bool {
    value.horizontal_m.is_some() || value.vertical_m.is_some()
}

/// Returns one fresh field value and folds its provenance into the group's
/// representative provenance.
///
/// Merged groups can hold fields from different updates. The public group
/// provenance is the newest retained field under the merge rule; a same-source
/// equal-time tie uses the arrival sequence so the later update is retained.
fn fresh_field<T: Copy>(
    field: Option<FieldFact<T>>,
    now: u64,
    stale_after: Option<u64>,
    precedence: Precedence,
    newest: &mut Option<(Provenance, u64)>,
) -> Option<T> {
    let field = field?;
    if !is_fresh(field.provenance.observed_at, now, stale_after) {
        return None;
    }
    let replace = match *newest {
        None => true,
        Some((existing_provenance, existing_sequence)) => provenance_is_newer(
            &existing_provenance,
            existing_sequence,
            &field.provenance,
            field.sequence,
            precedence,
        ),
    };
    if replace {
        *newest = Some((field.provenance, field.sequence));
    }
    Some(field.value)
}

/// Returns whether `candidate` is newer than `existing` for public group
/// provenance. Same-source equal-time pairs use the arrival sequence.
fn provenance_is_newer(
    existing: &Provenance,
    existing_sequence: u64,
    candidate: &Provenance,
    candidate_sequence: u64,
    precedence: Precedence,
) -> bool {
    if !should_accept(Some(existing), candidate, precedence) {
        return false;
    }
    let existing_wins = should_accept(Some(candidate), existing, precedence);
    !existing_wins || candidate_sequence > existing_sequence
}

fn fresh_altitude(
    state: &Option<MergedAltitude>,
    now: u64,
    stale_after: Option<u64>,
    precedence: Precedence,
) -> Option<Fact<Altitude>> {
    let state = state.as_ref()?;
    let mut newest = None;
    let msl_m = fresh_field(state.msl_m, now, stale_after, precedence, &mut newest);
    let ellipsoid_m = fresh_field(state.ellipsoid_m, now, stale_after, precedence, &mut newest);
    let geoid_separation_m = fresh_field(
        state.geoid_separation_m,
        now,
        stale_after,
        precedence,
        &mut newest,
    );
    let (provenance, _) = newest?;
    Some(Fact {
        value: Altitude {
            msl_m,
            ellipsoid_m,
            geoid_separation_m,
        },
        provenance,
    })
}

fn fresh_velocity(
    state: &Option<MergedVelocity>,
    now: u64,
    stale_after: Option<u64>,
    precedence: Precedence,
) -> Option<Fact<Velocity>> {
    let state = state.as_ref()?;
    let mut newest = None;
    let speed_mps = fresh_field(state.speed_mps, now, stale_after, precedence, &mut newest);
    let course_deg = fresh_field(state.course_deg, now, stale_after, precedence, &mut newest);
    let vertical_velocity_mps = fresh_field(
        state.vertical_velocity_mps,
        now,
        stale_after,
        precedence,
        &mut newest,
    );
    let (provenance, _) = newest?;
    Some(Fact {
        value: Velocity {
            speed_mps,
            course_deg,
            vertical_velocity_mps,
        },
        provenance,
    })
}

fn fresh_dop(
    state: &Option<MergedDop>,
    now: u64,
    stale_after: Option<u64>,
    precedence: Precedence,
) -> Option<Fact<Dop>> {
    let state = state.as_ref()?;
    let mut newest = None;
    let gdop = fresh_field(state.gdop, now, stale_after, precedence, &mut newest);
    let pdop = fresh_field(state.pdop, now, stale_after, precedence, &mut newest);
    let hdop = fresh_field(state.hdop, now, stale_after, precedence, &mut newest);
    let vdop = fresh_field(state.vdop, now, stale_after, precedence, &mut newest);
    let tdop = fresh_field(state.tdop, now, stale_after, precedence, &mut newest);
    let (provenance, _) = newest?;
    Some(Fact {
        value: Dop {
            gdop,
            pdop,
            hdop,
            vdop,
            tdop,
        },
        provenance,
    })
}

fn fresh_accuracy(
    state: &Option<MergedAccuracy>,
    now: u64,
    stale_after: Option<u64>,
    precedence: Precedence,
) -> Option<Fact<Accuracy>> {
    let state = state.as_ref()?;
    let mut newest = None;
    let horizontal_m = fresh_field(
        state.horizontal_m,
        now,
        stale_after,
        precedence,
        &mut newest,
    );
    let vertical_m = fresh_field(state.vertical_m, now, stale_after, precedence, &mut newest);
    let (provenance, _) = newest?;
    Some(Fact {
        value: Accuracy {
            horizontal_m,
            vertical_m,
        },
        provenance,
    })
}

fn provenance(
    origin: Origin,
    observed_at: u64,
    protocol_time: Option<NormalizedTime>,
) -> Provenance {
    Provenance {
        source: origin.source(),
        origin,
        observed_at,
        protocol_time,
    }
}

fn finite(value: Option<f64>) -> Option<f64> {
    value.filter(|value| value.is_finite())
}

fn finite_non_negative(value: Option<f64>) -> Option<f64> {
    value.filter(|value| value.is_finite() && *value >= 0.0)
}

fn finite_course(value: Option<f64>) -> Option<f64> {
    value.filter(|value| value.is_finite() && (0.0..=360.0).contains(value))
}

/// Returns the larger of two optional finite non-negative values.
fn max_finite_non_negative(first: Option<f64>, second: Option<f64>) -> Option<f64> {
    match (first, second) {
        (Some(first), Some(second)) => Some(if first >= second { first } else { second }),
        (Some(value), None) | (None, Some(value)) => Some(value),
        (None, None) => None,
    }
}

fn mm_to_m(value: i32) -> f64 {
    f64::from(value) / 1000.0
}

fn u32_mm_to_m(value: u32) -> f64 {
    f64::from(value) / 1000.0
}

fn cm_to_m(value: i32) -> f64 {
    f64::from(value) / 100.0
}

fn u32_cm_to_m(value: u32) -> f64 {
    f64::from(value) / 100.0
}

/// Returns whether a normalized fix mode provides a position/velocity solution.
fn fix_mode_has_solution(fix_mode: FixMode) -> bool {
    !matches!(fix_mode, FixMode::NoFix | FixMode::TimeOnly)
}

fn fix_from_quality(quality: FixQuality) -> FixMode {
    match quality {
        FixQuality::NoFix => FixMode::NoFix,
        FixQuality::Gps => FixMode::Autonomous,
        FixQuality::Differential => FixMode::Differential,
        FixQuality::Rtk => FixMode::RtkFixed,
        FixQuality::FloatRtk => FixMode::RtkFloat,
        FixQuality::Estimated => FixMode::Estimated,
        FixQuality::Manual => FixMode::Manual,
        FixQuality::Simulation => FixMode::Simulation,
        _ => FixMode::Unknown,
    }
}

fn fix_from_mode_indicator(mode: ModeIndicator) -> FixMode {
    match mode {
        ModeIndicator::Autonomous => FixMode::Autonomous,
        ModeIndicator::Differential => FixMode::Differential,
        ModeIndicator::Estimated => FixMode::Estimated,
        ModeIndicator::RtkFloat => FixMode::RtkFloat,
        ModeIndicator::Manual => FixMode::Manual,
        ModeIndicator::NotValid => FixMode::NoFix,
        ModeIndicator::Precise => FixMode::Precise,
        ModeIndicator::RtkInteger => FixMode::RtkFixed,
        ModeIndicator::Simulator => FixMode::Simulation,
        _ => FixMode::Unknown,
    }
}

fn fix_from_status(status: FixStatus, mode: Option<ModeIndicator>) -> FixMode {
    match status {
        FixStatus::Valid => mode.map_or(FixMode::Autonomous, fix_from_mode_indicator),
        _ => FixMode::NoFix,
    }
}

fn fix_from_gns_modes(modes: &[ModeIndicator]) -> FixMode {
    modes
        .first()
        .map_or(FixMode::Unknown, |mode| fix_from_mode_indicator(*mode))
}

fn fix_from_pubx(status: PubxNavStatus) -> FixMode {
    match status {
        PubxNavStatus::NoFix => FixMode::NoFix,
        PubxNavStatus::DeadReckoningOnly => FixMode::DeadReckoning,
        PubxNavStatus::Standalone2d | PubxNavStatus::Standalone3d => FixMode::Autonomous,
        PubxNavStatus::Differential2d | PubxNavStatus::Differential3d => FixMode::Differential,
        PubxNavStatus::CombinedDeadReckoning => FixMode::CombinedDeadReckoning,
        PubxNavStatus::TimeOnly => FixMode::TimeOnly,
        _ => FixMode::Unknown,
    }
}

fn fix_from_ubx(fix_type: UbxFixType, flags: u8, carrier_solution_bits: bool) -> FixMode {
    match fix_type {
        UbxFixType::NoFix => FixMode::NoFix,
        UbxFixType::DeadReckoningOnly => FixMode::DeadReckoning,
        UbxFixType::GnssDeadReckoning => FixMode::CombinedDeadReckoning,
        UbxFixType::TimeOnly => FixMode::TimeOnly,
        UbxFixType::TwoD | UbxFixType::ThreeD => {
            let fix_ok = flags & 0x01 != 0;
            if !fix_ok {
                return FixMode::NoFix;
            }
            let differential = flags & 0x02 != 0;
            if carrier_solution_bits {
                // Shifting a u8 by 6 is always in range; the fallback zero is
                // only for the lint's checked-shift API.
                let carrier = flags.checked_shr(6).unwrap_or(0) & 0x03;
                match carrier {
                    2 => FixMode::RtkFixed,
                    1 => FixMode::RtkFloat,
                    _ if differential => FixMode::Differential,
                    _ => FixMode::Autonomous,
                }
            } else if differential {
                FixMode::Differential
            } else {
                FixMode::Autonomous
            }
        }
        _ => FixMode::Unknown,
    }
}

struct UbxPositionFix {
    latitude_deg: f64,
    longitude_deg: f64,
    height_mm: i32,
    height_msl_mm: i32,
    h_acc_mm: u32,
    v_acc_mm: u32,
}

struct UbxUtcFields {
    date_valid: bool,
    time_valid: bool,
    year: u16,
    month: u8,
    day: u8,
    hour: u8,
    minute: u8,
    second: u8,
    nano_ns: i32,
}

fn normalized_from_ubx_fields(
    fields: UbxUtcFields,
    leap_seconds: u8,
) -> (Option<NormalizedTime>, Option<UtcTime>) {
    let UbxUtcFields {
        date_valid,
        time_valid,
        year,
        month,
        day,
        hour,
        minute,
        second,
        nano_ns,
    } = fields;
    if !time_valid {
        return (None, None);
    }
    if date_valid
        && let (Ok(date), Ok(time)) = (
            UtcDate::new(year, month, day),
            UtcTime::new(hour, minute, second, 0),
        )
        && let Ok(normalized) =
            NormalizedTime::from_utc_with_nano_offset(date, time, i64::from(nano_ns), leap_seconds)
    {
        return (Some(normalized), Some(normalized.utc_time()));
    }
    (None, normalized_time_of_day(hour, minute, second, nano_ns))
}

/// Normalizes a UBX time-of-day with a signed nanosecond fraction.
///
/// Fractions in `0..1e9` keep the wire second (including a leap second `60`).
/// Larger or negative fractions borrow or carry whole seconds and, because no
/// date is available, wrap modulo 24 hours. The full signed `i32` range is
/// normalized rather than rejected.
fn normalized_time_of_day(hour: u8, minute: u8, second: u8, nano_ns: i32) -> Option<UtcTime> {
    // Validate the base calendar-independent fields before arithmetic.
    UtcTime::new(hour, minute, second, 0).ok()?;
    if nano_ns >= 0
        && let Ok(nanoseconds) = u32::try_from(nano_ns)
        && let Ok(time) = UtcTime::new(hour, minute, second, nanoseconds)
    {
        return Some(time);
    }
    // The validated time components and an i32 fraction fit comfortably in
    // i64; checked operations make unexpected overflow return `None`.
    let offset_seconds = i64::from(nano_ns).checked_div_euclid(NANOS_PER_SECOND)?;
    let nanosecond = i64::from(nano_ns).checked_rem_euclid(NANOS_PER_SECOND)?;
    let base_seconds = i64::from(hour)
        .checked_mul(SECONDS_PER_HOUR)?
        .checked_add(i64::from(minute).checked_mul(SECONDS_PER_MINUTE)?)?
        .checked_add(i64::from(second))?;
    let total_seconds = base_seconds
        .checked_add(offset_seconds)?
        .checked_rem_euclid(SECONDS_PER_DAY)?;
    let hour = u8::try_from(total_seconds.checked_div(SECONDS_PER_HOUR)?).ok()?;
    let remainder = total_seconds.checked_rem(SECONDS_PER_HOUR)?;
    let minute = u8::try_from(remainder.checked_div(SECONDS_PER_MINUTE)?).ok()?;
    let second = u8::try_from(remainder.checked_rem(SECONDS_PER_MINUTE)?).ok()?;
    let nanosecond = u32::try_from(nanosecond).ok()?;
    UtcTime::new(hour, minute, second, nanosecond).ok()
}

#[cfg(test)]
mod tests {
    use super::{finite, finite_course, finite_non_negative};

    #[test]
    fn finite_helpers_reject_non_finite_and_out_of_range_values() {
        assert!(finite(Some(f64::NAN)).is_none());
        assert!(finite(Some(f64::INFINITY)).is_none());
        assert!(finite(Some(f64::NEG_INFINITY)).is_none());
        assert!(finite(Some(1.5)).is_some());
        assert!(finite(None).is_none());
        assert!(finite_non_negative(Some(-0.1)).is_none());
        assert!(finite_non_negative(Some(f64::NAN)).is_none());
        assert!(finite_non_negative(Some(0.0)).is_some());
        assert!(finite_course(Some(360.0)).is_some());
        assert!(finite_course(Some(360.1)).is_none());
        assert!(finite_course(Some(-0.1)).is_none());
        assert!(finite_course(Some(f64::NAN)).is_none());
    }
}
