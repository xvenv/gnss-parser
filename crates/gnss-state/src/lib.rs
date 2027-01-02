//! Optional aggregate GNSS state view layered on `gnss-parser`.
//!
//! `gnss-parser` is stateless and returns one decoded message per frame. This
//! crate merges selected NMEA 0183 (including u-blox PUBX) and UBX facts into
//! a current view with explicit source precedence, freshness, and UTC/GPS
//! time-base normalization. It also assembles multi-page NMEA GSV satellite
//! lists. Decoding and validation stay in `gnss-parser`; this crate never
//! parses bytes and never changes core decoding semantics.
//!
//! The crate is `#![no_std]` and uses `alloc` for owned snapshot satellite
//! and group lists. It has no `std`, I/O, clock, or global state. Callers
//! supply an explicit observation tick with every update and a current tick
//! when taking a snapshot.
//!
//! # Aggregated facts
//!
//! A [`StateSnapshot`] can contain:
//!
//! - absolute time ([`NormalizedTime`], UTC and GPS views) and UTC time of day;
//! - validated position;
//! - altitude (mean sea level, ellipsoid, geoid separation);
//! - ground and vertical velocity;
//! - dilution of precision (GDOP, PDOP, HDOP, VDOP, TDOP);
//! - horizontal and vertical accuracy;
//! - normalized fix mode;
//! - satellites used;
//! - assembled GSV satellites and per-group completeness;
//! - the latest UBX NAV-SAT satellite frame.
//!
//! Facts are updated from NMEA GGA, RMC, GLL, GNS, GSA, VTG, ZDA, GST, GBS,
//! PUBX,00, PUBX,04, and GSV, and from UBX NAV-PVT, HNR-PVT, NAV-POSLLH,
//! NAV-VELNED, NAV-DOP, NAV-TIMEGPS, NAV-TIMEUTC, and NAV-SAT. Other messages
//! are ignored. GST and GBS contribute accuracy (and time of day) only. NAV-SAT
//! is stored separately from GSV and replaces the previous frame wholesale.
//!
//! # Merge, freshness, and precedence
//!
//! For each fact group, if both the incoming and stored facts have normalized
//! protocol times, the newer instant is accepted and an older instant is
//! rejected regardless of the observation tick. Otherwise, or when the
//! protocol instants are equal, the larger `observed_at` tick wins, then the
//! higher configured [`Precedence`] (same-source ties replace). Altitude,
//! velocity, DOP, and accuracy merge field-wise: each field is compared
//! individually, provided fields replace stored fields, and absent fields keep
//! their previous values. Position, altitude, velocity, and accuracy are not
//! updated from a message whose normalized fix mode is [`FixMode::NoFix`] or
//! [`FixMode::TimeOnly`]; messages without a fix mode update their facts
//! directly.
//!
//! `StateConfig::stale_after_ticks` optionally limits the age of facts and GSV
//! pages included in `snapshot(now)`.
//!
//! # Time bases
//!
//! [`NormalizedTime`] holds both a UTC civil date/time and a GPS week and
//! time-of-week. Conversion uses the explicit GPS-minus-UTC offset in
//! [`StateConfig::leap_seconds`] (default 18 seconds, the value in use on
//! 1 January 2027) and a single offset rather than a historical leap-second
//! table. A civil value with `second == 60` has no single normalized instant
//! and is not used for the absolute time fact. Time-of-day facts are kept from
//! messages that carry a time even when no absolute date is usable; UBX signed
//! `nano_ns` fractions are normalized across the second boundary and, when the
//! date is unusable, modulo 24 hours for `time_of_day`.
//!
//! # GSV assembly
//!
//! GSV pages are grouped by `(talker, signal_id)`; each group keeps at most
//! nine pages (the NMEA maximum) and four satellites per page. A page replaces
//! its slot when its tick is not older than the stored page; a changed
//! `total_messages` resets the group. `snapshot(now)` reports per-group
//! completeness and lists satellites in deterministic order. The number of
//! groups is bounded by [`StateConfig::max_gsv_groups`].
//!
//! # Examples
//!
//! ```
//! use gnss_parser::decode_frame;
//! use gnss_state::{Aggregator, StateConfig};
//!
//! let mut state = Aggregator::new(StateConfig::default());
//! let gga = b"$GPGGA,092725.00,4717.11399,N,00833.91590,E,1,08,1.01,499.6,M,48.0,M,,0000*5B\r\n";
//! let rmc = b"$GPRMC,001031.00,A,4404.13993,N,12118.86023,W,0.146,,100117,,,A*65\r\n";
//! let page1 = b"$GPGSV,3,1,11,03,03,111,00,04,15,270,00,06,01,010,00,13,06,292,00*74\r\n";
//! let page2 = b"$GPGSV,3,2,11,14,25,170,00,16,57,208,39,18,67,296,40,19,40,246,00*74\r\n";
//! let page3 = b"$GPGSV,3,3,11,22,42,067,42,24,14,311,43,27,05,244,00,,,,*4D\r\n";
//!
//! state.update(&decode_frame(gga)?, 1);
//! state.update(&decode_frame(rmc)?, 2);
//! state.update(&decode_frame(page1)?, 3);
//! state.update(&decode_frame(page2)?, 4);
//! state.update(&decode_frame(page3)?, 5);
//!
//! let snapshot = state.snapshot(5);
//! assert!(snapshot.position.is_some());
//! assert!(snapshot.time.is_some());
//! let gsv = snapshot.gsv.ok_or("expected GSV assembly")?;
//! assert!(gsv.complete);
//! assert_eq!(gsv.satellites.len(), 11);
//! # Ok::<(), Box<dyn core::error::Error>>(())
//! ```

#![no_std]
#![forbid(unsafe_code)]

extern crate alloc;

mod aggregate;
mod config;
mod gsv;
mod model;
mod nav_sat;
mod time;

pub use aggregate::{Aggregator, StateSnapshot};
pub use config::{
    ConfigError, DEFAULT_LEAP_SECONDS, DEFAULT_MAX_GSV_GROUPS, DEFAULT_MAX_NAV_SAT_ENTRIES,
    Precedence, StateConfig,
};
pub use gsv::{GsvGroup, GsvSnapshot, Satellite};
pub use model::{
    Accuracy, Altitude, Dop, Fact, FixMode, Origin, Position, Provenance, Source, Velocity,
};
pub use nav_sat::{NavSatSatellite, NavSatSnapshot};
pub use time::{NormalizedTime, TimeError};
