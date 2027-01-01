//! Normalized UTC and GPS time.
//!
//! The parser exposes UTC civil date/time as input data; UBX messages also
//! carry GPS week/time-of-week and, for some messages, UTC fields. This module
//! defines one value that holds both views of the same instant, converted with
//! an explicit GPS-minus-UTC offset.

use core::fmt;

use gnss_parser::{UtcDate, UtcTime};

/// Seconds in one day.
pub(crate) const SECONDS_PER_DAY: i64 = 86_400;
/// Seconds in one GPS week.
const SECONDS_PER_WEEK: i64 = 604_800;
/// Seconds in one hour.
pub(crate) const SECONDS_PER_HOUR: i64 = 3_600;
/// Seconds in one minute.
pub(crate) const SECONDS_PER_MINUTE: i64 = 60;
/// GPS week nanoseconds: `604_800 * 1_000_000_000`.
const TOW_NS_LIMIT: u64 = 604_800_000_000_000;
/// Nanoseconds in one second, signed form.
pub(crate) const NANOS_PER_SECOND: i64 = 1_000_000_000;
/// Nanoseconds in one second, unsigned form.
const NANOS_PER_SECOND_U64: u64 = 1_000_000_000;
/// Seconds between 1970-01-01T00:00:00 UTC and the GPS epoch
/// 1980-01-06T00:00:00 UTC.
const GPS_EPOCH_UNIX_SECONDS: i64 = 315_964_800;

/// Reason a time value could not be normalized.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum TimeError {
    /// The date, GPS week, time of week, or converted instant is outside the
    /// representable range.
    OutOfRange,
    /// A civil value with `second == 60` cannot be mapped to one UTC/GPS
    /// instant because the layer has no leap-second table.
    LeapSecond,
}

impl fmt::Display for TimeError {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        formatter.write_str(match self {
            Self::OutOfRange => "time is outside the representable UTC/GPS range",
            Self::LeapSecond => "a leap-second civil value has no single normalized instant",
        })
    }
}

impl core::error::Error for TimeError {}

/// One instant represented in both UTC and GPS time bases.
///
/// UTC is stored as a validated civil date and time-of-day with nanoseconds;
/// GPS is stored as a week number and nanoseconds of week. The two views are
/// always produced together from the configured GPS-minus-UTC offset. Within
/// one configured offset, ordering is chronological. The derived comparison
/// also includes the GPS fields, so values built with different offsets for
/// the same UTC civil time are not equal and compare by their GPS fields.
///
/// The conversion uses a single leap-second offset, not a historical table.
/// The offset is explicit in [`StateConfig`](crate::StateConfig) and defaults
/// to 18 seconds (the value in use on 1 January 2027).
///
/// # Examples
///
/// ```
/// use gnss_parser::{UtcDate, UtcTime};
/// use gnss_state::NormalizedTime;
///
/// let date = UtcDate::new(2027, 1, 1)?;
/// let time = UtcTime::new(0, 0, 0, 0)?;
/// let instant = NormalizedTime::from_utc(date, time, 18)?;
/// assert_eq!(instant.gps_week(), 2451);
/// assert_eq!(instant.gps_tow_ms(), 432_018_000);
/// assert_eq!((instant.utc_date().year(), instant.utc_time().hour()), (2027, 0));
/// # Ok::<(), Box<dyn core::error::Error>>(())
/// ```
///
/// The reverse conversion yields the same civil date and time:
///
/// ```
/// use gnss_state::NormalizedTime;
///
/// let instant = NormalizedTime::from_gps(2451, 432_018_000_000_000, 18)?;
/// assert_eq!(instant.utc_date().year(), 2027);
/// assert_eq!((instant.utc_date().month(), instant.utc_date().day()), (1, 1));
/// assert_eq!((instant.utc_time().hour(), instant.utc_time().minute()), (0, 0));
/// # Ok::<(), Box<dyn core::error::Error>>(())
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[non_exhaustive]
pub struct NormalizedTime {
    utc_date: UtcDate,
    utc_time: UtcTime,
    gps_week: u32,
    gps_tow_ns: u64,
}

impl NormalizedTime {
    /// Converts a UTC civil date and time to a normalized UTC/GPS instant.
    ///
    /// `leap_seconds` is GPS minus UTC in seconds. The UTC date may be any
    /// validated `UtcDate`; the computed GPS time must not be negative. With
    /// a positive offset, UTC civil values up to `leap_seconds` before the GPS
    /// epoch therefore map into GPS week 0. A civil value with `second == 60`
    /// is rejected with [`TimeError::LeapSecond`].
    ///
    /// # Errors
    ///
    /// Returns [`TimeError::OutOfRange`] when the computed GPS time is
    /// negative, when the GPS week does not fit in `u32`, or when the
    /// converted date is outside the `UtcDate` range; returns
    /// [`TimeError::LeapSecond`] for `second == 60`.
    pub fn from_utc(date: UtcDate, time: UtcTime, leap_seconds: u8) -> Result<Self, TimeError> {
        Self::from_utc_with_nano_offset(date, time, 0, leap_seconds)
    }

    /// Converts a UTC civil date and time with a signed nanosecond offset.
    ///
    /// UBX UTC fields carry an integer second plus a signed nanosecond
    /// fraction (nominally `-1e9..1e9`; the full signed `i32` range is
    /// normalized). Offsets crossing a second boundary are normalized and
    /// validated against the representable date range.
    pub(crate) fn from_utc_with_nano_offset(
        date: UtcDate,
        time: UtcTime,
        nano_offset_ns: i64,
        leap_seconds: u8,
    ) -> Result<Self, TimeError> {
        if time.second() == 60 {
            return Err(TimeError::LeapSecond);
        }
        let base_seconds = utc_seconds(date, time)?;
        let total_nanoseconds = i64::from(time.nanosecond())
            .checked_add(nano_offset_ns)
            .ok_or(TimeError::OutOfRange)?;
        let extra_seconds = total_nanoseconds
            .checked_div_euclid(NANOS_PER_SECOND)
            .ok_or(TimeError::OutOfRange)?;
        let nanosecond = total_nanoseconds
            .checked_rem_euclid(NANOS_PER_SECOND)
            .ok_or(TimeError::OutOfRange)?;
        let utc_seconds = base_seconds
            .checked_add(extra_seconds)
            .ok_or(TimeError::OutOfRange)?;
        let nanosecond = u32::try_from(nanosecond).map_err(|_| TimeError::OutOfRange)?;
        Self::from_unix_seconds(utc_seconds, nanosecond, leap_seconds)
    }

    /// Converts a GPS week and nanosecond time-of-week to a normalized instant.
    ///
    /// `leap_seconds` is GPS minus UTC in seconds. `tow_ns` must be less than
    /// one week (`604_800_000_000_000`). The resulting UTC date must be in the
    /// `UtcDate` range; with a positive offset the UTC result can fall before
    /// the GPS epoch (week 0, TOW 0, offset 18 gives
    /// 1980-01-05T23:59:42 UTC).
    ///
    /// # Errors
    ///
    /// Returns [`TimeError::OutOfRange`] when `tow_ns` is not within one week,
    /// when the converted UTC date is outside the `UtcDate` range, or when an
    /// intermediate conversion overflows.
    pub fn from_gps(week: u32, tow_ns: u64, leap_seconds: u8) -> Result<Self, TimeError> {
        if tow_ns >= TOW_NS_LIMIT {
            return Err(TimeError::OutOfRange);
        }
        // The divisor is a nonzero constant, so both checked operations always
        // return a value; zero is unreachable.
        let tow_seconds = tow_ns.checked_div(NANOS_PER_SECOND_U64).unwrap_or(0);
        let nanosecond = u32::try_from(tow_ns.checked_rem(NANOS_PER_SECOND_U64).unwrap_or(0))
            .map_err(|_| TimeError::OutOfRange)?;
        let week_seconds = i64::from(week)
            .checked_mul(SECONDS_PER_WEEK)
            .ok_or(TimeError::OutOfRange)?;
        let tow_seconds = i64::try_from(tow_seconds).map_err(|_| TimeError::OutOfRange)?;
        let gps_seconds = week_seconds
            .checked_add(tow_seconds)
            .ok_or(TimeError::OutOfRange)?;
        let utc_seconds = gps_seconds
            .checked_add(GPS_EPOCH_UNIX_SECONDS)
            .and_then(|value| value.checked_sub(i64::from(leap_seconds)))
            .ok_or(TimeError::OutOfRange)?;
        let (utc_date, utc_time) = civil_from_unix_seconds(utc_seconds, nanosecond)?;
        Ok(Self {
            utc_date,
            utc_time,
            gps_week: week,
            gps_tow_ns: tow_ns,
        })
    }

    fn from_unix_seconds(
        utc_seconds: i64,
        nanosecond: u32,
        leap_seconds: u8,
    ) -> Result<Self, TimeError> {
        let (utc_date, utc_time) = civil_from_unix_seconds(utc_seconds, nanosecond)?;
        let gps_seconds = utc_seconds
            .checked_sub(GPS_EPOCH_UNIX_SECONDS)
            .and_then(|value| value.checked_add(i64::from(leap_seconds)))
            .ok_or(TimeError::OutOfRange)?;
        if gps_seconds < 0 {
            return Err(TimeError::OutOfRange);
        }
        let gps_week = gps_seconds
            .checked_div_euclid(SECONDS_PER_WEEK)
            .ok_or(TimeError::OutOfRange)?;
        let tow_seconds = gps_seconds
            .checked_rem_euclid(SECONDS_PER_WEEK)
            .ok_or(TimeError::OutOfRange)?;
        let gps_week = u32::try_from(gps_week).map_err(|_| TimeError::OutOfRange)?;
        let tow_seconds = u64::try_from(tow_seconds).map_err(|_| TimeError::OutOfRange)?;
        let gps_tow_ns = tow_seconds
            .checked_mul(NANOS_PER_SECOND_U64)
            .and_then(|value| value.checked_add(u64::from(nanosecond)))
            .ok_or(TimeError::OutOfRange)?;
        Ok(Self {
            utc_date,
            utc_time,
            gps_week,
            gps_tow_ns,
        })
    }

    /// Returns the UTC civil date.
    #[must_use]
    pub const fn utc_date(&self) -> UtcDate {
        self.utc_date
    }

    /// Returns the UTC time of day, including nanoseconds.
    #[must_use]
    pub const fn utc_time(&self) -> UtcTime {
        self.utc_time
    }

    /// Returns the GPS week number.
    #[must_use]
    pub const fn gps_week(&self) -> u32 {
        self.gps_week
    }

    /// Returns the GPS time of week in nanoseconds.
    #[must_use]
    pub const fn gps_tow_ns(&self) -> u64 {
        self.gps_tow_ns
    }

    /// Returns the GPS time of week in whole milliseconds, truncated toward
    /// zero.
    #[must_use]
    pub fn gps_tow_ms(&self) -> u64 {
        // The divisor is a nonzero constant, so checked_div always returns
        // Some; the fallback keeps the method total without an unwrap.
        self.gps_tow_ns.checked_div(1_000_000).unwrap_or(0)
    }
}

/// Returns seconds since the Unix epoch for a validated UTC date and time.
fn utc_seconds(date: UtcDate, time: UtcTime) -> Result<i64, TimeError> {
    if time.second() == 60 {
        return Err(TimeError::LeapSecond);
    }
    let days = days_from_civil(
        i64::from(date.year()),
        i64::from(date.month()),
        i64::from(date.day()),
    );
    // The validated time-of-day components give a sum below 86_400, so these
    // wrapping operations are exact and only satisfy the arithmetic lint.
    let seconds_of_day = i64::from(time.hour())
        .wrapping_mul(SECONDS_PER_HOUR)
        .wrapping_add(i64::from(time.minute()).wrapping_mul(SECONDS_PER_MINUTE))
        .wrapping_add(i64::from(time.second()));
    days.checked_mul(SECONDS_PER_DAY)
        .and_then(|value| value.checked_add(seconds_of_day))
        .ok_or(TimeError::OutOfRange)
}

/// Converts seconds since the Unix epoch plus nanoseconds to UTC civil values.
fn civil_from_unix_seconds(seconds: i64, nanosecond: u32) -> Result<(UtcDate, UtcTime), TimeError> {
    let days = seconds
        .checked_div_euclid(SECONDS_PER_DAY)
        .ok_or(TimeError::OutOfRange)?;
    let second_of_day = seconds
        .checked_rem_euclid(SECONDS_PER_DAY)
        .ok_or(TimeError::OutOfRange)?;
    let (year, month, day) = civil_from_days(days)?;
    let hour = second_of_day
        .checked_div(SECONDS_PER_HOUR)
        .and_then(|value| u8::try_from(value).ok())
        .ok_or(TimeError::OutOfRange)?;
    let remainder = second_of_day
        .checked_rem(SECONDS_PER_HOUR)
        .ok_or(TimeError::OutOfRange)?;
    let minute = remainder
        .checked_div(SECONDS_PER_MINUTE)
        .and_then(|value| u8::try_from(value).ok())
        .ok_or(TimeError::OutOfRange)?;
    let second = remainder
        .checked_rem(SECONDS_PER_MINUTE)
        .and_then(|value| u8::try_from(value).ok())
        .ok_or(TimeError::OutOfRange)?;
    let date = UtcDate::new(year, month, day).map_err(|_| TimeError::OutOfRange)?;
    let time = UtcTime::new(hour, minute, second, nanosecond).map_err(|_| TimeError::OutOfRange)?;
    Ok((date, time))
}

/// Days since 1970-01-01 for a validated proleptic Gregorian date.
///
/// `year` is `1..=9999`, `month` is `1..=12`, and `day` is valid for the
/// month. Every intermediate value in Howard Hinnant's civil-date algorithm
/// fits in `i64` for those inputs, so wrapping operations are exact; division
/// uses `checked_div` with a nonzero constant divisor.
fn days_from_civil(year: i64, month: i64, day: i64) -> i64 {
    let y = if month <= 2 {
        year.wrapping_sub(1)
    } else {
        year
    };
    let era = if y >= 0 { y } else { y.wrapping_sub(399) }
        .checked_div(400)
        .unwrap_or(0);
    let yoe = y.wrapping_sub(era.wrapping_mul(400));
    let mp = if month > 2 {
        month.wrapping_sub(3)
    } else {
        month.wrapping_add(9)
    };
    let doy = mp
        .wrapping_mul(153)
        .wrapping_add(2)
        .checked_div(5)
        .unwrap_or(0)
        .wrapping_add(day)
        .wrapping_sub(1);
    let doe = yoe
        .wrapping_mul(365)
        .wrapping_add(yoe.checked_div(4).unwrap_or(0))
        .wrapping_sub(yoe.checked_div(100).unwrap_or(0))
        .wrapping_add(doy);
    era.wrapping_mul(146_097)
        .wrapping_add(doe)
        .wrapping_sub(719_468)
}

/// Civil year, month, and day for days since 1970-01-01.
///
/// The inverse of [`days_from_civil`], with the same bounded-range wrapping
/// argument. The resulting date is validated with `UtcDate::new`.
fn civil_from_days(days: i64) -> Result<(u16, u8, u8), TimeError> {
    let z = days.wrapping_add(719_468);
    let era = if z >= 0 { z } else { z.wrapping_sub(146_096) }
        .checked_div(146_097)
        .unwrap_or(0);
    let doe = z.wrapping_sub(era.wrapping_mul(146_097));
    let yoe = doe
        .wrapping_sub(doe.checked_div(1_460).unwrap_or(0))
        .wrapping_add(doe.checked_div(36_524).unwrap_or(0))
        .wrapping_sub(doe.checked_div(146_096).unwrap_or(0))
        .checked_div(365)
        .unwrap_or(0);
    let year = yoe.wrapping_add(era.wrapping_mul(400));
    let doy = doe.wrapping_sub(
        yoe.wrapping_mul(365)
            .wrapping_add(yoe.checked_div(4).unwrap_or(0))
            .wrapping_sub(yoe.checked_div(100).unwrap_or(0)),
    );
    let mp = doy
        .wrapping_mul(5)
        .wrapping_add(2)
        .checked_div(153)
        .unwrap_or(0);
    let day = doy
        .wrapping_sub(
            mp.wrapping_mul(153)
                .wrapping_add(2)
                .checked_div(5)
                .unwrap_or(0),
        )
        .wrapping_add(1);
    let month = if mp < 10 {
        mp.wrapping_add(3)
    } else {
        mp.wrapping_sub(9)
    };
    let year = year.wrapping_add(if month <= 2 { 1 } else { 0 });
    if !(1..=9_999).contains(&year) {
        return Err(TimeError::OutOfRange);
    }
    let year = u16::try_from(year).map_err(|_| TimeError::OutOfRange)?;
    let month = u8::try_from(month).map_err(|_| TimeError::OutOfRange)?;
    let day = u8::try_from(day).map_err(|_| TimeError::OutOfRange)?;
    UtcDate::new(year, month, day).map_err(|_| TimeError::OutOfRange)?;
    Ok((year, month, day))
}

#[cfg(test)]
mod tests {
    use super::{TimeError, civil_from_days, days_from_civil};
    use gnss_parser::{UtcDate, UtcTime};

    #[test]
    fn civil_day_conversion_handles_epoch_and_boundaries() {
        assert_eq!(days_from_civil(1970, 1, 1), 0);
        assert_eq!(days_from_civil(1980, 1, 6), 3_657);
        assert_eq!(days_from_civil(2000, 2, 29), 11_016);
        assert_eq!(days_from_civil(2024, 2, 29), 19_782);
        assert_eq!(days_from_civil(1900, 3, 1), -25_508);
        assert_eq!(days_from_civil(2100, 3, 1), 47_541);
        assert_eq!(civil_from_days(-719_162), Ok((1, 1, 1)));
        assert_eq!(civil_from_days(2_932_896), Ok((9999, 12, 31)));
        for days in [
            -719_162i64,
            -1,
            0,
            1,
            3_657,
            10_957,
            11_016,
            19_782,
            2_932_896,
        ] {
            assert!(civil_from_days(days).is_ok());
            if let Ok((year, month, day)) = civil_from_days(days) {
                assert_eq!(
                    days_from_civil(i64::from(year), i64::from(month), i64::from(day)),
                    days
                );
            }
        }
    }

    #[test]
    fn day_conversion_rejects_dates_outside_the_utc_range() {
        assert_eq!(civil_from_days(-1_000_000), Err(TimeError::OutOfRange));
        assert_eq!(civil_from_days(4_000_000), Err(TimeError::OutOfRange));
    }

    #[test]
    fn leap_second_and_epoch_boundaries_are_reported() {
        let date = UtcDate::new(2027, 1, 1);
        let leap = UtcTime::new(23, 59, 60, 0);
        assert!(date.is_ok());
        assert!(leap.is_ok());
        if let (Ok(date), Ok(leap)) = (date, leap) {
            assert_eq!(
                super::NormalizedTime::from_utc(date, leap, 18),
                Err(TimeError::LeapSecond)
            );
        }
        if let (Ok(date), Ok(midnight)) = (UtcDate::new(1980, 1, 5), UtcTime::new(0, 0, 0, 0)) {
            assert_eq!(
                super::NormalizedTime::from_utc(date, midnight, 18),
                Err(TimeError::OutOfRange)
            );
        }
    }
}
