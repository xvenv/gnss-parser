//! UTC civil date and time-of-day values.
//!
//! The parser is stateless and has no clock. These types are pure value types
//! validated at construction. They represent UTC civil values as carried by
//! the protocol; no timezone, leap-second table, or UTC-to-GPS conversion is
//! applied. The only calendar arithmetic is the Gregorian leap-year rule used
//! to validate a date.

use core::fmt;

/// Reason a date or time value was rejected.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum DateTimeError {
    /// The calendar date does not exist.
    InvalidDate,
    /// The clock value is outside its valid range.
    InvalidTime,
}

impl fmt::Display for DateTimeError {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        formatter.write_str(match self {
            Self::InvalidDate => "invalid calendar date",
            Self::InvalidTime => "invalid time of day",
        })
    }
}

impl core::error::Error for DateTimeError {}

/// A UTC calendar date in the proleptic Gregorian calendar.
///
/// Years are stored four-digit style in the range `1..=9999`. A two-digit
/// year is mapped through [`UtcDate::from_two_digit_year`], which applies the
/// GPS-era convention documented on that method.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct UtcDate {
    year: u16,
    month: u8,
    day: u8,
}

impl UtcDate {
    /// Smallest accepted year.
    pub const MIN_YEAR: u16 = 1;
    /// Largest accepted year.
    pub const MAX_YEAR: u16 = 9999;

    /// Validates a calendar date and returns it.
    ///
    /// # Errors
    ///
    /// Returns [`DateTimeError::InvalidDate`] when the year is outside
    /// `1..=9999`, the month is not `1..=12`, or the day is outside the number
    /// of days in that month, including the Gregorian leap-year rule.
    pub fn new(year: u16, month: u8, day: u8) -> Result<Self, DateTimeError> {
        if !(Self::MIN_YEAR..=Self::MAX_YEAR).contains(&year) {
            return Err(DateTimeError::InvalidDate);
        }
        let days = days_in_month(year, month);
        if day == 0 || day > days {
            return Err(DateTimeError::InvalidDate);
        }
        Ok(Self { year, month, day })
    }

    /// Maps a two-digit year to a four-digit year and validates the date.
    ///
    /// Two-digit years `00..=79` map to `2000..=2079`, and `80..=99` map to
    /// `1980..=1999`. This is the common GPS-era window: a value is the number
    /// of years since 1980 within a 100-year span. The mapping is documented
    /// rather than configurable because the wire format carries no century.
    ///
    /// # Errors
    ///
    /// Returns [`DateTimeError::InvalidDate`] when `year` exceeds 99 or the
    /// resulting calendar date does not exist.
    pub fn from_two_digit_year(year: u8, month: u8, day: u8) -> Result<Self, DateTimeError> {
        let full_year = match year {
            0..=79 => 2000u16.saturating_add(u16::from(year)),
            80..=99 => 1900u16.saturating_add(u16::from(year)),
            _ => return Err(DateTimeError::InvalidDate),
        };
        Self::new(full_year, month, day)
    }

    /// Returns the four-digit year.
    #[must_use]
    pub const fn year(&self) -> u16 {
        self.year
    }

    /// Returns the month, `1..=12`.
    #[must_use]
    pub const fn month(&self) -> u8 {
        self.month
    }

    /// Returns the day of the month, `1..=31`.
    #[must_use]
    pub const fn day(&self) -> u8 {
        self.day
    }
}

/// A UTC time of day with nanosecond precision.
///
/// `second` may be `60` to represent a leap second; the parser does not
/// normalize it and performs no leap-second conversion. Fractional seconds
/// beyond nine digits are rejected at the parsing boundary because they cannot
/// be represented.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct UtcTime {
    hour: u8,
    minute: u8,
    second: u8,
    nanosecond: u32,
}

impl UtcTime {
    /// Largest representable nanosecond value.
    pub const MAX_NANOSECOND: u32 = 999_999_999;

    /// Validates a UTC time of day and returns it.
    ///
    /// # Errors
    ///
    /// Returns [`DateTimeError::InvalidTime`] when the hour is greater than
    /// 23, the minute is greater than 59, the second is greater than 60, or
    /// the nanosecond is greater than 999,999,999.
    pub fn new(hour: u8, minute: u8, second: u8, nanosecond: u32) -> Result<Self, DateTimeError> {
        if hour > 23 || minute > 59 || second > 60 || nanosecond > Self::MAX_NANOSECOND {
            return Err(DateTimeError::InvalidTime);
        }
        Ok(Self {
            hour,
            minute,
            second,
            nanosecond,
        })
    }

    /// Returns the hour, `0..=23`.
    #[must_use]
    pub const fn hour(&self) -> u8 {
        self.hour
    }

    /// Returns the minute, `0..=59`.
    #[must_use]
    pub const fn minute(&self) -> u8 {
        self.minute
    }

    /// Returns the second, `0..=60`.
    #[must_use]
    pub const fn second(&self) -> u8 {
        self.second
    }

    /// Returns the nanosecond within the second, `0..=999_999_999`.
    #[must_use]
    pub const fn nanosecond(&self) -> u32 {
        self.nanosecond
    }
}

fn is_leap_year(year: u16) -> bool {
    let divisible_by_4 = year.checked_rem(4) == Some(0);
    let divisible_by_100 = year.checked_rem(100) == Some(0);
    let divisible_by_400 = year.checked_rem(400) == Some(0);
    (divisible_by_4 && !divisible_by_100) || divisible_by_400
}

fn days_in_month(year: u16, month: u8) -> u8 {
    match month {
        1 | 3 | 5 | 7 | 8 | 10 | 12 => 31,
        4 | 6 | 9 | 11 => 30,
        2 if is_leap_year(year) => 29,
        2 => 28,
        _ => 0,
    }
}

#[cfg(test)]
mod tests {
    use super::{DateTimeError, UtcDate, UtcTime};
    use std::string::ToString;

    #[test]
    fn date_accepts_valid_calendar_dates() {
        assert_eq!(
            UtcDate::new(2024, 2, 29).map(|d| (d.year(), d.month(), d.day())),
            Ok((2024, 2, 29))
        );
        assert_eq!(
            UtcDate::new(2000, 2, 29).map(|d| d.day()),
            Ok(29),
            "2000 is a leap year"
        );
        assert_eq!(UtcDate::new(2023, 12, 31).map(|d| d.day()), Ok(31));
        assert_eq!(UtcDate::new(1, 1, 1).map(|d| d.year()), Ok(1));
        assert_eq!(UtcDate::new(9999, 12, 31).map(|d| d.year()), Ok(9999));
    }

    #[test]
    fn date_rejects_invalid_calendar_dates() {
        for (year, month, day) in [
            (0, 1, 1),
            (2023, 0, 1),
            (2023, 13, 1),
            (2023, 2, 29),
            (1900, 2, 29),
            (2023, 4, 31),
            (2023, 1, 0),
            (2023, 1, 32),
            (10000, 1, 1),
        ] {
            assert_eq!(
                UtcDate::new(year, month, day),
                Err(DateTimeError::InvalidDate),
                "year={year} month={month} day={day}"
            );
        }
    }

    #[test]
    fn two_digit_year_uses_the_1980_to_2079_window() {
        assert_eq!(
            UtcDate::from_two_digit_year(80, 1, 1).map(|d| d.year()),
            Ok(1980)
        );
        assert_eq!(
            UtcDate::from_two_digit_year(99, 12, 31).map(|d| d.year()),
            Ok(1999)
        );
        assert_eq!(
            UtcDate::from_two_digit_year(0, 1, 1).map(|d| d.year()),
            Ok(2000)
        );
        assert_eq!(
            UtcDate::from_two_digit_year(79, 12, 31).map(|d| d.year()),
            Ok(2079)
        );
        assert_eq!(
            UtcDate::from_two_digit_year(100, 1, 1),
            Err(DateTimeError::InvalidDate)
        );
        assert_eq!(
            UtcDate::from_two_digit_year(4, 2, 29).map(|d| d.year()),
            Ok(2004)
        );
    }

    #[test]
    fn time_accepts_boundaries_and_a_leap_second() {
        assert_eq!(
            UtcTime::new(0, 0, 0, 0).map(|t| (t.hour(), t.minute(), t.second(), t.nanosecond())),
            Ok((0, 0, 0, 0))
        );
        assert_eq!(
            UtcTime::new(23, 59, 60, 999_999_999).map(|t| t.second()),
            Ok(60)
        );
        assert_eq!(
            UtcTime::new(12, 34, 56, 789_000_000).map(|t| t.nanosecond()),
            Ok(789_000_000)
        );
    }

    #[test]
    fn time_rejects_out_of_range_values() {
        for (hour, minute, second, nanosecond) in [
            (24, 0, 0, 0),
            (0, 60, 0, 0),
            (0, 0, 61, 0),
            (0, 0, 0, 1_000_000_000),
        ] {
            assert_eq!(
                UtcTime::new(hour, minute, second, nanosecond),
                Err(DateTimeError::InvalidTime)
            );
        }
    }

    #[test]
    fn datetime_error_display_and_error_trait() {
        assert_eq!(
            DateTimeError::InvalidDate.to_string(),
            "invalid calendar date"
        );
        assert_eq!(
            DateTimeError::InvalidTime.to_string(),
            "invalid time of day"
        );
        let dynamic: &dyn core::error::Error = &DateTimeError::InvalidDate;
        assert!(dynamic.source().is_none());
    }

    #[test]
    fn date_and_time_are_send_sync_and_copy() {
        fn assert_traits<T: Send + Sync + Copy>() {}
        assert_traits::<UtcDate>();
        assert_traits::<UtcTime>();
    }
}
