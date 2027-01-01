//! Validated latitude and longitude values.
//!
//! A coordinate is stored as decimal degrees and can only be constructed
//! through a validating constructor, so a non-finite or out-of-range value
//! cannot reach a decoded message. Protocol-specific parsing (for example
//! NMEA degrees and minutes) converts to decimal degrees before constructing
//! these types.

use core::fmt;

/// Reason a coordinate value was rejected.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum CoordinateError {
    /// The value was NaN or infinite.
    NonFinite,
    /// The value was finite but outside the valid range for the coordinate.
    OutOfRange,
}

impl fmt::Display for CoordinateError {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        formatter.write_str(match self {
            Self::NonFinite => "coordinate is not finite",
            Self::OutOfRange => "coordinate is out of range",
        })
    }
}

impl core::error::Error for CoordinateError {}

/// A latitude in decimal degrees, in the inclusive range `-90.0..=90.0`.
///
/// Positive values are north of the equator and negative values are south.
/// The value is always finite.
#[derive(Debug, Clone, Copy, PartialEq, PartialOrd)]
pub struct Latitude(f64);

impl Latitude {
    /// Smallest accepted latitude in decimal degrees.
    pub const MIN_DEGREES: f64 = -90.0;
    /// Largest accepted latitude in decimal degrees.
    pub const MAX_DEGREES: f64 = 90.0;

    /// Validates `degrees` and returns a latitude.
    ///
    /// # Errors
    ///
    /// Returns [`CoordinateError::NonFinite`] for NaN or infinite values and
    /// [`CoordinateError::OutOfRange`] for values outside
    /// `-90.0..=90.0`.
    pub fn from_degrees(degrees: f64) -> Result<Self, CoordinateError> {
        validate(degrees, Self::MIN_DEGREES, Self::MAX_DEGREES).map(Self)
    }

    /// Returns the latitude in decimal degrees.
    #[must_use]
    pub const fn degrees(&self) -> f64 {
        self.0
    }
}

/// A longitude in decimal degrees, in the inclusive range `-180.0..=180.0`.
///
/// Positive values are east of the prime meridian and negative values are
/// west. The value is always finite.
#[derive(Debug, Clone, Copy, PartialEq, PartialOrd)]
pub struct Longitude(f64);

impl Longitude {
    /// Smallest accepted longitude in decimal degrees.
    pub const MIN_DEGREES: f64 = -180.0;
    /// Largest accepted longitude in decimal degrees.
    pub const MAX_DEGREES: f64 = 180.0;

    /// Validates `degrees` and returns a longitude.
    ///
    /// # Errors
    ///
    /// Returns [`CoordinateError::NonFinite`] for NaN or infinite values and
    /// [`CoordinateError::OutOfRange`] for values outside
    /// `-180.0..=180.0`.
    pub fn from_degrees(degrees: f64) -> Result<Self, CoordinateError> {
        validate(degrees, Self::MIN_DEGREES, Self::MAX_DEGREES).map(Self)
    }

    /// Returns the longitude in decimal degrees.
    #[must_use]
    pub const fn degrees(&self) -> f64 {
        self.0
    }
}

fn validate(degrees: f64, minimum: f64, maximum: f64) -> Result<f64, CoordinateError> {
    if !degrees.is_finite() {
        return Err(CoordinateError::NonFinite);
    }
    if degrees < minimum || degrees > maximum {
        return Err(CoordinateError::OutOfRange);
    }
    Ok(degrees)
}

#[cfg(test)]
mod tests {
    use super::{CoordinateError, Latitude, Longitude};
    use std::string::ToString;

    #[test]
    fn latitude_accepts_the_full_range() {
        assert_eq!(
            Latitude::from_degrees(-90.0).map(|v| v.degrees()),
            Ok(-90.0)
        );
        assert_eq!(Latitude::from_degrees(0.0).map(|v| v.degrees()), Ok(0.0));
        assert_eq!(Latitude::from_degrees(90.0).map(|v| v.degrees()), Ok(90.0));
        let value = 47.285_233_166_666_67;
        assert_eq!(
            Latitude::from_degrees(value).map(|v| v.degrees()),
            Ok(value)
        );
    }

    #[test]
    fn latitude_rejects_out_of_range_and_non_finite_values() {
        for value in [-90.000_1, 90.000_1, -180.0, 180.0] {
            assert_eq!(
                Latitude::from_degrees(value),
                Err(CoordinateError::OutOfRange)
            );
        }
        for value in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert_eq!(
                Latitude::from_degrees(value),
                Err(CoordinateError::NonFinite)
            );
        }
    }

    #[test]
    fn longitude_accepts_the_full_range() {
        assert_eq!(
            Longitude::from_degrees(-180.0).map(|v| v.degrees()),
            Ok(-180.0)
        );
        assert_eq!(Longitude::from_degrees(0.0).map(|v| v.degrees()), Ok(0.0));
        assert_eq!(
            Longitude::from_degrees(180.0).map(|v| v.degrees()),
            Ok(180.0)
        );
        let value = -121.314_328_5;
        assert_eq!(
            Longitude::from_degrees(value).map(|v| v.degrees()),
            Ok(value)
        );
    }

    #[test]
    fn longitude_rejects_out_of_range_and_non_finite_values() {
        for value in [-180.000_1, 180.000_1, -360.0, 360.0] {
            assert_eq!(
                Longitude::from_degrees(value),
                Err(CoordinateError::OutOfRange)
            );
        }
        for value in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert_eq!(
                Longitude::from_degrees(value),
                Err(CoordinateError::NonFinite)
            );
        }
    }

    #[test]
    fn coordinate_error_display_is_lowercase() {
        assert_eq!(
            CoordinateError::NonFinite.to_string(),
            "coordinate is not finite"
        );
        assert_eq!(
            CoordinateError::OutOfRange.to_string(),
            "coordinate is out of range"
        );
        let dynamic: &dyn core::error::Error = &CoordinateError::OutOfRange;
        assert!(dynamic.source().is_none());
    }
}
