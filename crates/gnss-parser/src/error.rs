//! Typed parser and configuration errors.
//!
//! Errors are non-exhaustive and carry protocol context, never raw payload
//! contents. Framing failures, decoding failures, and limit validation share
//! this type so callers handle one event contract. Additional variants may be
//! added without breaking existing matches.

use core::fmt;

/// GNSS protocol family that produced an error.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum Protocol {
    /// NMEA 0183 sentence protocol.
    Nmea,
    /// u-blox UBX binary protocol.
    Ubx,
    /// RTCM 3.x binary protocol.
    Rtcm,
}

impl fmt::Display for Protocol {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        formatter.write_str(match self {
            Self::Nmea => "NMEA",
            Self::Ubx => "UBX",
            Self::Rtcm => "RTCM",
        })
    }
}

/// Configurable parser limit identified by a validation error.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum LimitKind {
    /// Maximum NMEA sentence length in bytes, including `$`, the optional
    /// checksum, and the terminator (`max_nmea_bytes`, minimum 82).
    MaxNmeaBytes,
    /// Maximum accepted UBX payload length in bytes (`max_ubx_payload`, at
    /// most the protocol maximum 65535).
    MaxUbxPayload,
    /// Maximum accepted RTCM frame length in bytes, including preamble,
    /// header, payload, and CRC-24Q (`max_rtcm_bytes`, `6..=1029`).
    MaxRtcmBytes,
    /// Resynchronization work-window budget in bytes
    /// (`max_resync_work_bytes`, at least 1). The budget bounds bytes examined
    /// between `ScanWorkExceeded` resets, not cumulative work.
    MaxResyncWorkBytes,
}

impl fmt::Display for LimitKind {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        formatter.write_str(match self {
            Self::MaxNmeaBytes => "max_nmea_bytes",
            Self::MaxUbxPayload => "max_ubx_payload",
            Self::MaxRtcmBytes => "max_rtcm_bytes",
            Self::MaxResyncWorkBytes => "max_resync_work_bytes",
        })
    }
}

/// A typed parser or configuration error.
///
/// The enum is `#[non_exhaustive]`; additional variants may be added. Error
/// values describe the defect and never include frame contents or other
/// received data beyond reported lengths and integrity values.
///
/// # Examples
///
/// ```
/// use gnss_parser::{Error, Protocol, decode_frame};
///
/// let bad = b"$GPGGA,092725.00,4717.11399,N,00833.91590,E,1,08,1.01,499.6,M,48.0,M,,0000*00\r\n";
/// let error = decode_frame(bad).err();
/// assert!(matches!(
///     error,
///     Some(Error::ChecksumMismatch {
///         protocol: Protocol::Nmea,
///         expected: 0x5B,
///         actual: 0x00,
///     })
/// ));
/// let error = error.ok_or("expected a checksum mismatch")?;
/// assert!(error.to_string().contains("NMEA"));
/// # Ok::<(), &'static str>(())
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum Error {
    /// A frame's integrity check did not match the value computed over the
    /// covered bytes.
    ChecksumMismatch {
        /// Protocol whose frame failed verification.
        protocol: Protocol,
        /// Check value computed from the covered bytes, interpreted as a
        /// big-endian integer and zero-extended to 32 bits.
        expected: u32,
        /// Check value carried by the frame, interpreted as a big-endian
        /// integer and zero-extended to 32 bits.
        actual: u32,
    },
    /// A required integrity check was absent from the frame.
    MissingChecksum {
        /// Protocol that requires the missing check.
        protocol: Protocol,
    },
    /// A frame or payload is larger than a configured limit.
    LimitExceeded {
        /// Limit that was exceeded.
        limit: LimitKind,
        /// Observed size in bytes, or the smallest size that violates the
        /// limit when the full frame was not available to measure.
        value: usize,
        /// Effective maximum in bytes. This is the configured limit, or a
        /// lower bound derived from the streaming buffer capacity when that
        /// capacity is smaller than the configured limit.
        maximum: usize,
    },
    /// A frame ended before its declared content was complete.
    Truncated {
        /// Protocol whose frame was truncated.
        protocol: Protocol,
        /// Bytes required to complete the frame or field. For a NMEA
        /// sentence that is missing its terminator this is the number of
        /// available bytes plus one, the minimum needed to terminate it. For
        /// a UBX frame this is the total frame length implied by the declared
        /// payload length, or eight bytes when the length field is not yet
        /// available. For an RTCM frame this is the total frame length
        /// implied by the declared payload length, or eight bytes (the
        /// shortest complete RTCM message) when the header is not yet
        /// available.
        needed: usize,
        /// Bytes available in the examined input.
        available: usize,
    },
    /// A frame header, length, or structural field is invalid.
    MalformedFrame {
        /// Protocol whose frame is malformed.
        protocol: Protocol,
        /// Byte offset within the examined frame where the defect was detected.
        /// For an RTCM frame, offset `1` reports nonzero reserved header bits
        /// in strict mode or a declared payload shorter than the 12-bit
        /// message number, and offset `end` reports trailing bytes after a
        /// complete frame.
        offset: usize,
    },
    /// Resynchronization work in the current window would exceed the
    /// configured work-window budget. The parser emits this error, drops the
    /// failed candidate's buffered span, and starts a new window; the budget
    /// is not a cumulative cap across a feed or stream.
    ScanWorkExceeded {
        /// Configured work-window budget in bytes
        /// (`Limits::max_resync_work_bytes`).
        budget: usize,
    },
    /// A sentence or frame address is empty, malformed, or the wrong length.
    InvalidAddress {
        /// Protocol whose address is invalid.
        protocol: Protocol,
        /// Byte offset within the examined frame where the defect was
        /// detected: `1` for an empty or wrongly sized address, otherwise the
        /// offset of the invalid character.
        offset: usize,
    },
    /// A binary payload's length does not match the documented layout of its
    /// message.
    LengthMismatch {
        /// Protocol whose payload length is wrong.
        protocol: Protocol,
        /// Required payload length in bytes. For a layout with more than one
        /// accepted size this is the nearest accepted size, preferring a
        /// larger size when the actual length is between accepted sizes and
        /// the largest accepted size when the actual length is too long. For
        /// a counted RTCM message the expected length is the exact length
        /// implied by the counters read so far, or the shortest valid payload
        /// when a counter cannot be read.
        expected: usize,
        /// Actual payload length in bytes.
        actual: usize,
    },
    /// A required field position is absent from a sentence.
    MissingField {
        /// Protocol whose sentence is missing a field.
        protocol: Protocol,
        /// One-based data field index in the sentence layout.
        field: usize,
    },
    /// A sentence carries a field beyond its documented layout.
    ExtraField {
        /// Protocol whose sentence carries an extra field.
        protocol: Protocol,
        /// One-based index of the first unexpected field.
        field: usize,
    },
    /// A field's text does not match the grammar required for that field.
    ///
    /// This also covers an empty value in a position where a value is
    /// required.
    MalformedField {
        /// Protocol whose field is malformed.
        protocol: Protocol,
        /// One-based data field index.
        field: usize,
    },
    /// A field's parsed value is outside the range allowed for that field.
    OutOfRange {
        /// Protocol whose field is out of range.
        protocol: Protocol,
        /// One-based data field index.
        field: usize,
    },
    /// A date or time field holds an invalid calendar or clock value.
    InvalidDateTime {
        /// Protocol whose date or time field is invalid.
        protocol: Protocol,
        /// One-based data field index.
        field: usize,
    },
    /// The input does not begin with a frame sync sequence of a protocol that
    /// this build decodes.
    UnknownProtocol {
        /// Byte offset of the first unrecognized byte.
        offset: usize,
    },
    /// A configured limit value is outside its accepted range.
    InvalidLimit {
        /// Limit that rejected the value.
        limit: LimitKind,
        /// Rejected value.
        value: usize,
        /// Smallest accepted value.
        minimum: usize,
        /// Largest accepted value, or `None` when only a minimum applies.
        maximum: Option<usize>,
    },
}

impl fmt::Display for Error {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::ChecksumMismatch {
                protocol,
                expected,
                actual,
            } => write!(
                formatter,
                "checksum mismatch in {protocol} frame: expected {expected:#x}, got {actual:#x}"
            ),
            Self::MissingChecksum { protocol } => {
                write!(formatter, "missing checksum in {protocol} frame")
            }
            Self::LimitExceeded {
                limit,
                value,
                maximum,
            } => write!(
                formatter,
                "{limit} exceeded: {value} bytes, maximum {maximum}"
            ),
            Self::Truncated {
                protocol,
                needed,
                available,
            } => write!(
                formatter,
                "truncated {protocol} frame: {needed} bytes needed, {available} available"
            ),
            Self::MalformedFrame { protocol, offset } => {
                write!(formatter, "malformed {protocol} frame at offset {offset}")
            }
            Self::ScanWorkExceeded { budget } => write!(
                formatter,
                "resynchronization work exceeded the budget of {budget} bytes"
            ),
            Self::InvalidAddress { protocol, offset } => {
                write!(formatter, "invalid {protocol} address at offset {offset}")
            }
            Self::LengthMismatch {
                protocol,
                expected,
                actual,
            } => write!(
                formatter,
                "length mismatch in {protocol} payload: expected {expected} bytes, got {actual}"
            ),
            Self::MissingField { protocol, field } => {
                write!(formatter, "missing {protocol} field {field}")
            }
            Self::ExtraField { protocol, field } => {
                write!(formatter, "unexpected {protocol} field {field}")
            }
            Self::MalformedField { protocol, field } => {
                write!(formatter, "malformed {protocol} field {field}")
            }
            Self::OutOfRange { protocol, field } => {
                write!(formatter, "{protocol} field {field} is out of range")
            }
            Self::InvalidDateTime { protocol, field } => {
                write!(
                    formatter,
                    "invalid {protocol} date or time in field {field}"
                )
            }
            Self::UnknownProtocol { offset } => {
                write!(formatter, "unknown protocol at offset {offset}")
            }
            Self::InvalidLimit {
                limit,
                value,
                minimum,
                maximum,
            } => match maximum {
                Some(maximum) => write!(
                    formatter,
                    "invalid limit {limit}: {value} is outside {minimum}..={maximum}"
                ),
                None => write!(
                    formatter,
                    "invalid limit {limit}: {value} is below the minimum {minimum}"
                ),
            },
        }
    }
}

impl core::error::Error for Error {}

#[cfg(test)]
mod tests {
    use super::{Error, LimitKind, Protocol};
    use std::string::ToString;

    #[test]
    fn protocol_display_uses_standard_names() {
        assert_eq!(Protocol::Nmea.to_string(), "NMEA");
        assert_eq!(Protocol::Ubx.to_string(), "UBX");
        assert_eq!(Protocol::Rtcm.to_string(), "RTCM");
    }

    #[test]
    fn limit_kind_display_matches_field_names() {
        assert_eq!(LimitKind::MaxNmeaBytes.to_string(), "max_nmea_bytes");
        assert_eq!(LimitKind::MaxUbxPayload.to_string(), "max_ubx_payload");
        assert_eq!(LimitKind::MaxRtcmBytes.to_string(), "max_rtcm_bytes");
        assert_eq!(
            LimitKind::MaxResyncWorkBytes.to_string(),
            "max_resync_work_bytes"
        );
    }

    #[test]
    fn checksum_mismatch_reports_protocol_and_values() {
        let error = Error::ChecksumMismatch {
            protocol: Protocol::Ubx,
            expected: 0x0E34,
            actual: 0x0000,
        };
        assert_eq!(
            error.to_string(),
            "checksum mismatch in UBX frame: expected 0xe34, got 0x0"
        );
    }

    #[test]
    fn missing_checksum_reports_the_protocol() {
        let error = Error::MissingChecksum {
            protocol: Protocol::Nmea,
        };
        assert_eq!(error.to_string(), "missing checksum in NMEA frame");
    }

    #[test]
    fn limit_exceeded_reports_limit_value_and_maximum() {
        let error = Error::LimitExceeded {
            limit: LimitKind::MaxNmeaBytes,
            value: 300,
            maximum: 256,
        };
        assert_eq!(
            error.to_string(),
            "max_nmea_bytes exceeded: 300 bytes, maximum 256"
        );
    }

    #[test]
    fn truncated_reports_needed_and_available_bytes() {
        let error = Error::Truncated {
            protocol: Protocol::Rtcm,
            needed: 25,
            available: 10,
        };
        assert_eq!(
            error.to_string(),
            "truncated RTCM frame: 25 bytes needed, 10 available"
        );
    }

    #[test]
    fn malformed_frame_reports_offset() {
        let error = Error::MalformedFrame {
            protocol: Protocol::Ubx,
            offset: 4,
        };
        assert_eq!(error.to_string(), "malformed UBX frame at offset 4");
    }

    #[test]
    fn scan_work_exceeded_reports_budget() {
        let error = Error::ScanWorkExceeded { budget: 262_144 };
        assert_eq!(
            error.to_string(),
            "resynchronization work exceeded the budget of 262144 bytes"
        );
    }

    #[test]
    fn invalid_limit_display_covers_bounded_and_lower_bounded_ranges() {
        let bounded = Error::InvalidLimit {
            limit: LimitKind::MaxRtcmBytes,
            value: 2_048,
            minimum: 6,
            maximum: Some(1_029),
        };
        assert_eq!(
            bounded.to_string(),
            "invalid limit max_rtcm_bytes: 2048 is outside 6..=1029"
        );

        let lower_bounded = Error::InvalidLimit {
            limit: LimitKind::MaxNmeaBytes,
            value: 10,
            minimum: 82,
            maximum: None,
        };
        assert_eq!(
            lower_bounded.to_string(),
            "invalid limit max_nmea_bytes: 10 is below the minimum 82"
        );
    }

    #[test]
    fn length_mismatch_reports_expected_and_actual_bytes() {
        let error = Error::LengthMismatch {
            protocol: Protocol::Ubx,
            expected: 92,
            actual: 84,
        };
        assert_eq!(
            error.to_string(),
            "length mismatch in UBX payload: expected 92 bytes, got 84"
        );
    }

    #[test]
    fn error_implements_core_error_without_a_source() {
        let error = Error::ScanWorkExceeded { budget: 1 };
        let dynamic: &dyn core::error::Error = &error;
        assert!(dynamic.source().is_none());
        assert_eq!(
            dynamic.to_string(),
            "resynchronization work exceeded the budget of 1 bytes"
        );
    }

    #[test]
    fn address_and_field_errors_name_the_location() {
        assert_eq!(
            Error::InvalidAddress {
                protocol: Protocol::Nmea,
                offset: 1,
            }
            .to_string(),
            "invalid NMEA address at offset 1"
        );
        assert_eq!(
            Error::MissingField {
                protocol: Protocol::Nmea,
                field: 14,
            }
            .to_string(),
            "missing NMEA field 14"
        );
        assert_eq!(
            Error::ExtraField {
                protocol: Protocol::Nmea,
                field: 15,
            }
            .to_string(),
            "unexpected NMEA field 15"
        );
        assert_eq!(
            Error::MalformedField {
                protocol: Protocol::Nmea,
                field: 2,
            }
            .to_string(),
            "malformed NMEA field 2"
        );
        assert_eq!(
            Error::OutOfRange {
                protocol: Protocol::Nmea,
                field: 2,
            }
            .to_string(),
            "NMEA field 2 is out of range"
        );
        assert_eq!(
            Error::InvalidDateTime {
                protocol: Protocol::Nmea,
                field: 9,
            }
            .to_string(),
            "invalid NMEA date or time in field 9"
        );
        assert_eq!(
            Error::UnknownProtocol { offset: 0 }.to_string(),
            "unknown protocol at offset 0"
        );
    }
}
