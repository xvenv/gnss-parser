//! Explicit bounds for frame sizes and resynchronization work.
//!
//! Every parser input path is bounded. [`Limits`] holds those bounds, is
//! built through validated methods, and is passed explicitly to a parser
//! instance; there is no ambient or global configuration.

use crate::error::{Error, LimitKind};

/// Smallest accepted NMEA sentence bound, matching the NMEA 0183 maximum
/// sentence length of 82 bytes including delimiters and checksum.
const MIN_MAX_NMEA_BYTES: usize = 82;

/// Default NMEA sentence bound: large enough for vendor sentences while
/// remaining small and bounded.
const DEFAULT_MAX_NMEA_BYTES: usize = 256;

/// Smallest accepted UBX payload bound. A zero bound cannot accept any payload.
const MIN_MAX_UBX_PAYLOAD: u16 = 1;

/// Default UBX payload bound: the protocol maximum.
const DEFAULT_MAX_UBX_PAYLOAD: u16 = u16::MAX;

/// Smallest accepted RTCM frame bound: a three-byte header and a three-byte
/// CRC with an empty payload. A complete RTCM message that carries its
/// 12-bit message number needs at least eight bytes.
const MIN_MAX_RTCM_BYTES: usize = 6;

/// Largest accepted RTCM frame bound: 1023 payload bytes plus a three-byte
/// header and a three-byte CRC.
const MAX_MAX_RTCM_BYTES: usize = 1_029;

/// Default RTCM frame bound: the protocol maximum.
const DEFAULT_MAX_RTCM_BYTES: usize = MAX_MAX_RTCM_BYTES;

/// Default work-window budget for bytes examined while validating failed
/// resynchronization candidates.
const DEFAULT_MAX_RESYNC_WORK_BYTES: usize = 262_144;

/// Explicit parser bounds.
///
/// The defaults accept standard NMEA sentences, every UBX payload size, and
/// RTCM frames up to the protocol maximum. Customize a value by starting from
/// [`Limits::default`] and calling the `with_*` builder methods, each of which
/// validates its argument and returns [`Error::InvalidLimit`] when the value is
/// outside the protocol range.
///
/// `max_resync_work_bytes` is a work-window budget, not a cap on cumulative
/// work: a window starts at each `feed` or `finish` call and resets when the
/// parser emits [`Error::ScanWorkExceeded`]. One feed can therefore span
/// several windows and emit several such errors.
///
/// ```
/// use gnss_parser::{Error, Limits};
///
/// # fn main() -> Result<(), Error> {
/// let limits = Limits::default().with_max_nmea_bytes(512)?;
/// assert_eq!(limits.max_nmea_bytes(), 512);
///
/// let rejected = Limits::default().with_max_rtcm_bytes(2048);
/// assert!(matches!(rejected, Err(Error::InvalidLimit { .. })));
/// # Ok(())
/// # }
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct Limits {
    max_nmea_bytes: usize,
    max_ubx_payload: u16,
    max_rtcm_bytes: usize,
    max_resync_work_bytes: usize,
}

impl Limits {
    /// Creates a [`Limits`] value with the documented default bounds.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            max_nmea_bytes: DEFAULT_MAX_NMEA_BYTES,
            max_ubx_payload: DEFAULT_MAX_UBX_PAYLOAD,
            max_rtcm_bytes: DEFAULT_MAX_RTCM_BYTES,
            max_resync_work_bytes: DEFAULT_MAX_RESYNC_WORK_BYTES,
        }
    }

    /// Returns the maximum accepted NMEA sentence length in bytes.
    #[must_use]
    pub const fn max_nmea_bytes(&self) -> usize {
        self.max_nmea_bytes
    }

    /// Returns the maximum accepted UBX payload length in bytes.
    #[must_use]
    pub const fn max_ubx_payload(&self) -> u16 {
        self.max_ubx_payload
    }

    /// Returns the maximum accepted RTCM frame length in bytes.
    #[must_use]
    pub const fn max_rtcm_bytes(&self) -> usize {
        self.max_rtcm_bytes
    }

    /// Returns the work-window budget for bytes examined while validating
    /// failed resynchronization candidates.
    ///
    /// A window starts at each `feed` or `finish` call and resets when the
    /// parser emits [`Error::ScanWorkExceeded`], so the budget does not cap
    /// cumulative work across a feed or stream. Bytes counted include framing
    /// and header rejections as well as full candidate or frame lengths, not
    /// only bytes hashed.
    #[must_use]
    pub const fn max_resync_work_bytes(&self) -> usize {
        self.max_resync_work_bytes
    }

    /// Returns a copy whose NMEA sentence bound is `value`.
    ///
    /// # Errors
    ///
    /// Returns [`Error::InvalidLimit`] when `value` is below 82 bytes, the
    /// NMEA 0183 maximum sentence length. Any value from 82 bytes upward is
    /// accepted; the streaming parser still bounds assembled frames by its
    /// buffer capacity.
    pub const fn with_max_nmea_bytes(mut self, value: usize) -> Result<Self, Error> {
        if value < MIN_MAX_NMEA_BYTES {
            return Err(Error::InvalidLimit {
                limit: LimitKind::MaxNmeaBytes,
                value,
                minimum: MIN_MAX_NMEA_BYTES,
                maximum: None,
            });
        }
        self.max_nmea_bytes = value;
        Ok(self)
    }

    /// Returns a copy whose UBX payload bound is `value`.
    ///
    /// The argument type is `u16`, so values above the protocol maximum of
    /// 65535 cannot be represented.
    ///
    /// # Errors
    ///
    /// Returns [`Error::InvalidLimit`] when `value` is zero.
    pub const fn with_max_ubx_payload(mut self, value: u16) -> Result<Self, Error> {
        if value < MIN_MAX_UBX_PAYLOAD {
            return Err(Error::InvalidLimit {
                limit: LimitKind::MaxUbxPayload,
                value: value as usize,
                minimum: MIN_MAX_UBX_PAYLOAD as usize,
                maximum: Some(u16::MAX as usize),
            });
        }
        self.max_ubx_payload = value;
        Ok(self)
    }

    /// Returns a copy whose RTCM frame bound is `value`.
    ///
    /// # Errors
    ///
    /// Returns [`Error::InvalidLimit`] when `value` is below 6 bytes (an empty
    /// RTCM frame) or above 1029 bytes (the protocol maximum frame length). A
    /// bound below eight bytes admits no complete RTCM message, because the
    /// 12-bit message number needs at least two payload bytes.
    pub const fn with_max_rtcm_bytes(mut self, value: usize) -> Result<Self, Error> {
        if value < MIN_MAX_RTCM_BYTES || value > MAX_MAX_RTCM_BYTES {
            return Err(Error::InvalidLimit {
                limit: LimitKind::MaxRtcmBytes,
                value,
                minimum: MIN_MAX_RTCM_BYTES,
                maximum: Some(MAX_MAX_RTCM_BYTES),
            });
        }
        self.max_rtcm_bytes = value;
        Ok(self)
    }

    /// Returns a copy whose resynchronization work-window budget is `value`.
    ///
    /// The budget bounds bytes examined between work-window resets, not
    /// cumulative work across a feed or stream.
    ///
    /// # Errors
    ///
    /// Returns [`Error::InvalidLimit`] when `value` is zero.
    pub const fn with_max_resync_work_bytes(mut self, value: usize) -> Result<Self, Error> {
        if value == 0 {
            return Err(Error::InvalidLimit {
                limit: LimitKind::MaxResyncWorkBytes,
                value,
                minimum: 1,
                maximum: None,
            });
        }
        self.max_resync_work_bytes = value;
        Ok(self)
    }
}

impl Default for Limits {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::Limits;
    use crate::error::{Error, LimitKind};

    #[test]
    fn new_and_default_share_documented_values() {
        let from_new = Limits::new();
        assert_eq!(from_new, Limits::default());
        assert_eq!(from_new.max_nmea_bytes(), 256);
        assert_eq!(from_new.max_ubx_payload(), u16::MAX);
        assert_eq!(from_new.max_rtcm_bytes(), 1_029);
        assert_eq!(from_new.max_resync_work_bytes(), 262_144);
    }

    #[test]
    fn nmea_bound_accepts_minimum_and_larger_values() {
        let minimum = Limits::default().with_max_nmea_bytes(82);
        assert_eq!(
            minimum,
            Ok(Limits {
                max_nmea_bytes: 82,
                ..Limits::default()
            })
        );
        let larger = Limits::default().with_max_nmea_bytes(4_096);
        assert_eq!(larger.map(|limits| limits.max_nmea_bytes()), Ok(4_096));
    }

    #[test]
    fn nmea_bound_rejects_values_below_the_standard_maximum() {
        for value in [0usize, 1, 81] {
            assert_eq!(
                Limits::default().with_max_nmea_bytes(value),
                Err(Error::InvalidLimit {
                    limit: LimitKind::MaxNmeaBytes,
                    value,
                    minimum: 82,
                    maximum: None,
                })
            );
        }
    }

    #[test]
    fn ubx_payload_bound_accepts_one_and_the_protocol_maximum() {
        let minimum = Limits::default().with_max_ubx_payload(1);
        assert_eq!(
            minimum,
            Ok(Limits {
                max_ubx_payload: 1,
                ..Limits::default()
            })
        );
        let maximum = Limits::default().with_max_ubx_payload(u16::MAX);
        assert_eq!(maximum.map(|limits| limits.max_ubx_payload()), Ok(u16::MAX));
    }

    #[test]
    fn ubx_payload_bound_rejects_zero() {
        assert_eq!(
            Limits::default().with_max_ubx_payload(0),
            Err(Error::InvalidLimit {
                limit: LimitKind::MaxUbxPayload,
                value: 0,
                minimum: 1,
                maximum: Some(65_535),
            })
        );
    }

    #[test]
    fn rtcm_bound_accepts_the_empty_frame_and_protocol_maximum() {
        assert_eq!(
            Limits::default().with_max_rtcm_bytes(6),
            Ok(Limits {
                max_rtcm_bytes: 6,
                ..Limits::default()
            })
        );
        assert_eq!(
            Limits::default().with_max_rtcm_bytes(1_029),
            Ok(Limits {
                max_rtcm_bytes: 1_029,
                ..Limits::default()
            })
        );
    }

    #[test]
    fn rtcm_bound_rejects_values_outside_the_protocol_range() {
        for value in [0usize, 1, 5, 1_030, usize::MAX] {
            assert_eq!(
                Limits::default().with_max_rtcm_bytes(value),
                Err(Error::InvalidLimit {
                    limit: LimitKind::MaxRtcmBytes,
                    value,
                    minimum: 6,
                    maximum: Some(1_029),
                })
            );
        }
    }

    #[test]
    fn resync_work_budget_accepts_one_and_rejects_zero() {
        let minimum = Limits::default().with_max_resync_work_bytes(1);
        assert_eq!(
            minimum,
            Ok(Limits {
                max_resync_work_bytes: 1,
                ..Limits::default()
            })
        );
        assert_eq!(
            Limits::default().with_max_resync_work_bytes(0),
            Err(Error::InvalidLimit {
                limit: LimitKind::MaxResyncWorkBytes,
                value: 0,
                minimum: 1,
                maximum: None,
            })
        );
    }

    #[test]
    fn builder_updates_one_field_at_a_time() {
        let limits = Limits::default()
            .with_max_nmea_bytes(512)
            .and_then(|limits| limits.with_max_ubx_payload(1_024))
            .and_then(|limits| limits.with_max_rtcm_bytes(512))
            .and_then(|limits| limits.with_max_resync_work_bytes(64));
        assert_eq!(
            limits,
            Ok(Limits {
                max_nmea_bytes: 512,
                max_ubx_payload: 1_024,
                max_rtcm_bytes: 512,
                max_resync_work_bytes: 64,
            })
        );
    }

    #[test]
    fn builder_is_usable_in_a_const_context() {
        const LIMITS: Result<Limits, Error> = Limits::new().with_max_nmea_bytes(512);
        assert_eq!(LIMITS.map(|limits| limits.max_nmea_bytes()), Ok(512));
    }
}
