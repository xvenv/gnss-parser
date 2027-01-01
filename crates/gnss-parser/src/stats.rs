//! Saturating parser statistics.
//!
//! Counters are updated per emitted event and never overflow: each increment
//! saturates at the maximum value of its type.

use crate::error::Error;

/// Saturating counters describing what a stream parser observed.
///
/// A counter is incremented for each corresponding event. `valid_frames`
/// counts every accepted frame, including unknown NMEA sentences, generic
/// proprietary NMEA sentences, UBX messages without a typed decoder, and RTCM
/// messages without a typed decoder. `unknown_messages` counts accepted
/// unknown NMEA formatters, UBX messages without a typed decoder, and RTCM
/// messages without a typed decoder; generic proprietary NMEA sentences,
/// including PUBX poll requests, are valid but not unknown. Checksum failures
/// increment `checksum_failures`, over-limit candidates increment
/// `too_long_frames`, and framing or field decode failures increment
/// `malformed_frames`. `ScanWorkExceeded` has no dedicated frame counter; the
/// examined bytes are reflected in `resync_work_bytes`.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
#[non_exhaustive]
pub struct Stats {
    valid_frames: u64,
    unknown_messages: u64,
    checksum_failures: u64,
    malformed_frames: u64,
    too_long_frames: u64,
    skipped_noise_bytes: u64,
    resync_work_bytes: u64,
}

impl Stats {
    /// Creates a zeroed counter set.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            valid_frames: 0,
            unknown_messages: 0,
            checksum_failures: 0,
            malformed_frames: 0,
            too_long_frames: 0,
            skipped_noise_bytes: 0,
            resync_work_bytes: 0,
        }
    }

    /// Returns the number of accepted frames.
    #[must_use]
    pub const fn valid_frames(&self) -> u64 {
        self.valid_frames
    }

    /// Returns the number of accepted NMEA sentences with an unknown formatter,
    /// accepted UBX messages without a typed decoder, and accepted RTCM
    /// messages without a typed decoder. Generic proprietary NMEA sentences
    /// are valid frames but are not counted as unknown messages.
    #[must_use]
    pub const fn unknown_messages(&self) -> u64 {
        self.unknown_messages
    }

    /// Returns the number of checksum mismatches and missing required
    /// checksums.
    #[must_use]
    pub const fn checksum_failures(&self) -> u64 {
        self.checksum_failures
    }

    /// Returns the number of frames rejected by framing or field decoding.
    #[must_use]
    pub const fn malformed_frames(&self) -> u64 {
        self.malformed_frames
    }

    /// Returns the number of frames rejected for exceeding a size limit.
    #[must_use]
    pub const fn too_long_frames(&self) -> u64 {
        self.too_long_frames
    }

    /// Returns the number of bytes skipped as noise.
    #[must_use]
    pub const fn skipped_noise_bytes(&self) -> u64 {
        self.skipped_noise_bytes
    }

    /// Returns the cumulative number of candidate bytes examined for failed
    /// resynchronization candidates across all work windows. It can exceed
    /// [`Limits::max_resync_work_bytes`](crate::Limits) when a feed spans
    /// several work windows or when work is accumulated across calls.
    #[must_use]
    pub const fn resync_work_bytes(&self) -> u64 {
        self.resync_work_bytes
    }

    pub(crate) fn record_valid(&mut self, unknown: bool) {
        self.valid_frames = self.valid_frames.saturating_add(1);
        if unknown {
            self.unknown_messages = self.unknown_messages.saturating_add(1);
        }
    }

    pub(crate) fn record_error(&mut self, error: &Error) {
        match error {
            Error::ChecksumMismatch { .. } | Error::MissingChecksum { .. } => {
                self.checksum_failures = self.checksum_failures.saturating_add(1);
            }
            Error::LimitExceeded { .. } => {
                self.too_long_frames = self.too_long_frames.saturating_add(1);
            }
            Error::MalformedFrame { .. }
            | Error::Truncated { .. }
            | Error::LengthMismatch { .. }
            | Error::InvalidAddress { .. }
            | Error::MissingField { .. }
            | Error::ExtraField { .. }
            | Error::MalformedField { .. }
            | Error::OutOfRange { .. }
            | Error::InvalidDateTime { .. } => {
                self.malformed_frames = self.malformed_frames.saturating_add(1);
            }
            Error::ScanWorkExceeded { .. }
            | Error::UnknownProtocol { .. }
            | Error::InvalidLimit { .. } => {}
        }
    }

    pub(crate) fn add_noise(&mut self, bytes: usize) {
        let amount = u64::try_from(bytes).unwrap_or(u64::MAX);
        self.skipped_noise_bytes = self.skipped_noise_bytes.saturating_add(amount);
    }

    pub(crate) fn add_resync_work(&mut self, bytes: usize) {
        let amount = u64::try_from(bytes).unwrap_or(u64::MAX);
        self.resync_work_bytes = self.resync_work_bytes.saturating_add(amount);
    }
}

#[cfg(test)]
mod tests {
    use super::Stats;
    use crate::error::{Error, LimitKind, Protocol};

    #[test]
    fn new_and_default_are_zeroed() {
        assert_eq!(Stats::new(), Stats::default());
        let stats = Stats::new();
        assert_eq!(stats.valid_frames(), 0);
        assert_eq!(stats.unknown_messages(), 0);
        assert_eq!(stats.checksum_failures(), 0);
        assert_eq!(stats.malformed_frames(), 0);
        assert_eq!(stats.too_long_frames(), 0);
        assert_eq!(stats.skipped_noise_bytes(), 0);
        assert_eq!(stats.resync_work_bytes(), 0);
    }

    #[test]
    fn counters_saturate_instead_of_wrapping() {
        let mut stats = Stats {
            valid_frames: u64::MAX,
            unknown_messages: u64::MAX,
            checksum_failures: u64::MAX,
            malformed_frames: u64::MAX,
            too_long_frames: u64::MAX,
            skipped_noise_bytes: u64::MAX,
            resync_work_bytes: u64::MAX,
        };
        stats.record_valid(true);
        stats.record_error(&Error::MissingChecksum {
            protocol: Protocol::Nmea,
        });
        stats.record_error(&Error::LimitExceeded {
            limit: LimitKind::MaxNmeaBytes,
            value: 1,
            maximum: 0,
        });
        stats.add_noise(1);
        stats.add_resync_work(1);
        assert_eq!(stats.valid_frames(), u64::MAX);
        assert_eq!(stats.unknown_messages(), u64::MAX);
        assert_eq!(stats.checksum_failures(), u64::MAX);
        assert_eq!(stats.too_long_frames(), u64::MAX);
        assert_eq!(stats.skipped_noise_bytes(), u64::MAX);
        assert_eq!(stats.resync_work_bytes(), u64::MAX);
    }

    #[test]
    fn error_categories_increment_the_matching_counter() {
        let mut stats = Stats::new();
        stats.record_valid(false);
        stats.record_valid(true);
        assert_eq!(stats.valid_frames(), 2);
        assert_eq!(stats.unknown_messages(), 1);

        stats.record_error(&Error::ChecksumMismatch {
            protocol: Protocol::Nmea,
            expected: 1,
            actual: 2,
        });
        stats.record_error(&Error::MissingChecksum {
            protocol: Protocol::Nmea,
        });
        assert_eq!(stats.checksum_failures(), 2);

        stats.record_error(&Error::LimitExceeded {
            limit: LimitKind::MaxNmeaBytes,
            value: 300,
            maximum: 256,
        });
        assert_eq!(stats.too_long_frames(), 1);

        stats.record_error(&Error::MalformedFrame {
            protocol: Protocol::Nmea,
            offset: 1,
        });
        stats.record_error(&Error::MissingField {
            protocol: Protocol::Nmea,
            field: 2,
        });
        stats.record_error(&Error::InvalidDateTime {
            protocol: Protocol::Nmea,
            field: 9,
        });
        assert_eq!(stats.malformed_frames(), 3);

        stats.record_error(&Error::ScanWorkExceeded { budget: 10 });
        assert_eq!(stats.malformed_frames(), 3);
        assert_eq!(stats.checksum_failures(), 2);
        assert_eq!(stats.too_long_frames(), 1);
    }
}
