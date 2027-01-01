//! Decode configuration: integrity policy, field policy, and protocol mode.
//!
//! Configuration is explicit. [`ParserConfig`] bundles the validated
//! [`Limits`], the checksum policy, the field policy, and the stream protocol
//! mode. A decoder never reads configuration from a global.
//!
//! Scope of each setting: the checksum and field policies apply to NMEA
//! sentences, with the protocol-specific exceptions documented on
//! [`ChecksumPolicy`] and [`FieldPolicy`]; the protocol mode applies only to
//! [`StreamParser`](crate::StreamParser), because single-frame decoders select
//! the protocol from the leading byte. UBX and RTCM integrity checks are
//! always verified, and UBX payload lengths are exact in both field policies.

use crate::limits::Limits;

/// How a frame's integrity check is treated.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[non_exhaustive]
pub enum ChecksumPolicy {
    /// A checksum is required and must match. This is the default for new
    /// parsers and the strict validation contract.
    #[default]
    Required,
    /// A missing NMEA checksum is accepted, while a present one is still
    /// verified. Binary protocols whose integrity check is mandatory (UBX and
    /// RTCM 3) still verify it.
    Optional,
    /// Checksums are not verified. Intended for diagnostics on captures that
    /// are already known to be corrupt. This applies only to NMEA sentences;
    /// binary protocols with a mandatory integrity check (UBX and RTCM 3)
    /// still verify it. Checksum field grammar is framing: a present but
    /// malformed `*HH` suffix is still [`Error::MalformedFrame`](crate::Error)
    /// under every policy.
    Ignore,
}

/// How many fields a sentence layout accepts.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[non_exhaustive]
pub enum FieldPolicy {
    /// Accepts each sentence's documented field count and rejects fields
    /// beyond it. This is the default. For RTCM 3 frames, the six reserved
    /// header bits must also be zero.
    #[default]
    Strict,
    /// Tolerates extra trailing fields beyond the documented layout while
    /// still validating the known fields. For RTCM 3 frames, nonzero reserved
    /// header bits are accepted and preserved only in the raw frame. UBX
    /// payload lengths are exact in both modes, and for GSV the lenient mode
    /// parses the documented maximum layout (four satellite blocks plus an
    /// optional signal ID) and ignores fields beyond it; an incomplete
    /// satellite block remains a missing field.
    Lenient,
}

/// Which protocol the streaming parser expects.
///
/// This setting is used only by [`StreamParser`](crate::StreamParser).
/// Single-frame decoders ignore it and select the protocol from the leading
/// byte.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[non_exhaustive]
pub enum ProtocolMode {
    /// Recognizes every protocol this build implements. NMEA candidates begin
    /// with `$`, UBX candidates begin with `0xB5 0x62`, and RTCM candidates
    /// begin with `0xD3`; bytes that cannot start a candidate are counted as
    /// noise. When several candidates are buffered, the earliest start wins.
    #[default]
    Auto,
    /// Only NMEA sentence framing is applied; other bytes are skipped noise.
    Nmea,
    /// Only UBX frame framing is applied; other bytes are skipped noise.
    Ubx,
    /// Only RTCM 3 frame framing is applied; other bytes are skipped noise.
    Rtcm,
}

/// Complete decode configuration for a parser instance.
///
/// Defaults are the strict configuration: default [`Limits`], required
/// checksums, strict field validation, and automatic protocol detection. The
/// protocol mode applies only to [`StreamParser`](crate::StreamParser); the
/// checksum and field policies apply where the protocol supports them.
///
/// ```
/// use gnss_parser::{ChecksumPolicy, Limits, ParserConfig, ProtocolMode};
///
/// let config = ParserConfig::default()
///     .with_limits(Limits::default())
///     .with_checksum_policy(ChecksumPolicy::Optional)
///     .with_protocol_mode(ProtocolMode::Nmea);
/// assert_eq!(config.checksum_policy(), ChecksumPolicy::Optional);
/// assert_eq!(config.protocol_mode(), ProtocolMode::Nmea);
/// ```
///
/// The policies change what a single-frame decoder accepts:
///
/// ```
/// use gnss_parser::{ChecksumPolicy, FieldPolicy, ParserConfig, decode_frame_with_config};
///
/// let no_checksum = b"$GPGGA,092725.00,4717.11399,N,00833.91590,E,1,08,1.01,499.6,M,48.0,M,,0000\r\n";
/// assert!(decode_frame_with_config(no_checksum, &ParserConfig::default()).is_err());
/// let optional = ParserConfig::new().with_checksum_policy(ChecksumPolicy::Optional);
/// assert!(decode_frame_with_config(no_checksum, &optional).is_ok());
///
/// let extra = b"$GPTXT,01,01,02,hello,world*61\r\n";
/// assert!(decode_frame_with_config(extra, &ParserConfig::default()).is_err());
/// let lenient = ParserConfig::new().with_field_policy(FieldPolicy::Lenient);
/// assert!(decode_frame_with_config(extra, &lenient).is_ok());
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct ParserConfig {
    limits: Limits,
    checksum_policy: ChecksumPolicy,
    field_policy: FieldPolicy,
    protocol_mode: ProtocolMode,
}

impl ParserConfig {
    /// Creates a configuration with the documented defaults.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            limits: Limits::new(),
            checksum_policy: ChecksumPolicy::Required,
            field_policy: FieldPolicy::Strict,
            protocol_mode: ProtocolMode::Auto,
        }
    }

    /// Returns the frame bounds.
    #[must_use]
    pub const fn limits(&self) -> Limits {
        self.limits
    }

    /// Returns the checksum policy.
    #[must_use]
    pub const fn checksum_policy(&self) -> ChecksumPolicy {
        self.checksum_policy
    }

    /// Returns the field policy.
    #[must_use]
    pub const fn field_policy(&self) -> FieldPolicy {
        self.field_policy
    }

    /// Returns the streaming protocol mode. Single-frame decoders ignore it.
    #[must_use]
    pub const fn protocol_mode(&self) -> ProtocolMode {
        self.protocol_mode
    }

    /// Returns a copy with the given limits.
    #[must_use]
    pub const fn with_limits(mut self, limits: Limits) -> Self {
        self.limits = limits;
        self
    }

    /// Returns a copy with the given checksum policy.
    #[must_use]
    pub const fn with_checksum_policy(mut self, policy: ChecksumPolicy) -> Self {
        self.checksum_policy = policy;
        self
    }

    /// Returns a copy with the given field policy.
    #[must_use]
    pub const fn with_field_policy(mut self, policy: FieldPolicy) -> Self {
        self.field_policy = policy;
        self
    }

    /// Returns a copy with the given streaming protocol mode, which applies
    /// only to [`StreamParser`](crate::StreamParser).
    #[must_use]
    pub const fn with_protocol_mode(mut self, mode: ProtocolMode) -> Self {
        self.protocol_mode = mode;
        self
    }
}

impl Default for ParserConfig {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::{ChecksumPolicy, FieldPolicy, ParserConfig, ProtocolMode};
    use crate::limits::Limits;

    #[test]
    fn default_config_is_strict() {
        let config = ParserConfig::default();
        assert_eq!(config.limits(), Limits::default());
        assert_eq!(config.checksum_policy(), ChecksumPolicy::Required);
        assert_eq!(config.field_policy(), FieldPolicy::Strict);
        assert_eq!(config.protocol_mode(), ProtocolMode::Auto);
    }

    #[test]
    fn builders_replace_one_setting_at_a_time() {
        let limits = Limits::default().with_max_nmea_bytes(512);
        let limits = limits.unwrap_or_default();
        let config = ParserConfig::new()
            .with_limits(limits)
            .with_checksum_policy(ChecksumPolicy::Ignore)
            .with_field_policy(FieldPolicy::Lenient)
            .with_protocol_mode(ProtocolMode::Nmea);
        assert_eq!(config.limits().max_nmea_bytes(), 512);
        assert_eq!(config.checksum_policy(), ChecksumPolicy::Ignore);
        assert_eq!(config.field_policy(), FieldPolicy::Lenient);
        assert_eq!(config.protocol_mode(), ProtocolMode::Nmea);
    }
}
