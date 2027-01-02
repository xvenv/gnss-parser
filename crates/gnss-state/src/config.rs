//! Aggregation policy configuration.
//!
//! Sources, time zones, and freshness are explicit configuration; there is no
//! global state or wall clock. The defaults are documented and can be changed
//! with the builder methods.

use core::fmt;

/// Default GPS-minus-UTC offset in seconds used for time normalization.
///
/// The value in use on 1 January 2027 is 18 seconds. Callers processing
/// historical or future data can select another value with
/// [`StateConfig::with_leap_seconds`].
pub const DEFAULT_LEAP_SECONDS: u8 = 18;

/// Default maximum number of distinct GSV talker/signal groups kept.
pub const DEFAULT_MAX_GSV_GROUPS: usize = 64;

/// Default maximum number of satellites retained from a UBX NAV-SAT frame.
///
/// A NAV-SAT frame carries at most 255 satellites (`num_svs` is a `u8`); the
/// ceiling is a defensive bound. A frame larger than the ceiling is ignored
/// rather than truncated.
pub const DEFAULT_MAX_NAV_SAT_ENTRIES: usize = 256;

/// Which source wins when freshness cannot decide.
///
/// Freshness comparison (protocol time and observation tick) is always applied
/// first; source precedence only breaks a tie. See the crate documentation for
/// the complete merge order.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[non_exhaustive]
pub enum Precedence {
    /// UBX facts win over NMEA facts when both are equally fresh.
    #[default]
    UbxOverNmea,
    /// NMEA facts win over UBX facts when both are equally fresh.
    NmeaOverUbx,
}

/// Reason a [`StateConfig`] value was rejected.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum ConfigError {
    /// `max_gsv_groups` must be at least one.
    MaxGsvGroupsZero,
    /// `max_nav_sat_entries` must be at least one.
    MaxNavSatEntriesZero,
}

impl fmt::Display for ConfigError {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        formatter.write_str(match self {
            Self::MaxGsvGroupsZero => "max_gsv_groups must be at least 1",
            Self::MaxNavSatEntriesZero => "max_nav_sat_entries must be at least 1",
        })
    }
}

impl core::error::Error for ConfigError {}

/// Configuration for an [`Aggregator`](crate::Aggregator).
///
/// The default is `UbxOverNmea` precedence, an 18-second GPS-minus-UTC offset,
/// no stale-age limit, and at most 64 distinct GSV talker/signal groups.
///
/// # Examples
///
/// ```
/// use gnss_state::{Precedence, StateConfig};
///
/// let config = StateConfig::default()
///     .with_precedence(Precedence::NmeaOverUbx)
///     .with_leap_seconds(18)
///     .with_stale_after_ticks(Some(2_000))
///     .with_max_gsv_groups(8)?;
/// assert_eq!(config.precedence(), Precedence::NmeaOverUbx);
/// assert_eq!(config.stale_after_ticks(), Some(2_000));
/// assert_eq!(config.max_gsv_groups(), 8);
/// # Ok::<(), gnss_state::ConfigError>(())
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct StateConfig {
    precedence: Precedence,
    leap_seconds: u8,
    stale_after_ticks: Option<u64>,
    max_gsv_groups: usize,
    max_nav_sat_entries: usize,
}

impl StateConfig {
    /// Creates the default configuration.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            precedence: Precedence::UbxOverNmea,
            leap_seconds: DEFAULT_LEAP_SECONDS,
            stale_after_ticks: None,
            max_gsv_groups: DEFAULT_MAX_GSV_GROUPS,
            max_nav_sat_entries: DEFAULT_MAX_NAV_SAT_ENTRIES,
        }
    }

    /// Returns the source precedence used to break freshness ties.
    #[must_use]
    pub const fn precedence(&self) -> Precedence {
        self.precedence
    }

    /// Returns the GPS-minus-UTC offset in seconds used for time conversion.
    #[must_use]
    pub const fn leap_seconds(&self) -> u8 {
        self.leap_seconds
    }

    /// Returns the optional age limit in observation-tick units.
    #[must_use]
    pub const fn stale_after_ticks(&self) -> Option<u64> {
        self.stale_after_ticks
    }

    /// Returns the maximum number of distinct GSV talker/signal groups.
    #[must_use]
    pub const fn max_gsv_groups(&self) -> usize {
        self.max_gsv_groups
    }

    /// Returns the maximum number of satellites retained from a NAV-SAT frame.
    #[must_use]
    pub const fn max_nav_sat_entries(&self) -> usize {
        self.max_nav_sat_entries
    }

    /// Returns a copy with the given source precedence.
    #[must_use]
    pub const fn with_precedence(mut self, precedence: Precedence) -> Self {
        self.precedence = precedence;
        self
    }

    /// Returns a copy with the given GPS-minus-UTC offset in seconds.
    ///
    /// The offset applies to every time conversion; see
    /// [`NormalizedTime`](crate::NormalizedTime) for the conversion rules.
    /// Messages that carry their own leap-second fields do not override it.
    #[must_use]
    pub const fn with_leap_seconds(mut self, leap_seconds: u8) -> Self {
        self.leap_seconds = leap_seconds;
        self
    }

    /// Returns a copy with the given stale-age limit.
    ///
    /// `None` disables age filtering. When `Some(limit)`, `snapshot(now)`
    /// omits facts, merged-group fields, and GSV pages whose age
    /// `now.saturating_sub(observed_at)` is greater than `limit`. A future
    /// `observed_at` relative to `now` therefore has age zero and is fresh.
    /// The limit is in the same caller-defined tick units passed to
    /// [`Aggregator::update`](crate::Aggregator::update).
    #[must_use]
    pub const fn with_stale_after_ticks(mut self, limit: Option<u64>) -> Self {
        self.stale_after_ticks = limit;
        self
    }

    /// Returns a copy with the given GSV group limit.
    ///
    /// The limit bounds how many distinct `(talker, signal_id)` groups can be
    /// held. When a new group arrives at the limit and a stale-age limit is
    /// configured, groups whose stored pages are all stale relative to the
    /// incoming tick are evicted to make room; if no slot is freed, the page
    /// for the new group is ignored. Existing groups can still be updated.
    ///
    /// # Errors
    ///
    /// Returns [`ConfigError::MaxGsvGroupsZero`] when `value` is zero.
    pub const fn with_max_gsv_groups(mut self, value: usize) -> Result<Self, ConfigError> {
        if value == 0 {
            return Err(ConfigError::MaxGsvGroupsZero);
        }
        self.max_gsv_groups = value;
        Ok(self)
    }

    /// Returns a copy with the given NAV-SAT entry ceiling.
    ///
    /// The ceiling bounds how many satellites are retained from a single UBX
    /// NAV-SAT frame. Because the state layer keeps only the latest frame,
    /// retained memory is one frame's worth; the ceiling is a defensive bound.
    /// A frame whose satellite count exceeds the ceiling is ignored rather than
    /// truncated, so a partial list is never presented as complete.
    ///
    /// # Errors
    ///
    /// Returns [`ConfigError::MaxNavSatEntriesZero`] when `value` is zero.
    pub const fn with_max_nav_sat_entries(mut self, value: usize) -> Result<Self, ConfigError> {
        if value == 0 {
            return Err(ConfigError::MaxNavSatEntriesZero);
        }
        self.max_nav_sat_entries = value;
        Ok(self)
    }
}

impl Default for StateConfig {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::{ConfigError, Precedence, StateConfig};

    #[test]
    fn default_config_is_documented() {
        let config = StateConfig::default();
        assert_eq!(config.precedence(), Precedence::UbxOverNmea);
        assert_eq!(config.leap_seconds(), 18);
        assert_eq!(config.stale_after_ticks(), None);
        assert_eq!(config.max_gsv_groups(), 64);
        assert_eq!(config.max_nav_sat_entries(), 256);
    }

    #[test]
    fn zero_group_limit_is_rejected() {
        assert_eq!(
            StateConfig::default().with_max_gsv_groups(0),
            Err(ConfigError::MaxGsvGroupsZero)
        );
        assert_eq!(
            StateConfig::default()
                .with_max_gsv_groups(1)
                .map(|config| config.max_gsv_groups()),
            Ok(1)
        );
    }

    #[test]
    fn zero_nav_sat_entry_limit_is_rejected() {
        assert_eq!(
            StateConfig::default().with_max_nav_sat_entries(0),
            Err(ConfigError::MaxNavSatEntriesZero)
        );
        assert_eq!(
            StateConfig::default()
                .with_max_nav_sat_entries(1)
                .map(|config| config.max_nav_sat_entries()),
            Ok(1)
        );
    }
}
