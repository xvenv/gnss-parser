//! Bounded UBX NAV-SAT satellite storage.
//!
//! NAV-SAT is a full per-message snapshot of the satellites in view, not an
//! incremental page stream like NMEA GSV. The aggregator therefore keeps only
//! the most recent accepted frame and replaces the previous one wholesale; it
//! never merges individual satellites across frames. NAV-SAT is stored
//! separately from GSV because the decoded identifier spaces (`gnss_id`,
//! `sv_id` versus talker, signal ID, PRN) do not share a reliable mapping.

use alloc::vec::Vec;

use gnss_parser::ubx::{NavSat, NavSatSv};

use crate::gsv::is_fresh;

/// Builds the retained satellite list from a decoded NAV-SAT frame.
///
/// Returns `None` when the frame carries more satellites than `max_entries`, so
/// an over-large frame is ignored rather than truncated. Each record is decoded
/// through the parser's bounds-checked `NavSat::satellite`; a record that fails
/// to decode ends the list at that point, which cannot happen for a frame the
/// parser already validated.
pub(crate) fn satellites_from_frame(
    frame: &NavSat<'_>,
    max_entries: usize,
) -> Option<Vec<NavSatSatellite>> {
    let count = usize::from(frame.num_svs);
    if count > max_entries {
        return None;
    }
    let mut satellites = Vec::with_capacity(count);
    for index in 0..count {
        let Some(sv) = frame.satellite(index) else {
            break;
        };
        satellites.push(nav_sat_satellite(sv));
    }
    Some(satellites)
}

/// Maps one decoded satellite record to its retained form, extracting the
/// documented flag bits.
fn nav_sat_satellite(sv: NavSatSv) -> NavSatSatellite {
    // Bits 2..=0 are qualityInd; bit 3 is svUsed; bits 5..=4 are health. The
    // masks and shifts are constant and in range for a u32 flag word.
    let quality_ind = (sv.flags & 0x07) as u8;
    let sv_used = sv.flags & 0x08 != 0;
    let health = ((sv.flags >> 4) & 0x03) as u8;
    NavSatSatellite {
        gnss_id: sv.gnss_id,
        sv_id: sv.sv_id,
        cno_db_hz: sv.cno_db_hz,
        elevation_deg: sv.elevation_deg,
        azimuth_deg: sv.azimuth_deg,
        sv_used,
        quality_ind,
        health,
    }
}

/// One satellite entry retained from the latest accepted NAV-SAT frame.
///
/// The values are the decoded facts the parser already validates. Pseudorange
/// residuals and the full packed flag word are not aggregated here; they remain
/// available on the decoded `NavSat` message for callers that need them.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct NavSatSatellite {
    /// GNSS identifier as transmitted.
    pub gnss_id: u8,
    /// Satellite identifier within the GNSS.
    pub sv_id: u8,
    /// Carrier-to-noise ratio in dB-Hz.
    pub cno_db_hz: u8,
    /// Elevation in integer degrees.
    pub elevation_deg: i8,
    /// Azimuth in integer degrees.
    pub azimuth_deg: i16,
    /// Whether the satellite is used in the position solution.
    pub sv_used: bool,
    /// Signal quality indicator, `0..=7`.
    pub quality_ind: u8,
    /// Signal health, `0..=3`.
    pub health: u8,
}

/// The latest accepted UBX NAV-SAT frame.
///
/// `satellites` lists the satellites of that frame in wire order. The frame is
/// present only when it is fresh under the configured stale-age limit.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct NavSatSnapshot {
    /// Satellites of the latest accepted frame, in wire order.
    pub satellites: Vec<NavSatSatellite>,
    /// Caller-supplied observation tick of the accepted frame.
    pub observed_at: u64,
}

/// One stored NAV-SAT frame: its satellites, the tick that accepted it, and
/// the source precedence rank used to break an equal-tick tie.
#[derive(Debug, Clone, PartialEq, Eq)]
struct StoredNavSat {
    observed_at: u64,
    precedence_rank: u8,
    satellites: Vec<NavSatSatellite>,
}

/// Bounded NAV-SAT store used by an aggregator.
///
/// At most one frame is retained; a newer accepted frame replaces it. The
/// entry ceiling bounds retained memory defensively.
#[derive(Debug, Clone, Default)]
pub(crate) struct NavSatStore {
    stored: Option<StoredNavSat>,
}

impl NavSatStore {
    pub(crate) fn new() -> Self {
        Self { stored: None }
    }

    pub(crate) fn clear(&mut self) {
        self.stored = None;
    }

    /// Replaces the stored frame when `satellites` is newer than the stored
    /// frame under the merge rule, or when no frame is stored.
    ///
    /// `observed_at` is the caller tick; `precedence_rank` is the incoming
    /// source rank under the configured precedence. A frame is accepted when
    /// its tick is not older than the stored tick and, on an equal tick, its
    /// source rank is not lower; same-source equal-tick frames replace.
    ///
    /// NAV-SAT currently has a single source (`Source::Ubx`), so `precedence_rank`
    /// is constant in practice and the tie-break never changes the outcome. The
    /// parameter is kept for symmetry with the rest of the state layer and becomes
    /// meaningful only if a second NAV-SAT-like source is added later.
    pub(crate) fn update(
        &mut self,
        satellites: Vec<NavSatSatellite>,
        observed_at: u64,
        precedence_rank: u8,
        max_entries: usize,
    ) {
        // A frame larger than the ceiling is ignored rather than truncated, so
        // a partial list is never presented as complete.
        if satellites.len() > max_entries {
            return;
        }
        let replace = match &self.stored {
            None => true,
            Some(existing) => {
                observed_at > existing.observed_at
                    || (observed_at == existing.observed_at
                        && precedence_rank >= existing.precedence_rank)
            }
        };
        if replace {
            self.stored = Some(StoredNavSat {
                observed_at,
                precedence_rank,
                satellites,
            });
        }
    }

    pub(crate) fn snapshot(&self, now: u64, stale_after: Option<u64>) -> Option<NavSatSnapshot> {
        let stored = self.stored.as_ref()?;
        if !is_fresh(stored.observed_at, now, stale_after) {
            return None;
        }
        Some(NavSatSnapshot {
            satellites: stored.satellites.clone(),
            observed_at: stored.observed_at,
        })
    }
}
