//! Multi-page GSV satellite list assembly.
//!
//! Pages are grouped by talker identifier and signal ID. Each group keeps the
//! latest page for every page number, so partial and out-of-order input is
//! exposed as a partial list with explicit completeness information.

use alloc::collections::BTreeMap;
use alloc::vec::Vec;

use gnss_parser::nmea::{Gsv, TalkerId};

/// One assembled satellite entry from a GSV page.
#[derive(Debug, Clone, Copy, PartialEq)]
#[non_exhaustive]
pub struct Satellite {
    /// Talker identifier of the GSV sentence.
    pub talker: TalkerId,
    /// Signal ID field of the GSV sentence, when present.
    pub signal_id: Option<u8>,
    /// Satellite ID (PRN) as transmitted.
    pub prn: u8,
    /// Elevation in degrees, or `None` when empty.
    pub elevation_deg: Option<i8>,
    /// Azimuth in degrees true, or `None` when empty.
    pub azimuth_deg: Option<u16>,
    /// Signal-to-noise ratio in dB-Hz, or `None` when empty.
    pub snr_db_hz: Option<u8>,
    /// GSV page number this entry came from, `1..=total_messages`.
    pub page_number: u8,
    /// Total number of GSV pages in the group that supplied this entry.
    pub total_messages: u8,
    /// Caller-supplied observation tick of the page that supplied this entry.
    pub observed_at: u64,
}

/// Status of one `(talker, signal_id)` GSV group.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct GsvGroup {
    /// Talker identifier of the group.
    pub talker: TalkerId,
    /// Signal ID of the group, when present.
    pub signal_id: Option<u8>,
    /// Total number of pages reported by the latest accepted page.
    pub total_messages: u8,
    /// Number of fresh pages currently held for the group.
    pub pages_received: u8,
    /// Satellite count reported by the most recently observed fresh page.
    pub satellites_in_view: Option<u8>,
    /// Whether every page `1..=total_messages` is present and fresh.
    pub complete: bool,
}

/// Assembled GSV satellite view.
///
/// `satellites` contains the fresh pages of every active group in
/// deterministic order: groups sorted by talker wire bytes then signal ID
/// (`None` before `Some`), pages in page-number order, and satellites in wire
/// order. No deduplication or constellation mapping is applied.
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub struct GsvSnapshot {
    /// All fresh satellites across active groups in deterministic order.
    pub satellites: Vec<Satellite>,
    /// Per-group metadata in deterministic group order.
    pub groups: Vec<GsvGroup>,
    /// True when every active group is complete.
    pub complete: bool,
}

/// Key of a GSV group: talker bytes and optional signal ID.
type GsvKey = ([u8; 2], Option<u8>);

/// One stored GSV page.
#[derive(Debug, Clone, Copy, PartialEq)]
struct GsvPage {
    total_messages: u8,
    satellites_in_view: u8,
    observed_at: u64,
    satellites: [Option<Satellite>; 4],
}

/// Stored pages for one `(talker, signal_id)` group.
#[derive(Debug, Clone, Copy, PartialEq)]
struct GsvGroupState {
    total_messages: u8,
    pages: [Option<GsvPage>; 9],
}

impl GsvGroupState {
    fn new(total_messages: u8) -> Self {
        Self {
            total_messages,
            pages: [None; 9],
        }
    }

    fn apply_page(&mut self, page_number: u8, page: GsvPage) {
        if page_number == 0 || page_number > page.total_messages {
            return;
        }
        if page.total_messages != self.total_messages {
            // A page from a different page-count generation may reset the
            // group only if it is not older than every stored page. This
            // keeps a delayed old page from erasing newer pages of the
            // current generation.
            let newest = self
                .pages
                .iter()
                .flatten()
                .map(|existing| existing.observed_at)
                .max();
            if let Some(newest) = newest
                && page.observed_at < newest
            {
                return;
            }
            self.total_messages = page.total_messages;
            self.pages = [None; 9];
        }
        // page_number is validated as 1..=9 above; saturation only guards the
        // subtraction.
        let index = usize::from(page_number.saturating_sub(1));
        if let Some(slot) = self.pages.get_mut(index) {
            let accept = match slot {
                Some(existing) => page.observed_at >= existing.observed_at,
                None => true,
            };
            if accept {
                *slot = Some(page);
            }
        }
    }
}

/// Bounded GSV page store used by an aggregator.
#[derive(Debug, Clone, Default)]
pub(crate) struct GsvAssembler {
    groups: BTreeMap<GsvKey, GsvGroupState>,
}

impl GsvAssembler {
    pub(crate) fn new() -> Self {
        Self {
            groups: BTreeMap::new(),
        }
    }

    pub(crate) fn clear(&mut self) {
        self.groups.clear();
    }

    pub(crate) fn update(
        &mut self,
        gsv: &Gsv<'_>,
        observed_at: u64,
        max_groups: usize,
        stale_after: Option<u64>,
    ) {
        // The NMEA decoder already enforces these bounds; recheck them so a
        // future decoder change cannot create an invalid slot or group.
        if gsv.message_number == 0
            || gsv.total_messages == 0
            || gsv.total_messages > 9
            || gsv.message_number > gsv.total_messages
        {
            return;
        }
        let mut satellites: [Option<Satellite>; 4] = [None; 4];
        for (slot, source) in satellites.iter_mut().zip(gsv.satellites.iter()) {
            if let Some(source) = source {
                *slot = Some(Satellite {
                    talker: gsv.talker,
                    signal_id: gsv.signal_id,
                    prn: source.prn,
                    elevation_deg: source.elevation_deg,
                    azimuth_deg: source.azimuth_deg,
                    snr_db_hz: source.snr_db_hz,
                    page_number: gsv.message_number,
                    total_messages: gsv.total_messages,
                    observed_at,
                });
            }
        }
        let page = GsvPage {
            total_messages: gsv.total_messages,
            satellites_in_view: gsv.satellites_in_view,
            observed_at,
            satellites,
        };
        let key = (gsv.talker.to_bytes(), gsv.signal_id);
        if let Some(group) = self.groups.get_mut(&key) {
            group.apply_page(gsv.message_number, page);
        } else {
            if self.groups.len() >= max_groups && stale_after.is_some() {
                // Free slots held only by groups whose pages are all stale
                // relative to the incoming tick, so stale historical groups
                // cannot block fresh groups forever.
                self.groups.retain(|_, group| {
                    group
                        .pages
                        .iter()
                        .flatten()
                        .any(|stored| is_fresh(stored.observed_at, observed_at, stale_after))
                });
            }
            if self.groups.len() < max_groups {
                let mut group = GsvGroupState::new(gsv.total_messages);
                group.apply_page(gsv.message_number, page);
                self.groups.insert(key, group);
            }
        }
    }

    pub(crate) fn snapshot(&self, now: u64, stale_after: Option<u64>) -> Option<GsvSnapshot> {
        let mut satellites = Vec::new();
        let mut groups = Vec::new();
        let mut complete = true;
        for (key, group) in &self.groups {
            let mut pages_received = 0u8;
            let mut latest: Option<(u64, u8, u8)> = None;
            let total_messages = group.total_messages;
            for (index, slot) in group.pages.iter().enumerate() {
                let Some(page) = slot else {
                    continue;
                };
                if !is_fresh(page.observed_at, now, stale_after) {
                    continue;
                }
                // There are at most nine slots, so this count cannot saturate.
                pages_received = pages_received.saturating_add(1);
                for satellite in page.satellites.iter().flatten() {
                    satellites.push(*satellite);
                }
                // The slot index is 0..=8; saturation cannot drop a page.
                let page_number = u8::try_from(index.saturating_add(1)).unwrap_or(0);
                let replace_latest = match latest {
                    None => true,
                    Some((tick, number, _)) => {
                        page.observed_at > tick
                            || (page.observed_at == tick && page_number > number)
                    }
                };
                if replace_latest {
                    latest = Some((page.observed_at, page_number, page.satellites_in_view));
                }
            }
            if pages_received == 0 {
                continue;
            }
            let group_complete = pages_received == total_messages;
            if !group_complete {
                complete = false;
            }
            groups.push(GsvGroup {
                talker: TalkerId::from_bytes(key.0),
                signal_id: key.1,
                total_messages,
                pages_received,
                satellites_in_view: latest.map(|(_, _, view)| view),
                complete: group_complete,
            });
        }
        if groups.is_empty() {
            return None;
        }
        Some(GsvSnapshot {
            satellites,
            groups,
            complete,
        })
    }
}

/// Returns whether a fact or page is within the configured age limit.
pub(crate) fn is_fresh(observed_at: u64, now: u64, stale_after: Option<u64>) -> bool {
    match stale_after {
        // A future observed_at saturates to age zero and counts as fresh.
        Some(limit) => now.saturating_sub(observed_at) <= limit,
        None => true,
    }
}
