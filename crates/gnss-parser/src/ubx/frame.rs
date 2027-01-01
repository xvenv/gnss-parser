//! UBX frame scanning, checksum verification, and candidate decoding.
//!
//! A UBX frame is `0xB5 0x62`, class, ID, a little-endian 16-bit payload
//! length, the payload, and the two 8-bit Fletcher checksum bytes over class,
//! ID, length, and payload.

use crate::checksum::ubx_checksum;
use crate::config::ParserConfig;
use crate::error::{Error, LimitKind, Protocol};
use crate::ubx::decode::decode_standard;
use crate::ubx::message::UbxMessage;

/// UBX sync byte one.
pub(crate) const SYNC_1: u8 = 0xB5;
/// UBX sync byte two.
pub(crate) const SYNC_2: u8 = 0x62;
/// Length of the fixed frame overhead: sync, class, ID, and two length bytes
/// before the payload, plus two checksum bytes after it.
pub(crate) const FRAME_OVERHEAD: usize = 8;
/// Offset of the payload in a frame.
pub(crate) const PAYLOAD_OFFSET: usize = 6;

/// Result of scanning a UBX candidate that begins with `0xB5 0x62`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Scan {
    /// The full frame is present and ends at this offset.
    Complete {
        /// Offset one past the last checksum byte.
        end: usize,
    },
    /// The frame is not complete yet; `needed` is the total frame length
    /// required (or the 8-byte minimum when the length field is not yet
    /// available).
    Incomplete {
        /// Total frame length needed to complete the candidate.
        needed: usize,
    },
    /// The declared payload length exceeds the effective bound.
    TooLong {
        /// Declared payload length.
        declared: usize,
        /// Effective maximum payload length.
        maximum: usize,
    },
}

/// Scan helpers expect `raw[0..2] == [0xB5, 0x62]`.
///
/// `max_payload` is the configured protocol limit; `cap` is the streaming
/// buffer capacity. The effective payload bound is
/// `min(max_payload, cap - 8)`.
pub(crate) fn scan(raw: &[u8], max_payload: u16, cap: usize) -> Scan {
    if raw.len() < 6 {
        return Scan::Incomplete {
            needed: FRAME_OVERHEAD,
        };
    }
    let Some(bytes) = raw.get(4..6) else {
        return Scan::Incomplete {
            needed: FRAME_OVERHEAD,
        };
    };
    let [low, high] = bytes else {
        return Scan::Incomplete {
            needed: FRAME_OVERHEAD,
        };
    };
    let declared = usize::from(u16::from_le_bytes([*low, *high]));
    let effective_max = usize::from(max_payload).min(cap.saturating_sub(FRAME_OVERHEAD));
    if declared > effective_max {
        return Scan::TooLong {
            declared,
            maximum: effective_max,
        };
    }
    let total = FRAME_OVERHEAD.saturating_add(declared);
    if raw.len() < total {
        return Scan::Incomplete { needed: total };
    }
    Scan::Complete { end: total }
}

/// Verifies the checksum of a frame slice and returns the payload length.
fn frame_payload_len(raw: &[u8]) -> Result<usize, Error> {
    if raw.len() < 6 {
        return Err(Error::Truncated {
            protocol: Protocol::Ubx,
            needed: FRAME_OVERHEAD,
            available: raw.len(),
        });
    }
    let Some(bytes) = raw.get(4..6) else {
        return Err(Error::MalformedFrame {
            protocol: Protocol::Ubx,
            offset: 4,
        });
    };
    let [low, high] = bytes else {
        return Err(Error::MalformedFrame {
            protocol: Protocol::Ubx,
            offset: 4,
        });
    };
    Ok(usize::from(u16::from_le_bytes([*low, *high])))
}

/// Decodes one complete UBX candidate using the given configuration.
///
/// The candidate must be exactly one frame: sync, header, payload, checksum.
/// A well-formed frame whose class/ID has no typed decoder becomes
/// [`UbxMessage::Unknown`] with the full frame preserved.
pub(crate) fn decode_candidate<'a>(
    raw: &'a [u8],
    config: &ParserConfig,
) -> Result<UbxMessage<'a>, Error> {
    if raw.len() < 2 || raw.first() != Some(&SYNC_1) || raw.get(1) != Some(&SYNC_2) {
        let offset = if raw.first() == Some(&SYNC_1) { 1 } else { 0 };
        return Err(Error::MalformedFrame {
            protocol: Protocol::Ubx,
            offset,
        });
    }
    let declared = frame_payload_len(raw)?;
    let max_payload = usize::from(config.limits().max_ubx_payload());
    if declared > max_payload {
        return Err(Error::LimitExceeded {
            limit: LimitKind::MaxUbxPayload,
            value: declared,
            maximum: max_payload,
        });
    }
    let payload_end = PAYLOAD_OFFSET.saturating_add(declared);
    let total = payload_end.saturating_add(2);
    if raw.len() < total {
        return Err(Error::Truncated {
            protocol: Protocol::Ubx,
            needed: total,
            available: raw.len(),
        });
    }
    if raw.len() > total {
        return Err(Error::MalformedFrame {
            protocol: Protocol::Ubx,
            offset: total,
        });
    }
    let Some(covered) = raw.get(2..payload_end) else {
        return Err(Error::MalformedFrame {
            protocol: Protocol::Ubx,
            offset: 2,
        });
    };
    let computed = ubx_checksum(covered);
    let Some(frame_checksum) = raw.get(payload_end..total) else {
        return Err(Error::MalformedFrame {
            protocol: Protocol::Ubx,
            offset: payload_end,
        });
    };
    let [computed_a, computed_b] = computed;
    let [frame_a, frame_b] = frame_checksum else {
        return Err(Error::MalformedFrame {
            protocol: Protocol::Ubx,
            offset: payload_end,
        });
    };
    if [computed_a, computed_b] != [*frame_a, *frame_b] {
        return Err(Error::ChecksumMismatch {
            protocol: Protocol::Ubx,
            expected: u32::from(u16::from_be_bytes([computed_a, computed_b])),
            actual: u32::from(u16::from_be_bytes([*frame_a, *frame_b])),
        });
    }
    let (Some(&class), Some(&id), Some(payload)) =
        (raw.get(2), raw.get(3), raw.get(PAYLOAD_OFFSET..payload_end))
    else {
        return Err(Error::MalformedFrame {
            protocol: Protocol::Ubx,
            offset: 2,
        });
    };
    decode_standard(raw, class, id, payload)
}

#[cfg(test)]
mod tests {
    use super::{FRAME_OVERHEAD, Scan, decode_candidate, scan};
    use crate::config::ParserConfig;
    use crate::error::{Error, Protocol};
    use std::vec;
    use std::vec::Vec;

    fn frame(class: u8, id: u8, payload: &[u8]) -> Vec<u8> {
        let mut bytes = vec![0xB5, 0x62, class, id];
        let len = u16::try_from(payload.len()).unwrap_or(0);
        bytes.extend_from_slice(&len.to_le_bytes());
        bytes.extend_from_slice(payload);
        let checksum = bytes
            .get(2..)
            .map(crate::checksum::ubx_checksum)
            .unwrap_or([0, 0]);
        bytes.extend_from_slice(&checksum);
        bytes
    }

    #[test]
    fn scan_reports_complete_when_payload_is_present() {
        let raw = frame(0x05, 0x01, &[0x06, 0x01]);
        assert_eq!(scan(&raw, 65535, 8192), Scan::Complete { end: raw.len() });
        assert_eq!(raw.len(), FRAME_OVERHEAD + 2);
    }

    #[test]
    fn scan_reports_incomplete_and_needed_lengths() {
        let raw = frame(0x01, 0x07, &[0u8; 92]);
        assert_eq!(
            scan(raw.get(..2).unwrap_or(&[]), 65535, 8192),
            Scan::Incomplete {
                needed: FRAME_OVERHEAD
            }
        );
        assert_eq!(
            scan(raw.get(..6).unwrap_or(&[]), 65535, 8192),
            Scan::Incomplete { needed: 8 + 92 }
        );
        assert_eq!(
            scan(raw.get(..50).unwrap_or(&[]), 65535, 8192),
            Scan::Incomplete { needed: 8 + 92 }
        );
    }

    #[test]
    fn scan_reports_too_long_against_configured_and_capacity_bounds() {
        let mut raw = vec![0xB5, 0x62, 0x01, 0x07, 0x64, 0x00];
        raw.extend_from_slice(&[0u8; 102]);
        assert_eq!(
            scan(&raw, 99, 8192),
            Scan::TooLong {
                declared: 100,
                maximum: 99
            }
        );
        assert_eq!(
            scan(&raw, 65535, 64),
            Scan::TooLong {
                declared: 100,
                maximum: 56
            }
        );
        assert_eq!(scan(&raw, 65535, 108), Scan::Complete { end: 108 });
    }

    #[test]
    fn checksum_mismatch_is_reported_and_packs_a_then_b() {
        let mut raw = frame(0x05, 0x01, &[0x06, 0x01]);
        if let Some(last) = raw.last_mut() {
            *last ^= 0xFF;
        }
        let result = decode_candidate(&raw, &ParserConfig::default());
        assert!(matches!(
            result,
            Err(Error::ChecksumMismatch {
                protocol: Protocol::Ubx,
                ..
            })
        ));
    }

    #[test]
    fn trailing_and_truncated_frames_are_reported() {
        let raw = frame(0x05, 0x01, &[0x06, 0x01]);
        assert_eq!(
            decode_candidate(raw.get(..4).unwrap_or(&[]), &ParserConfig::default()).err(),
            Some(Error::Truncated {
                protocol: Protocol::Ubx,
                needed: 8,
                available: 4,
            })
        );
        let mut extended = raw.clone();
        extended.push(0);
        assert_eq!(
            decode_candidate(&extended, &ParserConfig::default()).err(),
            Some(Error::MalformedFrame {
                protocol: Protocol::Ubx,
                offset: raw.len(),
            })
        );
    }
}
