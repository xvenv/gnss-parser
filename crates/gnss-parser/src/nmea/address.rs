//! NMEA address parsing.
//!
//! A standard address is five ASCII alphanumeric characters: a two-character
//! talker identifier and a three-character formatter. An address beginning
//! with `P` is proprietary; its variable-length token and manufacturer
//! mnemonic are preserved.

use crate::error::{Error, Protocol};
use crate::nmea::sentence::TalkerId;

/// Smallest accepted proprietary address token length.
const MIN_PROPRIETARY_LEN: usize = 2;

/// Largest accepted proprietary address token length.
const MAX_PROPRIETARY_LEN: usize = 16;

/// Standard address token length.
const STANDARD_LEN: usize = 5;

/// Parsed sentence address.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Address<'a> {
    /// A standard five-character talker and formatter address.
    Standard {
        /// Talker identifier from the first two characters.
        talker: TalkerId,
        /// Three formatter characters.
        formatter: &'a [u8],
    },
    /// A proprietary address beginning with `P`.
    Proprietary {
        /// Full address token.
        address: &'a [u8],
        /// Manufacturer mnemonic: up to three characters after `P`.
        manufacturer: &'a [u8],
    },
}

fn invalid(offset: usize) -> Error {
    Error::InvalidAddress {
        protocol: Protocol::Nmea,
        offset,
    }
}

/// Parses and validates an address token.
///
/// `offset` is the byte offset of the address within the frame for error
/// reporting; the address starts at offset 1 (after `$`).
pub(crate) fn parse<'a>(address: &'a [u8]) -> Result<Address<'a>, Error> {
    if address.is_empty() {
        return Err(invalid(1));
    }
    for (index, &byte) in address.iter().enumerate() {
        if !byte.is_ascii_alphanumeric() {
            return Err(invalid(1usize.saturating_add(index)));
        }
    }
    if address.first() == Some(&b'P') {
        if address.len() < MIN_PROPRIETARY_LEN || address.len() > MAX_PROPRIETARY_LEN {
            return Err(invalid(1));
        }
        let manufacturer_end = address.len().min(4);
        let manufacturer = address.get(1..manufacturer_end).unwrap_or(&[]);
        return Ok(Address::Proprietary {
            address,
            manufacturer,
        });
    }
    if address.len() != STANDARD_LEN {
        return Err(invalid(1));
    }
    let talker_bytes = address.get(..2).unwrap_or(&[]);
    let formatter = address.get(2..).unwrap_or(&[]);
    let talker = match talker_bytes {
        [first, second] => TalkerId::from_bytes([*first, *second]),
        _ => return Err(invalid(1)),
    };
    Ok(Address::Standard { talker, formatter })
}

#[cfg(test)]
mod tests {
    use super::{Address, parse};
    use crate::error::{Error, Protocol};
    use crate::nmea::sentence::TalkerId;

    #[test]
    fn standard_address_splits_talker_and_formatter() {
        assert_eq!(
            parse(b"GPGGA"),
            Ok(Address::Standard {
                talker: TalkerId::Gps,
                formatter: b"GGA".as_slice(),
            })
        );
        assert_eq!(
            parse(b"GNGSA"),
            Ok(Address::Standard {
                talker: TalkerId::Multi,
                formatter: b"GSA".as_slice(),
            })
        );
        assert_eq!(
            parse(b"XXRMC"),
            Ok(Address::Standard {
                talker: TalkerId::Other(*b"XX"),
                formatter: b"RMC".as_slice(),
            })
        );
    }

    #[test]
    fn proprietary_address_preserves_token_and_manufacturer() {
        assert_eq!(
            parse(b"PUBX"),
            Ok(Address::Proprietary {
                address: b"PUBX".as_slice(),
                manufacturer: b"UBX".as_slice(),
            })
        );
        assert_eq!(
            parse(b"PGRMZ"),
            Ok(Address::Proprietary {
                address: b"PGRMZ".as_slice(),
                manufacturer: b"GRM".as_slice(),
            })
        );
        assert_eq!(
            parse(b"PMGNST"),
            Ok(Address::Proprietary {
                address: b"PMGNST".as_slice(),
                manufacturer: b"MGN".as_slice(),
            })
        );
        assert_eq!(
            parse(b"PAB"),
            Ok(Address::Proprietary {
                address: b"PAB".as_slice(),
                manufacturer: b"AB".as_slice(),
            })
        );
    }

    #[test]
    fn invalid_addresses_report_an_offset() {
        assert_eq!(
            parse(b""),
            Err(Error::InvalidAddress {
                protocol: Protocol::Nmea,
                offset: 1,
            })
        );
        assert_eq!(
            parse(b"GPG"),
            Err(Error::InvalidAddress {
                protocol: Protocol::Nmea,
                offset: 1,
            })
        );
        assert_eq!(
            parse(b"GPGGAX"),
            Err(Error::InvalidAddress {
                protocol: Protocol::Nmea,
                offset: 1,
            })
        );
        assert_eq!(
            parse(b"GP-GGA"),
            Err(Error::InvalidAddress {
                protocol: Protocol::Nmea,
                offset: 3,
            })
        );
        assert_eq!(
            parse(b"P"),
            Err(Error::InvalidAddress {
                protocol: Protocol::Nmea,
                offset: 1,
            })
        );
        let too_long = b"PABCDEFGHIJKLMNOPQ";
        assert_eq!(
            parse(too_long),
            Err(Error::InvalidAddress {
                protocol: Protocol::Nmea,
                offset: 1,
            })
        );
    }
}
