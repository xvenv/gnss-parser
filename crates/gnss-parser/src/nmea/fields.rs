//! NMEA field splitting and scalar parsing.
//!
//! All helpers treat field bytes as hostile: grammar is checked before values
//! are interpreted, arithmetic is checked, and every failure maps to a typed
//! [`Error`] carrying the one-based field index. An empty field is never
//! treated as zero; callers decide whether an empty value is `None` or a
//! malformed required field.

use crate::coordinate::{Latitude, Longitude};
use crate::error::{Error, Protocol};
use crate::time::{UtcDate, UtcTime};

/// Powers of ten used to scale fractional coordinate digits.
const POW10: [f64; 13] = [
    1.0,
    10.0,
    100.0,
    1_000.0,
    10_000.0,
    100_000.0,
    1_000_000.0,
    10_000_000.0,
    100_000_000.0,
    1_000_000_000.0,
    10_000_000_000.0,
    100_000_000_000.0,
    1_000_000_000_000.0,
];

pub(crate) fn malformed(field: usize) -> Error {
    Error::MalformedField {
        protocol: Protocol::Nmea,
        field,
    }
}

pub(crate) fn out_of_range(field: usize) -> Error {
    Error::OutOfRange {
        protocol: Protocol::Nmea,
        field,
    }
}

pub(crate) fn invalid_datetime(field: usize) -> Error {
    Error::InvalidDateTime {
        protocol: Protocol::Nmea,
        field,
    }
}

pub(crate) fn extra_field(field: usize) -> Error {
    Error::ExtraField {
        protocol: Protocol::Nmea,
        field,
    }
}

pub(crate) fn missing_field(field: usize) -> Error {
    Error::MissingField {
        protocol: Protocol::Nmea,
        field,
    }
}

/// Returns whether `field` equals `expected` byte for byte.
pub(crate) fn exact(field: &[u8], expected: &[u8]) -> bool {
    field == expected
}

/// A cursor over the comma-separated data fields of a sentence.
///
/// A sentence without a comma has no fields; a comma followed by an empty
/// string has one empty field. That distinction is preserved.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Fields<'a> {
    rest: Option<&'a [u8]>,
}

impl<'a> Fields<'a> {
    /// Creates an empty cursor for a sentence that has no comma.
    pub(crate) const fn empty() -> Self {
        Self { rest: None }
    }

    /// Creates a cursor over the bytes after the address comma.
    pub(crate) const fn new(fields: &'a [u8]) -> Self {
        Self { rest: Some(fields) }
    }

    /// Returns the next field, or `None` once all fields are consumed.
    pub(crate) fn next(&mut self) -> Option<&'a [u8]> {
        let rest = self.rest?;
        match rest.iter().position(|&byte| byte == b',') {
            Some(comma) => {
                let field = rest.get(..comma).unwrap_or(&[]);
                let after = rest.get(comma.saturating_add(1)..).unwrap_or(&[]);
                self.rest = Some(after);
                Some(field)
            }
            None => {
                self.rest = None;
                Some(rest)
            }
        }
    }

    /// Counts the fields that remain without consuming this cursor.
    pub(crate) fn count_remaining(self) -> usize {
        let mut this = self;
        let mut count = 0usize;
        while this.next().is_some() {
            count = count.saturating_add(1);
        }
        count
    }

    /// Returns the bytes of all unread fields, without a leading comma.
    pub(crate) const fn remaining(&self) -> Option<&'a [u8]> {
        self.rest
    }
}

/// A cursor that pairs each field with its one-based wire index.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Reader<'a> {
    fields: Fields<'a>,
    next_index: usize,
}

impl<'a> Reader<'a> {
    pub(crate) const fn new(fields: Fields<'a>) -> Self {
        Self {
            fields,
            next_index: 1,
        }
    }

    /// Returns the next field and its one-based index.
    pub(crate) fn next(&mut self) -> Option<(&'a [u8], usize)> {
        let field = self.fields.next()?;
        let index = self.next_index;
        self.next_index = self.next_index.saturating_add(1);
        Some((field, index))
    }

    /// Returns the next field, reporting `MissingField` when none remains.
    pub(crate) fn required(&mut self) -> Result<(&'a [u8], usize), Error> {
        match self.next() {
            Some(pair) => Ok(pair),
            None => Err(missing_field(self.next_index)),
        }
    }

    /// Returns the index of the next unread field.
    pub(crate) fn next_index(&self) -> usize {
        self.next_index
    }

    /// Counts the remaining fields without consuming the reader.
    pub(crate) fn remaining_count(&self) -> usize {
        self.fields.count_remaining()
    }

    /// Returns the bytes of all unread fields, without a leading comma.
    pub(crate) const fn remaining(&self) -> Option<&'a [u8]> {
        self.fields.remaining()
    }

    /// Consumes the reader and returns its underlying field cursor.
    pub(crate) const fn into_fields(self) -> Fields<'a> {
        self.fields
    }
}

fn digit(byte: u8) -> Option<u8> {
    match byte {
        b'0'..=b'9' => Some(byte.saturating_sub(b'0')),
        _ => None,
    }
}

fn hex_digit(byte: u8) -> Option<u8> {
    match byte {
        b'0'..=b'9' => Some(byte.saturating_sub(b'0')),
        b'a'..=b'f' => Some(byte.saturating_sub(b'a').saturating_add(10)),
        b'A'..=b'F' => Some(byte.saturating_sub(b'A').saturating_add(10)),
        _ => None,
    }
}

/// Parses an unsigned decimal integer of arbitrary length.
pub(crate) fn parse_u64(field: &[u8], index: usize) -> Result<u64, Error> {
    if field.is_empty() {
        return Err(malformed(index));
    }
    let mut value = 0u64;
    for &byte in field {
        let digit = digit(byte).ok_or_else(|| malformed(index))?;
        value = value
            .checked_mul(10)
            .and_then(|partial| partial.checked_add(u64::from(digit)))
            .ok_or_else(|| out_of_range(index))?;
    }
    Ok(value)
}

/// Parses an unsigned decimal integer in `0..=255`.
pub(crate) fn parse_u8(field: &[u8], index: usize) -> Result<u8, Error> {
    let value = parse_u64(field, index)?;
    u8::try_from(value).map_err(|_| out_of_range(index))
}

/// Parses an unsigned decimal integer in `0..=maximum`.
pub(crate) fn parse_u8_bounded(field: &[u8], index: usize, maximum: u8) -> Result<u8, Error> {
    let value = parse_u8(field, index)?;
    if value > maximum {
        return Err(out_of_range(index));
    }
    Ok(value)
}

/// Parses an unsigned decimal integer in `minimum..=maximum`.
pub(crate) fn parse_u8_range(
    field: &[u8],
    index: usize,
    minimum: u8,
    maximum: u8,
) -> Result<u8, Error> {
    let value = parse_u8(field, index)?;
    if value < minimum || value > maximum {
        return Err(out_of_range(index));
    }
    Ok(value)
}

/// Parses an unsigned decimal integer in `0..=maximum`.
pub(crate) fn parse_u16_bounded(field: &[u8], index: usize, maximum: u16) -> Result<u16, Error> {
    let value = parse_u64(field, index)?;
    let value = u16::try_from(value).map_err(|_| out_of_range(index))?;
    if value > maximum {
        return Err(out_of_range(index));
    }
    Ok(value)
}

/// Parses an optional unsigned decimal integer in `0..=maximum`.
pub(crate) fn parse_optional_u8_bounded(
    field: &[u8],
    index: usize,
    maximum: u8,
) -> Result<Option<u8>, Error> {
    if field.is_empty() {
        return Ok(None);
    }
    parse_u8_bounded(field, index, maximum).map(Some)
}

/// Parses an optional unsigned decimal integer in `0..=maximum`.
pub(crate) fn parse_optional_u16_bounded(
    field: &[u8],
    index: usize,
    maximum: u16,
) -> Result<Option<u16>, Error> {
    if field.is_empty() {
        return Ok(None);
    }
    parse_u16_bounded(field, index, maximum).map(Some)
}

/// Parses an optional one- or two-digit hexadecimal byte.
pub(crate) fn parse_optional_hex_u8(field: &[u8], index: usize) -> Result<Option<u8>, Error> {
    if field.is_empty() {
        return Ok(None);
    }
    parse_hex_u8(field, index).map(Some)
}

/// Parses exactly `count` decimal digits into an unsigned integer.
pub(crate) fn parse_fixed_digits(field: &[u8], index: usize, count: usize) -> Result<u32, Error> {
    if field.len() != count {
        return Err(malformed(index));
    }
    let mut value = 0u32;
    for &byte in field {
        let digit = digit(byte).ok_or_else(|| malformed(index))?;
        value = value
            .checked_mul(10)
            .and_then(|partial| partial.checked_add(u32::from(digit)))
            .ok_or_else(|| out_of_range(index))?;
    }
    Ok(value)
}

/// Parses one or two hexadecimal digits into a byte.
pub(crate) fn parse_hex_u8(field: &[u8], index: usize) -> Result<u8, Error> {
    if field.is_empty() {
        return Err(malformed(index));
    }
    if field.len() > 2 {
        return Err(out_of_range(index));
    }
    let mut value = 0u8;
    for &byte in field {
        let digit = hex_digit(byte).ok_or_else(|| malformed(index))?;
        value = value
            .checked_mul(16)
            .and_then(|partial| partial.checked_add(digit))
            .ok_or_else(|| out_of_range(index))?;
    }
    Ok(value)
}

/// Parses a signed decimal integer in `minimum..=maximum`.
pub(crate) fn parse_i8_in_range(
    field: &[u8],
    index: usize,
    minimum: i8,
    maximum: i8,
) -> Result<i8, Error> {
    let (negative, digits) = match field.first() {
        Some(b'-') => (true, field.get(1..).unwrap_or(&[])),
        Some(b'+') => (false, field.get(1..).unwrap_or(&[])),
        Some(_) => (false, field),
        None => return Err(malformed(index)),
    };
    if digits.is_empty() {
        return Err(malformed(index));
    }
    let magnitude = parse_u64(digits, index)?;
    let value: i64 = if negative {
        let Ok(magnitude) = i64::try_from(magnitude) else {
            return Err(out_of_range(index));
        };
        magnitude.checked_neg().ok_or_else(|| out_of_range(index))?
    } else {
        i64::try_from(magnitude).map_err(|_| out_of_range(index))?
    };
    if value < i64::from(minimum) || value > i64::from(maximum) {
        return Err(out_of_range(index));
    }
    i8::try_from(value).map_err(|_| out_of_range(index))
}

/// Parses a plain decimal number with an optional sign.
///
/// The accepted grammar is `[+-]?[0-9]+(\.[0-9]+)?`. Exponents, leading dots,
/// trailing dots, and non-finite results are rejected.
pub(crate) fn parse_f64(field: &[u8], index: usize) -> Result<f64, Error> {
    let digits = match field.first() {
        Some(b'+') | Some(b'-') => field.get(1..).unwrap_or(&[]),
        Some(_) => field,
        None => return Err(malformed(index)),
    };
    if digits.is_empty() {
        return Err(malformed(index));
    }
    let mut seen_dot = false;
    let mut digits_before_dot = 0usize;
    let mut digits_after_dot = 0usize;
    for &byte in digits {
        match byte {
            b'0'..=b'9' => {
                if seen_dot {
                    digits_after_dot = digits_after_dot.saturating_add(1);
                } else {
                    digits_before_dot = digits_before_dot.saturating_add(1);
                }
            }
            b'.' if !seen_dot => seen_dot = true,
            _ => return Err(malformed(index)),
        }
    }
    if digits_before_dot == 0 || (seen_dot && digits_after_dot == 0) {
        return Err(malformed(index));
    }
    let text = core::str::from_utf8(field).map_err(|_| malformed(index))?;
    let value: f64 = text.parse().map_err(|_| out_of_range(index))?;
    if value.is_finite() {
        Ok(value)
    } else {
        Err(out_of_range(index))
    }
}

/// Parses an optional non-negative decimal number.
pub(crate) fn parse_optional_non_negative_f64(
    field: &[u8],
    index: usize,
) -> Result<Option<f64>, Error> {
    if field.is_empty() {
        return Ok(None);
    }
    let value = parse_f64(field, index)?;
    if value < 0.0 {
        return Err(out_of_range(index));
    }
    Ok(Some(value))
}

/// Parses an optional decimal number.
pub(crate) fn parse_optional_f64(field: &[u8], index: usize) -> Result<Option<f64>, Error> {
    if field.is_empty() {
        return Ok(None);
    }
    parse_f64(field, index).map(Some)
}

/// Parses an optional course or orientation in degrees, `0..=360`.
pub(crate) fn parse_optional_course_deg(field: &[u8], index: usize) -> Result<Option<f64>, Error> {
    if field.is_empty() {
        return Ok(None);
    }
    let value = parse_f64(field, index)?;
    if !(0.0..=360.0).contains(&value) {
        return Err(out_of_range(index));
    }
    Ok(Some(value))
}

/// Parses an optional UTC time of day.
pub(crate) fn parse_optional_time(field: &[u8], index: usize) -> Result<Option<UtcTime>, Error> {
    if field.is_empty() {
        return Ok(None);
    }
    parse_time(field, index).map(Some)
}

/// Parses `hhmmss` with an optional `.fraction` of up to nine digits.
pub(crate) fn parse_time(field: &[u8], index: usize) -> Result<UtcTime, Error> {
    let (whole, fraction) = match field.iter().position(|&byte| byte == b'.') {
        Some(dot) => (
            field.get(..dot).unwrap_or(&[]),
            Some(field.get(dot.saturating_add(1)..).unwrap_or(&[])),
        ),
        None => (field, None),
    };
    if whole.len() != 6 {
        return Err(malformed(index));
    }
    let hour = two_digits(whole.get(0..2).unwrap_or(&[])).ok_or_else(|| malformed(index))?;
    let minute = two_digits(whole.get(2..4).unwrap_or(&[])).ok_or_else(|| malformed(index))?;
    let second = two_digits(whole.get(4..6).unwrap_or(&[])).ok_or_else(|| malformed(index))?;
    let nanosecond = match fraction {
        None => 0u32,
        Some(bytes) => {
            if bytes.is_empty() || bytes.len() > 9 {
                return Err(malformed(index));
            }
            let mut value = 0u32;
            for &byte in bytes {
                let digit = digit(byte).ok_or_else(|| malformed(index))?;
                value = value
                    .checked_mul(10)
                    .and_then(|partial| partial.checked_add(u32::from(digit)))
                    .ok_or_else(|| malformed(index))?;
            }
            let mut scale = 9usize.saturating_sub(bytes.len());
            while scale > 0 {
                value = value.checked_mul(10).ok_or_else(|| malformed(index))?;
                scale = scale.saturating_sub(1);
            }
            value
        }
    };
    UtcTime::new(hour, minute, second, nanosecond).map_err(|_| invalid_datetime(index))
}

/// Parses an RMC `ddmmyy` date.
pub(crate) fn parse_date_ddmmyy(field: &[u8], index: usize) -> Result<UtcDate, Error> {
    if field.len() != 6 {
        return Err(malformed(index));
    }
    let day = two_digits(field.get(0..2).unwrap_or(&[])).ok_or_else(|| malformed(index))?;
    let month = two_digits(field.get(2..4).unwrap_or(&[])).ok_or_else(|| malformed(index))?;
    let year = two_digits(field.get(4..6).unwrap_or(&[])).ok_or_else(|| malformed(index))?;
    UtcDate::from_two_digit_year(year, month, day).map_err(|_| invalid_datetime(index))
}

fn two_digits(bytes: &[u8]) -> Option<u8> {
    let [high, low] = bytes else {
        return None;
    };
    let high = digit(*high)?;
    let low = digit(*low)?;
    high.checked_mul(10)?.checked_add(low)
}

/// Parses an optional NMEA latitude pair (`ddmm.mmmm`, `N`/`S`).
///
/// Both fields empty yields `None`. A value without a hemisphere, or a
/// hemisphere without a value, is a malformed field.
pub(crate) fn parse_latitude(
    value: &[u8],
    value_index: usize,
    hemisphere: &[u8],
    hemisphere_index: usize,
) -> Result<Option<Latitude>, Error> {
    let Some(degrees) = coordinate_value(value, value_index, hemisphere, hemisphere_index, true)?
    else {
        return Ok(None);
    };
    Latitude::from_degrees(degrees)
        .map(Some)
        .map_err(|_| out_of_range(value_index))
}

/// Parses an optional NMEA longitude pair (`dddmm.mmmm`, `E`/`W`).
///
/// Both fields empty yields `None`. A value without a hemisphere, or a
/// hemisphere without a value, is a malformed field.
pub(crate) fn parse_longitude(
    value: &[u8],
    value_index: usize,
    hemisphere: &[u8],
    hemisphere_index: usize,
) -> Result<Option<Longitude>, Error> {
    let Some(degrees) = coordinate_value(value, value_index, hemisphere, hemisphere_index, false)?
    else {
        return Ok(None);
    };
    Longitude::from_degrees(degrees)
        .map(Some)
        .map_err(|_| out_of_range(value_index))
}

fn coordinate_value(
    value: &[u8],
    value_index: usize,
    hemisphere: &[u8],
    hemisphere_index: usize,
    latitude: bool,
) -> Result<Option<f64>, Error> {
    if value.is_empty() && hemisphere.is_empty() {
        return Ok(None);
    }
    if value.is_empty() {
        return Err(malformed(hemisphere_index));
    }
    if hemisphere.len() != 1 {
        return Err(malformed(hemisphere_index));
    }
    let (positive, negative) = if latitude { (b'N', b'S') } else { (b'E', b'W') };
    let is_negative = match hemisphere.first() {
        Some(&byte) if byte == positive => false,
        Some(&byte) if byte == negative => true,
        _ => return Err(malformed(hemisphere_index)),
    };
    let magnitude = coordinate_magnitude(value, value_index, latitude)?;
    Ok(Some(if is_negative { -magnitude } else { magnitude }))
}

fn coordinate_magnitude(value: &[u8], index: usize, latitude: bool) -> Result<f64, Error> {
    let (whole, fraction) = match value.iter().position(|&byte| byte == b'.') {
        Some(dot) => (
            value.get(..dot).unwrap_or(&[]),
            Some(value.get(dot.saturating_add(1)..).unwrap_or(&[])),
        ),
        None => (value, None),
    };
    if whole.len() < 3 || !whole.iter().all(|byte| byte.is_ascii_digit()) {
        return Err(malformed(index));
    }
    let split = whole.len().saturating_sub(2);
    let degrees = parse_u64(whole.get(..split).unwrap_or(&[]), index)?;
    let minutes_int = parse_u64(whole.get(split..).unwrap_or(&[]), index)?;
    let mut fraction_value = 0u64;
    let mut fraction_digits = 0usize;
    if let Some(bytes) = fraction {
        if bytes.is_empty() || bytes.len() > 12 {
            return Err(malformed(index));
        }
        for &byte in bytes {
            let digit = digit(byte).ok_or_else(|| malformed(index))?;
            fraction_value = fraction_value
                .checked_mul(10)
                .and_then(|partial| partial.checked_add(u64::from(digit)))
                .ok_or_else(|| out_of_range(index))?;
        }
        fraction_digits = bytes.len();
    }
    if minutes_int >= 60 {
        return Err(out_of_range(index));
    }
    let scale = POW10.get(fraction_digits).copied().unwrap_or(1.0);
    let minutes = (minutes_int as f64) + (fraction_value as f64) / scale;
    let total = (degrees as f64) + minutes / 60.0;
    let maximum = if latitude { 90.0 } else { 180.0 };
    if !total.is_finite() || total > maximum {
        return Err(out_of_range(index));
    }
    Ok(total)
}

#[cfg(test)]
mod tests {
    use super::{
        Fields, Reader, coordinate_magnitude, exact, parse_date_ddmmyy, parse_f64,
        parse_fixed_digits, parse_hex_u8, parse_i8_in_range, parse_latitude, parse_longitude,
        parse_time, parse_u8, parse_u8_range, parse_u16_bounded, parse_u64,
    };
    use crate::error::{Error, Protocol};

    fn malformed(field: usize) -> Error {
        Error::MalformedField {
            protocol: Protocol::Nmea,
            field,
        }
    }

    fn out_of_range(field: usize) -> Error {
        Error::OutOfRange {
            protocol: Protocol::Nmea,
            field,
        }
    }

    #[test]
    fn fields_preserve_empty_and_trailing_segments() {
        let mut fields = Fields::new(b"a,,b,");
        assert_eq!(fields.next(), Some(b"a".as_slice()));
        assert_eq!(fields.next(), Some(b"".as_slice()));
        assert_eq!(fields.next(), Some(b"b".as_slice()));
        assert_eq!(fields.next(), Some(b"".as_slice()));
        assert_eq!(fields.next(), None);

        let mut single = Fields::new(b"");
        assert_eq!(single.next(), Some(b"".as_slice()));
        assert_eq!(single.next(), None);

        let mut empty = Fields::empty();
        assert_eq!(empty.next(), None);
    }

    #[test]
    fn fields_count_remaining_does_not_consume() {
        let fields = Fields::new(b"a,b,c");
        assert_eq!(fields.count_remaining(), 3);
        assert_eq!(fields.count_remaining(), 3);
    }

    #[test]
    fn reader_numbers_fields_from_one_and_reports_the_missing_index() {
        let mut reader = Reader::new(Fields::new(b"a,b"));
        assert_eq!(reader.required().map(|v| v.1), Ok(1));
        assert_eq!(reader.required().map(|v| v.1), Ok(2));
        assert_eq!(reader.required(), Err(super::missing_field(3)));
        assert_eq!(reader.next_index(), 3);
    }

    #[test]
    fn integer_parsers_accept_digits_and_reject_other_grammar() {
        assert_eq!(parse_u64(b"0", 1), Ok(0));
        assert_eq!(parse_u64(b"123456789", 1), Ok(123_456_789));
        assert_eq!(parse_u64(b"", 1), Err(malformed(1)));
        assert_eq!(parse_u64(b"-1", 1), Err(malformed(1)));
        assert_eq!(parse_u64(b"1x", 1), Err(malformed(1)));
        assert_eq!(
            parse_u64(b"999999999999999999999999", 1),
            Err(out_of_range(1))
        );

        assert_eq!(parse_u8(b"08", 2), Ok(8));
        assert_eq!(parse_u8(b"255", 2), Ok(255));
        assert_eq!(parse_u8(b"256", 2), Err(out_of_range(2)));
        assert_eq!(parse_u8(b"-1", 2), Err(malformed(2)));

        assert_eq!(parse_u8_range(b"1", 1, 1, 9), Ok(1));
        assert_eq!(parse_u8_range(b"0", 1, 1, 9), Err(out_of_range(1)));
        assert_eq!(parse_u8_range(b"10", 1, 1, 9), Err(out_of_range(1)));

        assert_eq!(parse_u16_bounded(b"4095", 14, 4095), Ok(4095));
        assert_eq!(parse_u16_bounded(b"4096", 14, 4095), Err(out_of_range(14)));
        assert_eq!(parse_u16_bounded(b"", 14, 4095), Err(malformed(14)));
    }

    #[test]
    fn fixed_digits_and_hex_parsers_are_exact() {
        assert_eq!(parse_fixed_digits(b"2004", 4, 4), Ok(2004));
        assert_eq!(parse_fixed_digits(b"20", 4, 4), Err(malformed(4)));
        assert_eq!(parse_fixed_digits(b"20x4", 4, 4), Err(malformed(4)));

        assert_eq!(parse_hex_u8(b"0", 1), Ok(0));
        assert_eq!(parse_hex_u8(b"F", 1), Ok(15));
        assert_eq!(parse_hex_u8(b"0f", 1), Ok(15));
        assert_eq!(parse_hex_u8(b"FF", 1), Ok(255));
        assert_eq!(parse_hex_u8(b"", 1), Err(malformed(1)));
        assert_eq!(parse_hex_u8(b"G", 1), Err(malformed(1)));
        assert_eq!(parse_hex_u8(b"FFF", 1), Err(out_of_range(1)));
    }

    #[test]
    fn signed_integer_parser_handles_signs_and_bounds() {
        assert_eq!(parse_i8_in_range(b"0", 5, -13, 13), Ok(0));
        assert_eq!(parse_i8_in_range(b"13", 5, -13, 13), Ok(13));
        assert_eq!(parse_i8_in_range(b"-13", 5, -13, 13), Ok(-13));
        assert_eq!(parse_i8_in_range(b"+2", 5, -13, 13), Ok(2));
        assert_eq!(parse_i8_in_range(b"-14", 5, -13, 13), Err(out_of_range(5)));
        assert_eq!(parse_i8_in_range(b"14", 5, -13, 13), Err(out_of_range(5)));
        assert_eq!(parse_i8_in_range(b"-", 5, -13, 13), Err(malformed(5)));
        assert_eq!(parse_i8_in_range(b"+", 5, -13, 13), Err(malformed(5)));
        assert_eq!(parse_i8_in_range(b"", 5, -13, 13), Err(malformed(5)));
        assert_eq!(parse_i8_in_range(b"x", 5, -13, 13), Err(malformed(5)));
    }

    #[test]
    fn decimal_parser_accepts_plain_numbers_only() {
        assert_eq!(parse_f64(b"0", 1), Ok(0.0));
        assert_eq!(parse_f64(b"1.5", 1), Ok(1.5));
        assert_eq!(parse_f64(b"-1.5", 1), Ok(-1.5));
        assert_eq!(parse_f64(b"+2.25", 1), Ok(2.25));
        assert_eq!(parse_f64(b"0.000", 1), Ok(0.0));

        for bad in [
            b"".as_slice(),
            b"-",
            b"+",
            b".5",
            b"5.",
            b"1e3",
            b"1,2",
            b"1 ",
            b"abc",
        ] {
            assert_eq!(parse_f64(bad, 1), Err(malformed(1)), "{bad:?}");
        }
        assert_eq!(parse_f64(b"1e", 1), Err(malformed(1)));
        let huge = [b'9'; 400];
        assert_eq!(parse_f64(&huge, 1), Err(out_of_range(1)));
    }

    #[test]
    fn time_parser_handles_fractions_and_ranges() {
        assert_eq!(
            parse_time(b"092725", 1).map(|time| (
                time.hour(),
                time.minute(),
                time.second(),
                time.nanosecond()
            )),
            Ok((9, 27, 25, 0))
        );
        let parsed = parse_time(b"092725.50", 1);
        assert_eq!(
            parsed.map(|time| (time.hour(), time.minute(), time.second(), time.nanosecond())),
            Ok((9, 27, 25, 500_000_000))
        );
        let parsed = parse_time(b"235959.999999999", 1);
        assert_eq!(
            parsed.map(|time| (time.hour(), time.minute(), time.second(), time.nanosecond())),
            Ok((23, 59, 59, 999_999_999))
        );
        let parsed = parse_time(b"235960", 1);
        assert_eq!(parsed.map(|time| time.second()), Ok(60));
        let parsed = parse_time(b"000000.000000001", 1);
        assert_eq!(parsed.map(|time| time.nanosecond()), Ok(1));
    }

    #[test]
    fn time_parser_rejects_bad_grammar_and_ranges() {
        for bad in [
            b"".as_slice(),
            b"09272",
            b"0927250",
            b"09272x",
            b"092725.",
            b"092725.1234567890",
            b"092725.12x",
        ] {
            assert!(parse_time(bad, 3).is_err(), "{bad:?}");
        }
        assert_eq!(parse_time(b"240000", 3), Err(super::invalid_datetime(3)));
        assert_eq!(parse_time(b"096000", 3), Err(super::invalid_datetime(3)));
        assert_eq!(parse_time(b"090061", 3), Err(super::invalid_datetime(3)));
    }

    #[test]
    fn date_parser_uses_the_two_digit_window_and_validates() {
        assert_eq!(
            parse_date_ddmmyy(b"230394", 9).map(|date| date.year()),
            Ok(1994)
        );
        assert_eq!(
            parse_date_ddmmyy(b"010100", 9).map(|date| date.year()),
            Ok(2000)
        );
        assert_eq!(
            parse_date_ddmmyy(b"291204", 9).map(|date| date.day()),
            Ok(29)
        );
        assert_eq!(parse_date_ddmmyy(b"23039", 9), Err(malformed(9)));
        assert_eq!(
            parse_date_ddmmyy(b"290203", 9),
            Err(super::invalid_datetime(9))
        );
        assert_eq!(
            parse_date_ddmmyy(b"290204", 9).map(|date| date.year()),
            Ok(2004)
        );
        assert_eq!(
            parse_date_ddmmyy(b"320100", 9),
            Err(super::invalid_datetime(9))
        );
        assert_eq!(
            parse_date_ddmmyy(b"010100", 9).map(|date| (date.year(), date.month(), date.day())),
            Ok((2000, 1, 1))
        );
    }

    #[test]
    fn latitude_parser_converts_degrees_and_minutes() {
        let latitude = parse_latitude(b"4717.11399", 2, b"N", 3);
        assert!(matches!(
            latitude,
            Ok(Some(value)) if (value.degrees() - 47.285_233_166_666_67).abs() < 1e-12
        ));

        let south = parse_latitude(b"3352.5000", 2, b"S", 3);
        assert!(matches!(
            south,
            Ok(Some(value)) if (value.degrees() - -33.875).abs() < 1e-12
        ));

        assert_eq!(parse_latitude(b"", 2, b"", 3), Ok(None));
    }

    #[test]
    fn longitude_parser_handles_three_digit_degrees() {
        let longitude = parse_longitude(b"00833.91590", 4, b"E", 5);
        assert!(matches!(
            longitude,
            Ok(Some(value)) if (value.degrees() - 8.565_265).abs() < 1e-12
        ));

        let west = parse_longitude(b"12118.85961", 4, b"W", 5);
        assert!(matches!(
            west,
            Ok(Some(value)) if (value.degrees() - -121.314_326_833_333_33).abs() < 1e-12
        ));

        assert_eq!(parse_longitude(b"", 4, b"", 5), Ok(None));
    }

    #[test]
    fn coordinate_parser_rejects_malformed_and_out_of_range_values() {
        assert_eq!(parse_latitude(b"4717.1", 2, b"X", 3), Err(malformed(3)));
        assert_eq!(parse_latitude(b"4717.1", 2, b"", 3), Err(malformed(3)));
        assert_eq!(parse_latitude(b"", 2, b"N", 3), Err(malformed(3)));
        assert_eq!(parse_latitude(b"4717.1", 2, b"N", 3).map(|_| ()), Ok(()));
        assert_eq!(parse_latitude(b"9017.1", 2, b"N", 3), Err(out_of_range(2)));
        assert_eq!(parse_latitude(b"4760.0", 2, b"N", 3), Err(out_of_range(2)));
        assert_eq!(parse_latitude(b"47x7.1", 2, b"N", 3), Err(malformed(2)));
        assert_eq!(
            parse_longitude(b"18100.0", 4, b"E", 5),
            Err(out_of_range(4))
        );
        assert_eq!(
            parse_longitude(b"12118.85961", 4, b"N", 5),
            Err(malformed(5))
        );
        assert_eq!(
            coordinate_magnitude(b"1218.34", 2, true).map(|_| ()),
            Ok(())
        );
        assert_eq!(
            coordinate_magnitude(b"12.34", 2, true).map(|_| ()),
            Err(malformed(2))
        );
    }

    #[test]
    fn exact_compares_whole_fields_only() {
        assert!(exact(b"M", b"M"));
        assert!(!exact(b"MM", b"M"));
        assert!(!exact(b"", b"M"));
    }
}
