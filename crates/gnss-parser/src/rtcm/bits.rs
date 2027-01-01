//! Bounds-checked, most-significant-bit-first reads for RTCM payloads.
//!
//! RTCM payload fields are bit fields of arbitrary width packed big-endian
//! from the first payload bit. Every helper returns `None` when the requested
//! range is outside the payload; callers validate payload lengths first, so a
//! `None` here is a defensive outcome rather than an expected error path.

/// Cursor over a payload's bits, most significant bit first.
#[derive(Debug, Clone, Copy)]
pub(crate) struct BitReader<'a> {
    data: &'a [u8],
    bit_offset: usize,
}

impl<'a> BitReader<'a> {
    /// Creates a reader at the first bit of `data`.
    pub(crate) const fn new(data: &'a [u8]) -> Self {
        Self {
            data,
            bit_offset: 0,
        }
    }

    /// Creates a reader positioned at `bit_offset`, or returns `None` when
    /// the offset is past the end of `data`.
    pub(crate) fn at(data: &'a [u8], bit_offset: usize) -> Option<Self> {
        let total_bits = data.len().saturating_mul(8);
        if bit_offset > total_bits {
            return None;
        }
        Some(Self { data, bit_offset })
    }

    /// Returns the current bit position from the start of the payload.
    #[cfg(test)]
    pub(crate) const fn bit_offset(&self) -> usize {
        self.bit_offset
    }

    /// Returns the number of unread bits.
    #[cfg(test)]
    pub(crate) fn remaining_bits(&self) -> usize {
        self.data
            .len()
            .saturating_mul(8)
            .saturating_sub(self.bit_offset)
    }

    /// Reads `bits` bits as an unsigned integer (`1..=64`), advancing the
    /// cursor.
    pub(crate) fn read_u64(&mut self, bits: u32) -> Option<u64> {
        if bits == 0 || bits > 64 {
            return None;
        }
        let width = usize::try_from(bits).ok()?;
        let end = self.bit_offset.checked_add(width)?;
        let total_bits = self.data.len().saturating_mul(8);
        if end > total_bits {
            return None;
        }
        let mut value = 0u64;
        let mut position = self.bit_offset;
        while position < end {
            let byte_index = position >> 3;
            let bit_in_byte = position & 7;
            let byte = *self.data.get(byte_index)?;
            let bit = (byte >> (7u32.saturating_sub(u32::try_from(bit_in_byte).ok()?))) & 1;
            value = (value << 1) | u64::from(bit);
            position = position.saturating_add(1);
        }
        self.bit_offset = end;
        Some(value)
    }

    /// Reads `bits` bits as an unsigned integer that fits in a `u8`.
    pub(crate) fn read_u8(&mut self, bits: u32) -> Option<u8> {
        u8::try_from(self.read_u64(bits)?).ok()
    }

    /// Reads `bits` bits as an unsigned integer that fits in a `u16`.
    pub(crate) fn read_u16(&mut self, bits: u32) -> Option<u16> {
        u16::try_from(self.read_u64(bits)?).ok()
    }

    /// Reads `bits` bits as an unsigned integer that fits in a `u32`.
    pub(crate) fn read_u32(&mut self, bits: u32) -> Option<u32> {
        u32::try_from(self.read_u64(bits)?).ok()
    }

    /// Reads `bits` bits as a two's-complement signed integer (`1..=64`).
    pub(crate) fn read_i64(&mut self, bits: u32) -> Option<i64> {
        if bits == 0 || bits > 64 {
            return None;
        }
        let raw = self.read_u64(bits)?;
        let shift = 64u32.checked_sub(bits)?;
        let value = raw << shift;
        Some((value as i64) >> shift)
    }

    /// Reads `bits` bits as a two's-complement signed integer that fits in an
    /// `i8`.
    pub(crate) fn read_i8(&mut self, bits: u32) -> Option<i8> {
        i8::try_from(self.read_i64(bits)?).ok()
    }

    /// Reads `bits` bits as a two's-complement signed integer that fits in an
    /// `i16`.
    pub(crate) fn read_i16(&mut self, bits: u32) -> Option<i16> {
        i16::try_from(self.read_i64(bits)?).ok()
    }

    /// Reads `bits` bits as a two's-complement signed integer that fits in an
    /// `i32`.
    pub(crate) fn read_i32(&mut self, bits: u32) -> Option<i32> {
        i32::try_from(self.read_i64(bits)?).ok()
    }

    /// Reads a sign-magnitude field of `bits` bits (`2..=64`): the first bit
    /// is the sign (`1` negative) and the remaining `bits - 1` bits are the
    /// magnitude. A negative zero is returned as `0`.
    pub(crate) fn read_sign_magnitude(&mut self, bits: u32) -> Option<i64> {
        if !(2..=64).contains(&bits) {
            return None;
        }
        let sign = self.read_u64(1)?;
        let magnitude = self.read_u64(bits.checked_sub(1)?)?;
        let value = i64::try_from(magnitude).ok()?;
        if sign == 0 {
            Some(value)
        } else {
            value.checked_neg()
        }
    }
}

#[cfg(test)]
mod tests {
    use super::BitReader;

    #[test]
    fn reads_fields_across_byte_boundaries() {
        // 0b1011_0010, 0b1100_0101, 0b0110_1010
        let data = [0xB2, 0xC5, 0x6A];
        let mut reader = BitReader::new(&data);
        assert_eq!(reader.read_u16(12), Some(0b1011_0010_1100));
        assert_eq!(reader.read_u8(4), Some(0b0101));
        assert_eq!(reader.read_u8(8), Some(0b0110_1010));
        assert_eq!(reader.bit_offset(), 24);
        assert_eq!(reader.remaining_bits(), 0);
    }

    #[test]
    fn reads_signed_two_complement_and_sign_magnitude() {
        // 0b1111_1111, 0b1110_0001, 0b0111_1111
        let data = [0xFF, 0xE1, 0x7F];
        let mut reader = BitReader::new(&data);
        assert_eq!(reader.read_i8(8), Some(-1));
        assert_eq!(reader.read_i8(8), Some(-31));
        assert_eq!(reader.read_i8(8), Some(127));

        // Sign-magnitude: sign 1, magnitude 0b0101010 -> -42.
        let data = [0b1_0101010];
        let mut reader = BitReader::new(&data);
        assert_eq!(reader.read_sign_magnitude(8), Some(-42));

        // Negative zero decodes to zero and consumes the sign bit.
        let data = [0b1_0000000];
        let mut reader = BitReader::new(&data);
        assert_eq!(reader.read_sign_magnitude(8), Some(0));
        assert_eq!(reader.bit_offset(), 8);
    }

    #[test]
    fn reads_the_widest_fields_and_reports_overruns() {
        let data = [0xFF; 8];
        let mut reader = BitReader::new(&data);
        assert_eq!(reader.read_u64(64), Some(u64::MAX));
        assert_eq!(reader.read_u64(1), None);
        let mut reader = BitReader::new(&data);
        assert_eq!(reader.read_i64(64), Some(-1));
        assert_eq!(reader.read_u8(1), None);
        assert_eq!(
            BitReader::at(&data, 64).and_then(|mut r| r.read_u8(1)),
            None
        );
        assert!(BitReader::at(&data, 65).is_none());
    }
}
