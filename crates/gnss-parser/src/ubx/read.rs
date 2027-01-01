//! Bounds-checked little-endian reads for UBX payloads.
//!
//! Every helper returns `None` when the requested range is outside the slice.
//! Callers validate payload lengths before decoding, so a `None` here is a
//! defensive outcome rather than an expected error path.

pub(crate) fn slice_at(data: &[u8], offset: usize, length: usize) -> Option<&[u8]> {
    let end = offset.checked_add(length)?;
    data.get(offset..end)
}

pub(crate) fn u8_at(data: &[u8], offset: usize) -> Option<u8> {
    data.get(offset).copied()
}

pub(crate) fn i8_at(data: &[u8], offset: usize) -> Option<i8> {
    data.get(offset).map(|&byte| i8::from_le_bytes([byte]))
}

pub(crate) fn u16_at(data: &[u8], offset: usize) -> Option<u16> {
    let bytes = slice_at(data, offset, 2)?;
    let [a, b] = bytes else {
        return None;
    };
    Some(u16::from_le_bytes([*a, *b]))
}

pub(crate) fn i16_at(data: &[u8], offset: usize) -> Option<i16> {
    let bytes = slice_at(data, offset, 2)?;
    let [a, b] = bytes else {
        return None;
    };
    Some(i16::from_le_bytes([*a, *b]))
}

pub(crate) fn u32_at(data: &[u8], offset: usize) -> Option<u32> {
    let bytes = slice_at(data, offset, 4)?;
    let [a, b, c, d] = bytes else {
        return None;
    };
    Some(u32::from_le_bytes([*a, *b, *c, *d]))
}

pub(crate) fn i32_at(data: &[u8], offset: usize) -> Option<i32> {
    let bytes = slice_at(data, offset, 4)?;
    let [a, b, c, d] = bytes else {
        return None;
    };
    Some(i32::from_le_bytes([*a, *b, *c, *d]))
}

pub(crate) fn f32_at(data: &[u8], offset: usize) -> Option<f32> {
    let bytes = slice_at(data, offset, 4)?;
    let [a, b, c, d] = bytes else {
        return None;
    };
    Some(f32::from_le_bytes([*a, *b, *c, *d]))
}

pub(crate) fn f64_at(data: &[u8], offset: usize) -> Option<f64> {
    let bytes = slice_at(data, offset, 8)?;
    let [a, b, c, d, e, f, g, h] = bytes else {
        return None;
    };
    Some(f64::from_le_bytes([*a, *b, *c, *d, *e, *f, *g, *h]))
}
