/// Format a u32 as decimal ASCII without allocation.
///
/// The returned slice borrows the supplied buffer and contains only the
/// digits, with no sign or terminator.
pub fn u32_to_decimal(mut value: u32, out: &mut [u8; 10]) -> &[u8] {
    let mut pos = out.len();
    if value == 0 {
        out[9] = b'0';
        return &out[9..];
    }
    while value != 0 && pos != 0 {
        pos -= 1;
        out[pos] = b'0' + (value % 10) as u8;
        value /= 10;
    }
    &out[pos..]
}

/// Format a u32 as decimal ASCII with thousands separators, without allocation.
///
/// The returned slice borrows the supplied buffer and contains digits and
/// commas, with no sign or terminator.
pub fn u32_to_decimal_grouped(mut value: u32, out: &mut [u8; 13]) -> &[u8] {
    let mut pos = out.len();
    let mut group_digits = 0usize;

    loop {
        pos -= 1;
        out[pos] = b'0' + (value % 10) as u8;
        value /= 10;
        group_digits += 1;

        if value == 0 {
            break;
        }
        if group_digits == 3 {
            pos -= 1;
            out[pos] = b',';
            group_digits = 0;
        }
    }

    &out[pos..]
}
