// SPDX-License-Identifier: Apache-2.0
//! The lists of events in the apps' text.

/// The rows of an `MCU_EVENTS` or `LINUX_EVENTS` line. No floating point
/// intermediates: timestamps are exact through the full 64-bit time base.
pub(super) fn event_rows(list: &str) -> Option<Vec<[u64; 4]>> {
    let mut list = list.trim().strip_prefix('[')?.strip_suffix(']')?.trim();
    let mut rows = Vec::new();
    if list.is_empty() { return Some(rows); }
    loop {
        let (row, rest) = list.strip_prefix('[')?.split_once(']')?;
        let mut fields = row.split(',');
        let mut values = [0; 4];
        for v in &mut values {
            let digits = fields.next()?.trim();
            if !digits.as_bytes().iter().all(u8::is_ascii_digit) { return None; }
            *v = digits.parse().ok()?;
        }
        if fields.next().is_some() { return None; }
        rows.push(values);
        if rest.trim().is_empty() { return Some(rows); }
        list = rest.trim_start().strip_prefix(',')?.trim_start();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_row_has_four_numbers() {
        assert_eq!(event_rows("[[1,2,3,4],[5,6,7,8]]"), Some(vec![[1, 2, 3, 4], [5, 6, 7, 8]]));
        assert_eq!(event_rows("[[1,2,3]]"), None);
    }
}
