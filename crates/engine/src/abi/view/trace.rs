// SPDX-License-Identifier: Apache-2.0
//! Shared capture policy for native trace viewers. Each viewer keeps one
//! display cache, with stable absolute IDs assigned here. No second 2M-row
//! copy or platform-dependent wire layout is needed. See view-trace.h.
mod archive;

use super::rows::event_rows;
use std::{ffi::c_void, fmt::Write, mem::size_of, ptr, slice, str};

type Event = [u64; 4];

#[derive(Default)]
pub struct Trace {
    first: u64,
    end: u64,
    counts: [u64; 15],
    console: Vec<u8>,
    completed: usize,
    last_position: Option<(f64, f64)>,
}

#[repr(C)]
pub struct Span {
    abi: u32,
    size: u32,
    first: u64,
    end: u64,
    console: *const u8,
    bytes: u64,
}

#[repr(C)]
struct Motion {
    tick: u64,
    ms: u64,
    left: i32,
    right: i32,
    values: [f64; 11],
}

#[no_mangle]
pub unsafe extern "C" fn sweepersim_native_view_events_v1(
    line: *const u8,
    bytes: u32,
    kind: u32,
    out: *mut Event,
    capacity: u32,
) -> i32 {
    if line.is_null() || (capacity != 0 && out.is_null()) {
        return -1;
    }
    let Ok(line) = str::from_utf8(slice::from_raw_parts(line, bytes as usize)) else {
        return -1;
    };
    let Some((key, body)) = line.split_once(' ') else {
        return -1;
    };
    match (kind, key) {
        (0 | 1, "MCU_EVENTS") | (0 | 2, "LINUX_EVENTS") => (),
        _ => return -1,
    }
    let Some(rows) = event_rows(body) else {
        return -1;
    };
    if !rows.is_empty() && rows.len() <= capacity as usize {
        ptr::copy_nonoverlapping(rows.as_ptr(), out, rows.len());
    }
    rows.len() as i32
}

#[no_mangle]
pub extern "C" fn sweepersim_native_view_trace_create_v1() -> *mut Trace {
    Box::into_raw(Box::new(Trace::default()))
}

#[no_mangle]
pub unsafe extern "C" fn sweepersim_native_view_trace_free_v1(trace: *mut Trace) {
    if !trace.is_null() {
        drop(Box::from_raw(trace));
    }
}

#[no_mangle]
pub unsafe extern "C" fn sweepersim_native_view_trace_push_v1(
    trace: *mut Trace,
    rows: *mut Event,
    count: u32,
    mask: u32,
    limit: u64,
    keep: u64,
    span: *mut Span,
) -> i32 {
    let Some(t) = trace.as_mut() else { return -1 };
    if span.is_null()
        || (*span).size < size_of::<Span>() as u32
        || (count != 0 && rows.is_null())
        || count > i32::MAX as u32
        || (limit != 0 && keep > limit)
        || t.end.checked_add(count as u64).is_none()
    {
        return -1;
    }
    let rows = if count == 0 {
        &mut []
    } else {
        slice::from_raw_parts_mut(rows, count as usize)
    };
    // Keep only the unfinished line between calls.
    t.console.drain(..t.completed);
    t.completed = 0;
    let mut n = 0;
    for i in 0..rows.len() {
        let [_, channel, a, b] = rows[i];
        if !(1..=14).contains(&channel) || mask & (1 << channel) == 0 {
            continue;
        }
        let total = &mut t.counts[channel as usize];
        *total = total.saturating_add(if channel == 12 { b } else { 1 });
        rows[n] = rows[i];
        n += 1;
        if channel == 1 {
            match a as u8 {
                b'\r' | b'\n' if t.console.len() > t.completed => {
                    t.console.push(b'\n');
                    t.completed = t.console.len();
                }
                ch @ (b'\t' | 32..=126) => t.console.push(ch),
                _ => (),
            }
        }
    }
    t.end += n as u64;
    if limit != 0 && t.end - t.first > limit {
        t.first = t.end - keep;
    }
    span.write(Span {
        abi: 1,
        size: size_of::<Span>() as u32,
        first: t.first,
        end: t.end,
        console: if t.console.is_empty() {
            ptr::null()
        } else {
            t.console.as_ptr()
        },
        bytes: t.console.len() as u64,
    });
    n as i32
}

#[no_mangle]
pub unsafe extern "C" fn sweepersim_native_view_trace_counts_v1(
    trace: *const Trace,
    totals: *mut u64,
) -> i32 {
    let Some(t) = trace.as_ref() else { return -1 };
    if totals.is_null() {
        return -1;
    }
    ptr::copy_nonoverlapping(t.counts.as_ptr(), totals, t.counts.len());
    0
}

#[no_mangle]
pub unsafe extern "C" fn sweepersim_native_view_trace_pose_v1(trace: *mut Trace, x: f64, y: f64) -> i32 {
    let Some(t) = trace.as_mut() else { return -1 };
    if !x.is_finite() || !y.is_finite() {
        return -1;
    }
    if let Some((lx, ly)) = t.last_position {
        if (x - lx).hypot(y - ly) < 0.002 {
            return 0;
        }
    }
    t.last_position = Some((x, y));
    1
}

const CHANNELS: [&str; 15] = [
    "",
    "USART1 TX",
    "USART2 TX",
    "USART2 RX",
    "SPI2 MOSI / MISO",
    "IMU · DRDY",
    "PE9 · Left",
    "PE11 · Right",
    "Keys A·B·C",
    "Bumper",
    "UART0 TX",
    "UART0 RX",
    "LiDAR UART",
    "TWI1 ACK",
    "DLDO mV",
];
pub(super) fn decimal(text: &mut String, v: f64) {
    // Preserve the established CSV notation: signed,
    // minimum two-digit exponent and a fraction for whole values.
    let start = text.len();
    let _ = write!(text, "{v:?}");
    if let Some(e) = text[start..].find('e') {
        let sign = start + e + 1;
        if text.as_bytes()[sign] != b'-' {
            text.insert(sign, '+');
        }
        if text.len() == sign + 2 {
            text.insert(sign + 1, '0');
        }
    }
}

pub(super) type WriteChunk = unsafe extern "C" fn(*mut c_void, *const u8, u32);

const EVENTS_HEADER: &str = "tick,time_ms,channel,data,secondary\n";

/// One transfer `[tick, channel, value, reply]` as CSV of `format` 0 (bytes in
/// hexadecimal) or 1; false for a channel that is none.
fn event_row(text: &mut String, format: u32, [tick, ch, a, b]: Event) -> bool {
    if !(1..=14).contains(&ch) {
        return false;
    }
    let name = match (format, ch) {
        (0, 4) => "SPI2",
        (0, 8) => "Panel keys",
        _ => CHANNELS[ch as usize],
    };
    let _ = write!(text, "{tick},{:.6},{name},", tick as f64 / 72000.);
    if format == 1 {
        let _ = write!(text, "{a},{b}");
    } else {
        let _ = write!(text, "{a:02X},");
        match ch {
            4 | 13 => {
                let _ = write!(text, "{b:02X}");
            }
            12 | 14 => {
                let _ = write!(text, "{b}");
            }
            _ => (),
        }
    }
    text.push('\n');
    true
}

/// The transfers as the analyzer exports them.
pub fn events_csv(rows: impl Iterator<Item = [u64; 4]>) -> Option<String> {
    let mut text = EVENTS_HEADER.to_owned();
    for row in rows {
        event_row(&mut text, 1, row).then_some(())?;
    }
    Some(text)
}

#[no_mangle]
pub unsafe extern "C" fn sweepersim_native_view_trace_csv_v1(
    format: u32,
    rows: *const c_void,
    count: u32,
    write: Option<WriteChunk>,
    ctx: *mut c_void,
) -> i32 {
    let Some(write) = write else { return -1 };
    if count != 0 && rows.is_null() {
        return -1;
    }
    let mut text = match format {
        0 => "tick,model_ms,channel,byte_or_mosi_hex,miso_hex_or_burst_bytes\n",
        1 => EVENTS_HEADER,
        2 => "uart2_end_tick,mcu_ms,left_count,right_count,ax_m_s2,ay_m_s2,az_m_s2,gx_rad_s,gy_rad_s,gz_rad_s,qx,qy,qz,qw,mean_filtered_counts\n",
        _ => return -1,
    }.to_owned();
    for i in 0..count as usize {
        if format == 2 {
            let m = &*rows.cast::<Motion>().add(i);
            let _ = write!(text, "{},{},{},{}", m.tick, m.ms, m.left, m.right);
            for v in m.values {
                text.push(',');
                if !v.is_nan() {
                    decimal(&mut text, v);
                }
            }
            text.push('\n');
        } else if !event_row(&mut text, format, *rows.cast::<Event>().add(i)) {
            return -1;
        }
        if text.len() >= 64 * 1024 {
            write(ctx, text.as_ptr(), text.len() as u32);
            text.clear();
        }
    }
    if !text.is_empty() {
        write(ctx, text.as_ptr(), text.len() as u32);
    }
    0
}
