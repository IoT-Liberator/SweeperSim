// SPDX-License-Identifier: Apache-2.0
//! Client of sweepersim-engine's view-trace.h. The engine selects rows, maintains totals
//! and assembles USART1 text. The display cache owns no borrowed pointers.
use crate::strings as s;
use crate::{bounded, Event, Result};
use std::{collections::VecDeque, ffi::c_void, ptr::NonNull};
type Row = [u64; 4];
const CHANNEL_MASK: u32 = 0x1ffe;
// Rows retained for the analyzer, as many as the macOS app keeps: a busy board
// produces tens of thousands a second.
const HISTORY: u64 = 2_000_000;
#[repr(C)]
struct Span {
    abi: u32,
    size: u32,
    first: u64,
    end: u64,
    console: *const u8,
    bytes: u64,
}
unsafe extern "C" {
    #[cfg(test)]
    fn sweepersim_native_view_events_v1(
        line: *const u8,
        bytes: u32,
        kind: u32,
        out: *mut Row,
        capacity: u32,
    ) -> i32;
    fn sweepersim_native_view_trace_create_v1() -> *mut c_void;
    fn sweepersim_native_view_trace_free_v1(trace: *mut c_void);
    fn sweepersim_native_view_trace_push_v1(
        trace: *mut c_void,
        rows: *mut Row,
        count: u32,
        mask: u32,
        limit: u64,
        keep: u64,
        span: *mut Span,
    ) -> i32;
    fn sweepersim_native_view_trace_counts_v1(trace: *const c_void, totals: *mut u64) -> i32;
    fn sweepersim_native_view_trace_csv_v1(
        format: u32,
        rows: *const c_void,
        count: u32,
        write: unsafe extern "C" fn(*mut c_void, *const u8, u32),
        ctx: *mut c_void,
    ) -> i32;
}

pub struct Trace {
    handle: NonNull<c_void>,
    partial: bool,
    scratch: Vec<Row>,
}
// SAFETY: the engine's trace is owned by this value alone and keeps nothing of
// the thread that made it; the scratch rows are refilled by each call.
unsafe impl Send for Trace {}
impl Drop for Trace {
    fn drop(&mut self) {
        unsafe { sweepersim_native_view_trace_free_v1(self.handle.as_ptr()) }
    }
}
impl Trace {
    pub fn new() -> Result<Self> {
        let handle = NonNull::new(unsafe { sweepersim_native_view_trace_create_v1() })
            .ok_or(s::fault_trace_creation_failed())?;
        Ok(Self {
            handle,
            partial: false,
            scratch: Vec::new(),
        })
    }
    #[cfg(test)]
    pub fn decode(&mut self, line: &str) -> Result<()> {
        let bytes = u32::try_from(line.len()).map_err(|_| s::fault_trace_line_too_large())?;
        self.scratch.resize(self.scratch.len().max(64), [0; 4]);
        loop {
            let count = unsafe {
                sweepersim_native_view_events_v1(
                    line.as_ptr(),
                    bytes,
                    0,
                    self.scratch.as_mut_ptr(),
                    self.scratch.len() as u32,
                )
            };
            let count = usize::try_from(count).map_err(|_| s::fault_malformed_trace_line())?;
            if count <= self.scratch.len() {
                self.scratch.truncate(count);
                return Ok(());
            }
            self.scratch.resize(count, [0; 4]);
        }
    }
    pub fn copy_events(&mut self, rows: &[Row]) {
        self.scratch.clear();
        self.scratch.extend_from_slice(rows);
    }
    pub fn stage(&mut self, rows: Vec<Row>) {
        self.scratch = rows;
    }
    pub fn publish(
        &mut self,
        cache: &mut VecDeque<Event>,
        totals: &mut [u64; 13],
        console: Option<&mut VecDeque<String>>,
    ) -> Result<()> {
        let size = std::mem::size_of::<Span>() as u32;
        let mut span = Span {
            abi: 1,
            size,
            first: 0,
            end: 0,
            console: std::ptr::null(),
            bytes: 0,
        };
        let count =
            u32::try_from(self.scratch.len()).map_err(|_| s::fault_trace_batch_too_large())?;
        let n = unsafe {
            sweepersim_native_view_trace_push_v1(
                self.handle.as_ptr(),
                self.scratch.as_mut_ptr(),
                count,
                CHANNEL_MASK,
                HISTORY,
                HISTORY,
                &mut span,
            )
        };
        let mut all = [0; 15];
        if n < 0
            || n as u32 > count
            || span.abi != 1
            || span.size != size
            || span.first > span.end
            || span.end - span.first > HISTORY
            || unsafe {
                sweepersim_native_view_trace_counts_v1(self.handle.as_ptr(), all.as_mut_ptr())
            } != 0
        {
            return Err(s::fault_trace_abi_mismatch());
        }
        totals.copy_from_slice(&all[..13]);
        let retained = (span.end - span.first) as usize;
        let added = (n as usize).min(retained);
        let discard = cache.len().saturating_sub(retained - added);
        cache.drain(..discard);
        for &[t, c, a, b] in &self.scratch[n as usize - added..n as usize] {
            cache.push_back(Event(t, c as usize, a, b));
        }
        if let Some(lines) = console {
            if self.partial {
                lines.pop_back();
            }
            self.partial = false;
            if span.bytes != 0 {
                if span.console.is_null() || span.bytes > isize::MAX as u64 {
                    return Err(s::fault_invalid_console_span());
                }
                // The caller owns this handle until drop. Copy before the next push.
                let data = unsafe { std::slice::from_raw_parts(span.console, span.bytes as usize) };
                let text = String::from_utf8_lossy(data);
                for line in text.lines() {
                    bounded(lines, line.to_owned(), 500);
                }
                self.partial = !text.ends_with('\n');
            }
        }
        Ok(())
    }
}
pub(crate) unsafe extern "C" fn append(ctx: *mut c_void, bytes: *const u8, len: u32) {
    if len != 0 && !bytes.is_null() {
        let output = unsafe { &mut *ctx.cast::<Vec<u8>>() };
        output.extend_from_slice(unsafe { std::slice::from_raw_parts(bytes, len as usize) });
    }
}
pub fn csv<'a>(events: impl Iterator<Item = &'a Event>) -> String {
    let rows: Vec<Row> = events.map(|e| [e.0, e.1 as u64, e.2, e.3]).collect();
    let mut output = Vec::new();
    let status = unsafe {
        sweepersim_native_view_trace_csv_v1(
            1,
            rows.as_ptr().cast(),
            rows.len() as u32,
            append,
            std::ptr::from_mut(&mut output).cast(),
        )
    };
    if status != 0 {
        return String::new();
    }
    String::from_utf8(output).unwrap_or_default()
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn wire_partial_lines_counts_retention_and_csv() {
        let mut trace = Trace::new().unwrap();
        let mut console = VecDeque::new();
        let mut cache = VecDeque::new();
        let mut totals = [0; 13];
        trace.decode("MCU_EVENTS [[1,1,65,0],[1,1,66,0]]").unwrap();
        trace
            .publish(&mut cache, &mut totals, Some(&mut console))
            .unwrap();
        assert_eq!(console[0], "AB");
        trace
            .decode("MCU_EVENTS [[2,1,67,0],[3,1,10,0],[4,1,68,0]]")
            .unwrap();
        trace
            .publish(&mut cache, &mut totals, Some(&mut console))
            .unwrap();
        assert_eq!(console, ["ABC", "D"]);
        assert!(trace.decode("MCU_EVENTS [[1,2]]").is_err());
        trace
            .decode("LINUX_EVENTS [[4,10,66,0],[5,12,1,127],[5,14,0,3300]]")
            .unwrap();
        trace.publish(&mut cache, &mut totals, None).unwrap();
        assert_eq!(cache.len(), 7);
        assert_eq!((totals[1], totals[10], totals[12]), (5, 1, 127));
        let text = csv(cache.iter());
        assert_eq!(text.lines().count(), 8);
        assert!(text.contains("LiDAR UART,1,127"));
        assert!(!text.contains("3300"));
        trace.stage((0..HISTORY + 4).map(|t| [t, 2, 0, 0]).collect());
        trace.publish(&mut cache, &mut totals, None).unwrap();
        assert_eq!(cache.len(), HISTORY as usize);
        assert_eq!(cache.front().unwrap().0, 4);
        assert_eq!(totals[2], HISTORY + 4);
    }
}
