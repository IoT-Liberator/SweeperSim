// SPDX-License-Identifier: Apache-2.0
//! Borrow the runtime's live view for the duration of a single dispatch.
//! A view may point into the caller's line and into the runtime's scratch storage.
use crate::strings as s;
use crate::Result;
use std::{ffi::c_void, marker::PhantomData, ptr::NonNull};
type Row = [u64; 4];
#[repr(C)]
#[derive(Default)]
struct Text {
    ptr: *const u8,
    len: u32,
    reserved: u32,
}
impl Text {
    fn get(&self) -> &str {
        if self.len == 0 {
            return "";
        }
        // The runtime accepts UTF-8 lines and exposes slices at character boundaries.
        std::str::from_utf8(unsafe { std::slice::from_raw_parts(self.ptr, self.len as usize) })
            .unwrap_or_default()
    }
}
#[repr(C)]
struct Field {
    key: Text,
    value: Text,
}
#[repr(C)]
pub struct Beam {
    pub tick: u64,
    pub bin: u32,
    pub(crate) reserved: u32,
    pub points: [f64; 5],
}
#[repr(C)]
#[derive(Default)]
struct Raw {
    abi: u32,
    size: u32,
    kind: u32,
    flags: u32,
    field_count: u32,
    event_count: u32,
    beam_count: u32,
    point_count: u32,
    brush: u32,
    paused: u32,
    rays: u64,
    step: u64,
    x: f64,
    y: f64,
    yaw: f64,
    seconds: f64,
    rpm: f64,
    led_pct: f64,
    speed: f64,
    sync_gap_ms: f64,
    text: Text,
    fields: *const Field,
    events: *const Row,
    beams: *const Beam,
    points: *const [f64; 2],
}
unsafe extern "C" {
    fn sweepersim_native_view_stream_create_v1(bins: u32) -> *mut c_void;
    fn sweepersim_native_view_stream_line_v1(
        stream: *mut c_void,
        line: *const u8,
        bytes: u32,
        out: *mut Raw,
    ) -> i32;
    fn sweepersim_native_view_stream_free_v1(stream: *mut c_void);
}
pub struct Stream(NonNull<c_void>);
// SAFETY: the engine's stream is owned by this value alone and keeps nothing
// of the thread that made it.
unsafe impl Send for Stream {}
pub struct Packet<'a> {
    raw: Raw,
    _borrow: PhantomData<(&'a mut Stream, &'a str)>,
}
impl Stream {
    pub fn new(bins: usize) -> Result<Self> {
        let bins = u32::try_from(bins).map_err(|_| s::fault_invalid_lidar_bin_count())?;
        NonNull::new(unsafe { sweepersim_native_view_stream_create_v1(bins) })
            .map(Self)
            .ok_or(s::fault_stream_creation_failed())
    }
    pub fn feed<'a>(&'a mut self, line: &'a str) -> Result<Packet<'a>> {
        let bytes = u32::try_from(line.len()).map_err(|_| s::fault_live_line_too_large())?;
        let size = std::mem::size_of::<Raw>() as u32;
        let mut raw = Raw {
            size,
            ..Default::default()
        };
        if unsafe {
            sweepersim_native_view_stream_line_v1(self.0.as_ptr(), line.as_ptr(), bytes, &mut raw)
        } != 0
            || raw.abi != 1
            || raw.size != size
        {
            return Err(s::fault_live_stream_abi_mismatch());
        }
        Ok(Packet {
            raw,
            _borrow: PhantomData,
        })
    }
}
impl Drop for Stream {
    fn drop(&mut self) {
        unsafe { sweepersim_native_view_stream_free_v1(self.0.as_ptr()) }
    }
}
impl Packet<'_> {
    // All nonempty ranges are valid until the next feed. The exclusive
    // borrow prevents that call or destruction while data are in use.
    unsafe fn range<T>(&self, p: *const T, n: u32) -> &[T] {
        if n == 0 {
            &[]
        } else {
            unsafe { std::slice::from_raw_parts(p, n as usize) }
        }
    }
    pub fn brush(&self) -> u32 {
        self.raw.brush
    }
    pub fn kind(&self) -> u32 {
        self.raw.kind
    }
    pub fn clock(&self) -> bool {
        self.raw.flags & 2 != 0
    }
    pub fn map(&self) -> bool {
        self.raw.flags & 4 != 0
    }
    pub fn text(&self) -> &str {
        self.raw.text.get()
    }
    pub fn paused(&self) -> bool {
        self.raw.paused != 0
    }
    pub fn step(&self) -> u64 {
        self.raw.step
    }
    pub fn events(&self) -> &[Row] {
        unsafe { self.range(self.raw.events, self.raw.event_count) }
    }
    pub fn sweep(&self) -> Option<&[Beam]> {
        (self.raw.flags & 8 != 0)
            .then(|| unsafe { self.range(self.raw.beams, self.raw.beam_count) })
    }
    pub fn trail(&self) -> Option<&[[f64; 2]]> {
        (self.raw.flags & 16 != 0)
            .then(|| unsafe { self.range(self.raw.points, self.raw.point_count) })
    }
    pub fn fields(&self) -> impl Iterator<Item = (&str, &str)> {
        unsafe { self.range(self.raw.fields, self.raw.field_count) }
            .iter()
            .map(|f| (f.key.get(), f.value.get()))
    }
    pub fn led(&self) -> Option<f64> {
        (self.raw.flags & 128 != 0).then_some(self.raw.led_pct)
    }
    pub fn speed(&self) -> Option<f64> {
        (self.raw.flags & 256 != 0).then_some(self.raw.speed)
    }
    pub fn sync(&self) -> Option<(f64, bool)> {
        (self.raw.flags & 512 != 0).then_some((self.raw.sync_gap_ms, self.raw.flags & 1024 != 0))
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn inline_scan_clock_map_and_partial_sweeps() {
        let mut stream = Stream::new(400).unwrap();
        let packet=stream.feed("POSE x=1 y=2 yaw=3 rays=400 SCAN_RAYS [[1,399,0,0,1,1,2],[4,0,0,0,3,0,3],[2,0,0,0,1,1,2]]").unwrap();
        assert!(packet.clock() && !packet.map());
        assert_eq!(packet.trail().unwrap(), &[[1., 2.]]);
        let beams = packet.sweep().unwrap();
        assert_eq!((beams.len(), beams[0].tick, beams[1].bin), (2, 4, 399));
        assert!(stream
            .feed("SCAN_RAYS [[2,0,0,0,1,1,2]]")
            .unwrap()
            .sweep()
            .is_none());
        let meta = stream
            .feed("ROBOT_MAP_STATUS t=0.1 reason=waiting")
            .unwrap();
        assert!(meta.clock() && meta.map());
        assert_eq!(meta.fields().next(), Some(("reason", "waiting")));
        assert_eq!(
            stream.feed("MCU_EVENTS [[1,8,2,0]]").unwrap().events(),
            &[[1, 8, 2, 0]]
        );
        assert!(stream.feed("CONTROL_PAUSE on").unwrap().paused());
        assert_eq!(
            stream.feed("LED_PWM tim2_ch3_pct=12.5").unwrap().led(),
            Some(12.5)
        );
    }
}
#[cfg(test)]
mod control_tests {
    use super::*;
    #[test]
    fn only_a_confirmed_board_key_toggles_the_rendered_request() {
        let v = crate::engine_view::View::new(false);
        let mut stream = Stream::new(360).unwrap();
        for (line, code, active) in [
            ("CONTROL_KEY key=A ack=false", 0, false),
            ("CONTROL_KEY key=A ack=true", 1, true),
            ("CONTROL_KEY key=B ack=false", 0, true),
            ("CONTROL_KEY key=B ack=true", 2, false),
            ("CONTROL_KEY key=C ack=true", 3, true),
            ("CONTROL_KEY key=A ack=true", 1, false),
            ("EXPLORE_BUTTON acked=True", 4, true),
        ] {
            let packet = stream.feed(line).unwrap();
            assert_eq!(packet.brush(), code);
            assert_eq!(v.accepted(code).unwrap(), active);
        }
    }
}
