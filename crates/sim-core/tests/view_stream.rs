// SPDX-License-Identifier: Apache-2.0
//! Test against the exported ABI with temporary, immediately released input.
extern crate sweepersim_engine;
use std::{ffi::c_void, mem, ptr, slice, str};

#[repr(C)]
#[derive(Default, Clone, Copy)]
struct Text {
    ptr: *const u8,
    len: u32,
    reserved: u32,
}
impl Text {
    unsafe fn get(&self) -> &str {
        str::from_utf8(slice::from_raw_parts(self.ptr, self.len as usize)).unwrap()
    }
}
#[repr(C)]
struct Field {
    key: Text,
    value: Text,
}
#[repr(C)]
struct Ray {
    tick: u64,
    bin: u32,
    reserved: u32,
    points: [f64; 5],
}
#[repr(C)]
#[derive(Default)]
struct Line {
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
    events: *const [u64; 4],
    beams: *const Ray,
    points: *const [f64; 2],
}
extern "C" {
    fn sweepersim_native_view_stream_create_v1(bins: u32) -> *mut c_void;
    fn sweepersim_native_view_stream_free_v1(s: *mut c_void);
    fn sweepersim_native_view_stream_line_v1(
        s: *mut c_void,
        data: *const u8,
        n: u32,
        out: *mut Line,
    ) -> i32;
}
struct Session(*mut c_void);
impl Session {
    fn new(bins: u32) -> Self {
        Self(unsafe { sweepersim_native_view_stream_create_v1(bins) })
    }
    fn feed(&mut self, line: &str) -> Line {
        let mut out = Line {
            size: mem::size_of::<Line>() as u32,
            ..Line::default()
        };
        let mut input = line.as_bytes().to_vec();
        assert_eq!(
            unsafe {
                sweepersim_native_view_stream_line_v1(self.0, input.as_ptr(), input.len() as u32, &mut out)
            },
            0
        );
        input.fill(0);
        assert_eq!(out.abi, 1);
        out
    }
}
impl Drop for Session {
    fn drop(&mut self) {
        unsafe { sweepersim_native_view_stream_free_v1(self.0) }
    }
}

#[test]
fn headers_and_exact_input_ownership() {
    let mut s = Session::new(0);
    let mut invalid = Line {
        kind: 42,
        ..Line::default()
    };
    assert!(unsafe { sweepersim_native_view_stream_line_v1(s.0, ptr::null(), 0, &mut invalid) } < 0);
    assert_eq!(invalid.kind, 42);
    let uart = s.feed("UART0 text with spaces");
    assert_eq!(uart.kind, 1);
    assert_eq!(unsafe { uart.text.get() }, "text with spaces");
    let core = s.feed("CORE virtual=1.5 wall=0.25 tags=exact");
    assert_eq!((core.kind, core.field_count, core.flags), (3, 3, 2));
    let fields = unsafe { slice::from_raw_parts(core.fields, core.field_count as usize) };
    assert_eq!(
        unsafe { (fields[2].key.get(), fields[2].value.get()) },
        ("tags", "exact")
    );
    let e = s.feed("LINUX_EVENTS [[11,14,2,3300],[11,12,249,230]]");
    assert_eq!((e.kind, e.event_count), (8, 2));
    assert_eq!(
        unsafe { slice::from_raw_parts(e.events, 2) },
        [[11, 14, 2, 3300], [11, 12, 249, 230]]
    );
    assert_eq!(s.feed("MCU_EVENTS [[1,2,3,4]]").kind, 7);
    let status = s.feed("ROBOT_MAP_STATUS t=12.4 state=unreadable reason=busy");
    assert_eq!(
        (status.kind, status.flags, status.seconds),
        (6, 2 | 4 | 8192, 12.4)
    );
    assert_eq!(unsafe { (*status.fields).value.get() }, "busy");
    let pose = s.feed("ROBOT_MAP_POSE t=12.6 path=220");
    assert_eq!((pose.flags, pose.step), (2 | 4 | 4096 | 16384, 220));
    assert_eq!(s.feed("ROBOT_MAP_GRID t=13").flags, 2 | 4 | 2048);
}

#[test]
fn simultaneous_streams_hold_independent_sweep_and_trail() {
    let mut a = Session::new(360);
    let mut b = Session::new(400);
    let line =
        "POSE x=1 y=2 yaw=3 rays=400 SCAN_RAYS [[1,399,0,0,1,1,2],[4,0,0,0,3,0,3],[2,0,0,0,1,1,2]]";
    let x = a.feed(line);
    let y = b.feed(line);
    assert_eq!(
        (x.kind, x.rays, x.flags, x.beam_count),
        (4, 400, 2 | 8 | 16, 1)
    );
    assert_eq!((y.beam_count, y.point_count), (2, 1));
    let rays = unsafe { slice::from_raw_parts(y.beams, 2) };
    assert_eq!(
        (rays[0].bin, rays[0].tick, rays[0].points[4], rays[1].bin),
        (0, 4, 3., 399)
    );
    assert_eq!(unsafe { *y.points }, [1., 2.]);
    assert_eq!(a.feed("LDS_DATA off rpm=59.9").flags, 1 | 8 | 64);
    assert_eq!(a.feed("LDS_SPEED rpm=302.25").beam_count, 0);
    assert_eq!(b.feed("SCAN_RAYS [[4,0,0,0,1,1,2]]").flags, 0);
    assert_eq!(b.feed("SCAN_RAYS [[5,0,0,0,1,1,2],[0]]").flags, 0);
    assert_eq!(b.feed("POSE x=1.001 y=2 yaw=3 rays=450").point_count, 1);
    let y = b.feed("POSE x=1.011 y=2 yaw=3 rays=451");
    assert_eq!((y.point_count, y.beam_count), (2, 2));
    assert_eq!(unsafe { (*y.beams).tick }, 4);
}

#[test]
fn independent_resets_and_observed_commands() {
    let mut s = Session::new(0);
    assert_eq!(s.feed("CONTROL_KEY key=A ack=false").brush, 0);
    for (key, n) in [("A", 1), ("B", 2), ("C", 3)] {
        assert_eq!(s.feed(&format!("CONTROL_KEY key={key} ack=true")).brush, n);
    }
    assert_eq!(
        s.feed("EXPLORE_BUTTON t=120 acked=True btn_field={}").brush,
        4
    );
    assert_eq!(s.feed("LED_PWM tim2_ch3_pct=75.24").led_pct, 75.24);
    assert_eq!(
        s.feed("CONTROL_STEP tick=35999999999999").step,
        35999999999999
    );
    for i in 0..6 {
        let v = s.feed(&format!(
            "CORE wall={i} virtual={} sync_gap_us={}",
            i * 2,
            if i < 3 { -3100 } else { 3000 }
        ));
        assert_eq!(v.flags & 1024 != 0, (2..5).contains(&i));
        assert_eq!(v.flags & 256 != 0, i > 0);
        if i > 0 {
            assert_eq!(v.speed, 2.);
        }
    }
    assert_eq!(s.feed("CONTROL_PAUSE on").paused, 1);
    assert_eq!(s.feed("CORE wall=100 virtual=10").flags, 2);
    assert_eq!(s.feed("CONTROL_PAUSE off").paused, 0);
    assert_eq!(s.feed("CORE wall=120 virtual=50").flags, 2);
    assert_eq!(s.feed("CORE wall=121 virtual=53").speed, 3.);
    assert_eq!(s.feed("CORE wall=0 virtual=0").flags, 2);
}
