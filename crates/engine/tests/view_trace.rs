// SPDX-License-Identifier: Apache-2.0
//! ABI checks for the shared recorder. Synthetic data only.
extern crate sweepersim_engine;
use std::{ffi::c_void, ptr, slice};

type Event = [u64; 4];
type Handle = *mut c_void;
#[repr(C)]
struct Span {
    abi: u32,
    size: u32,
    first: u64,
    end: u64,
    console: *const u8,
    bytes: u64,
}
impl Span {
    fn new() -> Self {
        Self {
            abi: 1,
            size: std::mem::size_of::<Self>() as u32,
            first: 0,
            end: 0,
            console: ptr::null(),
            bytes: 0,
        }
    }
    /// # Safety
    /// `console` is what a push gave, and no push on that trace came since.
    unsafe fn text(&self) -> &[u8] {
        if self.bytes == 0 {
            &[]
        } else {
            slice::from_raw_parts(self.console, self.bytes as usize)
        }
    }
}
extern "C" {
    fn sweepersim_native_view_trace_create_v1() -> Handle;
    fn sweepersim_native_view_trace_free_v1(t: Handle);
    fn sweepersim_native_view_trace_push_v1(
        t: Handle,
        p: *mut Event,
        n: u32,
        mask: u32,
        limit: u64,
        keep: u64,
        span: *mut Span,
    ) -> i32;
    fn sweepersim_native_view_trace_csv_v1(
        format: u32,
        p: *const c_void,
        n: u32,
        write: unsafe extern "C" fn(Handle, *const u8, u32),
        ctx: Handle,
    ) -> i32;
}
#[test]
fn batch_larger_than_retention_same_tick_console_and_two_sessions() {
    // SAFETY: `a` and `b` are live until freed at the end; every row count is the
    // array's own, and `text` is read before the next push on its trace.
    unsafe {
        let a = sweepersim_native_view_trace_create_v1();
        let b = sweepersim_native_view_trace_create_v1();
        let mut span = Span::new();
        let mut events = [
            [99, 1, 65, 0],
            [99, 9, 3, 0],
            [99, 1, 13, 0],
            [99, 12, 249, 230],
            [99, 1, 66, 0],
        ];
        assert_eq!(
            sweepersim_native_view_trace_push_v1(
                a,
                events.as_mut_ptr(),
                5,
                0x1ffe,
                4,
                2,
                &mut span
            ),
            5
        );
        assert_eq!((span.first, span.end), (3, 5));
        assert_eq!(span.text(), b"A\nB");
        assert_eq!(
            sweepersim_native_view_trace_push_v1(b, events.as_mut_ptr(), 5, 0xfe, 0, 0, &mut span),
            3
        );
        assert_eq!((span.first, span.end), (0, 3));
        assert_eq!(
            events[..3],
            [[99, 1, 65, 0], [99, 1, 13, 0], [99, 1, 66, 0]]
        );
        let mut next = [[100, 1, 10, 0]];
        assert_eq!(
            sweepersim_native_view_trace_push_v1(a, next.as_mut_ptr(), 1, 0x1ffe, 4, 2, &mut span),
            1
        );
        assert_eq!(span.text(), b"B\n");
        assert_eq!((span.first, span.end), (3, 6));
        let mut large = vec![[1, 9, 1, 0]; 65_550];
        assert_eq!(
            sweepersim_native_view_trace_push_v1(
                b,
                large.as_mut_ptr(),
                65_550,
                0x1ffe,
                65_536,
                65_536,
                &mut span
            ),
            65_550
        );
        assert_eq!((span.first, span.end), (17, 65_553));
        sweepersim_native_view_trace_free_v1(a);
        sweepersim_native_view_trace_free_v1(b);
    }
}
#[test]
fn both_existing_csv_dialects() {
    /// # Safety
    /// `ctx` is a `Vec<u8>` used by no one else, `p` holds `n` bytes.
    unsafe extern "C" fn collect(ctx: Handle, p: *const u8, n: u32) {
        (*ctx.cast::<Vec<u8>>()).extend_from_slice(slice::from_raw_parts(p, n as usize))
    }
    let rows: [Event; 3] = [
        [72_000, 4, 2, 255],
        [144_000, 9, 3, 0],
        [216_000, 12, 249, 204],
    ];
    let render = |format| {
        let mut out = Vec::<u8>::new();
        // SAFETY: `rows` holds the 3 rows, and `collect` gets the vector it expects.
        unsafe {
            assert_eq!(
                sweepersim_native_view_trace_csv_v1(
                    format,
                    rows.as_ptr().cast(),
                    3,
                    collect,
                    ptr::addr_of_mut!(out).cast()
                ),
                0
            );
        }
        String::from_utf8(out).unwrap()
    };
    assert!(render(0).ends_with("72000,1.000000,SPI2,02,FF\n144000,2.000000,Bumper,03,\n216000,3.000000,LiDAR UART,F9,204\n"));
    assert!(render(1).ends_with("72000,1.000000,SPI2 MOSI / MISO,2,255\n144000,2.000000,Bumper,3,0\n216000,3.000000,LiDAR UART,249,204\n"));
    let spans: [Event; 3] = [
        [72_000, 0, 144_000, 0],
        [144_000, 8, 1, 0],
        [216_000, 0, 0, 0],
    ];
    for format in [0, 1] {
        let text = sweepersim_engine::view::events_csv(spans.into_iter()).unwrap();
        let mut out = Vec::<u8>::new();
        // SAFETY: `spans` holds the 3 rows, and `collect` gets the vector at `write`.
        unsafe {
            let write = ptr::addr_of_mut!(out).cast();
            assert_eq!(
                sweepersim_native_view_trace_csv_v1(
                    format,
                    spans.as_ptr().cast(),
                    3,
                    collect,
                    write
                ),
                0
            );
        }
        for said in [text, String::from_utf8(out).unwrap()] {
            let lines: Vec<_> = said.lines().skip(1).collect();
            assert_eq!(lines[0], "72000,1.000000,Not recorded,144000,");
            assert!(
                lines[1].starts_with("144000,2.000000,Buttons A·B·C,"),
                "{said}"
            );
            assert_eq!(lines[2], "216000,3.000000,Not recorded,,");
        }
    }
}
