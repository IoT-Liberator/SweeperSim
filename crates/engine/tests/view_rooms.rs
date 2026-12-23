//! ABI checks for the robot's room plane. Synthetic lines only.
extern crate sweepersim_engine;
use std::{ffi::c_void, mem::size_of};

#[repr(C)]
#[derive(Default)]
struct Rooms {
    abi: u32,
    size: u32,
    x: u32,
    y: u32,
    w: u32,
    h: u32,
    count: u32,
    reserved: u32,
    revision: u64,
}
#[repr(C)]
#[derive(Clone, Copy, Default, Debug)]
struct Label {
    id: u32,
    column: u32,
    row: u32,
    cells: u32,
}
extern "C" {
    fn sweepersim_native_view_create_v1() -> *mut c_void;
    fn sweepersim_native_view_free_v1(view: *mut c_void);
    fn sweepersim_native_view_map_line_v1(view: *mut c_void, data: *const u8, len: u32) -> i32;
    fn sweepersim_native_view_map_rooms_v1(
        view: *mut c_void,
        info: *mut Rooms,
        cells: *mut u8,
        capacity: u32,
        labels: *mut Label,
        label_capacity: u32,
    ) -> i32;
}

struct View(*mut c_void);
impl View {
    fn line(&self, line: &str) -> bool {
        unsafe { sweepersim_native_view_map_line_v1(self.0, line.as_ptr(), line.len() as u32) == 0 }
    }
    fn rooms(&self) -> (Rooms, Vec<u8>, Vec<Label>) {
        let mut info = Rooms { size: size_of::<Rooms>() as u32, ..Rooms::default() };
        let mut cells = vec![0u8; 64];
        let mut labels = vec![Label::default(); 31];
        let rc = unsafe { sweepersim_native_view_map_rooms_v1(self.0, &mut info, cells.as_mut_ptr(), 64, labels.as_mut_ptr(), 31) };
        assert_eq!(rc, 0);
        cells.truncate((info.w * info.h) as usize);
        labels.truncate(info.count as usize);
        (info, cells, labels)
    }
}

fn base64(bytes: &[u8]) -> String {
    const DIGITS: &[u8] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut text = String::new();
    for chunk in bytes.chunks(3) {
        let n = (0..3).fold(0u32, |n, i| n << 8 | u32::from(chunk.get(i).copied().unwrap_or(0)));
        for i in 0..4 {
            text.push(if i <= chunk.len() { DIGITS[(n >> (18 - 6 * i)) as usize & 63] as char } else { '=' });
        }
    }
    text
}

#[test]
fn rooms_are_read_labelled_inside_and_cleared() {
    let view = View(unsafe { sweepersim_native_view_create_v1() });
    // An L-shaped room 1 around room 2, 3 x 3, rows from the bottom up:
    //   1 2 2
    //   1 2 2
    //   1 1 1
    let runs = [1u8, 2, 1, 0, 2, 1, 1, 0, 2, 1];
    let line = format!(
        "ROBOT_MAP_ROOMS t=1 x=10 y=20 w=3 h=3 cell_mm=50 size=1024 rooms=2 cells=9 rle={}",
        base64(&runs)
    );
    assert!(view.line(&line));
    let (info, cells, labels) = view.rooms();
    assert_eq!(cells, [1, 1, 1, 1, 2, 2, 1, 2, 2]);
    assert_eq!((info.x, info.y, info.w, info.h, info.count, info.revision), (10, 20, 3, 3, 2, 1));
    for label in &labels {
        assert_eq!(u32::from(cells[(label.row * 3 + label.column) as usize]), label.id, "{label:?}");
    }
    assert_eq!(labels.iter().map(|l| (l.id, l.cells)).collect::<Vec<_>>(), [(1, 5), (2, 4)]);
    for bad in [line.replace("rooms=2", "rooms=3"), line.replace("cells=9", "cells=8"), line.replace("w=3", "w=4")] {
        assert!(!view.line(&bad), "{bad}");
    }
    assert_eq!(view.rooms().0.revision, 1);
    assert!(view.line("ROBOT_MAP_ROOMS t=2 rooms=0"));
    let (info, cells, _) = view.rooms();
    assert_eq!((info.count, info.revision, cells.len()), (0, 2, 0));
    assert!(view.line(&line));
    assert!(view.line("ROBOT_MAP_STATUS t=3 state=none"));
    assert_eq!(view.rooms().0.count, 0);
    unsafe { sweepersim_native_view_free_v1(view.0) };
}
