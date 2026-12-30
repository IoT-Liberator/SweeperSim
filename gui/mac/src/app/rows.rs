// SPDX-License-Identifier: Apache-2.0
//! What the run holds, lent or copied: rows, transfers and the physics view.
use super::{handle, App};
use std::{
    ffi::c_void,
    panic::{catch_unwind, AssertUnwindSafe},
    ptr,
};
use sweepersim_engine::{host::MapHead, view::View};
use sweepersim_gui_shared::{channels::Source, point_cloud::CHUNK, Session};

pub const LIVE: u32 = 1;
pub const TRUTH: u32 = 2;
pub const MCU: u32 = 3;
pub const REGISTERS: u32 = 4;
pub const COUNTERS: u32 = 5;
pub const TRAIL: u32 = 6;
pub const SCAN: u32 = 7;
pub const SOFT: u32 = 8;
pub const MAP: u32 = 9;
pub const MAP_CLASSES: u32 = 10;
pub const MAP_ROOMS: u32 = 11;
pub const ROOMS: u32 = 12;
pub const PATH: u32 = 13;
pub const CLOUD: u32 = 14;
pub const GAPS: u32 = 15;
pub const ELECTRICAL: u32 = 16;

/// `sweepersim_app_gap`.
#[repr(C)]
pub struct Gap {
    pub from: u64,
    pub to: u64,
}

/// `sweepersim_transfer`.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct Transfer {
    pub tick: u64,
    pub channel: u32,
    pub reserved: u32,
    pub value: u64,
    pub reply: u64,
}

/// Rows where they lie.
#[derive(Clone, Copy)]
struct Lent {
    first: *const c_void,
    count: u32,
}

const NONE: Lent = Lent {
    first: ptr::null(),
    count: 0,
};

/// The rows of `rows` from the index `from` on.
fn lend<T>(rows: &[T], from: u64) -> Lent {
    match usize::try_from(from).ok().and_then(|from| rows.get(from..)) {
        Some(rest) if !rest.is_empty() => Lent {
            first: rest.as_ptr().cast(),
            count: rest.len().try_into().unwrap_or(u32::MAX),
        },
        _ => NONE,
    }
}

/// One row, where the run has it.
fn one<T>(row: &T, there: bool, from: u64) -> Lent {
    lend(std::slice::from_ref(row), if there { from } else { 1 })
}

fn rows(app: &App, run: &Session, kind: u32, from: u64) -> Lent {
    let map = &run.map;
    match kind {
        LIVE => one(&run.live, run.live.sequence > 0, from),
        TRUTH => one(run.truth(), run.truth().sequence > 0, from),
        MCU => one(run.mcu(), run.mcu().tick_hz != 0, from),
        REGISTERS => lend(run.registers(), from),
        COUNTERS => lend(run.counters(), from),
        TRAIL => lend(&run.trail, from),
        SCAN => lend(&run.rays, from),
        SOFT => lend(&run.soft, from),
        MAP => one(&map.head, map.head != MapHead::default(), from),
        MAP_CLASSES => lend(&map.grid, from),
        MAP_ROOMS => lend(map.rooms(), from),
        ROOMS => lend(&map.labels, from),
        PATH => lend(&map.path, from),
        CLOUD => {
            let from = usize::try_from(from).unwrap_or(usize::MAX);
            let chunk = run.cloud.points.parts.get(from / CHUNK);
            chunk.map_or(NONE, |chunk| lend(chunk, (from % CHUNK) as u64))
        }
        GAPS => lend(&app.gaps, from),
        ELECTRICAL => run
            .electrical_record()
            .map_or(NONE, |record| one(record, true, from)),
        _ => NONE,
    }
}

/// # Safety
/// The arguments are as app.h says.
#[no_mangle]
pub unsafe extern "C" fn sweepersim_app_rows_v1(
    app: *mut App,
    kind: u32,
    from: u64,
    count: *mut u32,
) -> *const c_void {
    // SAFETY: app.h: the handle of the calling thread and room for a count.
    let (app, count) = unsafe { (handle(app), count.as_mut()) };
    let lent = catch_unwind(AssertUnwindSafe(|| {
        let app = app.as_deref()?;
        Some(rows(app, app.run.as_ref()?, kind, from))
    }));
    let lent = lent.ok().flatten().unwrap_or(NONE);
    if let Some(count) = count {
        *count = lent.count;
    }
    lent.first
}

/// # Safety
/// The arguments are as app.h says.
#[no_mangle]
pub unsafe extern "C" fn sweepersim_app_transfers_v1(
    app: *mut App,
    channel: u32,
    tick: u64,
    out: *mut Transfer,
    capacity: u32,
    upto: *mut u64,
) -> u32 {
    // SAFETY: app.h: the handle of the calling thread, room for `capacity`
    // transfers at `out` and for one number at `upto`.
    let (app, upto) = unsafe { (handle(app), upto.as_mut()) };
    let copied = catch_unwind(AssertUnwindSafe(|| {
        let run = app.as_deref()?.run.as_ref()?;
        let source = Source::try_from(channel as usize).ok()?;
        let most = if out.is_null() { 0 } else { capacity as usize };
        let (all, newest) = run.transfers_upto(source, tick, most);
        let mut count = 0;
        for event in newest {
            let transfer = Transfer {
                tick: event.0,
                channel: event.1 as u32,
                reserved: 0,
                value: event.2,
                reply: event.3,
            };
            // SAFETY: there are `most` transfers at most, and room for them.
            unsafe { out.add(count).write(transfer) };
            count += 1;
        }
        Some((all, count as u32))
    }));
    let (all, count) = copied.ok().flatten().unwrap_or_default();
    if let Some(upto) = upto {
        *upto = all;
    }
    count
}

/// # Safety
/// The arguments are as app.h says.
#[no_mangle]
pub unsafe extern "C" fn sweepersim_app_view_v1(app: *mut App) -> *mut View {
    // SAFETY: app.h: the handle of the calling thread.
    let app = unsafe { handle(app) };
    let run = app.and_then(|app| app.run.as_mut());
    run.map_or(ptr::null_mut(), |run| run.motion.view())
}
