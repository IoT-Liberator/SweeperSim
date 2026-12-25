// SPDX-License-Identifier: Apache-2.0
//! The exports a viewer reads while a run is going.
//!
//! Status of a reader: 0 = success, 1 = invalid input, 4 = nothing published
//! yet, -1 = panic.

use crate::observe::readouts::{application, latest_application};
use std::{
    ffi::{c_char, c_int, c_void, CStr},
    io::{self, Write},
    panic::{catch_unwind, AssertUnwindSafe},
    path::Path,
    ptr,
};

const MAX_PATH: usize = 4096;
const OK: c_int = 0;
const ERROR: c_int = 1;
const PANIC: c_int = -1;
const NO_SNAPSHOT: c_int = 4;

type OutputFn = unsafe extern "C" fn(*mut c_void, *const u8, usize);

/// # Safety
/// `p` is null or a NUL-terminated string.
unsafe fn text<'a>(p: *const c_char, name: &str, limit: usize) -> Result<&'a str, String> {
    if p.is_null() {
        return Err(format!("missing {name}"));
    }
    let bytes = unsafe { CStr::from_ptr(p) }.to_bytes();
    if bytes.is_empty() || bytes.len() > limit {
        return Err(format!("invalid {name} length (expected 1..={limit} bytes)"));
    }
    std::str::from_utf8(bytes).map_err(|_| format!("{name} is not UTF-8"))
}

/// A caller's `write` callback as a writer.
#[derive(Clone, Copy)]
struct Output {
    callback: OutputFn,
    user: *mut c_void,
}

impl Write for Output {
    fn write(&mut self, bytes: &[u8]) -> io::Result<usize> {
        if !bytes.is_empty() {
            unsafe { (self.callback)(self.user, bytes.as_ptr(), bytes.len()) };
        }
        Ok(bytes.len())
    }

    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

/// The simulation's true state, as the physics worker last published it
/// (see `observe/true_pose.rs`): a read-only side channel that nothing in the simulation
/// waits for or depends on. `out` points to an `SweeperSimTruthV1` whose `size`
/// field the caller has set to its `sizeof` (144). Returns 0 with the
/// snapshot stored; `NO_SNAPSHOT` (4), storing nothing, when the newest run
/// has not published yet or the call lost a race with the writer (ask again);
/// 1 for invalid input; -1 on panic. A copy is never torn. No session handle:
/// the snapshot is that of the program's own session, so one run at a time is
/// meaningful. Callable from any thread at any rate.
#[no_mangle]
pub unsafe extern "C" fn sweepersim_native_truth_v1(out: *mut crate::observe::true_pose::TruthV1) -> c_int {
    catch_unwind(|| {
        let Some(out) = (unsafe { out.as_mut() }) else { return ERROR };
        if out.size != crate::observe::true_pose::SIZE {
            return ERROR;
        }
        match latest_application().truth() {
            Some(t) => {
                *out = t;
                OK
            }
            None => NO_SNAPSHOT,
        }
    })
    .unwrap_or(PANIC)
}

/// Latest Robot · live inspector row. Same status codes as truth. The caller
/// supplies the size of its RobotLiveV1. Leave the buffer untouched on failure.
///
/// # Safety
/// A non-null, aligned out must point to a writable RobotLiveV1 buffer
/// with its size field initialized, exclusively held for this call.
#[no_mangle]
pub unsafe extern "C" fn sweepersim_native_robot_live_v1(out: *mut crate::observe::latest_io::RobotLiveV1) -> c_int {
    use crate::observe::latest_io::SIZE;
    catch_unwind(|| {
        if out.is_null() || !out.is_aligned() || unsafe { ptr::addr_of!((*out).size).read() } != SIZE {
            return ERROR;
        }
        let Some(row) = application(false).live() else { return NO_SNAPSHOT };
        unsafe { out.write(row) };
        OK
    })
    .unwrap_or(PANIC)
}

// Both exports take a capacity in whole triangles. Reject a bad pointer
// before constructing a Rust slice, including for a zero-length buffer.
pub(super) unsafe fn soft_output(out: *mut f32, capacity: u32, write: impl FnOnce(&mut [f32]) -> c_int) -> c_int {
    if out.is_null() || !out.is_aligned() {
        return -1;
    }
    if capacity as usize > crate::physics::soft::MAX_TRIANGLES {
        return -2;
    }
    catch_unwind(AssertUnwindSafe(|| {
        let len = capacity as usize * crate::observe::soft_skin::STRIDE;
        write(unsafe { std::slice::from_raw_parts_mut(out, len) })
    }))
    .unwrap_or(-1)
}

/// Latest soft geometry for this truth/physics (run, epoch), sampled at
/// 50 Hz of virtual time. Returns the triangle count (0 for an empty
/// scene), -1 for no complete matching sample, null or misaligned output
/// or panic, -2 for insufficient capacity or a capacity above 32768.
/// Ignore the buffer after any negative result. One triangle is ten native
/// floats: kind (1 sack, 2 upholstery), then three xyz vertices in scene
/// metres. Reading has no effect on a run and can never block physics.
///
/// # Safety
/// Supply separate, aligned, initialized and exclusively writable storage
/// for capacity * 10 floats. Capacity is in triangles.
#[no_mangle]
pub unsafe extern "C" fn sweepersim_native_soft_v1(run: u32, epoch: u32, out: *mut f32, capacity: u32) -> c_int {
    let read = |dst: &mut [f32]| {
        // Whichever of the two drew the run.
        let drawn = [false, true].into_iter().map(|bench| application(bench).soft_skin(run, epoch, dst));
        drawn.into_iter().find(|&n| n != -1).unwrap_or(-1)
    };
    unsafe { soft_output(out, capacity, read) }
}

/// Undeformed geometry of a soft XML file before a run. Same format and
/// result as sweepersim_native_soft_v1. Path and load errors return -1 and send
/// the reason once as UTF-8 to the optional error callback.
/// Does not start a worker, change the scene, or access the live slot.
///
/// # Safety
/// As above. path is a separate, readable NUL-terminated UTF-8 string.
/// The callback and user pointer obey the module's output rules.
#[no_mangle]
pub unsafe extern "C" fn sweepersim_native_soft_preview_v1(
    path: *const c_char,
    out: *mut f32,
    capacity: u32,
    error: Option<OutputFn>,
    user: *mut c_void,
) -> c_int {
    let preview = |dst: &mut [f32]| {
        let result = unsafe { text(path, "soft", MAX_PATH) }.and_then(|p| crate::physics::soft::load(Path::new(p)));
        match result {
            Ok(specs) => {
                let skins: Vec<_> = specs.iter().map(crate::physics::soft::Skin::rest).collect();
                crate::observe::soft_skin::preview(&skins, dst)
            }
            Err(reason) => {
                if let Some(callback) = error {
                    let _ = Output { callback, user }.write_all(reason.as_bytes());
                }
                -1
            }
        }
    };
    unsafe { soft_output(out, capacity, preview) }
}

/// Read-only physics history, one SweeperSimPhysicsV1 (physics_history.rs) per
/// 2.5 ms of virtual time. Source 0 is the robot run (Linux or native), 1
/// the standalone MCU bench. Each retains 8192 steps (20.48 s) independently.
/// Pass (run, after) = (0, 0) initially, then the last returned run and
/// sequence. A new run starts at sequence 1. Oldest rows are overwritten:
/// *dropped reports how many were missed before the first row of this batch.
/// With after = UINT64_MAX read just the newest row, setting *dropped to 0.
///
/// Returns a count (only that prefix is valid), 0 when empty, caught up or
/// raced by the producer (keep the cursor), -1 for invalid arguments, -2
/// on panic. Any number of threads can read concurrently. The worker never
/// waits for, or consumes data from, a reader.
///
/// # Safety
/// Supply separate, aligned, writable storage for *dropped and capacity
/// rows, with out[0].size initialized to sizeof(SweeperSimPhysicsV1) (232).
#[no_mangle]
pub unsafe extern "C" fn sweepersim_native_physics_v1(
    source: u32,
    run: u32,
    after: u64,
    out: *mut crate::observe::physics_history::PhysicsV1,
    capacity: u32,
    dropped: *mut u64,
) -> c_int {
    use crate::observe::physics_history as history;
    catch_unwind(|| {
        let readouts = match source {
            0 => application(false),
            1 => application(true),
            _ => return -1,
        };
        if out.is_null() || dropped.is_null() || capacity == 0 || unsafe { (*out).size } != history::SIZE {
            return -1;
        }
        let (count, lost) = readouts.forces(run, after, capacity as usize, |i, row| unsafe { out.add(i).write(row) });
        unsafe { dropped.write(lost) };
        count as c_int
    })
    .unwrap_or(-2)
}

#[cfg(test)]
mod tests;
