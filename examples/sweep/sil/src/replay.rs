// SPDX-License-Identifier: Apache-2.0
//! Feed an input recording of the simulator to this build, without the
//! simulator, and report the first output that differs.
use crate::{sweepersim_sil_v2_create, sweepersim_sil_v2_destroy, sweepersim_sil_v2_step};
use std::ffi::c_void;
use std::fs::File;
use std::io::BufReader;
use std::path::Path;
use sweepersim_sil::{recorded_config, recorded_input, tape, v2};

/// Both contexts, destroyed however the replay ends.
struct Slots([*mut c_void; 2]);

impl Drop for Slots {
    fn drop(&mut self) {
        for ctx in self.0 {
            // SAFETY: null or from create, and not used again.
            unsafe { sweepersim_sil_v2_destroy(ctx) };
        }
    }
}

/// The bytes of an output, as the simulator recorded them.
fn bytes(out: &v2::Output) -> &[u8] {
    // SAFETY: repr(C), integers and floats without padding.
    unsafe { std::slice::from_raw_parts((out as *const v2::Output).cast(), std::mem::size_of::<v2::Output>()) }
}

/// Returns how many outputs were compared. The recording must start at time 0.
pub fn replay(path: &Path) -> Result<u64, String> {
    let file = File::open(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let mut reader = tape::Reader::new(BufReader::new(file)).map_err(|e| e.to_string())?;
    let mut slots = Slots([std::ptr::null_mut(); 2]);
    let mut produced: [Option<v2::Output>; 2] = [None, None];
    let mut compared = 0;
    while let Some(block) = reader.next().map_err(|e| e.to_string())? {
        let slot = usize::from(block.slot);
        let at = |what: &str| format!("step {}, slot {}: {what}", block.step, ["ap", "mcu"][slot]);
        if let Some(config) = recorded_config(&block) {
            // SAFETY: a valid configuration.
            slots.0[slot] = unsafe { sweepersim_sil_v2_create(&config) };
            if slots.0[slot].is_null() {
                return Err(at("create refused"));
            }
        } else if let Some(input) = recorded_input(&block) {
            let mut out = v2::Output::default();
            // SAFETY: the context of this slot and two valid structs.
            if slots.0[slot].is_null() || unsafe { sweepersim_sil_v2_step(slots.0[slot], &input, &mut out) } != 0 {
                return Err(at("step failed"));
            }
            produced[slot] = Some(out);
        } else if block.kind == tape::OUTPUT {
            let out = produced[slot].take().ok_or_else(|| at("output without input"))?;
            if block.bytes != bytes(&out) {
                return Err(at("output differs from the recording"));
            }
            compared += 1;
        }
    }
    Ok(compared)
}
