// SPDX-License-Identifier: Apache-2.0
//! The pages of the details window.
use crate::{
    abi::{answer, text, Write},
    column::{live_row, physics_row, LIDAR},
};
use serde_json::{json, Value};
use std::{
    collections::BTreeMap,
    ffi::{c_char, c_void},
};
use sweepersim_engine::{
    host::{LiveRow, McuRow, TruthRow},
    view::{Electrical, PhysicsV1},
};
use sweepersim_gui_shared::{geometry::Part, inspector};

/// `sweepersim_words_page` of words.h.
#[repr(C)]
pub struct Page {
    page: *const c_char,
    live: *const LiveRow,
    mcu: *const McuRow,
    truth: *const TruthRow,
    physics: *const PhysicsV1,
    electrical: *const Electrical,
    list_json: *const c_char,
    count: u64,
    lost: u64,
    events: u64,
    flags: u32,
    reserved: u32,
}

fn list<T: serde::de::DeserializeOwned>(json: &str) -> Result<T, String> {
    serde_json::from_str(json).map_err(|e| e.to_string())
}

/// # Safety
/// Every pointer of `input` is NULL or as words.h says.
unsafe fn page_of(input: &Page) -> Result<String, String> {
    // SAFETY: NULL or rows of session.h, as this function's caller promised.
    let (live, mcu) = unsafe { (input.live.as_ref(), input.mcu.as_ref()) };
    let row = live_row(live, mcu);
    // SAFETY: NULL or a physics sample, as this function's caller promised.
    let physics = unsafe { input.physics.as_ref() }.map(physics_row);
    let lidar = input.flags & LIDAR != 0;
    // SAFETY: NULL or a string, as this function's caller promised.
    let json = unsafe { text(input.list_json) };
    // SAFETY: NULL or a string, as this function's caller promised.
    Ok(match unsafe { text(input.page) } {
        "chassis" => inspector::chassis_page(
            input.count,
            input.lost,
            input.events,
            &physics.unwrap_or_default(),
            lidar,
        ),
        "motors" => inspector::motion_page(row, lidar),
        "imu" => {
            // SAFETY: NULL or a truth row, as this function's caller promised.
            let truth = unsafe { input.truth.as_ref() }.ok_or("no truth row")?;
            inspector::imu_page(row, physics.as_ref(), truth, lidar)
        }
        "sensors" => {
            let labels: Vec<(String, String)> = list(json)?;
            let part = |name: &str| Part::NAMED.iter().find(|n| n.0 == name).map(|n| n.1);
            let labels = labels
                .into_iter()
                .filter_map(|(label, name)| Some((label, part(&name)?)));
            inspector::sensors_page(row, labels)
        }
        "processors" => inspector::counters_page(&list::<BTreeMap<String, String>>(json)?),
        "power" => {
            // SAFETY: NULL or an electrical record, as this function's caller promised.
            let record = unsafe { input.electrical.as_ref() }.ok_or("no electrical record")?;
            inspector::power_page(record)
        }
        other => return Err(format!("no page {other}")),
    })
}

/// # Safety
/// The arguments are as words.h says.
#[no_mangle]
pub unsafe extern "C" fn sweepersim_words_page_v1(
    page: *const Page,
    out: Option<Write>,
    user: *mut c_void,
) -> i32 {
    // SAFETY: NULL or a `sweepersim_words_page` (words.h).
    let page = unsafe { page.as_ref() };
    // SAFETY: `out` and `user` are the caller's, and the page's pointers are as words.h says.
    unsafe {
        answer(out, user, || {
            let value: Value = json!(page_of(page.ok_or("no page")?)?);
            Ok(value)
        })
    }
}
