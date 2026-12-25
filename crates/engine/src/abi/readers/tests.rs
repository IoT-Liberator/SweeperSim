// SPDX-License-Identifier: Apache-2.0
use super::*;

#[test]
fn soft_exports_reject_invalid_buffers_before_writing() {
    let mut storage = [17_f32; 11];
    let aligned = storage.as_mut_ptr();
    let misaligned = aligned.cast::<u8>().wrapping_add(1).cast::<f32>();
    let excess = crate::physics::soft::MAX_TRIANGLES as u32 + 1;
    for (out, capacity, result) in [(ptr::null_mut(), 1, -1), (misaligned, 1, -1), (aligned, excess, -2)] {
        unsafe {
            assert_eq!(sweepersim_native_soft_v1(0, 0, out, capacity), result);
            assert_eq!(sweepersim_native_soft_preview_v1(ptr::null(), out, capacity, None, ptr::null_mut()), result);
        }
    }
    assert_eq!(storage, [17.; 11]);
}

#[test]
fn soft_preview_reports_oversize_file_and_short_buffer() {
    unsafe extern "C" fn collect(user: *mut c_void, bytes: *const u8, len: usize) {
        let out = unsafe { &mut *user.cast::<Vec<u8>>() };
        out.extend_from_slice(unsafe { std::slice::from_raw_parts(bytes, len) });
    }
    let file = std::env::temp_dir().join(format!("preview-{}.xml", std::process::id()));
    let path = std::ffi::CString::new(file.to_str().unwrap()).unwrap();
    let mut xml = br#"<soft><sack center="1 1 0.25" size="1 1 0.64"/></soft>"#.to_vec();
    let mut out = vec![0.; crate::physics::soft::MAX_TRIANGLES * crate::observe::soft_skin::STRIDE];
    let mut message = Vec::<u8>::new();
    let mut preview = |capacity| unsafe {
        sweepersim_native_soft_preview_v1(
            path.as_ptr(), out.as_mut_ptr(), capacity, Some(collect), (&mut message as *mut Vec<u8>).cast(),
        )
    };
    std::fs::write(&file, &xml).unwrap();
    assert_eq!(preview(1), -2);
    let capacity = crate::physics::soft::MAX_TRIANGLES as u32;
    assert!(preview(capacity) > 0);
    // Keep the XML valid right up to and beyond the byte limit.
    xml.resize(crate::physics::soft::MAX_FILE as usize + 1, b' ');
    std::fs::write(&file, xml).unwrap();
    assert_eq!(preview(capacity), -1);
    std::fs::remove_file(&file).unwrap();
    let text = String::from_utf8(message).unwrap();
    assert!(text.contains(file.to_str().unwrap()) && text.contains("<soft>"), "{text}");
}

#[test]
fn robot_live_rejects_bad_buffers_without_writing() {
    use crate::observe::latest_io::RobotLiveV1;
    let mut row = RobotLiveV1 { size: 144, sequence: 17, ..Default::default() };
    let original = row;
    unsafe {
        assert_eq!(sweepersim_native_robot_live_v1(ptr::null_mut()), ERROR);
        assert_eq!(sweepersim_native_robot_live_v1(&mut row), ERROR);
        assert_eq!(sweepersim_native_robot_live_v1(ptr::addr_of_mut!(row).byte_add(1)), ERROR);
    }
    assert_eq!(row, original);
}

#[test]
fn physics_history_rejects_bad_buffers_and_sources() {
    use crate::observe::physics_history::{PhysicsV1, SIZE};
    let mut row = PhysicsV1::default();
    let mut dropped = 99;
    unsafe {
        assert_eq!(sweepersim_native_physics_v1(0, 0, 0, &mut row, 1, &mut dropped), -1);
        row.size = SIZE;
        assert_eq!(sweepersim_native_physics_v1(0, 0, 0, ptr::null_mut(), 1, &mut dropped), -1);
        assert_eq!(sweepersim_native_physics_v1(0, 0, 0, &mut row, 0, &mut dropped), -1);
        assert_eq!(sweepersim_native_physics_v1(0, 0, 0, &mut row, 1, ptr::null_mut()), -1);
        assert_eq!(sweepersim_native_physics_v1(2, 0, 0, &mut row, 1, &mut dropped), -1);
        assert_eq!(dropped, 99);
    }
}
