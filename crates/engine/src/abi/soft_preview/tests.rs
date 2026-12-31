// SPDX-License-Identifier: Apache-2.0
use super::*;
use std::ptr;

#[test]
fn invalid_buffers_are_refused_before_writing() {
    let mut storage = [17_f32; 11];
    let aligned = storage.as_mut_ptr();
    let misaligned = aligned.cast::<u8>().wrapping_add(1).cast::<f32>();
    let excess = crate::physics::soft::MAX_TRIANGLES as u32 + 1;
    for (out, capacity, result) in [
        (ptr::null_mut(), 1, -1),
        (misaligned, 1, -1),
        (aligned, excess, -2),
    ] {
        // SAFETY: each call is refused before the null path or a bad buffer is used.
        unsafe {
            assert_eq!(
                sweepersim_native_soft_preview_v1(
                    ptr::null(),
                    out,
                    capacity,
                    None,
                    ptr::null_mut()
                ),
                result
            );
        }
    }
    assert_eq!(storage, [17.; 11]);
}

#[test]
fn an_oversize_file_and_a_short_buffer_are_reported() {
    /// # Safety
    /// `user` is a `Vec<u8>` used by no one else, `bytes` holds `len` bytes.
    unsafe extern "C" fn collect(user: *mut c_void, bytes: *const u8, len: usize) {
        // SAFETY: `user` is the `message` vector below, not used by others in a call.
        let out = unsafe { &mut *user.cast::<Vec<u8>>() };
        // SAFETY: the engine lends `len` bytes for this call.
        out.extend_from_slice(unsafe { std::slice::from_raw_parts(bytes, len) });
    }
    let file = std::env::temp_dir().join(format!("preview-{}.xml", std::process::id()));
    let path = std::ffi::CString::new(file.to_str().unwrap()).unwrap();
    let mut xml = br#"<soft><sack center="1 1 0.25" size="1 1 0.64"/></soft>"#.to_vec();
    let mut out = vec![0.; crate::physics::soft::MAX_TRIANGLES * crate::observe::soft_skin::STRIDE];
    let mut message = Vec::<u8>::new();
    // SAFETY: `path` is a CString, `out` holds the most floats that any `capacity`
    // given here allows, and `collect` gets the vector it expects.
    let mut preview = |capacity| unsafe {
        sweepersim_native_soft_preview_v1(
            path.as_ptr(),
            out.as_mut_ptr(),
            capacity,
            Some(collect),
            (&mut message as *mut Vec<u8>).cast(),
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
    assert!(
        text.contains(file.to_str().unwrap()) && text.contains("<soft>"),
        "{text}"
    );
}
