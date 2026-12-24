// SPDX-License-Identifier: Apache-2.0
//! The five C functions of `src/abi/session.h` as a test calls them.
use serde_json::Value;
use std::{
    ffi::{c_char, c_int, c_void, CString},
    ptr,
};

type Write = unsafe extern "C" fn(*mut c_void, *const u8, usize);

extern "C" {
    fn sweepersim_catalog_v1(extra: *const c_char, examples: *const c_char, out: Option<Write>, user: *mut c_void) -> c_int;
    fn sweepersim_open_v1(config: *const c_char, session: *mut *mut c_void, refusal: Option<Write>, user: *mut c_void) -> c_int;
    fn sweepersim_command_v1(session: *mut c_void, command: *const c_char, reply: Option<Write>, user: *mut c_void) -> c_int;
    fn sweepersim_read_v1(session: *mut c_void, kind: u32, after: u64, rows: *mut c_void, capacity: u32, next: *mut u64) -> c_int;
    fn sweepersim_close_v1(session: *mut c_void);
}

unsafe extern "C" fn collect(user: *mut c_void, bytes: *const u8, len: usize) {
    (*user.cast::<Vec<u8>>()).extend_from_slice(std::slice::from_raw_parts(bytes, len));
}

pub fn catalog() -> Vec<Value> {
    let mut reply = Vec::<u8>::new();
    let user = ptr::addr_of_mut!(reply).cast();
    let status = unsafe { sweepersim_catalog_v1(ptr::null(), ptr::null(), Some(collect), user) };
    assert_eq!(status, 0, "{}", String::from_utf8_lossy(&reply));
    let catalog: Value = serde_json::from_slice(&reply).unwrap();
    catalog["robots"].as_array().unwrap().clone()
}

pub struct Session {
    raw: *mut c_void,
    /// The bytes of text read so far.
    read: u64,
}

impl Session {
    pub fn open(config: &Value) -> Result<Self, String> {
        let config = CString::new(config.to_string()).unwrap();
        let mut raw = ptr::null_mut();
        let mut reply = Vec::<u8>::new();
        let user = ptr::addr_of_mut!(reply).cast();
        match unsafe { sweepersim_open_v1(config.as_ptr(), &mut raw, Some(collect), user) } {
            0 => Ok(Self { raw, read: 0 }),
            _ => Err(String::from_utf8_lossy(&reply).into_owned()),
        }
    }

    /// The reply, or the sentence that says why not.
    pub fn command(&mut self, command: &Value) -> Result<Value, String> {
        let command = CString::new(command.to_string()).unwrap();
        let mut reply = Vec::<u8>::new();
        let user = ptr::addr_of_mut!(reply).cast();
        match unsafe { sweepersim_command_v1(self.raw, command.as_ptr(), Some(collect), user) } {
            0 => Ok(serde_json::from_slice(&reply).unwrap()),
            _ => Err(String::from_utf8_lossy(&reply).into_owned()),
        }
    }

    /// What the run has written since the last call; `None` once it has ended.
    #[allow(dead_code)]
    pub fn text(&mut self) -> Option<String> {
        let mut rows = vec![0u8; 1 << 16];
        let mut next = 0;
        let count = unsafe {
            sweepersim_read_v1(self.raw, 1, self.read, rows.as_mut_ptr().cast(), rows.len() as u32, &mut next)
        };
        assert!(count >= 0, "read failed: {count}");
        rows.truncate(count as usize);
        self.read = next;
        (count > 0).then(|| String::from_utf8_lossy(&rows).into_owned())
    }
}

impl Drop for Session {
    fn drop(&mut self) {
        unsafe { sweepersim_close_v1(self.raw) };
    }
}
