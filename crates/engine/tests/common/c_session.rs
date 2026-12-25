// SPDX-License-Identifier: Apache-2.0
//! The C functions of `src/abi/session.h` as a test calls them.
use serde_json::Value;
use std::{
    ffi::{c_char, c_int, c_void, CString},
    ptr,
    sync::mpsc,
    thread::{self, JoinHandle},
};

type Write = unsafe extern "C" fn(*mut c_void, *const u8, usize);

extern "C" {
    fn sweepersim_catalog_v1(extra: *const c_char, examples: *const c_char, out: Option<Write>, user: *mut c_void) -> c_int;
    fn sweepersim_open_v1(config: *const c_char, session: *mut *mut c_void, refusal: Option<Write>, user: *mut c_void) -> c_int;
    fn sweepersim_command_v1(session: *mut c_void, command: *const c_char, reply: Option<Write>, user: *mut c_void) -> c_int;
    fn sweepersim_read_v1(session: *mut c_void, kind: u32, after: u64, rows: *mut c_void, capacity: u32, next: *mut u64) -> c_int;
    fn sweepersim_wait_v1(session: *mut c_void, after: u64, now: *mut u64) -> c_int;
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
    /// The thread that reads the text, once [`lines`](Self::lines) began.
    reader: Option<JoinHandle<()>>,
}

/// What of a session `read` is given on a thread of its own.
struct Reads(*mut c_void);
// SAFETY: read may be called from one thread of its own (session.h).
unsafe impl Send for Reads {}

impl Session {
    pub fn open(config: &Value) -> Result<Self, String> {
        let config = CString::new(config.to_string()).unwrap();
        let mut raw = ptr::null_mut();
        let mut reply = Vec::<u8>::new();
        let user = ptr::addr_of_mut!(reply).cast();
        match unsafe { sweepersim_open_v1(config.as_ptr(), &mut raw, Some(collect), user) } {
            0 => Ok(Self { raw, read: 0, reader: None }),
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
        let (text, next) = read(self.raw, self.read);
        self.read = next;
        (!text.is_empty()).then_some(text)
    }

    /// Wait for something new after `after`; `None` once the run has ended.
    #[allow(dead_code)]
    pub fn wait(&self, after: u64) -> Option<u64> {
        let mut now = after;
        match unsafe { sweepersim_wait_v1(self.raw, after, &mut now) } {
            1 => Some(now),
            0 => None,
            failed => panic!("wait failed: {failed}"),
        }
    }

    /// Every row of a history of `kind`.
    #[allow(dead_code)]
    pub fn history<T: Copy>(&self, kind: u32, empty: T) -> Vec<T> {
        let mut rows = vec![empty; 512];
        let (mut all, mut cursor) = (Vec::new(), 0);
        loop {
            let (count, next) = self.take(kind, cursor, &mut rows).expect("a history");
            if count == 0 {
                return all;
            }
            all.extend_from_slice(&rows[..count]);
            cursor = next;
        }
    }

    /// Rows of `kind` after the cursor `after`; how many, or `None` when the
    /// engine refuses the call.
    #[allow(dead_code)]
    pub fn read_rows<T>(&self, kind: u32, after: u64, rows: &mut [T]) -> Option<usize> {
        self.take(kind, after, rows).map(|(count, _)| count)
    }

    /// [`read_rows`](Self::read_rows), with the cursor or revision it gave.
    #[allow(dead_code)]
    pub fn take<T>(&self, kind: u32, after: u64, rows: &mut [T]) -> Option<(usize, u64)> {
        let mut next = after;
        let count = unsafe {
            sweepersim_read_v1(self.raw, kind, after, rows.as_mut_ptr().cast(), rows.len() as u32, &mut next)
        };
        usize::try_from(count).ok().map(|count| (count, next))
    }

    /// The lines of the run's text from here on, read on a thread of their
    /// own as an app does.
    #[allow(dead_code)]
    pub fn lines(&mut self) -> mpsc::Receiver<String> {
        assert!(self.reader.is_none(), "a text has one reader");
        let (send, lines) = mpsc::channel();
        let (session, mut next) = (Reads(self.raw), self.read);
        self.reader = Some(thread::spawn(move || {
            let Reads(raw) = { session };
            let mut part = String::new();
            loop {
                let (text, after) = read(raw, next);
                if text.is_empty() {
                    return;
                }
                next = after;
                part += &text;
                while let Some(end) = part.find('\n') {
                    let line: String = part.drain(..=end).collect();
                    // A test that has heard enough drops its end.
                    let _ = send.send(line.trim_end().into());
                }
            }
        }));
        lines
    }
}

/// The text after the cursor `after`, and the next cursor. Empty once the run
/// has ended.
fn read(session: *mut c_void, after: u64) -> (String, u64) {
    let mut rows = vec![0u8; 1 << 16];
    let mut next = after;
    let count =
        unsafe { sweepersim_read_v1(session, 1, after, rows.as_mut_ptr().cast(), rows.len() as u32, &mut next) };
    assert!(count >= 0, "read failed: {count}");
    rows.truncate(count as usize);
    (String::from_utf8_lossy(&rows).into_owned(), next)
}

impl Drop for Session {
    fn drop(&mut self) {
        if let Some(reader) = self.reader.take() {
            // Its waiting read ends with the run.
            let _ = self.command(&"stop".into());
            let _ = reader.join();
        }
        unsafe { sweepersim_close_v1(self.raw) };
    }
}
