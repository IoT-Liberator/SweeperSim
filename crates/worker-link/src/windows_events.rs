// SPDX-License-Identifier: MIT OR Apache-2.0
//! Windows cross-process waits use two auto-reset events. A bell has one
//! consumer. Repeated signals may coalesce because the sequence lives in RAM.
use std::io;
use std::os::windows::io::{AsRawHandle, FromRawHandle, OwnedHandle};
use std::time::Duration;
use windows_sys::Win32::Foundation::{WAIT_OBJECT_0, WAIT_TIMEOUT};
use windows_sys::Win32::System::Threading::{
    CreateEventW, SetEvent, WaitForSingleObject, INFINITE,
};

#[derive(Debug)]
pub struct Events {
    incoming: OwnedHandle,
    outgoing: OwnedHandle,
}

impl Events {
    pub fn pair(session: u64, host: bool) -> io::Result<Self> {
        fn event(session: u64, side: &str) -> io::Result<OwnedHandle> {
            let name: Vec<_> = format!("Local\\swsw.{session:016x}.{side}\0")
                .encode_utf16()
                .collect();
            // The first endpoint creates the pair. Both endpoints retain it.
            // SAFETY: `name` is NUL-terminated and lives through the call; a non-null handle is
            // owned once.
            unsafe {
                let handle = CreateEventW(std::ptr::null(), 0, 0, name.as_ptr());
                if handle.is_null() {
                    return Err(io::Error::last_os_error());
                }
                Ok(OwnedHandle::from_raw_handle(handle))
            }
        }
        let a = event(session, "host")?;
        let b = event(session, "worker")?;
        let (incoming, outgoing) = if host { (a, b) } else { (b, a) };
        Ok(Self { incoming, outgoing })
    }

    pub fn park(&self, timeout: Option<Duration>) -> Result<(), ()> {
        let ms = timeout.map_or(INFINITE, |t| {
            t.as_nanos()
                .div_ceil(1_000_000)
                .min(u128::from(INFINITE - 1)) as u32
        });
        // SAFETY: `incoming` is an event handle that `self` keeps open.
        match unsafe { WaitForSingleObject(self.incoming.as_raw_handle(), ms) } {
            WAIT_OBJECT_0 | WAIT_TIMEOUT => Ok(()),
            _ => Err(()),
        }
    }

    pub fn wake(&self) {
        // SAFETY: `outgoing` is an event handle that `self` keeps open.
        unsafe {
            SetEvent(self.outgoing.as_raw_handle());
        }
    }
}
