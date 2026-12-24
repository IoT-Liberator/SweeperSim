// SPDX-License-Identifier: Apache-2.0
//! A session object: its command inbox and output.

use super::*;

#[derive(Clone, Copy)]
pub(super) struct Output {
    pub(super) callback: OutputFn,
    pub(super) user: *mut c_void,
}

// SAFETY: a run calls its callback on the thread that called it; the engine
// only asks that its writers can be sent.
unsafe impl Send for Output {}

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

#[derive(Default)]
pub(super) struct Inbox {
    pub(super) options: RunOptions,
    pub(super) processors: BoardOverrides,
    pub(super) board_robot: Option<std::sync::Arc<crate::robot::Robot>>,
    pub(super) map_saving: bool,
    pub(super) board_flash: Option<std::path::PathBuf>,
    pub(super) firmware_robot: Option<std::sync::Arc<crate::robot::Robot>>,
    pub(super) recording: Option<File>,
    pub(super) commands: VecDeque<String>,
    pub(super) started: bool,
    pub(super) closed: bool,
}

#[derive(Default)]
pub(super) struct Session {
    pub(super) inbox: Mutex<Inbox>,
    pub(super) available: Condvar,
}

impl Session {
    pub(super) fn lock(&self) -> std::sync::MutexGuard<'_, Inbox> {
        self.inbox.lock().unwrap_or_else(|e| e.into_inner())
    }

    pub(super) fn send(&self, command: &str) -> c_int {
        let mut inbox = self.lock();
        if inbox.closed {
            return CLOSED;
        }
        // Never evict or coalesce an accepted control. Reserve one additional
        // slot for shutdown even when ordinary commands have filled the FIFO.
        let limit = QUEUE_CAPACITY + usize::from(command == "quit");
        if inbox.commands.len() >= limit {
            return BUSY;
        }
        inbox.commands.push_back(command.to_owned());
        self.available.notify_one();
        OK
    }

    pub(super) fn next(&self) -> Option<String> {
        self.lock().commands.pop_front()
    }

    // Unlike the autonomous runtimes, the bench advances only on commands.
    pub(super) fn wait_next(&self) -> Option<String> {
        let mut inbox = self
            .available
            .wait_while(self.lock(), |inbox| !inbox.closed && inbox.commands.is_empty())
            .unwrap_or_else(|e| e.into_inner());
        inbox.commands.pop_front()
    }
}

pub(super) struct Running<'a>(pub(super) &'a Session);

impl Drop for Running<'_> {
    fn drop(&mut self) {
        let mut inbox = self.0.lock();
        inbox.closed = true;
        inbox.commands.clear();
        self.0.available.notify_all();
    }
}

impl Session {
    pub(super) fn record(&self, power: bool, run: impl FnOnce(Option<crate::observe::telemetry::Recorder>) -> Result<(), String>) -> Result<(), String> {
        let file = self.lock().recording.take();
        let Some(file) = file else { return run(None) };
        let (recorder, writer) = crate::observe::telemetry::start(file, power)?;
        // The host may unload the runtime immediately after the ABI returns.
        // Join the file thread even if the producer unwinds.
        let result = catch_unwind(AssertUnwindSafe(|| run(Some(recorder))));
        let flushed = writer.finish();
        match result {
            Ok(status) => status.and(flushed),
            Err(payload) => std::panic::resume_unwind(payload),
        }
    }
}
