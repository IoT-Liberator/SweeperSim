// SPDX-License-Identifier: Apache-2.0
//! The server's side of one worker process: start it, send commands, collect
//! chunks, and turn its death or silence into a structured error.

use super::fail::Fail;
use super::workspace::TempDir;
use crate::run_evaluation::Record;
use serde_json::{json, Value};
use std::{
    io::{BufRead, BufReader, Read, Seek, SeekFrom, Write},
    path::{Path, PathBuf},
    process::{Child, ChildStdin, Command, Stdio},
    sync::mpsc::{self, Receiver, RecvTimeoutError},
    time::{Duration, Instant},
};
use sweepersim_engine::host::LIBRARY_LOAD_LIMIT;

/// Strings that must not reach a client, with their replacements.
#[derive(Clone, Default)]
pub struct Scrub(pub Vec<(String, String)>);

impl Scrub {
    /// Known locations only: for the firmware's own console.
    pub fn known(&self, text: &str) -> String {
        // An absolute panic location is a path of the machine that built the
        // code (it may hold spaces): keep the file's name only.
        if let Some((head, location)) = text.split_once("panicked at ") {
            if rooted(location) {
                let (path, rest) = location.split_at(location.find('\n').unwrap_or(location.len()));
                let name = path.rsplit(['/', '\\']).next().unwrap_or("");
                return format!(
                    "{}panicked at <path>/{name}{}",
                    self.replace(head),
                    self.replace(rest)
                );
            }
        }
        self.replace(text)
    }

    fn replace(&self, text: &str) -> String {
        let mut out = text.to_owned();
        for (from, to) in &self.0 {
            // Windows resolves a path to its `\\?\` form and also accepts
            // forward slashes; a message may hold either.
            let plain = from.strip_prefix(r"\\?\").unwrap_or(from);
            for spelling in [from.as_str(), plain, &plain.replace('\\', "/")] {
                if spelling.len() > 1 {
                    out = out.replace(spelling, to);
                }
            }
        }
        out
    }

    /// Error messages: also drop any other absolute path.
    pub fn error(&self, text: &str) -> String {
        let mut text = self.replace(text);
        // The loader lists every place it searched; its first reason is enough.
        if let (Some(at), Some(end)) = (text.find("dlopen("), text.find("tried: ")) {
            let reason = text[end..]
                .split_once('(')
                .and_then(|(_, r)| r.split_once(')'))
                .map_or("unknown reason", |r| r.0);
            text = format!(
                "{}the dynamic loader rejected the file: {reason}",
                &text[..at]
            );
        }
        let mut out = String::new();
        let (mut done, mut before) = (0, None);
        for (at, c) in text.char_indices() {
            if at >= done {
                if before.is_none_or(|b: char| b.is_whitespace() || "'\"(=:`".contains(b)) {
                    let rest = &text[at..];
                    let end = rest.find(|c: char| c.is_whitespace() || "'\"),`".contains(c));
                    let token = &rest[..end.unwrap_or(rest.len())];
                    // A lone `/name` is a device or a unit, not a file of this computer.
                    if rooted(token) && (!token.starts_with('/') || token.matches('/').count() > 1)
                    {
                        out.push_str("<path>");
                        if token.ends_with(':') {
                            out.push(':');
                        }
                        done = at + token.len();
                    }
                }
                if at >= done {
                    out.push(c);
                }
            }
            before = Some(c);
        }
        out.truncate(floor(&out, 2000));
        out
    }
}

/// Whether `text` starts like an absolute path: `/`, a drive, or a share.
fn rooted(text: &str) -> bool {
    let drive =
        matches!(text.as_bytes(), [letter, b':', b'/' | b'\\', ..] if letter.is_ascii_alphabetic());
    let share = text
        .strip_prefix(r"\\")
        .is_some_and(|share| share.contains('\\'));
    text.starts_with('/') || drive || share
}

fn floor(s: &str, mut n: usize) -> usize {
    n = n.min(s.len());
    while !s.is_char_boundary(n) {
        n -= 1;
    }
    n
}

pub struct Process {
    child: Child,
    stdin: Option<ChildStdin>,
    messages: Receiver<Value>,
    console: PathBuf,
    console_sent: u64,
    scrub: Scrub,
    /// Longest silence accepted while a command is executing.
    limit: Duration,
    /// How long the command in progress may go without progress.
    allowed: Duration,
    /// When the command in progress last advanced, and where to.
    progress: (Instant, u64),
    /// Holds the scene, the artifact copies and the console.
    _dir: TempDir,
}

impl Process {
    /// Start a worker in `dir` and hand it `init`.
    pub fn spawn(
        dir: TempDir,
        mut init: Value,
        scrub: Scrub,
        limit: Duration,
    ) -> Result<Self, Fail> {
        let failed = || Fail::new("backend_failure", "Cannot start the worker process.");
        let console = dir.0.join("console.log");
        let file = std::fs::File::create(&console).map_err(|_| failed())?;
        init["console"] = json!(console);
        let mut command = Command::new(std::env::current_exe().map_err(|_| failed())?);
        command.arg("mcp-worker").current_dir(&dir.0).env_clear();
        // The firmware gets no environment from the owner's shell.
        for key in ["TMPDIR", "TEMP", "SystemRoot"] {
            if let Some(value) = std::env::var_os(key) {
                command.env(key, value);
            }
        }
        let mut child = command
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::from(file))
            .spawn()
            .map_err(|_| failed())?;
        let stdout = child.stdout.take().ok_or_else(failed)?;
        let (tx, messages) = mpsc::channel();
        std::thread::spawn(move || {
            for line in BufReader::new(stdout).lines() {
                let Ok(line) = line else { break };
                // Anything else on the pipe is not part of the protocol.
                if let Ok(value) = serde_json::from_str::<Value>(&line) {
                    if tx.send(value).is_err() {
                        break;
                    }
                }
            }
        });
        let stdin = child.stdin.take();
        let progress = (Instant::now(), 0);
        let mut process = Self {
            child,
            stdin,
            messages,
            console,
            console_sent: 0,
            scrub,
            limit,
            allowed: limit,
            progress,
            _dir: dir,
        };
        process.send(&init);
        Ok(process)
    }

    /// The session's own directory; gone with the process handle.
    pub fn dir(&self) -> &std::path::Path {
        &self._dir.0
    }

    /// A send to a dead worker is reported by the next wait.
    pub fn send(&mut self, command: &Value) {
        if command["op"] != "pause" {
            self.progress.0 = Instant::now();
            // The libraries are loaded to be asked what they are (the first
            // request) and at the start; the engine gives a load its own limit
            // and its own sentence.
            let loading = if command["op"] == "start" || command["slots"].is_object() {
                LIBRARY_LOAD_LIMIT
            } else {
                Duration::ZERO
            };
            self.allowed = self.limit + loading;
        }
        if let Some(stdin) = &mut self.stdin {
            let _ = writeln!(stdin, "{command}").and_then(|()| stdin.flush());
        }
    }

    fn absorb(&mut self, message: &mut Value, record: &mut Record) -> Option<Value> {
        if let Some(chunk) = message.get_mut("chunk") {
            self.console_sent = chunk["o"].as_u64().unwrap_or(self.console_sent);
            let scrub = self.scrub.clone();
            record.chunk(chunk, &|t| scrub.known(t));
            if record.t_ns != self.progress.1 {
                self.progress = (Instant::now(), record.t_ns);
            }
        }
        if let Some(closed) = message.get("closed") {
            let scrub = self.scrub.clone();
            if let Some(text) = closed["l"].as_str() {
                record.console(record.t_ns as f64 / 1e6, text, &|t| scrub.known(t));
            }
            record.finish_console(&|t| scrub.known(t));
            return Some(closed.clone());
        }
        message.get_mut("done").map(Value::take)
    }

    /// A command's reply. The worker's engine may see a call that does not
    /// return before this watchdog does; the run ends the same way.
    fn reply(&mut self, done: Value, record: &mut Record) -> Result<Value, Fail> {
        if done["error"]["code"] == "firmware_hung" {
            return Err(self.hung(record));
        }
        Ok(done)
    }

    /// Take what has arrived without waiting; the reply of a command started
    /// earlier if it is there.
    pub fn poll(&mut self, record: &mut Record) -> Result<Option<Value>, Fail> {
        loop {
            match self.messages.try_recv() {
                Ok(mut message) => {
                    if let Some(done) = self.absorb(&mut message, record) {
                        return self.reply(done, record).map(Some);
                    }
                }
                Err(mpsc::TryRecvError::Empty) => {
                    // The watchdog of a run nobody is waiting on.
                    return if self.progress.0.elapsed() > self.allowed {
                        Err(self.hung(record))
                    } else {
                        Ok(None)
                    };
                }
                Err(mpsc::TryRecvError::Disconnected) => return Err(self.died(record)),
            }
        }
    }

    /// Wait for the reply of the command in progress. `tick` runs a few times
    /// a second and may ask for a pause.
    pub fn wait(
        &mut self,
        record: &mut Record,
        tick: &mut dyn FnMut(&Record) -> bool,
    ) -> Result<Value, Fail> {
        let mut paused = false;
        let mut ticked = Instant::now();
        loop {
            let message = self.messages.recv_timeout(Duration::from_millis(50));
            if ticked.elapsed() >= Duration::from_millis(50) {
                ticked = Instant::now();
                if tick(record) && !paused {
                    paused = true;
                    self.send(&json!({"op":"pause"}));
                }
            }
            match message {
                Ok(mut message) => {
                    if let Some(done) = self.absorb(&mut message, record) {
                        return self.reply(done, record);
                    }
                }
                Err(RecvTimeoutError::Timeout) => {}
                Err(RecvTimeoutError::Disconnected) => return Err(self.died(record)),
            }
            if self.progress.0.elapsed() > self.allowed {
                return Err(self.hung(record));
            }
        }
    }

    fn rest_of_console(&mut self, record: &mut Record) {
        let mut bytes = Vec::new();
        if let Ok(mut file) = std::fs::File::open(&self.console) {
            let end = file.seek(SeekFrom::End(0)).unwrap_or(0);
            // Only the last part matters after a crash.
            let from = self.console_sent.max(end.saturating_sub(64 << 10));
            if file.seek(SeekFrom::Start(from)).is_ok() {
                let _ = file.take(64 << 10).read_to_end(&mut bytes);
            }
            self.console_sent = end;
        }
        let scrub = self.scrub.clone();
        record.console(
            record.t_ns as f64 / 1e6,
            &String::from_utf8_lossy(&bytes),
            &|t| scrub.known(t),
        );
        record.finish_console(&|t| scrub.known(t));
    }

    fn crash(
        &mut self,
        record: &mut Record,
        code: &'static str,
        message: String,
        mut details: Value,
    ) -> Fail {
        self.rest_of_console(record);
        // The panic message may lie above a long tail: keep it in view.
        let from = record.lines.len().saturating_sub(16);
        let panic = record.lines[..from]
            .iter()
            .position(|(_, l)| l.contains("panicked at"));
        let above = panic
            .into_iter()
            .flat_map(|i| record.lines[i..from].iter().take(4));
        let tail: Vec<&str> = above
            .chain(&record.lines[from..])
            .map(|(_, l)| &l[..floor(l, 400)])
            .collect();
        details["last_committed_ns"] = json!(record.t_ns.to_string());
        details["console_tail"] = json!(tail);
        let hint = if code == "firmware_hung" {
            "A firmware call did not return. Look for a loop that waits for something; step must return within the tick."
        } else {
            "The library killed its process: a segmentation fault, abort, or a panic unwinding out of an extern \"C\" function. The console holds the panic message; the session's telemetry up to the crash can still be read."
        };
        record.crash = Some(json!({"code":code,"message":message.clone()}));
        Fail::new(code, message).details(details).hint(hint)
    }

    fn died(&mut self, record: &mut Record) -> Fail {
        let status = self.child.wait().ok();
        #[cfg(unix)]
        let signal = {
            use std::os::unix::process::ExitStatusExt;
            status.and_then(|s| s.signal())
        };
        #[cfg(not(unix))]
        let signal: Option<i32> = None;
        let cause = match signal {
            Some(4) => "signal SIGILL".to_owned(),
            Some(5) => "signal SIGTRAP".to_owned(),
            Some(6) => "signal SIGABRT".to_owned(),
            Some(8) => "signal SIGFPE".to_owned(),
            Some(10) => "signal SIGBUS".to_owned(),
            Some(11) => "signal SIGSEGV".to_owned(),
            Some(n) => format!("signal {n}"),
            None => format!(
                "exit status {}",
                status.and_then(|s| s.code()).unwrap_or(-1)
            ),
        };
        let at = record.t_ns as f64 / 1e9;
        let message = format!(
            "The process running the firmware ended ({cause}) after {at:.3} s of virtual time."
        );
        self.crash(record, "firmware_crashed", message, json!({"cause":cause}))
    }

    fn hung(&mut self, record: &mut Record) -> Fail {
        let _ = self.child.kill();
        let _ = self.child.wait();
        let at = record.t_ns as f64 / 1e9;
        let message = format!(
            "The firmware made no progress for {} s of real time after {at:.3} s of virtual time and was killed.",
            self.allowed.as_secs()
        );
        self.crash(record, "firmware_hung", message, json!({}))
    }

    pub fn scrub(&self) -> &Scrub {
        &self.scrub
    }
}

impl Drop for Process {
    fn drop(&mut self) {
        drop(self.stdin.take());
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

pub fn path_text(path: &Path) -> String {
    path.to_string_lossy().into_owned()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_path_of_this_computer_does_not_reach_a_client() {
        let scrub = Scrub::default();
        for (said, told) in [
            (
                "cannot read /home/a/fw.so: gone",
                "cannot read <path>: gone",
            ),
            (
                r"cannot read C:\Users\a\fw.dll: gone",
                "cannot read <path>: gone",
            ),
            ("cannot read c:/Users/a/fw.dll", "cannot read <path>"),
            (r"open '\\server\share\fw.dll'", "open '<path>'"),
            (r"open (\\?\D:\a\fw.dll)", "open (<path>)"),
            (r"file=C:\a/b\fw.rs:12:5:", "file=<path>:"),
            // Not paths.
            (
                "1 m/s at /dev, a\\b, e:g, see sweepersim:x",
                "1 m/s at /dev, a\\b, e:g, see sweepersim:x",
            ),
        ] {
            assert_eq!(scrub.error(said), told);
        }
        for location in [
            "/home/a b/src/fw.rs",
            r"C:\a b\src/fw.rs",
            r"\\?\C:\a\fw.rs",
        ] {
            assert_eq!(
                scrub.known(&format!("panicked at {location}:7:3:\nplanned / panic")),
                "panicked at <path>/fw.rs:7:3:\nplanned / panic"
            );
        }
        // A known directory, however the firmware or the system spells it.
        let scrub = Scrub(vec![(r"\\?\C:\work dir".into(), "<workspace>".into())]);
        for said in [r"\\?\C:\work dir", r"C:\work dir", "C:/work dir"] {
            assert_eq!(scrub.known(&format!("{said}: full")), "<workspace>: full");
        }
    }
}
