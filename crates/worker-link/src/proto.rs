// SPDX-License-Identifier: MIT OR Apache-2.0
//! Commands, replies and their payloads: one set for every emulator worker.
//!
//! Every command and every reply is an [`Envelope`]: a typed, versioned
//! header and up to 4064 bytes of payload. The command space is open: an
//! opcode is a `u32`, and a worker answers one it does not implement with
//! [`status::UNSUPPORTED`]. Payloads only ever grow at their end; a reader
//! zero-fills a shorter payload and ignores the tail of a longer one, so a
//! new field is a minor ABI change.

use std::mem::size_of;

pub const ENVELOPE_BYTES: usize = 4096;
pub const PAYLOAD_BYTES: usize = ENVELOPE_BYTES - 32;

#[repr(C, align(64))]
#[derive(Clone, Copy)]
pub struct Envelope {
    pub opcode: u32,
    /// Version of the payload layout for this opcode.
    pub version: u16,
    pub flags: u16,
    pub seq: u32,
    pub generation: u32,
    /// Replies only; see [`status`].
    pub status: u32,
    /// Bytes of payload in use.
    pub length: u32,
    pub reserved: [u32; 2],
    pub payload: [u64; PAYLOAD_BYTES / 8],
}

const _: () = assert!(size_of::<Envelope>() == ENVELOPE_BYTES);

impl Envelope {
    pub fn new(opcode: u32) -> Self {
        Self {
            opcode,
            version: 0,
            flags: 0,
            seq: 0,
            generation: 0,
            status: 0,
            length: 0,
            reserved: [0; 2],
            payload: [0; PAYLOAD_BYTES / 8],
        }
    }

    /// Store `value` as the payload.
    pub fn put<T: Payload>(&mut self, value: &T) {
        const { assert!(size_of::<T>() <= PAYLOAD_BYTES) };
        let n = value.used().min(size_of::<T>());
        // SAFETY: T is plain data of at most PAYLOAD_BYTES (asserted at
        // compile time above), and the payload array is that long.
        unsafe { std::ptr::copy_nonoverlapping((value as *const T).cast::<u8>(), self.payload.as_mut_ptr().cast::<u8>(), n) };
        self.length = n as u32;
        self.version = T::VERSION;
    }

    /// Read the payload as `T`: missing bytes are zero, extra bytes ignored.
    pub fn get<T: Payload>(&self) -> T {
        const { assert!(size_of::<T>() <= PAYLOAD_BYTES) };
        let mut value = T::zeroed();
        let n = (self.length as usize).min(size_of::<T>()).min(PAYLOAD_BYTES);
        // SAFETY: every bit pattern is a valid T (trait contract).
        unsafe { std::ptr::copy_nonoverlapping(self.payload.as_ptr().cast::<u8>(), (&mut value as *mut T).cast::<u8>(), n) };
        value
    }

    /// A UTF-8 text payload (error replies).
    pub fn put_text(&mut self, text: &str) {
        let mut out = Text::zeroed();
        out.set(text);
        self.put(&out);
    }

    pub fn text(&self) -> String {
        self.get::<Text>().as_string()
    }

    /// Copy an envelope out of shared memory with volatile reads, so that a
    /// peer that breaks the protocol can only give us wrong values, never a
    /// data race in our own memory.
    ///
    /// # Safety
    /// `src` must be valid for reads of an `Envelope`.
    pub unsafe fn read_shared(src: *const Envelope, dst: &mut Envelope) {
        let words = src.cast::<u64>();
        let head = dst as *mut Envelope as *mut u64;
        for i in 0..4 {
            // SAFETY: both are envelopes (the caller's promise for `src`) and begin with 32 bytes
            // of integers.
            unsafe { head.add(i).write(words.add(i).read_volatile()) };
        }
        let used = (dst.length as usize).min(PAYLOAD_BYTES).div_ceil(8);
        for i in 0..used {
            // SAFETY: `used` is at most the payload's length, so the word is inside the envelope.
            dst.payload[i] = unsafe { words.add(4 + i).read_volatile() };
        }
        dst.payload[used..].fill(0);
    }

    /// Copy an envelope into shared memory (header and used payload).
    ///
    /// # Safety
    /// `dst` must be valid for writes of an `Envelope` that nobody else reads
    /// or writes until ownership passes.
    pub unsafe fn write_shared(&self, dst: *mut Envelope) {
        let words = dst.cast::<u64>();
        let head = self as *const Envelope as *const u64;
        let used = (self.length as usize).min(PAYLOAD_BYTES).div_ceil(8);
        for i in 0..4 {
            // SAFETY: `dst` is writable (the caller's promise); the header is 32 initialised bytes
            // of `self`.
            unsafe { words.add(i).write_volatile(head.add(i).read()) };
        }
        for i in 0..used {
            // SAFETY: `used` is at most the payload's length, so the word is inside `dst`.
            unsafe { words.add(4 + i).write_volatile(self.payload[i]) };
        }
    }
}

/// A payload type.
///
/// # Safety
/// The type must be `#[repr(C)]`, at most [`PAYLOAD_BYTES`] long, made only
/// of integers and arrays of integers, and have no padding, so that every
/// bit pattern is a valid value and every byte of it is initialised.
pub unsafe trait Payload: Copy {
    const VERSION: u16;
    /// The bytes that carry something; what follows them is left out and
    /// reads as zero.
    fn used(&self) -> usize {
        size_of::<Self>()
    }
    fn zeroed() -> Self {
        // SAFETY: all-zero is a valid value (trait contract).
        unsafe { std::mem::zeroed() }
    }
}

/// Opcodes. `0x0100..=0x01FF` is reserved for debug operations.
pub mod op {
    pub const INIT: u32 = 0x0010;
    pub const RUN_QUANTUM: u32 = 0x0020;
    pub const DELIVER: u32 = 0x0021;
    pub const DRAIN: u32 = 0x0022;
    pub const READ_REGS: u32 = 0x0030;
    pub const SHUTDOWN: u32 = 0x00F0;
    /// Look a point up by name ([`super::Text`]); the reply's
    /// [`super::PointValue`] carries its number.
    pub const POINT: u32 = 0x0040;
    /// Put a [`super::PointValue`] on a point.
    pub const SET_POINT: u32 = 0x0041;
    /// What stands on the point of a [`super::PointValue`].
    pub const GET_POINT: u32 = 0x0042;

    // Reserved: no worker implements them.
    pub const DEBUG_READ_REGS_ALL: u32 = 0x0100;
    pub const DEBUG_WRITE_REGS: u32 = 0x0101;
    pub const DEBUG_CP15: u32 = 0x0102;
    pub const DEBUG_STEP: u32 = 0x0103;
    pub const DEBUG_CODE_HOOK_ADD: u32 = 0x0104;
    pub const DEBUG_CODE_HOOK_DEL: u32 = 0x0105;
    pub const DEBUG_MEM_HOOK_ADD: u32 = 0x0106;
    pub const DEBUG_MEM_HOOK_DEL: u32 = 0x0107;
    pub const DEBUG_TRANSLATE: u32 = 0x0108;
    pub const DEBUG_CONTEXT_SAVE: u32 = 0x0109;
    pub const DEBUG_CONTEXT_RESTORE: u32 = 0x010A;
    pub const DEBUG_INSN_COUNT: u32 = 0x010B;
    pub const DEBUG_FIRST: u32 = 0x0100;
    pub const DEBUG_LAST: u32 = 0x01FF;

    /// A name for logs.
    pub fn name(code: u32) -> String {
        match code {
            INIT => "INIT".into(),
            RUN_QUANTUM => "RUN_QUANTUM".into(),
            DELIVER => "DELIVER".into(),
            DRAIN => "DRAIN".into(),
            READ_REGS => "READ_REGS".into(),
            SHUTDOWN => "SHUTDOWN".into(),
            POINT => "POINT".into(),
            SET_POINT => "SET_POINT".into(),
            GET_POINT => "GET_POINT".into(),
            other => format!("opcode {other:#06x}"),
        }
    }
}

/// Reply status codes.
pub mod status {
    pub const OK: u32 = 0;
    pub const UNSUPPORTED: u32 = 1;
    pub const BAD_REQUEST: u32 = 2;
    pub const NOT_INITIALIZED: u32 = 3;
    pub const STALE_GENERATION: u32 = 4;
    /// The engine failed; the payload is [`super::Text`].
    pub const ENGINE_ERROR: u32 = 5;

    pub fn name(code: u32) -> &'static str {
        match code {
            OK => "ok",
            UNSUPPORTED => "unsupported",
            BAD_REQUEST => "bad request",
            NOT_INITIALIZED => "not initialised",
            STALE_GENERATION => "stale generation",
            ENGINE_ERROR => "engine error",
            _ => "unknown status",
        }
    }
}

/// Capability bits in `Header::worker_caps` and `Header::host_caps`.
pub mod caps {
    pub const QUANTUM: u64 = 1 << 0;
    pub const DECISION_NOTIFY: u64 = 1 << 1;
    pub const REGS_READ: u64 = 1 << 2;
    pub const REINIT: u64 = 1 << 3;
    pub const RX_DELIVER_TX_DRAIN: u64 = 1 << 4;
    /// Unconditional power events, and the chip's service notices, on the TX ring.
    pub const POWER_EVENTS: u64 = 1 << 8;
    /// `POINT`, `SET_POINT` and `GET_POINT`, and the values a quantum sets and
    /// watches.
    pub const POINTS: u64 = 1 << 11;
    /// What every worker that runs a board answers.
    pub const BOARD: u64 = QUANTUM | DECISION_NOTIFY | REGS_READ | REINIT | RX_DELIVER_TX_DRAIN | POWER_EVENTS | POINTS;
    // Reserved for debug operations; no worker sets them yet.
    pub const DEBUG_REGS_ALL: u64 = 1 << 16;
    pub const DEBUG_REGS_WRITE: u64 = 1 << 17;
    pub const DEBUG_CP15: u64 = 1 << 18;
    pub const DEBUG_STEP: u64 = 1 << 19;
    pub const DEBUG_CODE_HOOKS: u64 = 1 << 20;
    pub const DEBUG_MEM_HOOKS: u64 = 1 << 21;
    pub const DEBUG_TRANSLATE: u64 = 1 << 22;
    pub const DEBUG_CONTEXT: u64 = 1 << 23;
    pub const DEBUG_INSN_COUNT: u64 = 1 << 24;
}

/// The `port` of a `GUEST_POWER` event: what the guest asked for. Its `value`
/// is the chip's own code for how it asked.
pub mod power {
    pub const OFF: u8 = 0;
    pub const RESET: u8 = 1;
}

/// What a quantum did: `QuantumReply::path` and the published decision.
pub mod path {
    pub const SLICE: u32 = 1;
    pub const IDLE: u32 = 2;
}

/// Why a quantum's execution ended: `QuantumReply::stop`.
pub mod stop {
    /// The code budget ran out.
    pub const BUDGET: u32 = 1;
    /// The guest executed WFI.
    pub const WFI: u32 = 2;
    /// A hook stopped the engine for another reason.
    pub const REQUESTED: u32 = 3;
    /// An unmapped access or an unhandled trap; see `fault`.
    pub const FAULT: u32 = 4;
    /// `uc_emu_start` failed; see `run_error`.
    pub const ENGINE_ERROR: u32 = 5;
}

/// `QuantumRequest::flags`.
pub const NOTIFY_DECISION: u32 = 1;
/// Include bus controller steps in the TX ring.
pub const TRACE_BUS: u32 = 2;
/// Report every read a circuit completed.
pub const TRACE_READS: u32 = 4;

#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Text {
    pub len: u32,
    pub _pad: u32,
    pub bytes: [u8; 1024],
}

// SAFETY: `repr(C)`, two `u32` and 1024 bytes: no padding, within the payload limit.
unsafe impl Payload for Text {
    const VERSION: u16 = 1;
}

impl Text {
    pub fn set(&mut self, text: &str) {
        self.len = copy_text(&mut self.bytes, text);
    }

    pub fn as_string(&self) -> String {
        read_text(&self.bytes, self.len)
    }
}

/// `INIT`: build (or rebuild, with a new generation) the engine over the RAM
/// the host has loaded. The text is the board: one
/// [`crate::circuit::Circuit`] a line, and lines that say what boots, as each
/// worker names them.
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BoardText {
    pub len: u32,
    pub _pad: u32,
    pub bytes: [u8; 4000],
}

// SAFETY: `repr(C)`, two `u32` and 4000 bytes: no padding, within the payload limit.
unsafe impl Payload for BoardText {
    const VERSION: u16 = 1;
}

impl Default for BoardText {
    fn default() -> Self {
        Self::zeroed()
    }
}

impl BoardText {
    /// `false`: the text does not fit.
    pub fn set(&mut self, text: &str) -> bool {
        let Some(room) = self.bytes.get_mut(..text.len()) else {
            return false;
        };
        room.copy_from_slice(text.as_bytes());
        self.len = text.len() as u32;
        true
    }

    pub fn as_string(&self) -> String {
        read_text(&self.bytes, self.len)
    }
}

/// What stands on a point of a board.
#[derive(Clone, Debug, PartialEq)]
pub enum Value {
    /// Nobody drives it.
    Open,
    Level(bool),
    /// Of a pin's rail, of a converter's full scale or of a period.
    Share(f64),
    /// A part's physical quantity, in the unit its point names.
    Numbers(Vec<f64>),
}

/// The most numbers one point takes.
pub const POINT_NUMBERS: usize = 400;

#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PointValue {
    pub point: u32,
    kind: u32,
    count: u32,
    _pad: u32,
    /// `f64` bits.
    numbers: [u64; POINT_NUMBERS],
}

// SAFETY: `repr(C)`, four `u32` and a `u64` array: no padding, within the payload limit.
unsafe impl Payload for PointValue {
    const VERSION: u16 = 1;
}

impl PointValue {
    /// Numbers past [`POINT_NUMBERS`] are left out.
    pub fn new(point: u32, value: &Value) -> Self {
        let mut all = Self::zeroed();
        all.point = point;
        let numbers: &[f64] = match value {
            Value::Open => &[],
            Value::Level(level) => {
                all.kind = 1;
                &[f64::from(u8::from(*level))]
            }
            Value::Share(share) => {
                all.kind = 2;
                &[*share]
            }
            Value::Numbers(numbers) => {
                all.kind = 3;
                numbers
            }
        };
        for (to, from) in all.numbers.iter_mut().zip(numbers) {
            *to = from.to_bits();
        }
        all.count = numbers.len().min(POINT_NUMBERS) as u32;
        all
    }

    /// `None`: a kind this side does not know.
    pub fn value(&self) -> Option<Value> {
        let count = (self.count as usize).min(POINT_NUMBERS);
        let mut numbers = self.numbers[..count].iter().map(|&n| f64::from_bits(n));
        match self.kind {
            0 => Some(Value::Open),
            1 => Some(Value::Level(numbers.next()? != 0.0)),
            2 => Some(Value::Share(numbers.next()?)),
            3 => Some(Value::Numbers(numbers.collect())),
            _ => None,
        }
    }
}

/// The most values one quantum sets, and the most points it watches.
pub const QUANTUM_SETS: usize = 8;
pub const WATCHED_POINTS: usize = 64;

/// A [`Value`] of up to three numbers on a point, as a quantum carries it.
/// [`PointValue`] takes longer ones.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ShortValue {
    pub point: u32,
    kind: u32,
    count: u32,
    _pad: u32,
    /// `f64` bits.
    numbers: [u64; 3],
}

impl ShortValue {
    /// Numbers past the third are left out.
    pub fn new(point: u32, value: &Value) -> Self {
        let mut all = Self { point, ..Self::default() };
        let (kind, numbers): (u32, &[f64]) = match value {
            Value::Open => (0, &[]),
            Value::Level(level) => (1, &[f64::from(u8::from(*level))]),
            Value::Share(share) => (2, &[*share]),
            Value::Numbers(numbers) => (3, numbers),
        };
        all.kind = kind;
        all.count = numbers.len().min(3) as u32;
        for (to, from) in all.numbers.iter_mut().zip(numbers) {
            *to = from.to_bits();
        }
        all
    }

    /// `None`: a kind this side does not know.
    pub fn value(&self) -> Option<Value> {
        let mut numbers = self.numbers.iter().take(self.count as usize).map(|&n| f64::from_bits(n));
        match self.kind {
            0 => Some(Value::Open),
            1 => Some(Value::Level(numbers.next()? != 0.0)),
            2 => Some(Value::Share(numbers.next()?)),
            3 => Some(Value::Numbers(numbers.collect())),
            _ => None,
        }
    }
}

/// `RUN_QUANTUM`: values to set, one stretch of the guest's time, and the
/// points whose values the reply carries.
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct QuantumRequest {
    /// Ticks of the board's 24 MHz counter to add first.
    pub step: u64,
    /// A sleeping guest is not woken later than this tick (the end of the
    /// run); 0: no limit.
    pub wake_limit: u64,
    /// [`NOTIFY_DECISION`], [`TRACE_BUS`] and [`TRACE_READS`].
    pub flags: u32,
    /// How many of `sets` and of `watch` hold.
    pub set_count: u32,
    pub watch_count: u32,
    pub _pad: u32,
    pub sets: [ShortValue; QUANTUM_SETS],
    pub watch: [u32; WATCHED_POINTS],
}

impl Default for QuantumRequest {
    fn default() -> Self {
        Self::zeroed()
    }
}

impl QuantumRequest {
    pub fn sets(&self) -> &[ShortValue] {
        &self.sets[..(self.set_count as usize).min(QUANTUM_SETS)]
    }

    pub fn watched(&self) -> &[u32] {
        &self.watch[..(self.watch_count as usize).min(WATCHED_POINTS)]
    }
}

// SAFETY: `repr(C)`, integers with no padding (see the size test), within the payload limit.
unsafe impl Payload for QuantumRequest {
    const VERSION: u16 = 3;
    fn used(&self) -> usize {
        std::mem::offset_of!(Self, watch) + self.watched().len() * size_of::<u32>()
    }
}

/// What the host reads of the board between quanta, beside the points it
/// watches.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct BoardStatus {
    /// The board's counter.
    pub ticks: u64,
    /// Ticks skipped while the guest waited for an interrupt.
    pub idle: u64,
    pub pc: u64,
    /// The processor's state register: CPSR, or PSTATE.
    pub cpsr: u64,
    /// TX events waiting in the worker because the ring was full.
    pub tx_overflow: u64,
    /// Not 0: the guest waits for an interrupt, so the next quantum may sleep
    /// instead of running code. The worker alone knows the guest's ways.
    pub may_sleep: u64,
    pub counters: Counters,
}

/// What an emulator counts of its own work; zero where nothing does.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Counters {
    /// Code budget used, in bytes.
    pub executed: u64,
    /// IRQ entries.
    pub irq: u64,
    /// Guest exceptions by number (2 is SVC).
    pub exceptions: [u64; 8],
    /// Transmit-holding writes of the first eight serial ports.
    pub uart_tx: [u64; 8],
}

// SAFETY: `repr(C)`, integers with no padding (see the size test), within the payload limit.
unsafe impl Payload for BoardStatus {
    const VERSION: u16 = 2;
}

#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct QuantumReply {
    pub status: BoardStatus,
    /// [`path`].
    pub path: u32,
    /// [`stop`].
    pub stop: u32,
    /// Code budget used by this quantum.
    pub consumed: u64,
    /// Ticks this quantum skipped while idle.
    pub idle_jump: u64,
    /// Wall time the worker spent on the command, from reading it to
    /// writing this reply. Diagnostic: the host subtracts it from its own
    /// wait to get the cost of the round trip.
    pub worker_ns: u64,
    pub run_error_len: u32,
    pub fault_len: u32,
    /// The sentence of a `uc_emu_start` failure.
    pub run_error: [u8; 256],
    /// The sentence of an unmapped access or an unhandled trap.
    pub fault: [u8; 256],
    pub reading_count: u32,
    pub _pad: u32,
    /// The watched points' values, in the request's order.
    pub readings: [ShortValue; WATCHED_POINTS],
}

// SAFETY: `repr(C)`, integers with no padding (see the size test), within the payload limit.
unsafe impl Payload for QuantumReply {
    const VERSION: u16 = 2;
    fn used(&self) -> usize {
        std::mem::offset_of!(Self, readings) + self.readings().len() * size_of::<ShortValue>()
    }
}

impl QuantumReply {
    pub fn readings(&self) -> &[ShortValue] {
        &self.readings[..(self.reading_count as usize).min(WATCHED_POINTS)]
    }

    /// Answer a request's watched points with what `value` says of each.
    pub fn read_points(&mut self, request: &QuantumRequest, mut value: impl FnMut(u32) -> Value) {
        self.reading_count = request.watched().len() as u32;
        for (reading, &point) in self.readings.iter_mut().zip(request.watched()) {
            *reading = ShortValue::new(point, &value(point));
        }
    }

    fn text(bytes: &[u8], len: u32) -> Option<String> {
        (len > 0 && !bytes.is_empty()).then(|| read_text(bytes, len))
    }

    pub fn run_error(&self) -> Option<String> {
        Self::text(&self.run_error, self.run_error_len)
    }

    pub fn fault(&self) -> Option<String> {
        Self::text(&self.fault, self.fault_len)
    }

    pub fn set_run_error(&mut self, text: &str) {
        self.run_error_len = copy_text(&mut self.run_error, text);
    }

    pub fn set_fault(&mut self, text: &str) {
        self.fault_len = copy_text(&mut self.fault, text);
    }
}

fn read_text(bytes: &[u8], len: u32) -> String {
    String::from_utf8_lossy(&bytes[..(len as usize).min(bytes.len())]).into_owned()
}

fn copy_text(out: &mut [u8], text: &str) -> u32 {
    let mut n = text.len().min(out.len());
    while !text.is_char_boundary(n) {
        n -= 1;
    }
    out[..n].copy_from_slice(&text.as_bytes()[..n]);
    n as u32
}

/// `DRAIN` reply: TX events still waiting in the worker.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct DrainReply {
    pub waiting: u64,
}

// SAFETY: `repr(C)`, one `u64`.
unsafe impl Payload for DrainReply {
    const VERSION: u16 = 1;
}

/// `READ_REGS` reply.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Regs {
    pub r: [u32; 13],
    pub sp: u32,
    pub lr: u32,
    pub pc: u32,
    pub cpsr: u32,
    pub spsr: u32,
    pub timer_value: u64,
    pub timer_deadline: u64,
    pub timer_control: u32,
    pub _pad: u32,
}

// SAFETY: `repr(C)`, integers with its padding spelled out, within the payload limit.
unsafe impl Payload for Regs {
    const VERSION: u16 = 1;
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn payloads_have_the_documented_sizes_and_no_padding() {
        // Sum of field sizes equals the struct size: nothing implicit.
        assert_eq!(size_of::<ShortValue>(), 4 * 4 + 3 * 8);
        assert_eq!(size_of::<QuantumRequest>(), 8 + 8 + 4 * 4 + QUANTUM_SETS * 40 + WATCHED_POINTS * 4);
        assert_eq!(size_of::<BoardStatus>(), 6 * 8 + size_of::<Counters>());
        assert_eq!(size_of::<Counters>(), 8 * 18);
        assert_eq!(size_of::<QuantumReply>(), 192 + 4 + 4 + 8 + 8 + 8 + 4 + 4 + 256 + 256 + 4 + 4 + WATCHED_POINTS * 40);
        assert_eq!(size_of::<Regs>(), 13 * 4 + 5 * 4 + 8 + 8 + 4 + 4);
        assert_eq!(size_of::<Text>(), 8 + 1024);
        assert!(size_of::<QuantumReply>() <= PAYLOAD_BYTES);
    }

    #[test]
    fn only_what_is_used_crosses_and_the_rest_reads_zero() {
        let mut env = Envelope::new(op::RUN_QUANTUM);
        let mut request = QuantumRequest { step: 12_000, set_count: 1, watch_count: 2, ..Default::default() };
        request.sets[0] = ShortValue::new(7, &Value::Numbers(vec![1.0, -0.0, 0.5, 9.0]));
        request.watch[..2].copy_from_slice(&[3, 4]);
        env.put(&request);
        assert_eq!((env.version, env.length as usize), (3, 16 + 16 + 320 + 8));
        let got = env.get::<QuantumRequest>();
        assert_eq!((got.step, got.watched()), (12_000, &[3, 4][..]));
        assert_eq!(got.sets()[0].value(), Some(Value::Numbers(vec![1.0, -0.0, 0.5])));
        let mut reply = QuantumReply::zeroed();
        reply.read_points(&request, |point| if point == 3 { Value::Level(true) } else { Value::Open });
        env.put(&reply);
        assert_eq!(env.length as usize, size_of::<QuantumReply>() - (WATCHED_POINTS - 2) * 40);
        let readings: Vec<_> = env.get::<QuantumReply>().readings().iter().map(|r| (r.point, r.value())).collect();
        assert_eq!(readings, [(3, Some(Value::Level(true))), (4, Some(Value::Open))]);
        // An older peer sent only the first field.
        env.length = 8;
        assert_eq!(env.get::<QuantumReply>().readings(), []);
    }

    #[test]
    fn envelopes_cross_shared_memory_with_their_payload() {
        let mut shared = Box::new(Envelope::new(0));
        let mut out = Envelope::new(op::INIT);
        out.seq = 9;
        out.generation = 2;
        let mut board = BoardText::zeroed();
        assert!(board.set("compass qmc TWI1 0x2c"));
        out.put(&board);
        // SAFETY: `shared` is a live envelope that nobody else uses.
        unsafe { out.write_shared(&mut *shared) };
        let mut back = Envelope::new(0);
        back.payload[505] = 0xdead;
        // SAFETY: `shared` is a live envelope.
        unsafe { Envelope::read_shared(&*shared, &mut back) };
        assert_eq!((back.opcode, back.seq, back.generation), (op::INIT, 9, 2));
        assert_eq!(back.get::<BoardText>().as_string(), "compass qmc TWI1 0x2c");
        assert_eq!(back.payload[505], 0, "unused payload is cleared, not left from before");
        let mut text = Envelope::new(0);
        text.put_text("UNMAPPED 1 0x100000 4 0x40000010 — ok");
        assert_eq!(text.text(), "UNMAPPED 1 0x100000 4 0x40000010 — ok");
    }

    #[test]
    fn reply_texts_are_cut_on_a_character_boundary() {
        let mut reply = QuantumReply::zeroed();
        assert_eq!(reply.fault(), None);
        reply.set_fault(&"é".repeat(200));
        assert_eq!(reply.fault_len, 256);
        reply.set_run_error(&format!("x{}", "é".repeat(200)));
        assert_eq!(reply.run_error_len, 255);
        assert!(reply.run_error().unwrap().starts_with('x'));
    }
}
