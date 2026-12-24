// SPDX-License-Identifier: MIT OR Apache-2.0
//! Commands, replies and their payloads.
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
        let n = size_of::<T>();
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
            unsafe { head.add(i).write(words.add(i).read_volatile()) };
        }
        let used = (dst.length as usize).min(PAYLOAD_BYTES).div_ceil(8);
        for i in 0..used {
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
            unsafe { words.add(i).write_volatile(head.add(i).read()) };
        }
        for i in 0..used {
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

    // Reserved, not implemented by worker ABI 1.0: see the design note.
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
    /// The worker takes the slice's code budget from `InitRequest` (v2).
    pub const SLICE_BUDGET: u64 = 1 << 5;
    /// INIT v3 configures TWI1 targets. RUN_QUANTUM v2 supplies their fields.
    pub const COMPASS: u64 = 1 << 6;
    /// INIT v4 supplies per-chip analogue and supply parameters.
    pub const COMPASS_PARAMS: u64 = 1 << 7;
    /// Unconditional ARISC service, queue and power events on the TX ring.
    pub const POWER_EVENTS: u64 = 1 << 8;
    /// Complete TWI1 XYZ reads as single, timestamped TX events.
    pub const QMC_READ: u64 = 1 << 9;
    /// PG13 transitions share the ordered TX ring with UART2 traffic.
    pub const MCU_IDLE: u64 = 1 << 10;
    /// `POINT`, `SET_POINT` and `GET_POINT`.
    pub const POINTS: u64 = 1 << 11;
    /// Required for the paired R16 board. Other users of the IPC may
    /// request a smaller subset, e.g. a synthetic IPC test.
    pub const ALLWINNER_R16_REQUIRED: u64 = QUANTUM | DECISION_NOTIFY | RX_DELIVER_TX_DRAIN | SLICE_BUDGET
        | COMPASS | COMPASS_PARAMS | POWER_EVENTS | MCU_IDLE;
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
/// Include TWI1 acknowledgements and DLDO1–4 transitions in the TX ring (COMPASS capability).
pub const TRACE_POWER_BUS: u32 = 2;
/// Observe only completed QMC read bursts, if negotiated via QMC_READ.
pub const TRACE_QMC_READ: u32 = 4;

#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Text {
    pub len: u32,
    pub _pad: u32,
    pub bytes: [u8; 1024],
}

unsafe impl Payload for Text {
    const VERSION: u16 = 1;
}

impl Text {
    pub fn set(&mut self, text: &str) {
        let mut n = text.len().min(self.bytes.len());
        while !text.is_char_boundary(n) {
            n -= 1;
        }
        self.bytes[..n].copy_from_slice(&text.as_bytes()[..n]);
        self.len = n as u32;
    }

    pub fn as_string(&self) -> String {
        let n = (self.len as usize).min(self.bytes.len());
        String::from_utf8_lossy(&self.bytes[..n]).into_owned()
    }
}

/// `INIT` of the RK3308 profile: the text that names the guest's files and
/// what is wired where.
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BoardText {
    pub len: u32,
    pub _pad: u32,
    pub bytes: [u8; 4000],
}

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
        let n = (self.len as usize).min(self.bytes.len());
        String::from_utf8_lossy(&self.bytes[..n]).into_owned()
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

/// Per-device parameters from the robot description. Every `*_bits` entry
/// is an f64 encoded as a u64, as for the fields in RUN_QUANTUM.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct CompassParams {
    pub noise_ut_bits: [u64; 3],
    pub offset_ut_bits: u64,
    pub gains_bits: [u64; 4],
    pub self_test_ut_bits: [u64; 3],
    pub trim_step_bits: u64,
    pub self_test_us: u32,
    pub min_mv: u32,
}

/// `INIT`: build (or rebuild, with a new generation) the engine over the RAM
/// the host has loaded.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct InitRequest {
    /// Where the kernel image lies in RAM; the worker scans it once for the
    /// counter and timer instructions it hooks.
    pub kernel_offset: u64,
    pub kernel_len: u64,
    pub cpsr: u32,
    pub r1: u32,
    pub r2: u32,
    pub pc: u32,
    /// Version 2: code budget of one slice, in bytes. 0 (a version-1 host)
    /// means the R16's default of 400,000. A worker that honours it
    /// announces `caps::SLICE_BUDGET`.
    pub slice_budget: u64,
    /// Version 3: up to two independently seeded QMC devices. A zero
    /// address leaves the slot empty, including for a shorter INIT.
    pub compass_seed: [u64; 2],
    pub compass_addr: [u8; 2],
    pub compass_trim: [[i8; 3]; 2],
    /// Version 4: required for each slot with a nonzero address.
    pub compass_params: [CompassParams; 2],
}

unsafe impl Payload for InitRequest {
    const VERSION: u16 = 4;
}

/// `RUN_QUANTUM`: one iteration of the board loop from the receive FIFOs to
/// the end of the execution (design note, section 3).
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct QuantumRequest {
    /// AP ticks to add to the counter first.
    pub step: u64,
    /// An idle jump never goes past this tick (the end of the run).
    pub wake_limit: u64,
    /// [`NOTIFY_DECISION`], [`TRACE_POWER_BUS`] and [`TRACE_QMC_READ`].
    pub flags: u32,
    /// Bit n: raise UART n's receive line when its FIFO holds data and the
    /// guest enabled the receive interrupt.
    pub rx_line_mask: u32,
    /// Version 2: f64 bits, microtesla in each mounted sensor frame, in
    /// the same slot order as INIT. Held until the next observation.
    pub compass_ut_bits: [[u64; 3]; 2],
}

unsafe impl Payload for QuantumRequest {
    const VERSION: u16 = 2;
}

/// SoC state the host reads between quanta, returned after every quantum.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct BoardStatus {
    /// AP counter.
    pub ticks: u64,
    /// AP ticks skipped while the guest waited for an interrupt.
    pub idle: u64,
    /// Code budget used, in bytes.
    pub executed: u64,
    /// IRQ entries.
    pub irq: u64,
    /// Guest exceptions by number (2 is SVC).
    pub exceptions: [u64; 8],
    /// Transmit-holding writes per UART.
    pub uart_tx: [u64; 5],
    /// TX events waiting in the worker because the ring was full.
    pub tx_overflow: u64,
    /// `f64` bits of the share of the PWM0 period PH0 is high.
    pub pwm0_high_bits: u64,
    pub pc: u32,
    pub cpsr: u32,
    /// Receive FIFO levels of UARTs 0 to 2.
    pub fifo_len: [u32; 3],
    /// Interrupt-enable registers of UARTs 0 to 2.
    pub ier: [u32; 3],
    /// 1 when PH0 carries PWM0 and `pwm0_high_bits` is meaningful.
    pub pwm0_valid: u32,
    /// 1 when a guest read emptied the UART0 receive FIFO since the last reply.
    pub uart0_drained: u32,
}

unsafe impl Payload for BoardStatus {
    const VERSION: u16 = 1;
}

impl BoardStatus {
    pub fn pwm0_high(&self) -> Option<f64> {
        (self.pwm0_valid != 0).then(|| f64::from_bits(self.pwm0_high_bits))
    }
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
    /// `uc_emu_start` failure, worded as the in-process host worded it.
    pub run_error: [u8; 256],
    /// Unmapped access or unhandled trap, worded likewise.
    pub fault: [u8; 256],
}

unsafe impl Payload for QuantumReply {
    const VERSION: u16 = 1;
}

impl QuantumReply {
    fn text(bytes: &[u8], len: u32) -> Option<String> {
        let n = (len as usize).min(bytes.len());
        (n > 0).then(|| String::from_utf8_lossy(&bytes[..n]).into_owned())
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

unsafe impl Payload for Regs {
    const VERSION: u16 = 1;
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn payloads_have_the_documented_sizes_and_no_padding() {
        // Sum of field sizes equals the struct size: nothing implicit.
        assert_eq!(size_of::<CompassParams>(), 12 * 8 + 2 * 4);
        assert_eq!(size_of::<InitRequest>(), 8 + 8 + 4 * 4 + 8 + 16 + 2 + 6 + 2 * 104);
        assert!(size_of::<InitRequest>() <= PAYLOAD_BYTES);
        assert_eq!(size_of::<QuantumRequest>(), 8 + 8 + 4 + 4 + 48);
        assert_eq!(size_of::<BoardStatus>(), 4 * 8 + 8 * 8 + 5 * 8 + 8 + 8 + 4 + 4 + 12 + 12 + 4 + 4);
        assert_eq!(size_of::<QuantumReply>(), 192 + 4 + 4 + 8 + 8 + 8 + 4 + 4 + 256 + 256);
        assert_eq!(size_of::<Regs>(), 13 * 4 + 5 * 4 + 8 + 8 + 4 + 4);
        assert_eq!(size_of::<Text>(), 8 + 1024);
        assert!(size_of::<QuantumReply>() <= PAYLOAD_BYTES);
    }

    #[test]
    fn shorter_and_longer_payloads_are_read_compatibly() {
        let mut env = Envelope::new(op::RUN_QUANTUM);
        env.put(&QuantumRequest {
            step: 12_000, wake_limit: u64::MAX, flags: NOTIFY_DECISION,
            rx_line_mask: 7, compass_ut_bits: [[7; 3]; 2],
        });
        assert_eq!(env.version, 2);
        assert_eq!(env.get::<QuantumRequest>().compass_ut_bits, [[7; 3]; 2]);
        assert_eq!(env.get::<QuantumRequest>().step, 12_000);
        // An older peer sent only the first field.
        env.length = 8;
        let old = env.get::<QuantumRequest>();
        assert_eq!(old.compass_ut_bits, [[0; 3]; 2]);
        assert_eq!((old.step, old.wake_limit, old.flags), (12_000, 0, 0));
        // A newer peer sent more than we know.
        env.length = 200;
        assert_eq!(env.get::<QuantumRequest>().rx_line_mask, 7);
    }

    #[test]
    fn envelopes_cross_shared_memory_with_their_payload() {
        let mut shared = Box::new(Envelope::new(0));
        let mut out = Envelope::new(op::INIT);
        out.seq = 9;
        out.generation = 2;
        out.put(&InitRequest {
            kernel_offset: 0x8000, kernel_len: 4, cpsr: 0x1d3, r1: 0x1029, r2: 0x4000_0100, pc: 0x4000_8000,
            compass_seed: [1, 2], compass_addr: [44, 45], compass_trim: [[0, 1, 2], [0, -3, 4]],
            compass_params: [CompassParams {
                gains_bits: [1, 2, 3, 4], self_test_us: 3000, min_mv: 2400,
                ..CompassParams::default()
            }; 2],
            ..InitRequest::default()
        });
        unsafe { out.write_shared(&mut *shared) };
        let mut back = Envelope::new(0);
        back.payload[100] = 0xdead;
        unsafe { Envelope::read_shared(&*shared, &mut back) };
        assert_eq!((back.opcode, back.seq, back.generation), (op::INIT, 9, 2));
        assert_eq!(back.get::<InitRequest>().pc, 0x4000_8000);
        assert_eq!(back.version, 4);
        let params = back.get::<InitRequest>().compass_params[1];
        assert_eq!((params.gains_bits, params.self_test_us, params.min_mv), ([1, 2, 3, 4], 3000, 2400));
        back.length = 64; // v3
        assert_eq!(back.get::<InitRequest>().compass_params, [CompassParams::default(); 2]);
        assert_eq!(back.get::<InitRequest>().compass_trim[1], [0, -3, 4]);
        back.length = 40; // v2
        assert_eq!(back.get::<InitRequest>().compass_addr, [0; 2]);
        assert_eq!(back.payload[100], 0, "unused payload is cleared, not left from before");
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
