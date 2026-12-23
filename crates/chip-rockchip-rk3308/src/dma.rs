// SPDX-License-Identifier: MIT OR Apache-2.0
//! A CoreLink DMA-330 (PL330, Arm DDI 0424), as far as
//! `drivers/dma/pl330.c` uses one: its eight channels execute programs from
//! memory, started and killed through the debug registers, paced by
//! peripheral requests and reporting through events. Transfers take no time.
//! Caches, the secure state and the barriers have no effect; an instruction it
//! does not know faults the channel.

use std::collections::VecDeque;

pub const CHANNELS: usize = 8;
const EVENTS: u32 = 16;
const INTEN: u32 = 0x20;
const EVENT_STATUS: u32 = 0x24;
const INTERRUPT_STATUS: u32 = 0x28;
const INTERRUPT_CLEAR: u32 = 0x2c;
const FAULT_CHANNELS: u32 = 0x34;
const FAULT_TYPE: u32 = 0x40;
const CHANNEL_STATUS: u32 = 0x100;
const ADDRESSES: u32 = 0x400;
const DEBUG_COMMAND: u32 = 0xd04;
const DEBUG_INSTRUCTION: u32 = 0xd08;
const DEBUG_INSTRUCTION_HIGH: u32 = 0xd0c;
/// PrimeCell part 330 by Arm, revision r1p1; then the PrimeCell signature.
const PERIPHERAL_ID: [u32; 4] = [0x30, 0x13, 0x24, 0x00];
const CELL_ID: [u32; 4] = [0x0d, 0xf0, 0x05, 0xb1];
/// CR0..CR4 and CRD: 32 peripheral requests, 8 channels, 16 events, everything
/// non-secure; a 64 bit bus with 16 line buffers.
const CONFIGURATION: [u32; 6] = [
    1 | 1 << 2 | 7 << 4 | 31 << 12 | (EVENTS - 1) << 17,
    7 << 4 | 5,
    0,
    0xffff_ffff,
    0xffff_ffff,
    3 | 3 << 4 | 7 << 8 | 3 << 12 | 15 << 16 | 127 << 20,
];
/// An invalid instruction, in the channel's fault type register.
const UNDEFINED: u32 = 1;
const BUS: u32 = 1 << 16;
/// No room left in the MFIFO.
const FULL: u32 = 1 << 12;
/// The 128 lines of 8 bytes the configuration registers give.
const MFIFO: usize = 1024;
/// A program that never waits is stopped after this many instructions.
const RUNAWAY: u32 = 1 << 24;

/// What the controller reaches: memory, registers and request lines.
pub trait Port {
    /// Whether peripheral `request` has `bytes` to give, or room for them.
    fn ready(&mut self, request: u8, bytes: usize) -> bool;
    fn read(&mut self, address: u32, into: &mut [u8]) -> bool;
    fn write(&mut self, address: u32, from: &[u8]) -> bool;
}

#[derive(Clone, Copy, Default, PartialEq, Eq)]
enum State {
    #[default]
    Stopped,
    Executing,
    /// Waiting for a peripheral.
    Waiting,
    Faulting,
}

#[derive(Default)]
struct Channel {
    state: State,
    pc: u32,
    source: u32,
    destination: u32,
    control: u32,
    loops: [u32; 2],
    buffer: VecDeque<u8>,
    fault: u32,
}

/// One side of a burst: beat size in bytes, beats, and whether the address
/// moves.
fn side(control: u32, shift: u32) -> (usize, usize, bool) {
    let size = 1 << (control >> (shift + 1) & 7);
    let beats = (control >> (shift + 4) & 0xf) as usize + 1;
    (size, beats, control >> shift & 1 != 0)
}

impl Channel {
    fn load(&mut self, port: &mut dyn Port) -> bool {
        let (size, beats, moves) = side(self.control, 0);
        (0..beats).all(|_| {
            let mut beat = [0; 128];
            let ok = port.read(self.source, &mut beat[..size]);
            self.buffer.extend(&beat[..size]);
            if moves {
                self.source = self.source.wrapping_add(size as u32);
            }
            ok
        })
    }

    fn store(&mut self, port: &mut dyn Port) -> bool {
        let (size, beats, moves) = side(self.control, 14);
        (0..beats).all(|_| {
            let mut beat = [0; 128];
            if self.buffer.len() < size {
                return false;
            }
            beat.iter_mut()
                .zip(self.buffer.drain(..size))
                .for_each(|(to, from)| *to = from);
            let ok = port.write(self.destination, &beat[..size]);
            if moves {
                self.destination = self.destination.wrapping_add(size as u32);
            }
            ok
        })
    }

    /// One instruction. `Ok(Some)` is an event it sends.
    fn step(&mut self, port: &mut dyn Port) -> Result<Option<u32>, u32> {
        let mut code = [0; 6];
        let mut fetch = |at: u32, into: &mut [u8]| port.read(at, into).then_some(()).ok_or(BUS);
        fetch(self.pc, &mut code[..1])?;
        let op = code[0];
        let length = match op {
            0xbc => 6,
            0x54 | 0x56 => 3,
            0x20 | 0x22 | 0x25 | 0x27 | 0x29 | 0x2b | 0x30..=0x32 | 0x34 | 0x35 => 2,
            0x28..=0x3f => 2,
            0x00 | 0x04..=0x0b | 0x12 | 0x13 | 0x18 => 1,
            _ => return Err(UNDEFINED),
        };
        fetch(self.pc + 1, &mut code[1..length])?;
        let request = code[1] >> 3;
        let mut next = self.pc + length as u32;
        let mut event = None;
        match op {
            0x00 => self.state = State::Stopped,
            // LD, ST and their peripheral forms; single and burst alike.
            0x04..=0x07 | 0x25 | 0x27 => {
                let (size, beats, _) = side(self.control, 0);
                if self.buffer.len() + size * beats > MFIFO {
                    return Err(FULL);
                }
                self.load(port).then_some(()).ok_or(BUS)?;
            }
            0x08..=0x0b | 0x29 | 0x2b => self.store(port).then_some(()).ok_or(BUS)?,
            0x12 | 0x13 | 0x18 | 0x35 => {}
            0x20 | 0x22 => self.loops[usize::from(op >> 1 & 1)] = code[1].into(),
            0x30..=0x32 => {
                let (size, beats, _) = side(self.control, 0);
                let (to_size, to_beats, _) = side(self.control, 14);
                if !port.ready(request, (size * beats).min(to_size * to_beats)) {
                    self.state = State::Waiting;
                    return Ok(None);
                }
                self.state = State::Executing;
            }
            0x34 => event = Some(u32::from(request)),
            // ADDH to the source or the destination address.
            0x54 | 0x56 => {
                let add = u32::from(u16::from_le_bytes([code[1], code[2]]));
                if op == 0x54 {
                    self.source = self.source.wrapping_add(add);
                } else {
                    self.destination = self.destination.wrapping_add(add);
                }
            }
            0xbc => {
                let value = u32::from_le_bytes([code[2], code[3], code[4], code[5]]);
                match code[1] {
                    0 => self.source = value,
                    1 => self.control = value,
                    2 => self.destination = value,
                    _ => return Err(UNDEFINED),
                }
            }
            // LPEND: bit 2 the loop counter, bit 4 clear for ever.
            0x28 | 0x2c | 0x38 | 0x39 | 0x3b | 0x3c | 0x3d | 0x3f => {
                let counter = &mut self.loops[usize::from(op >> 2 & 1)];
                if op & 1 << 4 == 0 || *counter != 0 {
                    *counter = counter.saturating_sub(1);
                    next = self.pc.wrapping_sub(code[1].into());
                }
            }
            _ => return Err(UNDEFINED),
        }
        self.pc = next;
        Ok(event)
    }
}

#[derive(Default)]
pub struct Dmac {
    enabled: u32,
    events: u32,
    channels: [Channel; CHANNELS],
    instruction: [u32; 2],
}

impl Dmac {
    fn faults(&self) -> u32 {
        (0..CHANNELS)
            .filter(|&n| self.channels[n].state == State::Faulting)
            .fold(0, |all, n| all | 1 << n)
    }

    /// The event line.
    pub fn irq(&self) -> bool {
        self.events & self.enabled != 0
    }

    /// The abort line.
    pub fn abort(&self) -> bool {
        self.faults() != 0
    }

    pub fn read(&self, offset: u32) -> u32 {
        let channel = |base: u32, stride: u32| {
            let n = offset.checked_sub(base)? / stride;
            self.channels.get(n as usize)
        };
        match offset {
            INTEN => self.enabled,
            EVENT_STATUS => self.events,
            INTERRUPT_STATUS => self.events & self.enabled,
            FAULT_CHANNELS => self.faults(),
            0xfe0..=0xfef => PERIPHERAL_ID[(offset / 4 % 4) as usize],
            0xff0..=0xfff => CELL_ID[(offset / 4 % 4) as usize],
            0xe00..=0xe14 => CONFIGURATION[((offset - 0xe00) / 4) as usize],
            _ => {
                if let Some(c) = channel(FAULT_TYPE, 4) {
                    c.fault
                } else if let Some(c) = channel(CHANNEL_STATUS, 8) {
                    if offset % 8 == 4 {
                        return c.pc;
                    }
                    // The state, and the channel is non-secure.
                    let state = match c.state {
                        State::Stopped => 0,
                        State::Executing => 1,
                        State::Waiting => 7,
                        State::Faulting => 0xf,
                    };
                    state | 1 << 21
                } else if let Some(c) = channel(ADDRESSES, 0x20) {
                    match offset % 0x20 {
                        0x00 => c.source,
                        0x04 => c.destination,
                        0x08 => c.control,
                        0x0c => c.loops[0],
                        0x10 => c.loops[1],
                        _ => 0,
                    }
                } else {
                    // The manager stays stopped and debug is never busy.
                    0
                }
            }
        }
    }

    pub fn write(&mut self, offset: u32, value: u32) {
        match offset {
            INTEN => self.enabled = value,
            INTERRUPT_CLEAR => self.events &= !value,
            DEBUG_INSTRUCTION => self.instruction[0] = value,
            DEBUG_INSTRUCTION_HIGH => self.instruction[1] = value,
            DEBUG_COMMAND if value & 3 == 0 => self.debug(),
            _ => {}
        }
    }

    fn debug(&mut self) {
        let [low, high] = self.instruction;
        let (op, argument) = ((low >> 16) as u8, (low >> 24) as u8);
        if low & 1 == 0 {
            // DMAGO, from the manager.
            if op & !2 == 0xa0 {
                let channel = &mut self.channels[usize::from(argument & 7)];
                if channel.state == State::Stopped {
                    *channel = Channel {
                        state: State::Executing,
                        pc: high,
                        ..Channel::default()
                    };
                }
            }
        } else if op == 0x01 {
            // DMAKILL.
            let channel = &mut self.channels[(low >> 8 & 7) as usize];
            channel.state = State::Stopped;
            channel.fault = 0;
        }
    }

    /// Run every channel as far as it can go. Whether any of them moved.
    pub fn run(&mut self, port: &mut dyn Port) -> bool {
        let mut moved = false;
        for channel in &mut self.channels {
            let mut budget = RUNAWAY;
            while matches!(channel.state, State::Executing | State::Waiting) {
                let fault = match channel.step(port) {
                    Ok(Some(event)) => {
                        self.events |= 1 << (event % EVENTS);
                        None
                    }
                    Ok(None) if channel.state == State::Waiting => break,
                    Ok(None) => None,
                    Err(fault) => Some(fault),
                };
                moved = true;
                budget -= 1;
                if let Some(fault) = fault.or((budget == 0).then_some(UNDEFINED)) {
                    channel.state = State::Faulting;
                    channel.fault = fault;
                }
            }
        }
        moved
    }
}
