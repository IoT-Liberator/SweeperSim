// SPDX-License-Identifier: Apache-2.0
//! A firmware library in the R16's place: it sees the chip's mapped
//! peripherals and nothing else, no guest memory, operating system or emulator.

use super::{Core, IpcStats, HZ};
use crate::sil::processor_nodes::{Node, PeripheralBus, AP, S50};
use std::path::Path;
use sweepersim_chip_allwinner_r16::{BoardOutput, DeviceIo};
use sweepersim_worker_link::circuit::Circuit;
use sweepersim_worker_link::proto::{path, Value, BoardStatus, QuantumReply, QuantumRequest, TRACE_READS};
use sweepersim_worker_link::Event;

/// What runs in the chip's place: one bounded step at a time.
pub(super) trait Program {
    fn step(&mut self, bus: &mut Port, ticks: u64, budget: u32) -> Result<(), String>;
    fn reset(&mut self) -> Result<(), String>;
}

impl Program for Node {
    fn step(&mut self, bus: &mut Port, ticks: u64, budget: u32) -> Result<(), String> {
        Node::step(self, bus, HZ as u32, ticks, budget).map(|_| ())
    }

    fn reset(&mut self) -> Result<(), String> {
        Node::reset(self)
    }
}

pub(super) struct Library {
    program: Box<dyn Program>,
    /// What is wired to the chip, for its reset.
    circuits: Vec<Circuit>,
    status: BoardStatus,
    port: Port,
    reply: Option<QuantumReply>,
}

pub(super) struct Port {
    io: DeviceIo,
    tick: u64,
    sent: Vec<Event>,
    trace_reads: bool,
}

impl Port {
    // Mapped board peripherals only. No CPU memory or device identity.
    fn address(addr: u32, width: u32) -> Result<(), i32> {
        // DeviceIo is word-indexed. A partial write outside a UART
        // cannot be emulated by a read-modify-write on a side-effecting register.
        if addr % 4 != 0 || (width != 4 && !(0x01c2_8000..0x01c2_8c00).contains(&addr)) {
            return Err(-1);
        }
        match addr {
            0x01c2_0000..=0x01c2_03ff | // clocks
            0x01c2_0800..=0x01c2_0bff | // PIO
            0x01c2_1400..=0x01c2_17ff | // PWM
            0x01c2_8000..=0x01c2_8bff | // UART 0..2
            0x01c2_ac00..=0x01c2_b7ff => Ok(()), // TWI0..2
            _ => Err(-1),
        }
    }
    fn mask(width: u32) -> u32 {
        match width {
            1 => 255,
            2 => 65535,
            _ => u32::MAX,
        }
    }
}

impl Port {
    /// The chip's peripherals as they are at power on.
    fn wired(circuits: &[Circuit]) -> Result<Self, String> {
        let mut io = DeviceIo::new();
        for circuit in circuits {
            io.wire(circuit)?;
        }
        Ok(Self { io, tick: 0, sent: Vec::new(), trace_reads: false })
    }
}

impl PeripheralBus for Port {
    fn read(&mut self, addr: u32, width: u32) -> Result<u32, i32> {
        Self::address(addr, width)?;
        let value = self.io.read(addr);
        if self.trace_reads {
            if let Some((point, meta, xyz)) = self.io.completed_read(addr, value) {
                let mut bytes = [meta; 7];
                bytes[1..].copy_from_slice(&xyz);
                self.sent.push(Event::bus_read(self.tick, point, &bytes));
            }
        }
        Ok(value & Self::mask(width))
    }
    fn write(&mut self, addr: u32, width: u32, value: u32) -> Result<(), i32> {
        Self::address(addr, width)?;
        let value = value & Self::mask(width);
        let (tick, sent) = (self.tick, &mut self.sent);
        self.io.write_output_at(addr, value, tick, &mut |output| {
            sent.push(match output {
                BoardOutput::Uart(port) => Event::uart_tx(tick, port, value as u8),
                BoardOutput::Pin { point, level } => Event::pin(tick, point, &level.map_or(Value::Open, Value::Level)),
            });
        });
        Ok(())
    }
}

impl Library {
    /// # Safety
    /// As [`Node::load`]: the library at `path` is trusted native code.
    pub(super) unsafe fn load(path: &Path, circuits: &[Circuit]) -> Result<Self, String> {
        let node = unsafe { Node::load(path, S50, AP)? };
        Self::running(Box::new(node), circuits)
    }

    pub(super) fn running(program: Box<dyn Program>, circuits: &[Circuit]) -> Result<Self, String> {
        let port = Port::wired(circuits)?;
        let status = Self::at_power_on(&port.io);
        Ok(Self { program, circuits: circuits.to_vec(), status, port, reply: None })
    }
}

impl Library {
    fn at_power_on(io: &DeviceIo) -> BoardStatus {
        BoardStatus { supplies_mv: io.dldo_outputs_mv(), ..BoardStatus::default() }
    }
}

impl Core for Library {
    fn point(&mut self, name: &str) -> Result<u32, String> {
        self.port.io.point(name)
    }

    fn status(&self) -> &BoardStatus {
        &self.status
    }

    fn ram(&self) -> &[u8] {
        &[]
    }

    fn sent(&self) -> &[Event] {
        &self.port.sent
    }

    fn waiting(&self, port: usize) -> usize {
        self.port.io.queues[port].len()
    }

    fn queue_rx(&mut self, port: usize, byte: u8) {
        self.port.io.queues[port].push_back(byte);
    }

    fn begin(&mut self, request: &QuantumRequest) -> Result<(), String> {
        let start = self.status.ticks;
        // As the emulated chip does: the counter advances first, and what the
        // slice does happens at its end.
        let end = start + request.step;
        let port = &mut self.port;
        port.tick = end;
        port.sent.clear();
        port.trace_reads = request.flags & TRACE_READS != 0;
        port.io.set_time(end);
        for set in request.sets.iter().take(request.set_count as usize) {
            let (numbers, count) = set.values();
            port.io.set(set.point, &numbers[..count]);
        }
        self.program.step(port, start, request.step as u32)?;
        let io = &port.io;
        let duty = io.pwm0_high();
        self.status = BoardStatus {
            ticks: end,
            uart_tx: io.uart_tx,
            fifo_len: std::array::from_fn(|p| io.queues[p].len() as u32),
            ier: std::array::from_fn(|p| io.ier(p)),
            pwm0_valid: u32::from(duty.is_some()),
            pwm0_high_bits: duty.unwrap_or(0.).to_bits(),
            supplies_mv: io.dldo_outputs_mv(),
            ..Default::default()
        };
        // Same observer snapshot as a committed slice. No guest instruction,
        // IRQ or worker time is charged to native code.
        self.reply = Some(QuantumReply {
            status: self.status,
            path: path::SLICE,
            stop: 0,
            consumed: 0,
            idle_jump: 0,
            worker_ns: 0,
            run_error_len: 0,
            fault_len: 0,
            run_error: [0; 256],
            fault: [0; 256],
        });
        Ok(())
    }

    fn decision(&mut self) -> Result<Option<u32>, String> {
        Ok(Some(path::SLICE))
    }

    fn finish(&mut self) -> Result<QuantumReply, String> {
        self.reply.take().ok_or_else(|| "no pending processor step".into())
    }

    fn restart(&mut self) -> Result<(), String> {
        self.port = Port::wired(&self.circuits)?;
        self.status = Self::at_power_on(&self.port.io);
        self.reply = None;
        self.program.reset()
    }

    fn cost(&self) -> IpcStats {
        IpcStats::default()
    }

    fn describe(&self) -> String {
        "local processor".into()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::processor::{allwinner_r16::{Options, R16}, tests::any_chip_echoes_and_toggles};
    use crate::processor::{Happened, PointKind, Processor, Value};
    use crate::tick::PER_MS;

    /// Drive PG13 low and listen on UART2 at the first step, then echo every
    /// received byte and toggle PG13.
    struct Echo;

    impl Program for Echo {
        fn step(&mut self, bus: &mut Port, ticks: u64, _budget: u32) -> Result<(), String> {
            const UART2: u32 = 0x01c2_8800;
            const PG_CFG1: u32 = 0x01c2_08dc;
            const PG_DATA: u32 = 0x01c2_08e8;
            let failed = |e| format!("peripheral error {e}");
            if ticks == 0 {
                bus.write(PG_DATA, 4, 0).map_err(failed)?;
                bus.write(PG_CFG1, 4, 1 << 20).map_err(failed)?;
                bus.write(UART2 + 4, 4, 1).map_err(failed)?;
            }
            while bus.read(UART2 + 0x14, 4).map_err(failed)? & 1 != 0 {
                let byte = bus.read(UART2, 4).map_err(failed)?;
                bus.write(UART2, 4, byte).map_err(failed)?;
                let data = bus.read(PG_DATA, 4).map_err(failed)?;
                bus.write(PG_DATA, 4, data ^ (1 << 13)).map_err(failed)?;
            }
            Ok(())
        }

        fn reset(&mut self) -> Result<(), String> {
            Ok(())
        }
    }

    fn stand_in() -> R16 {
        let library = Library::running(Box::new(Echo), &[]).unwrap();
        R16::new(Box::new(library), Options::default(), &[]).unwrap()
    }

    #[test]
    fn what_a_slice_of_a_library_does_is_not_before_the_tick_begin_returned() {
        let mut chip = stand_in();
        for _ in 0..2 {
            let until = chip.begin(chip.now() + PER_MS).unwrap();
            let mut out = Vec::new();
            chip.finish(&mut out).unwrap();
            assert!(!out.is_empty() || until > PER_MS);
            for happened in &out {
                let (Happened::Pin { at, .. } | Happened::Byte { at, .. }) = happened else { panic!("{happened:?}") };
                assert!(*at >= until, "{at} is before {until}");
            }
            let port = chip.point("UART2", PointKind::Serial).unwrap();
            chip.send(port, 7).unwrap();
        }
    }

    #[test]
    fn a_supply_is_read_at_any_time() {
        let pmic: Circuit = "pmic axp22x 0x12=0x18 0x15=0x1a 0x16=0x1a".parse().unwrap();
        let library = Library::running(Box::new(Echo), std::slice::from_ref(&pmic)).unwrap();
        let chip = R16::new(Box::new(library), Options::default(), &[pmic]).unwrap();
        let rail = |name| chip.get(chip.point(name, PointKind::Circuit).unwrap());
        assert_eq!(rail("pmic.dldo1"), Value::Numbers(vec![3.3]));
        assert_eq!(rail("pmic.dldo3"), Value::Numbers(vec![0.0]));
    }

    #[test]
    fn a_library_in_the_r16s_place_echoes_and_toggles() {
        any_chip_echoes_and_toggles(&mut stand_in(), PER_MS, "UART2", "PG13");
    }
    #[test]
    fn processor_ap_uses_registers_not_memory_or_automatic_power() {
        let mut port = Port { io: DeviceIo::new(), tick: 123, sent: Vec::new(), trace_reads: false };
        assert_eq!(port.io.dldo3_mv(), 0);
        const UART2: u32 = 0x01c2_8800;
        assert!(port.write(UART2 + 1, 1, 1).is_err());
        assert!(port.write(0x01c2_1404, 2, 1).is_err());
        assert!(port.read(0x4000_0000, 4).is_err());
        // DLAB selects the divisor, so a write at offset zero sends nothing.
        port.write(UART2 + 12, 1, 0x83).unwrap();
        port.write(UART2, 1, 1).unwrap();
        assert!(port.sent.is_empty());
        port.write(UART2 + 12, 1, 3).unwrap();
        port.write(UART2, 1, 9).unwrap();
        assert_eq!(port.sent, [Event::uart_tx(123, 2, 9)]);
        port.io.queues[2].push_back(12);
        assert_eq!(port.read(UART2 + 20, 4).unwrap() & 1, 1);
        assert_eq!(port.read(UART2, 1).unwrap(), 12);
        assert_eq!(port.read(UART2 + 20, 4).unwrap() & 1, 0);
    }
}
