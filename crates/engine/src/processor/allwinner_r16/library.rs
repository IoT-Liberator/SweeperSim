// SPDX-License-Identifier: Apache-2.0
//! A firmware library in the R16's place: it sees the chip's mapped
//! peripherals and nothing else, no guest memory, operating system or emulator.

use super::{Core, HostCost, HZ};
use crate::library_runner::register_library::{PeripheralBus, RegisterLibrary, AP, S50};
use std::path::Path;
use sweepersim_chip_allwinner_r16::{BoardOutput, DeviceIo};
use sweepersim_error::Error;
use sweepersim_worker_link::circuit::Circuit;
use sweepersim_worker_link::proto::{
    path, BoardStatus, Payload, QuantumReply, QuantumRequest, Value, TRACE_READS,
};
use sweepersim_worker_link::Event;

/// What runs in the chip's place: one bounded step at a time.
pub(crate) trait Program {
    fn step(&mut self, bus: &mut Port, ticks: u64, budget: u32) -> Result<(), Error>;
    fn reset(&mut self) -> Result<(), Error>;
}

impl Program for RegisterLibrary {
    fn step(&mut self, bus: &mut Port, ticks: u64, budget: u32) -> Result<(), Error> {
        RegisterLibrary::step(self, bus, HZ as u32, ticks, budget).map(|_| ())
    }

    fn reset(&mut self) -> Result<(), Error> {
        RegisterLibrary::reset(self)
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

pub(crate) struct Port {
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
    fn wired(circuits: &[Circuit]) -> Result<Self, Error> {
        let mut io = DeviceIo::new();
        for circuit in circuits {
            io.wire(circuit)?;
        }
        Ok(Self {
            io,
            tick: 0,
            sent: Vec::new(),
            trace_reads: false,
        })
    }
}

impl PeripheralBus for Port {
    fn read(&mut self, addr: u32, width: u32) -> Result<u32, i32> {
        Self::address(addr, width)?;
        let value = self.io.read(addr);
        if self.trace_reads {
            if let Some(read) = self.io.completed_read(addr, value) {
                let mut bytes = [read.meta; 7];
                bytes[1..].copy_from_slice(&read.data);
                self.sent
                    .push(Event::bus_read(self.tick, read.circuit, &bytes));
            }
        }
        Ok(value & Self::mask(width))
    }
    fn write(&mut self, addr: u32, width: u32, value: u32) -> Result<(), i32> {
        Self::address(addr, width)?;
        let value = value & Self::mask(width);
        let (tick, sent) = (self.tick, &mut self.sent);
        self.io
            .write_output_at(addr, width as u8, value, tick, &mut |output| {
                sent.push(match output {
                    BoardOutput::Uart(port) => Event::uart_tx(tick, port, value as u8),
                    BoardOutput::Pin { point, level } => {
                        Event::pin(tick, point, &level.map_or(Value::Open, Value::Level))
                    }
                });
            });
        Ok(())
    }
}

impl Library {
    /// # Safety
    /// As [`RegisterLibrary::load`]: the library at `path` is trusted native code.
    pub(super) unsafe fn load(path: &Path, circuits: &[Circuit]) -> Result<Self, Error> {
        // SAFETY: the trust in `path` is this function's caller's.
        let library = unsafe { RegisterLibrary::load(path, S50, AP)? };
        Self::running(Box::new(library), circuits)
    }

    pub(super) fn running(program: Box<dyn Program>, circuits: &[Circuit]) -> Result<Self, Error> {
        let port = Port::wired(circuits)?;
        Ok(Self {
            program,
            circuits: circuits.to_vec(),
            status: BoardStatus::default(),
            port,
            reply: None,
        })
    }
}

impl Core for Library {
    fn status(&self) -> &BoardStatus {
        &self.status
    }

    fn value(&self, point: u32) -> Value {
        self.port.io.value(point)
    }

    fn ram(&self) -> &[u8] {
        &[]
    }

    fn sent(&self) -> &[Event] {
        &self.port.sent
    }

    fn pending(&self, _port: usize) -> usize {
        0
    }

    fn queue_rx(&mut self, port: usize, byte: u8) {
        self.port.io.queues[port].push_back(byte);
    }

    fn begin(&mut self, request: &QuantumRequest) -> Result<(), Error> {
        let start = self.status.ticks;
        // As the emulated chip does: the counter advances first, and what the
        // slice does happens at its end.
        let end = start + request.step;
        let port = &mut self.port;
        port.tick = end;
        port.sent.clear();
        port.trace_reads = request.flags & TRACE_READS != 0;
        port.io.set_time(end);
        for set in request.sets() {
            if let Some(Value::Numbers(numbers)) = set.value() {
                port.io.set(set.point, &numbers);
            }
        }
        self.program.step(port, start, request.step as u32)?;
        self.status.ticks = end;
        self.status.counters.uart_tx[..port.io.uart_tx.len()].copy_from_slice(&port.io.uart_tx);
        // Same observer snapshot as a committed slice. No guest instruction,
        // IRQ or worker time is charged to native code.
        let mut reply = QuantumReply::zeroed();
        (reply.status, reply.path) = (self.status, path::SLICE);
        self.reply = Some(reply);
        Ok(())
    }

    fn decision(&mut self) -> Result<Option<u32>, Error> {
        Ok(Some(path::SLICE))
    }

    fn finish(&mut self) -> Result<QuantumReply, Error> {
        self.reply
            .take()
            .ok_or_else(|| Error::fault("no pending processor step"))
    }

    fn restart(&mut self) -> Result<(), Error> {
        self.port = Port::wired(&self.circuits)?;
        self.status = BoardStatus::default();
        self.reply = None;
        self.program.reset()
    }

    fn cost(&self) -> HostCost {
        HostCost::default()
    }

    fn describe(&self) -> String {
        "local processor".into()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::processor::{
        allwinner_r16::{Options, R16},
        tests::any_chip_echoes_and_toggles,
    };
    use crate::processor::{Happened, PointKind, Processor, Value};
    use crate::tick::PER_MS;

    /// Drive PG13 low and listen on UART2 at the first step, then echo every
    /// received byte and toggle PG13.
    struct Echo;

    impl Program for Echo {
        fn step(&mut self, bus: &mut Port, ticks: u64, _budget: u32) -> Result<(), Error> {
            const UART2: u32 = 0x01c2_8800;
            const PG_CFG1: u32 = 0x01c2_08dc;
            const PG_DATA: u32 = 0x01c2_08e8;
            let failed = |e| Error::fault(format!("peripheral error {e}"));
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

        fn reset(&mut self) -> Result<(), Error> {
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
                let (Happened::Pin { at, .. } | Happened::Byte { at, .. }) = happened else {
                    panic!("{happened:?}")
                };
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

    /// Drive PH0 high as a plain output, as a program that wants the motor at
    /// full drive may.
    struct FullDrive;

    impl Program for FullDrive {
        fn step(&mut self, bus: &mut Port, _ticks: u64, _budget: u32) -> Result<(), Error> {
            const PH_CFG0: u32 = 0x01c2_08fc;
            const PH_DATA: u32 = 0x01c2_090c;
            let failed = |e| Error::fault(format!("peripheral error {e}"));
            bus.write(PH_DATA, 4, 1).map_err(failed)?;
            bus.write(PH_CFG0, 4, 1).map_err(failed)
        }

        fn reset(&mut self) -> Result<(), Error> {
            Ok(())
        }
    }

    #[test]
    fn a_pin_driven_high_is_high_all_of_the_time() {
        let library = Library::running(Box::new(FullDrive), &[]).unwrap();
        let mut chip = R16::new(Box::new(library), Options::default(), &[]).unwrap();
        chip.begin(chip.now() + PER_MS).unwrap();
        chip.finish(&mut Vec::new()).unwrap();
        let share = chip.point("PH0", PointKind::PwmPin).unwrap();
        assert_eq!(chip.get(share), Value::Share(1.0));
    }

    #[test]
    fn a_library_in_the_r16s_place_echoes_and_toggles() {
        any_chip_echoes_and_toggles(&mut stand_in(), PER_MS, "UART2", "PG13");
    }
    #[test]
    fn processor_ap_uses_registers_not_memory_or_automatic_power() {
        let mut port = Port {
            io: DeviceIo::new(),
            tick: 123,
            sent: Vec::new(),
            trace_reads: false,
        };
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
