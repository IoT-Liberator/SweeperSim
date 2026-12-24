// SPDX-License-Identifier: Apache-2.0
//! Two CPU backends for the same AP scheduling boundary. The local backend
//! owns only peripheral state, no guest memory, OS, or emulator process.
use super::{path, InitRequest, QuantumReply, QuantumRequest, Soc, HZ, TRACE_QMC_READ};
use crate::{sil::register_library::{RegisterLibrary, PeripheralBus, AP, S50}, allwinner_r16::worker::IpcStats};
use ::sweepersim_chip_allwinner_r16::{BoardOutput, DeviceIo};
use sweepersim_worker_link::{proto::BoardStatus, Event};
use std::path::Path;

pub(super) enum Processor {
    Linux(Box<Soc>),
    Local(Box<Local>),
}

pub(super) struct Local {
    library: RegisterLibrary,
    status: BoardStatus,
    port: Port,
    reply: Option<QuantumReply>,
}
struct Port {
    io: DeviceIo,
    tick: u64,
    sent: Vec<Event>,
    trace_qmc: bool,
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
            0x01c2_b000..=0x01c2_b3ff => Ok(()), // TWI1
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

impl PeripheralBus for Port {
    fn read(&mut self, addr: u32, width: u32) -> Result<u32, i32> {
        Self::address(addr, width)?;
        let value = self.io.read(addr);
        if self.trace_qmc {
            if let Some((slot, meta, xyz)) = self.io.observed_qmc(addr, value) {
                self.sent.push(Event::qmc_read(self.tick, slot, meta, xyz));
            }
        }
        Ok(value & Self::mask(width))
    }
    fn write(&mut self, addr: u32, width: u32, value: u32) -> Result<(), i32> {
        Self::address(addr, width)?;
        let value = value & Self::mask(width);
        match self.io.write_output_at(addr, value, self.tick) {
            Some(BoardOutput::Uart(port)) => {
                self.sent.push(Event::uart_tx(self.tick, port, value as u8))
            }
            Some(BoardOutput::McuIdle(high)) => self.sent.push(Event::mcu_idle(self.tick, high)),
            None => (),
        }
        Ok(())
    }
}

impl Local {
    fn advance(&mut self, request: &QuantumRequest) -> Result<(), String> {
        let start = self.status.ticks;
        let port = &mut self.port;
        port.tick = start;
        port.sent.clear();
        port.io.uart0_drained = false;
        port.trace_qmc = request.flags & TRACE_QMC_READ != 0;
        port.io.set_fields(
            start,
            request.compass_ut_bits.map(|axes| axes.map(f64::from_bits)),
        );
        self.library
            .step(port, HZ as u32, start, request.step as u32)?;
        let io = &port.io;
        let duty = io.pwm0_high();
        self.status = BoardStatus {
            ticks: start + request.step,
            uart_tx: io.uart_tx,
            fifo_len: std::array::from_fn(|p| io.queues[p].len() as u32),
            ier: std::array::from_fn(|p| io.ier(p)),
            pwm0_valid: u32::from(duty.is_some()),
            pwm0_high_bits: duty.unwrap_or(0.).to_bits(),
            uart0_drained: u32::from(io.uart0_drained),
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
}
impl Processor {
    pub fn local(path: &Path, init: &InitRequest) -> Result<Self, String> {
        let library = unsafe { RegisterLibrary::load(path, S50, AP)? };
        let mut io = DeviceIo::new();
        let parts = init.compass_params.map(|p| ::sweepersim_chip_allwinner_r16::qmc::Characteristics {
            noise_rms_ut: p.noise_ut_bits.map(f64::from_bits),
            offset_limit_ut: f64::from_bits(p.offset_ut_bits),
            counts_per_ut: p.gains_bits.map(f64::from_bits),
            self_test_ut: p.self_test_ut_bits.map(f64::from_bits),
            trim_step: f64::from_bits(p.trim_step_bits),
            self_test_us: p.self_test_us,
            min_mv: p.min_mv,
        });
        io.install_compasses(
            init.compass_addr,
            init.compass_seed,
            init.compass_trim,
            parts,
        );
        let port = Port {
            io,
            tick: 0,
            sent: Vec::new(),
            trace_qmc: false,
        };
        Ok(Self::Local(Box::new(Local {
            library,
            status: BoardStatus::default(),
            port,
            reply: None,
        })))
    }
    pub fn status(&self) -> &BoardStatus {
        match self {
            Self::Linux(s) => &s.status,
            Self::Local(s) => &s.status,
        }
    }
    pub fn stats(&self) -> IpcStats {
        match self {
            Self::Linux(s) => s.stats,
            Self::Local(_) => IpcStats::default(),
        }
    }
    pub fn sent(&self) -> &[Event] {
        match self {
            Self::Linux(s) => &s.sent,
            Self::Local(s) => &s.port.sent,
        }
    }
    pub fn ram(&self) -> &[u8] {
        match self {
            Self::Linux(s) => s.ram(),
            Self::Local(_) => &[],
        }
    }
    pub fn fifo_len(&self, p: usize) -> usize {
        match self {
            Self::Linux(s) => s.fifo_len(p),
            Self::Local(s) => s.port.io.queues[p].len(),
        }
    }
    pub fn queue_rx(&mut self, p: usize, b: u8) {
        match self {
            Self::Linux(s) => s.queue_rx(p, b),
            Self::Local(s) => s.port.io.queues[p].push_back(b),
        }
    }
    pub fn begin(&mut self, r: &QuantumRequest) -> Result<(), String> {
        match self {
            Self::Linux(s) => s.begin(r),
            Self::Local(s) => s.advance(r),
        }
    }
    pub fn decision(&mut self) -> Result<Option<u32>, String> {
        match self {
            Self::Linux(s) => s.decision(),
            Self::Local(_) => Ok(Some(path::SLICE)),
        }
    }
    pub fn finish(&mut self) -> Result<QuantumReply, String> {
        match self {
            Self::Linux(s) => s.finish(),
            Self::Local(s) => s
                .reply
                .take()
                .ok_or_else(|| "no pending processor step".into()),
        }
    }
    pub fn describe(&self) -> String {
        match self {
            Self::Linux(s) => s.describe(),
            Self::Local(_) => "local processor".into(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn processor_ap_uses_registers_not_memory_or_automatic_power() {
        let mut port = Port {
            io: DeviceIo::new(),
            tick: 123,
            sent: Vec::new(),
            trace_qmc: false,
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
