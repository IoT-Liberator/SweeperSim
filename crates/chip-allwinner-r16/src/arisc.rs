// SPDX-License-Identifier: MIT OR Apache-2.0
//! R16 / sun8iw5 ARISC as seen from the ARM side. Transactions complete at
//! the doorbell write. The ARM may poll a reply immediately, or sleep and
//! receive a mailbox interrupt. The coprocessor never executes guest code.
//!
//! Register references in Linux: drivers/mailbox/sun6i-msgbox.c,
//! drivers/hwspinlock/sun6i_hwspinlock.c and drivers/bus/sunxi-rsb.c.
//! The queue assignments, SRAM layout and service fields are the 32-bit
//! sun8iw5 BSP interface, inferred from the board's Linux driver.

use crate::axp::Axp22x;
use std::collections::VecDeque;

const RESET: u32 = 0x01f0_1c00;
const BOX: u32 = 0x01c1_7000;
const LOCK: u32 = 0x01c1_8100;
const SRAM: usize = 0x40000;
const POOL: u32 = 0x13000;
const FRAME: usize = 64;
// Eight 32-bit words per channel, the board's FIFO-full threshold.
const FIFO_DEPTH: usize = 8;
/// End of SRAM A2, including the last 4 KiB used as a message pool.
pub const LOW_SIZE: usize = SRAM + 0x14000;
pub const IRQ: usize = 81;

// The payload is an offset from SRAM A2, never a guest virtual pointer.
// The first four bytes are state, synchronisation, service, and result.
// Bytes 4..20 belong to Linux (linkage, callback and private context).
type Message = [u8; FRAME];
const INITIALIZED: u8 = 2;
const PROCESSED: u8 = 5;
const HARD_SYNC: u8 = 2;
const STARTUP: u8 = 0x90;
// Allwinner linux-3.4-sunxi drivers/arisc/include/arisc_messages.h.
const FAKE_POWER_OFF: u8 = 0x19;
const AXP_REBOOT: u8 = 0x58;
const RSB_READ: u8 = 0x80;
const RSB_WRITE: u8 = 0x81;
const RSB_BITS: u8 = 0x82;
const AXP_ADDRESS: u32 = 0x2d; // RSB primary PMIC, independent of TWI1
const INVALID: u8 = 22;
const NO_DEVICE: u8 = 6;
const UNAVAILABLE: u8 = 61;
const UNSUPPORTED: u8 = 95;

/// One MMIO write can complete one service. Return observations directly
/// to the caller so even a guest that never drains a FIFO needs no log queue.
#[derive(Default, Debug, PartialEq, Eq)]
pub struct Effects {
    /// First unavailable or unsupported request of this type, with status.
    pub service: Option<(u8, u8)>,
    /// First dropped notification on this queue, with its SRAM offset.
    pub overflow: Option<(u8, u32)>,
    /// Terminal AXP register and written byte, or ARISC service and mode.
    pub power: Option<(u8, u32)>,
}

fn message(low: &mut [u8], offset: u32) -> Option<&mut Message> {
    if !(POOL..0x14000).contains(&offset) || offset as usize % FRAME != 0 {
        return None;
    }
    let start = SRAM + offset as usize;
    low.get_mut(start..start + FRAME)?.try_into().ok()
}

fn arg(m: &Message, index: usize) -> u32 {
    let pos = 20 + 4 * index;
    u32::from_le_bytes(m[pos..pos + 4].try_into().unwrap())
}

fn put(m: &mut Message, index: usize, value: u32) {
    let pos = 20 + 4 * index;
    m[pos..pos + 4].copy_from_slice(&value.to_le_bytes());
}

#[derive(Default)]
struct Services {
    // Programmed by Linux at boot. There is no DRAM timing simulation or
    // suspend cycle in this board. Keep the requested settings for readback.
    dram: [u32; 24],
    pmu: [u32; 3],
    standby: [u32; 9],
    vf: [(u32, u32); 16], // Hz, mV
    cpu_khz: Option<u32>,
    nmi_enabled: bool,
    debug_level: u32,
    baud: u32,
}

#[derive(Default)]
pub struct Arisc {
    pub axp: Axp22x,
    reset: u32,
    locks: u32,
    irq_enable: u32,
    irq_pending: u32,
    rx: [VecDeque<u32>; 8],
    services: Services,
    reported: [u64; 4],
    overflow_reported: u8,
}

impl Arisc {
    pub fn handles(addr: u32) -> bool {
        addr == RESET || (BOX..BOX + 0x1a0).contains(&addr) || (LOCK..LOCK + 128).contains(&addr)
    }

    pub fn irq(&self) -> bool {
        self.irq_pending & self.irq_enable != 0
    }

    pub fn cpu_khz(&self) -> Option<u32> {
        self.services.cpu_khz
    }

    pub fn read(&mut self, addr: u32) -> Option<u32> {
        if !Self::handles(addr) {
            return None;
        }
        if addr == RESET {
            return Some(self.reset);
        }
        if addr >= LOCK {
            let bit = 1 << ((addr - LOCK) / 4);
            let held = self.locks & bit != 0;
            self.locks |= bit;
            return Some(u32::from(held));
        }
        let off = addr - BOX;
        let queue = &mut self.rx[((off >> 2) & 7) as usize];
        Some(match off {
            0x60 => self.irq_enable,
            0x70 => self.irq_pending,
            0x100..=0x11f => u32::from(queue.len() >= FIFO_DEPTH),
            0x140..=0x15f => queue.len() as u32,
            0x180..=0x19f => queue.pop_front().unwrap_or(0),
            _ => 0,
        })
    }

    /// The caller lends the low physical mapping only during the MMIO write.
    pub fn write(&mut self, addr: u32, value: u32, low: &mut [u8]) -> Effects {
        let mut effects = Effects::default();
        if !Self::handles(addr) {
            return effects;
        }
        if addr == RESET {
            let rising = self.reset & 1 == 0 && value & 1 != 0;
            self.reset = value;
            if value & 1 == 0 {
                self.services = Services::default();
                self.rx.iter_mut().for_each(VecDeque::clear);
                self.irq_pending = 0;
            } else if rising {
                // Linux polls queue 2 before enabling interrupts. It checks
                // the interface revision and returns this frame on queue 3.
                if let Some(m) = message(low, POOL) {
                    m.fill(0);
                    m[..3].copy_from_slice(&[INITIALIZED, HARD_SYNC, STARTUP]);
                    // Assumed interface revision for this target's driver.
                    // Public Allwinner linux-3.4-sunxi arisc_cfgs.h uses 102
                    // for sun8iw5, so 0xa0 is not a family constant. The
                    // printable version names this model, not a real build.
                    put(m, 0, 0xa0);
                    let version = b"R16 simulator";
                    m[24..24 + version.len()].copy_from_slice(version);
                    self.publish(2, POOL, &mut effects);
                }
            }
        } else if addr >= LOCK {
            if value == 0 {
                self.locks &= !(1 << ((addr - LOCK) / 4));
            }
        } else {
            match addr - BOX {
                0x60 => self.irq_enable = value,
                0x70 => {
                    // A receiver can clear the latch only after draining.
                    for (n, queue) in self.rx.iter().enumerate() {
                        if queue.is_empty() {
                            self.irq_pending &= !(value & (1 << (2 * n)));
                        }
                    }
                }
                0x184 if self.reset & 1 != 0 => self.request(low, value, 0, &mut effects),
                0x18c if self.reset & 1 != 0 => {
                    // Feedback for a coprocessor-initiated synchronous call.
                    if let Some(m) = message(low, value) {
                        if m[2] == STARTUP && value == POOL {
                            m[0] = 0;
                        }
                    }
                }
                0x190 if self.reset & 1 != 0 => self.request(low, value, 5, &mut effects),
                _ => {}
            }
        }
        effects
    }

    fn publish(&mut self, channel: usize, offset: u32, effects: &mut Effects) {
        // Overflow policy is a model assumption. The service and its SRAM
        // result stand. Drop only the newest doorbell, preserving older
        // entries and the level IRQ. Diagnose once per channel per run.
        if self.rx[channel].len() >= FIFO_DEPTH {
            let bit = 1 << channel;
            if self.overflow_reported & bit == 0 {
                self.overflow_reported |= bit;
                effects.overflow = Some((channel as u8, offset));
            }
            return;
        }
        self.rx[channel].push_back(offset);
        self.irq_pending |= 1 << (2 * channel);
    }

    fn request(&mut self, low: &mut [u8], offset: u32, reply: usize, effects: &mut Effects) {
        let Some(m) = message(low, offset) else {
            // An invalid address has no writable result byte. Never follow it.
            return;
        };
        let status = self.handle_service(m, effects);
        if matches!(status, UNSUPPORTED | UNAVAILABLE) {
            let opcode = m[2];
            let seen = &mut self.reported[usize::from(opcode / 64)];
            let bit = 1 << (opcode % 64);
            if *seen & bit == 0 {
                *seen |= bit;
                effects.service = Some((opcode, status));
            }
        }
        m[3] = status;
        m[0] = PROCESSED;
        self.publish(reply, offset, effects);

        // A PMU NMI is a distinct inbound message, separate from the
        // completion. The driver re-enables it after servicing the PMU.
        // Defer this unsolicited event while full. Allocating a frame now
        // would strand it without a matching notification.
        if self.services.nmi_enabled && self.axp.irq() && self.rx[0].len() < FIFO_DEPTH {
            for free in (POOL..0x14000).step_by(FRAME).rev() {
                let Some(event) = message(low, free) else {
                    continue;
                };
                if event[0] == 0 {
                    event.fill(0);
                    event[0] = INITIALIZED;
                    event[2] = 0x50;
                    put(event, 0, 1);
                    self.publish(0, free, effects);
                    self.services.nmi_enabled = false;
                    break;
                }
            }
        }
    }

    fn handle_service(&mut self, m: &mut Message, effects: &mut Effects) -> u8 {
        let s = &mut self.services;
        match m[2] {
            // No wake receiver or restart cycle. End the board run on
            // entry, leaving normal standby setup and ARISC reset alone.
            FAKE_POWER_OFF => effects.power = Some((FAKE_POWER_OFF, 0)),
            AXP_REBOOT => {
                // Family assumption from Allwinner drivers/arisc/interfaces/
                // arisc_axp.c (sun8iw7): shutdown, wait for IR, restart.
                let mode = arg(m, 0);
                if mode > 2 {
                    return INVALID;
                }
                effects.power = Some((AXP_REBOOT, mode));
            }
            0x20 => match u32::from_le_bytes(m[16..20].try_into().unwrap()) {
                0 => {
                    for (i, &v) in s.standby.iter().enumerate() {
                        put(m, i, v);
                    }
                }
                1 => s.standby = std::array::from_fn(|i| arg(m, i)),
                _ => return INVALID,
            },
            0x30 => {
                let khz = arg(m, 0);
                if arg(m, 1) != 1 || crate::cpu_pll(khz).is_none() {
                    return INVALID;
                }
                // The VF entries are upper limits in Hz. Choose the lowest
                // limit covering the request, ignoring unused slots.
                let hz = u64::from(khz) * 1000;
                let Some(&(_, mv)) =
                    s.vf.iter()
                        .filter(|&&(freq, mv)| u64::from(freq) >= hz && mv != 0)
                        .min_by_key(|&&(freq, _)| freq)
                else {
                    return INVALID;
                };
                if !self.axp.set_dcdc3_mv(mv) {
                    return INVALID;
                }
                s.cpu_khz = Some(khz);
            }
            0x31 => {
                let Some(row) = s.vf.get_mut(arg(m, 0) as usize) else {
                    return INVALID;
                };
                *row = (arg(m, 1), arg(m, 2));
            }
            0x51 => s.nmi_enabled = false,
            0x52 => s.nmi_enabled = true,
            // No per-unit PMU identifier is provisioned. Leave the caller's
            // payload intact. Device type is a separate RSB register read.
            0x53 => return UNAVAILABLE,
            0x54 => s.pmu = std::array::from_fn(|i| arg(m, i)),
            0x60 => s.debug_level = arg(m, 0),
            0x61 => {} // loopback echoes the supplied payload
            0x62 => s.baud = arg(m, 0),
            0x63 => {
                let start = arg(m, 0) as usize;
                let count = arg(m, 1) as usize;
                if count == 0 || count > 9 || start >= s.dram.len() || count > s.dram.len() - start
                {
                    return INVALID;
                }
                for i in 0..count {
                    s.dram[start + i] = arg(m, 2 + i);
                }
            }
            RSB_READ | RSB_WRITE | RSB_BITS => return self.rsb(m, effects),
            _ => return UNSUPPORTED,
        }
        0
    }

    fn rsb(&mut self, m: &mut Message, effects: &mut Effects) -> u8 {
        let desc = arg(m, 0);
        let count = (desc & 0xffff) as usize;
        let width = desc >> 16;
        if arg(m, 1) != AXP_ADDRESS {
            return NO_DEVICE;
        }
        if !(1..=4).contains(&count) || width != 1 || (m[2] == RSB_BITS && arg(m, 8) > 1) {
            return INVALID;
        }
        // AXP22x registers are byte-wide. The register numbers are packed
        // into one word, while each corresponding value has a word of its own.
        for i in 0..count {
            let reg = m[28 + i];
            if m[2] == RSB_READ {
                put(m, 3 + i, self.axp.read(reg).into());
            } else {
                // Allwinner drivers/arisc/interfaces/arisc_rsb.c and
                // include/linux/arisc/arisc.h. The synchronous model does
                // not charge the optional per-register delays in argument 7.
                let data = arg(m, 3 + i) as u8;
                let value = match m[2] {
                    RSB_BITS if arg(m, 8) == 0 => self.axp.read(reg) & !data,
                    RSB_BITS => self.axp.read(reg) | data,
                    _ => data,
                };
                if self.axp.write(reg, value) {
                    effects.power = Some((reg, value.into()));
                    break;
                }
            }
        }
        0
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn start() -> (Arisc, Vec<u8>) {
        let mut a = Arisc::default();
        let mut low = vec![0; LOW_SIZE];
        a.write(RESET, 0x80, &mut low);
        a.write(RESET, 0x81, &mut low);
        assert_eq!(a.read(RESET), Some(0x81));
        assert_eq!(a.read(BOX + 0x148), Some(1));
        assert_eq!(a.read(BOX + 0x188), Some(POOL));
        let m = message(&mut low, POOL).unwrap();
        assert_eq!(&m[..4], &[INITIALIZED, HARD_SYNC, STARTUP, 0]);
        assert_eq!(arg(m, 0), 0xa0);
        // Linux takes ownership, replaces the argument and returns the slot.
        m[0] = 3;
        put(m, 0, 0x4100_0000);
        a.write(BOX + 0x70, 0x10, &mut low);
        a.write(BOX + 0x18c, POOL, &mut low);
        assert_eq!(message(&mut low, POOL).unwrap()[0], 0);
        a.write(BOX + 0x60, 0x11, &mut low);
        assert!(!a.irq());
        (a, low)
    }

    fn send(a: &mut Arisc, low: &mut [u8], offset: u32, op: u8, sync: u8, args: &[u32]) -> Effects {
        let m = message(low, offset).unwrap();
        m[..4].copy_from_slice(&[INITIALIZED, sync, op, 0xff]);
        for (i, &v) in args.iter().enumerate() {
            put(m, i, v);
        }
        let reg = if sync == HARD_SYNC { 0x190 } else { 0x184 };
        assert_eq!(a.read(BOX + reg - 0x80), Some(0));
        let effects = a.write(BOX + reg, offset, low);
        assert_eq!(message(low, offset).unwrap()[0], PROCESSED);
        effects
    }

    fn poll(a: &mut Arisc, low: &mut [u8], op: u8, args: &[u32]) -> u8 {
        send(a, low, POOL, op, HARD_SYNC, args);
        assert_eq!(a.read(BOX + 0x154), Some(1));
        assert_eq!(a.read(BOX + 0x194), Some(POOL));
        assert_eq!(a.read(BOX + 0x154), Some(0));
        assert!(!a.irq());
        message(low, POOL).unwrap()[3]
    }

    #[test]
    fn startup_is_edge_triggered_and_hardware_locks_are_test_and_set() {
        let (mut a, mut low) = start();
        a.write(RESET, 0x81, &mut low);
        assert_eq!(a.read(BOX + 0x148), Some(0));
        a.write(RESET, 0x80, &mut low);
        a.write(RESET, 0x81, &mut low);
        assert!(a.irq());
        assert_eq!(a.read(BOX + 0x148), Some(1));
        for n in [0, 31] {
            let addr = LOCK + 4 * n;
            assert_eq!(a.read(addr), Some(0));
            assert_eq!(a.read(addr), Some(1));
            a.write(addr, 0, &mut low);
            assert_eq!(a.read(addr), Some(0));
        }
    }

    #[test]
    fn soft_sync_read_and_async_completion_keep_context_and_irq_until_drained() {
        let (mut a, mut low) = start();
        let next = POOL + FRAME as u32;
        let m = message(&mut low, POOL).unwrap();
        m[4..20].fill(0xa5);
        send(
            &mut a,
            &mut low,
            POOL,
            RSB_READ,
            1,
            &[0x10001, AXP_ADDRESS, 3],
        );
        send(&mut a, &mut low, next, 0x61, 0, &[123]);
        assert!(a.irq());
        assert_eq!(a.read(BOX + 0x140), Some(2));
        let m = message(&mut low, POOL).unwrap();
        assert_eq!(m[3], 0);
        assert_eq!(&m[4..20], &[0xa5; 16]);
        assert_eq!(arg(m, 3), u32::from(a.axp.read(3)));
        assert_eq!(a.read(BOX + 0x180), Some(POOL));
        a.write(BOX + 0x70, 1, &mut low);
        assert!(a.irq());
        assert_eq!(a.read(BOX + 0x180), Some(next));
        assert_eq!(arg(message(&mut low, next).unwrap(), 0), 123);
        assert!(a.irq());
        a.write(BOX + 0x70, 1, &mut low);
        assert!(!a.irq());
    }

    #[test]
    fn rsb_register_pairs_reach_the_power_path_and_are_read_back_as_words() {
        let (mut a, mut low) = start();
        assert_eq!(a.axp.dldo3_mv(), 0);
        let enabled = u32::from(a.axp.read(0x12) | 0x20);
        let write = [0x10002, AXP_ADDRESS, 0x1217, 26, enabled];
        assert_eq!(poll(&mut a, &mut low, RSB_WRITE, &write), 0);
        assert_ne!(a.axp.dldo3_mv(), 0);
        assert_eq!(
            poll(&mut a, &mut low, RSB_READ, &[0x10002, AXP_ADDRESS, 0x1712]),
            0
        );
        let m = message(&mut low, POOL).unwrap();
        assert_eq!([arg(m, 3), arg(m, 4)], [enabled, 26]);
        assert_eq!(
            poll(&mut a, &mut low, RSB_WRITE, &[0x10001, 0x3a, 0x12, 0]),
            NO_DEVICE
        );
        assert_eq!(
            poll(&mut a, &mut low, RSB_WRITE, &[0x10005, AXP_ADDRESS]),
            INVALID
        );
        assert_ne!(a.axp.dldo3_mv(), 0);
    }

    #[test]
    fn boot_configuration_and_cpu_voltage_use_the_guest_table() {
        let (mut a, mut low) = start();
        assert_eq!(poll(&mut a, &mut low, 0x63, &[23, 1, 123]), 0);
        assert_eq!(a.services.dram[23], 123);
        assert_eq!(poll(&mut a, &mut low, 0x63, &[23, 2, 0, 0]), INVALID);
        assert_eq!(poll(&mut a, &mut low, 0x54, &[7, 8, 9]), 0);
        assert_eq!(a.services.pmu, [7, 8, 9]);
        message(&mut low, POOL).unwrap()[16..20].copy_from_slice(&1u32.to_le_bytes());
        assert_eq!(poll(&mut a, &mut low, 0x20, &[100, 200]), 0);
        message(&mut low, POOL).unwrap()[16..20].fill(0);
        assert_eq!(poll(&mut a, &mut low, 0x20, &[0, 0]), 0);
        assert_eq!(arg(message(&mut low, POOL).unwrap(), 1), 200);
        assert_eq!(poll(&mut a, &mut low, 0x31, &[0, 1_200_000_000, 1240]), 0);
        assert_eq!(poll(&mut a, &mut low, 0x31, &[1, 600_000_000, 1140]), 0);
        for (khz, mv) in [(912_000, 1240), (600_000, 1140)] {
            assert_eq!(poll(&mut a, &mut low, 0x30, &[khz, 1]), 0);
            assert_eq!(a.cpu_khz(), Some(khz));
            assert_eq!(600 + u32::from(a.axp.read(0x23) & 0x3f) * 20, mv);
        }
        // A request without an encodable PLL or matching row cannot
        // partially change the rail while leaving the clock behind.
        for khz in [600_001, 1_296_000] {
            assert_eq!(poll(&mut a, &mut low, 0x30, &[khz, 1]), INVALID);
            assert_eq!(a.cpu_khz(), Some(600_000));
            assert_eq!(a.axp.read(0x23), 27);
        }
    }

    #[test]
    fn only_power_commands_end_the_run_including_masked_rsb_writes() {
        let (mut a, mut low) = start();
        let mut command = |op, args: &[u32]| {
            let effects = send(&mut a, &mut low, POOL, op, HARD_SYNC, args);
            assert_eq!(a.read(BOX + 0x194), Some(POOL));
            assert_eq!(effects.service, None);
            (message(&mut low, POOL).unwrap()[3], effects.power)
        };
        assert_eq!(command(0x20, &[]), (0, None));
        assert_eq!(command(0x19, &[23]), (0, Some((0x19, 0))));
        for mode in 0..=2 {
            assert_eq!(command(0x58, &[mode]), (0, Some((0x58, mode))));
        }
        assert_eq!(command(0x58, &[3]), (INVALID, None));
        for (reg, control, bit) in [(0x31, 0x03, 0x40), (0x32, 0x43, 0x80)] {
            let block = |data| [0x10001, AXP_ADDRESS, reg, data];
            assert_eq!(command(0x81, &block(control)), (0, None));
            let bits = |op| [0x10001, AXP_ADDRESS, reg, bit, 0, 0, 0, 0, op];
            assert_eq!(command(0x82, &bits(2)), (INVALID, None));
            assert_eq!(command(0x82, &bits(0)), (0, None));
            let expected = (0, Some((reg as u8, control | bit)));
            assert_eq!(command(0x82, &bits(1)), expected);
            assert_eq!(command(0x81, &block(control | bit)), expected);
        }
    }

    #[test]
    fn full_mailboxes_drop_newest_report_once_and_recover_in_order() {
        let (mut a, mut low) = start();
        for (sync, queue) in [(1, 0u8), (HARD_SYNC, 5)] {
            let off = u32::from(queue) * 4;
            let frame = |n: u32| POOL + n * FRAME as u32;
            for n in 0..10 {
                let effects = send(&mut a, &mut low, frame(n), 0x61, sync, &[]);
                assert_eq!(effects.overflow, (n == 8).then_some((queue, frame(8))));
                assert_eq!(a.read(BOX + 0x140 + off), Some((n + 1).min(8)));
                assert_eq!(a.read(BOX + 0x100 + off), Some(u32::from(n >= 7)));
            }
            assert_eq!(a.irq(), queue == 0);
            assert_eq!(a.read(BOX + 0x180 + off), Some(frame(0)));
            assert_eq!(a.read(BOX + 0x100 + off), Some(0));
            assert_eq!(
                send(&mut a, &mut low, frame(10), 0x61, sync, &[]),
                Effects::default()
            );
            for n in (1..8).chain([10]) {
                assert_eq!(a.read(BOX + 0x180 + off), Some(frame(n)));
            }
            assert_eq!(a.read(BOX + 0x140 + off), Some(0));
            a.write(BOX + 0x70, 1 << (queue * 2), &mut low);
            assert!(!a.irq());
        }
    }

    #[test]
    fn a_full_mailbox_cannot_hide_a_power_request() {
        let (mut a, mut low) = start();
        for n in 0..8 {
            send(&mut a, &mut low, POOL + 64 * n, 0x61, 1, &[]);
        }
        let off = POOL + 8 * 64;
        let effects = send(
            &mut a,
            &mut low,
            off,
            0x81,
            1,
            &[0x10001, AXP_ADDRESS, 0x32, 0xc3],
        );
        assert_eq!(effects.overflow, Some((0, off)));
        assert_eq!(effects.power, Some((0x32, 0xc3)));
        assert_eq!(message(&mut low, off).unwrap()[3], 0);
        assert_eq!(a.read(BOX + 0x140), Some(8));
        assert!(a.irq());
    }

    #[test]
    fn failure_is_returned_every_time_and_reported_once_per_type() {
        let (mut a, mut low) = start();
        for n in 0..2 {
            for (op, status) in [(0xff, UNSUPPORTED), (0x53, UNAVAILABLE)] {
                let effects = send(&mut a, &mut low, POOL, op, HARD_SYNC, &[]);
                assert_eq!(a.read(BOX + 0x194), Some(POOL));
                assert_eq!(message(&mut low, POOL).unwrap()[3], status);
                assert_eq!(effects.service, (n == 0).then_some((op, status)));
                assert_eq!(effects.power, None);
            }
        }
        assert_eq!(a.reported, [0, 1 << (0x53 - 64), 0, 1 << 63]);
        for bad in [POOL - 64, POOL + 1, 0x14000, u32::MAX] {
            a.write(BOX + 0x190, bad, &mut low);
        }
        assert_eq!(a.read(BOX + 0x154), Some(0));
    }
}
