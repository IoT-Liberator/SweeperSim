// SPDX-License-Identifier: MIT OR Apache-2.0
//! AXP22x register interface behind the R16's ARISC-managed RSB.
//!
//! Register layout and ADC units follow X-Powers' AXP223 data sheet,
//! sections 9.5, 9.8 and 10 (https://dl.linux-sunxi.org/AXP/AXP223-en.pdf).
//! The board starts after bootloader configuration. Its voltage selectors
//! reproduce the idle regulator readback on one S50, not silicon reset values.
//! Linux owns consumer counts, charger policy and regulator registration.

const OUT2: u8 = 0x12;
const DCDC3: u8 = 0x23;

#[derive(Clone, Debug)]
pub struct Axp22x {
    reg: [u8; 256],
}

impl Default for Axp22x {
    fn default() -> Self {
        let mut reg = [0; 256];

        // Inferred from the S50 power-supply read during cleaning. ACIN is
        // present and usable, VBUS absent. At zero current, latch the direction
        // bit Linux exposes as battery online. Battery present, no active
        // charge, activation, overtemperature or low-power interrupt.
        reg[0x00] = 0xc4;
        reg[0x01] = 0x20;
        // A family ID accepted by U-Boot drivers/power/axp221.c. Exact
        // silicon revision on the measured unit is unknown.
        reg[0x03] = 0x06;

        reg[0x10] = 0xff; // DC5LDO, DCDC1..5 and ALDO1..2 on
        reg[0x12] = 0x18; // DLDO1..2 on, DC1SW, DLDO3..4 and ELDO1..3 off
        reg[0x13] = 0x80; // ALDO3 on
        reg[0x15] = 26; // DLDO1 and DLDO2 at 3.3 V, other D/ELDOs at 0.7 V
        reg[0x16] = 26;
        reg[0x1c] = 4; // DC5LDO at 1.1 V
        reg[0x21..=0x25].copy_from_slice(&[17, 25, 27, 25, 10]); // 3.3, 1.1, 1.14, 1.1, 1.5 V
        reg[0x28..=0x2a].copy_from_slice(&[26, 18, 23]); // ALDO1..3 at 3.3, 2.5, 3.0 V

        // Both GPIO LDOs are disabled. Linux displays their reset selectors
        // as 3.8 V even with the outputs off.
        reg[0x90..=0x93].copy_from_slice(&[7, 31, 7, 31]);

        // AXP223 v1.0 §10.1, pp. 32–34 (linux-sunxi.org/images/e/e5/
        // AXP223_Datasheet_V1.0_en.pdf). Assume the listed control defaults
        // survive the bootloader, except that charging starts disabled. The MCU
        // manages the robot's pack. Gauge, pack ADCs and TS remain zero, as
        // inferred from the reported measurements and Linux's TS fallback.
        reg[0x30..=0x39]
            .copy_from_slice(&[0x60, 0x03, 0x43, 0x46, 0x45, 0x0e, 0x5d, 0x08, 0xa5, 0x1f]);
        reg[0x3c..=0x3d].copy_from_slice(&[0xfc, 0x16]);
        // IRQ enable defaults, §10.1 p. 33. No IRQ status is latched.
        reg[0x40..=0x44].copy_from_slice(&[0xd8, 0xff, 0x03, 0x03, 0x00]);
        let die_adc = 2677 + 300; // Synthetic 30 °C die, 0.1 °C/LSB
        reg[0x56] = (die_adc >> 4) as u8;
        reg[0x57] = (die_adc & 15) as u8;
        // §10.1 pp. 33–34: DCDC mode, ADC enable and timing, thermal
        // control, gauge control and low warning. No S50 register capture.
        reg[0x80] = 0x80;
        reg[0x82] = 0xe0;
        reg[0x84] = 0x32;
        reg[0x8f] = 0x01;
        reg[0xb8] = 0xc0;
        reg[0xe6] = 0xa0;
        Self { reg }
    }
}

impl Axp22x {
    pub fn read(&self, reg: u8) -> u8 {
        self.reg[reg as usize]
    }

    /// The charger and fuel-gauge configuration (including OCV calibration)
    /// is retained for readback. There is no chemistry or timed fault model.
    /// Returns true for a terminal power command (AXP223 v1.0 pp. 41–42).
    /// The software restart bit self-clears. Power-off ends the board run.
    pub fn write(&mut self, reg: u8, value: u8) -> bool {
        let cell = &mut self.reg[reg as usize];
        *cell = match reg {
            0x00..=0x03 | 0x56..=0x59 | 0x78..=0x7d | 0xb9 | 0xbc..=0xbd | 0xe2..=0xe5 => {
                return false
            }
            0x31 => value & !0x40,
            0x48..=0x4c => *cell & !value, // latched interrupt status, W1C
            0x13 => value & 0x80,
            0x15..=0x1b | 0x21 | 0x25 | 0x28..=0x2a | 0x91 | 0x93 => value & 0x1f,
            0x1c => value & 7,
            0x22..=0x24 => value & 0x3f,
            _ => value,
        };
        (reg == 0x31 && value & 0x40 != 0) || (reg == 0x32 && value & 0x80 != 0)
    }

    /// Level of the active-low IRQ output expressed as "asserted". With
    /// constant supplies there are no plug, charge or low-battery edges.
    pub fn irq(&self) -> bool {
        (0..5).any(|i| self.reg[0x40 + i] & self.reg[0x48 + i] != 0)
    }

    pub fn dldo3_powered(&self) -> bool {
        self.dldo3_mv() != 0
    }

    /// Physical output in mV. A disabled selector is still visible over RSB.
    pub fn dldo3_mv(&self) -> u32 {
        self.dldo_mv(2)
    }

    /// DLDO1 through DLDO4 in rail order (AXP223 v1.0 pp. 35–37).
    pub fn dldo_outputs_mv(&self) -> [u32; 4] {
        [0, 1, 2, 3].map(|index| self.dldo_mv(index))
    }

    fn dldo_mv(&self, index: u8) -> u32 {
        if self.read(OUT2) & (1 << (3 + index)) != 0 {
            700 + u32::from(self.read(0x15 + index).min(26)) * 100
        } else {
            0
        }
    }

    /// ARISC DVFS requests use mV. Select the lowest available setting
    /// satisfying the request, in the same bank read by Linux over RSB.
    pub fn set_dcdc3_mv(&mut self, mv: u32) -> bool {
        if !(600..=1860).contains(&mv) {
            return false;
        }
        self.write(DCDC3, (mv - 600).div_ceil(20) as u8);
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn idle_regulator_readback() {
        let p = Axp22x::default();
        // Ordered as Linux's 20 PMIC regulators, excluding regulator.0 (dummy).
        // Each tuple is (enabled, selector voltage in mV). The kernel uses
        // input-status bit 0 for RTC and a zero-width selector for DC1SW.
        let on = |reg: u8, bit: u8| p.read(reg) & (1u8 << bit) != 0;
        let mv = |reg, min, step| min + step * u32::from(p.read(reg));
        let rails = [
            (on(0x10, 1), mv(0x21, 1600, 100)),
            (on(0x10, 2), mv(0x22, 600, 20)),
            (on(0x10, 3), mv(0x23, 600, 20)),
            (on(0x10, 4), mv(0x24, 600, 20)),
            (on(0x10, 5), mv(0x25, 1000, 50)),
            (on(0x00, 0), 3000),
            (on(0x10, 6), mv(0x28, 700, 100)),
            (on(0x10, 7), mv(0x29, 700, 100)),
            (on(0x13, 7), mv(0x2a, 700, 100)),
            (on(0x12, 3), mv(0x15, 700, 100)),
            (on(0x12, 4), mv(0x16, 700, 100)),
            (on(0x12, 5), mv(0x17, 700, 100)),
            (on(0x12, 6), mv(0x18, 700, 100)),
            (on(0x12, 0), mv(0x19, 700, 100)),
            (on(0x12, 1), mv(0x1a, 700, 100)),
            (on(0x12, 2), mv(0x1b, 700, 100)),
            (on(0x10, 0), mv(0x1c, 700, 100)),
            (p.read(0x90) & 7 == 3, mv(0x91, 700, 100)),
            (p.read(0x92) & 7 == 3, mv(0x93, 700, 100)),
            (on(0x12, 7), 700),
        ];
        assert_eq!(
            rails.map(|(enabled, _)| enabled),
            [
                true, true, true, true, true, false, true, true, true, true, true, false, false,
                false, false, false, true, false, false, false,
            ]
        );
        assert_eq!(
            rails.map(|(_, voltage)| voltage),
            [
                3300, 1100, 1140, 1100, 1500, 3000, 3300, 2500, 3000, 3300, 3300, 700, 700, 700,
                700, 700, 1100, 3800, 3800, 700,
            ]
        );
    }

    #[test]
    fn shutdown_and_software_restart_are_distinct_from_control_writes() {
        let mut p = Axp22x::default();
        assert!(!p.write(0x31, 0x83));
        assert!(!p.write(0x32, 0x43));
        assert!(p.write(0x31, 0x43));
        assert_eq!(p.read(0x31), 0x03);
        assert!(p.write(0x32, 0xc3));
    }

    #[test]
    fn dldo_trace_readback_keeps_rail_order_and_zeroes_disabled_outputs() {
        let mut p = Axp22x::default();
        assert_eq!(p.dldo_outputs_mv(), [3300, 3300, 0, 0]);
        for i in 0..4 {
            p.write(0x15 + i, 8 + i);
        }
        p.write(0x12, 0x78);
        assert_eq!(p.dldo_outputs_mv(), [1500, 1600, 1700, 1800]);
        p.write(0x12, 0x48);
        assert_eq!(p.dldo_outputs_mv(), [1500, 0, 0, 1800]);
        assert_eq!(p.dldo3_mv(), 0);
    }

    #[test]
    fn dldo3_voltage_and_output_switch_are_independent() {
        let mut p = Axp22x::default();
        p.write(0x17, 26);
        assert_eq!(p.dldo3_mv(), 0);
        p.write(0x12, p.read(0x12) | 0x20);
        assert_eq!(p.dldo3_mv(), 3300);
        p.write(0x17, 0xe0 | 11);
        assert_eq!(p.read(0x17), 11);
        assert_eq!(p.dldo3_mv(), 1800);
        p.write(0x12, p.read(0x12) & !0x20);
        assert!(!p.dldo3_powered());
        assert_eq!(p.read(0x12), 0x18);
        assert_eq!(p.read(0x17), 11);
    }

    #[test]
    fn dvfs_uses_the_dcdc3_voltage_selector() {
        let mut p = Axp22x::default();
        for (requested, selector) in [(1240, 32), (1360, 38), (1130, 27)] {
            assert!(p.set_dcdc3_mv(requested));
            assert_eq!(p.read(0x23), selector);
        }
        assert!(!p.set_dcdc3_mv(1861));
        assert_eq!(p.read(0x23), 27);
    }

    #[test]
    fn status_adc_and_type_are_read_only_charger_config_is_not() {
        let mut p = Axp22x::default();
        for (reg, expected) in [(0, 0xc4), (1, 0x20), (3, 6), (0x78, 0), (0xb9, 0)] {
            p.write(reg, 0xff);
            assert_eq!(p.read(reg), expected);
        }
        assert_eq!(u16::from(p.read(0x56)) * 16 + u16::from(p.read(0x57)), 2977);
        p.write(0x33, 0x48);
        assert_eq!(p.read(0x33), 0x48);
        assert!(!p.irq());
    }

    #[test]
    fn irq_mask_and_write_one_to_clear_are_separate() {
        let mut p = Axp22x::default();
        p.write(0x40, 0);
        p.reg[0x48] = 0x60; // two synthetic events
        assert!(!p.irq());
        p.write(0x40, 0x40);
        assert!(p.irq());
        p.write(0x48, 0x40);
        assert!(!p.irq());
        assert_eq!(p.read(0x48), 0x20);
        p.write(0x48, 0xff);
        assert_eq!(p.read(0x48), 0);
    }
}
