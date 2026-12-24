// SPDX-License-Identifier: Apache-2.0
//! The panel lamps: electrical high fractions of the four observed outputs.
//! Never read an advancing timer or infer LED colour or optical brightness.
use crate::s50_wiring::pinout::{Pinout, TimerOut};
use s50_stm32::Mcu;

const APB2: u32 = 0x4002_1018;
const APB1: u32 = APB2 + 4;

pub(crate) fn high_pct(m: &Mcu, pinout: &Pinout) -> [Option<f64>; 4] {
    let apb2 = m.periph_peek(APB2).unwrap_or_default();
    let apb1 = m.periph_peek(APB1).unwrap_or_default();
    pinout.lamps.map(|(at, out)| {
        // TIM8 is the advanced timer of APB2; the others are on APB1.
        let advanced = out.timer == 8;
        let enabled = if advanced { apb2 & (1 << 13) != 0 } else { apb1 & (1 << (out.timer - 2)) != 0 };
        // PB3 is a JTAG pin until the debug port is remapped.
        let jtag = (at.port, at.pin) == (1, 3);
        if apb2 & (1 << (2 + at.port)) == 0 || (jtag && !matches!(m.sys().p.afio_swj_cfg(), 2 | 4)) {
            return None;
        }
        let bit = at.pin;
        let config = (m.periph_peek(at.register(4 * (bit / 8)))? >> (4 * (bit % 8))) & 15;
        if config & 3 == 0 {
            return None; // input
        }
        if config >> 2 == 0 {
            // Includes the loader's blink and a forced GPIO state.
            return Some(if m.periph_peek(at.register(0x0c))? & (1 << bit) != 0 {
                100.
            } else {
                0.
            });
        }
        if config >> 2 != 2 || !enabled || !out.reaches(m, at) {
            return None;
        }
        if advanced && out.register(m, 0x44) & (1 << 15) == 0 {
            return None; // main output gate
        }
        high_share(m, out).map(|share| 100. * share)
    })
}

/// The compare share of the first lamp's timer output, whatever its pin does.
pub(crate) fn first_compare_pct(m: &Mcu, pinout: &Pinout) -> Option<f64> {
    let out = pinout.lamps[0].1;
    (out.register(m, 0x2c) > 0).then(|| out.compare_share(m) * 100.0)
}

/// The share of a period in which an output compare channel commands high.
fn high_share(m: &Mcu, out: TimerOut) -> Option<f64> {
    let mode = out.mode(m);
    if !out.enabled(m) || mode & 3 != 0 {
        return None;
    }
    let edge_aligned_up = out.register(m, 0) & 0x70 == 0;
    let active = match (mode >> 4) & 7 {
        4 => 0.,
        5 => 1.,
        pwm @ (6 | 7) if edge_aligned_up => {
            if out.register(m, 0x2c) == 0 {
                return None;
            }
            if pwm == 6 {
                out.compare_share(m)
            } else {
                1. - out.compare_share(m)
            }
        }
        _ => return None,
    };
    Some(if out.inverted(m) { 1. - active } else { active })
}

#[cfg(test)]
mod tests {
    use super::*;

    const TIM2: u32 = 0x4000_0000;
    const TIM8: u32 = 0x4001_3400;
    const PB: u32 = 0x4001_0c00;
    const PC: u32 = 0x4001_1000;

    #[test]
    fn panel_observation_respects_mux_polarity_and_output_gates() {
        let pinout = Pinout::resolve(crate::robot::s50()).unwrap();
        let mut m = Mcu::default();
        m.init();
        let set = |a, v| m.periph_write(a, 4, v);
        set(APB2, 0x2019); // AFIO, PB, PC, TIM8
        set(APB1, 1);
        set(0x4001_0004, (2 << 24) | (3 << 8));
        set(PB, 0x4444_b444);
        set(PB + 4, 0x4444_bb44);
        set(PC, 0xb444_4444);
        for timer in [TIM2, TIM8] {
            set(timer + 0x2c, 99);
            set(timer + 0x18, 0x6000);
            set(timer + 0x38, 25);
            set(timer + 0x20, 0x10);
            set(timer, 1);
        }
        set(TIM2 + 0x1c, 0x7060);
        set(TIM2 + 0x3c, 50);
        set(TIM2 + 0x40, 100);
        set(TIM2 + 0x20, 0x1130);
        set(TIM8 + 0x44, 1 << 15);
        let want = [Some(50.), Some(75.), Some(25.), Some(0.)];
        let counts = || [TIM2, TIM8].map(|t| m.periph_peek(t + 0x24));
        let before = counts();
        for _ in 0..50 {
            assert_eq!(high_pct(&m, &pinout), want);
        }
        assert_eq!(counts(), before);
        set(TIM8 + 0x44, 0);
        set(TIM2 + 0x20, 0x0130);
        assert_eq!(high_pct(&m, &pinout), [Some(50.), Some(75.), None, None]);
        set(0x4001_0004, (2 << 24) | (1 << 8));
        assert_eq!(high_pct(&m, &pinout), [None, Some(75.), None, None]);
        set(0x4001_0004, 3 << 8);
        set(TIM2 + 0x1c, 0x4040);
        assert_eq!(high_pct(&m, &pinout), [Some(0.), None, None, None]);
        set(TIM2, 0);
        assert_eq!(high_pct(&m, &pinout), [None; 4]);
    }
}
