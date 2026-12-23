// SPDX-License-Identifier: Apache-2.0
//! The panel lamps: electrical high fractions of the four observed outputs.
//! Never read an advancing timer or infer LED colour or optical brightness.
use s50_stm32::Mcu;

const TIM2: u32 = 0x4000_0000;
const TIM8: u32 = 0x4001_3400;
const PB: u32 = 0x4001_0c00;
const PC: u32 = 0x4001_1000;
const APB2: u32 = 0x4002_1018;
const APB1: u32 = APB2 + 4;

pub(crate) fn high_pct(m: &Mcu) -> [Option<f64>; 4] {
    let apb2 = m.periph_peek(APB2).unwrap_or_default();
    let apb1 = m.periph_peek(APB1).unwrap_or_default();
    // Slot order. Timer channels are zero-based in tim_chan_pin.
    [(0x1a, 2), (0x13, 1), (0x27, 1), (0x1b, 3)].map(|(pin, ch)| {
        let (port, gpio_clock, timer, number, enabled) = if pin == 0x27 {
            (PC, 1 << 4, TIM8, 8, apb2 & (1 << 13) != 0)
        } else {
            (PB, 1 << 3, TIM2, 2, apb1 & 1 != 0)
        };
        if apb2 & gpio_clock == 0 || (pin == 0x13 && !matches!(m.sys().p.afio_swj_cfg(), 2 | 4)) {
            return None;
        }
        let bit = pin as u32 & 15;
        let config = (m.periph_peek(port + 4 * (bit / 8))? >> (4 * (bit % 8))) & 15;
        if config & 3 == 0 {
            return None; // input
        }
        if config >> 2 == 0 {
            // Includes the loader's PB10 blink and a forced GPIO state.
            return Some(if m.periph_peek(port + 12)? & (1 << bit) != 0 {
                100.
            } else {
                0.
            });
        }
        if config >> 2 != 2 || !enabled || m.tim_chan_pin(number, ch) != pin {
            return None;
        }
        if timer == TIM8 && m.periph_peek(TIM8 + 0x44)? & (1 << 15) == 0 {
            return None; // main output gate
        }
        pwm(m, timer, u32::from(ch))
    })
}

fn pwm(m: &Mcu, base: u32, ch: u32) -> Option<f64> {
    let cr1 = m.periph_peek(base)?;
    let ccer = m.periph_peek(base + 0x20)? >> (ch * 4);
    let channel = m.periph_peek(base + 0x18 + (ch / 2) * 4)? >> (ch % 2 * 8);
    if cr1 & 1 == 0 || ccer & 1 == 0 || channel & 3 != 0 {
        return None;
    }
    let mode = (channel >> 4) & 7;
    let active = match mode {
        4 => 0.,
        5 => 1.,
        6 | 7 if cr1 & 0x70 == 0 => {
            // observed edge-aligned up-counting
            let arr = m.periph_peek(base + 0x2c)?;
            if arr == 0 {
                return None;
            }
            let ccr = m.periph_peek(base + 0x34 + 4 * ch)?;
            let duty = (f64::from(ccr) / (f64::from(arr) + 1.)).min(1.);
            if mode == 6 {
                duty
            } else {
                1. - duty
            }
        }
        _ => return None,
    };
    Some(100. * if ccer & 2 == 0 { active } else { 1. - active })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn panel_observation_respects_mux_polarity_and_output_gates() {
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
            assert_eq!(high_pct(&m), want);
        }
        assert_eq!(counts(), before);
        set(TIM8 + 0x44, 0);
        set(TIM2 + 0x20, 0x0130);
        assert_eq!(high_pct(&m), [Some(50.), Some(75.), None, None]);
        set(0x4001_0004, (2 << 24) | (1 << 8));
        assert_eq!(high_pct(&m), [None, Some(75.), None, None]);
        set(0x4001_0004, 3 << 8);
        set(TIM2 + 0x1c, 0x4040);
        assert_eq!(high_pct(&m), [Some(0.), None, None, None]);
        set(TIM2, 0);
        assert_eq!(high_pct(&m), [None; 4]);
    }
}
