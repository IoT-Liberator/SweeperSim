// SPDX-License-Identifier: Apache-2.0
//! The panel lamps: electrical high fractions of the four observed outputs.
//! Never read an advancing timer or infer LED colour or optical brightness.
use crate::{
    processor::{Processor, Value},
    robot_classes::roborock_s50::wiring::pinout::Pinout,
};

pub(crate) fn high_pct(chip: &dyn Processor, pinout: &Pinout) -> [Option<f64>; 4] {
    pinout.lamps.map(|lamp| match chip.get(lamp) {
        Value::Share(share) => Some(100. * share),
        _ => None,
    })
}

/// The compare fraction of the first lamp's timer output, whatever its pin does.
pub(crate) fn first_compare_pct(chip: &dyn Processor, pinout: &Pinout) -> Option<f64> {
    let (base, channel) = pinout.first_lamp_timer;
    let register = |offset: u32| {
        let bytes = chip.read((base + offset).into(), 4).ok()?;
        Some(u32::from_le_bytes(bytes[..].try_into().ok()?))
    };
    let arr = register(0x2c).unwrap_or(0);
    (arr > 0).then(|| {
        let ccr = register(0x30 + 4 * channel).unwrap_or(0);
        (f64::from(ccr) / (f64::from(arr) + 1.0) * 100.0).clamp(0.0, 100.0)
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::processor::stm32f103::F103;

    const APB2: u32 = 0x4002_1018;
    const APB1: u32 = APB2 + 4;
    const TIM2: u32 = 0x4000_0000;
    const TIM8: u32 = 0x4001_3400;
    const PB: u32 = 0x4001_0c00;
    const PC: u32 = 0x4001_1000;

    #[test]
    fn panel_observation_respects_mux_polarity_and_output_gates() {
        let pinout = Pinout::resolve(crate::description::s50()).unwrap();
        let mut chip = F103::default();
        chip.mcu.init();
        let m = &chip.mcu;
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
            assert_eq!(high_pct(&chip, &pinout), want);
        }
        assert_eq!(counts(), before);
        set(TIM8 + 0x44, 0);
        set(TIM2 + 0x20, 0x0130);
        assert_eq!(high_pct(&chip, &pinout), [Some(50.), Some(75.), None, None]);
        set(0x4001_0004, (2 << 24) | (1 << 8));
        assert_eq!(high_pct(&chip, &pinout), [None, Some(75.), None, None]);
        set(0x4001_0004, 3 << 8);
        set(TIM2 + 0x1c, 0x4040);
        assert_eq!(high_pct(&chip, &pinout), [Some(0.), None, None, None]);
        set(TIM2, 0);
        assert_eq!(high_pct(&chip, &pinout), [None; 4]);
    }
}
