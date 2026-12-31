// SPDX-License-Identifier: Apache-2.0
//! The names of the ports, buses and timers of a robot's board, for the views
//! that draw it. A board whose wiring is not described has none: a view then
//! names its parts only.
use super::{board_wired, Robot, Role};
use crate::processor::{allwinner_r16, stm32f103};
use std::collections::BTreeMap;

/// Each name under the word the apps ask for it by.
pub(crate) fn board_names(robot: &Robot) -> BTreeMap<&'static str, String> {
    let mut names = BTreeMap::new();
    if !board_wired(robot) || robot.wires.is_empty() {
        return names;
    }
    let mut put = |key, name: Option<String>| {
        if let Some(name) = name {
            names.insert(key, name);
        }
    };
    // `mcu:PB10/TIM2_CH3` is at the pin PB10 and the timer output TIM2_CH3.
    let place = |signal: &str| {
        robot
            .wires
            .get(signal)
            .and_then(|w| w.at.split_once(':'))
            .map(|(_, at)| at)
    };
    let timer = |signal: &str| {
        let output = place(signal)?.rsplit('/').next()?;
        Some(output.split('_').next()?.to_owned())
    };
    let link = place("application_link");
    put("link", link.map(Into::into));
    put("console", place("service_console").map(Into::into));
    put("left_encoder", place("encoder_left").map(Into::into));
    put("right_encoder", place("encoder_right").map(Into::into));
    put("exti", place("encoder_left").map(|_| "EXTI".into()));
    put("gpio", Some("GPIO".into()));
    put("left_motor", timer("wheel_left_pwm"));
    put("right_motor", timer("wheel_right_pwm"));
    put("motor_timer", timer("wheel_left_pwm"));
    put(
        "lamp",
        place("lamp_0")
            .and_then(|at| at.rsplit('/').next())
            .map(|out| out.replace('_', " ")),
    );
    put("lamp_timer", timer("lamp_0"));
    if let Some((_, imu)) = robot.circuits.iter().find(|(_, c)| c.name == "imu") {
        put("imu", imu.places.first().cloned());
        put("imu_maker", (imu.part == "bmi160").then(|| "Bosch".into()));
        // A pin's interrupt line has the pin's number, whatever its port.
        put(
            "ready",
            imu.option("int")
                .ok()
                .and_then(|pin| pin.get(2..))
                .map(|n| format!("EXTI{n}")),
        );
    }
    // What the emulation of the chips knows of them: each answers for the part
    // numbers it stands for.
    let chip = |role| {
        robot
            .processors
            .iter()
            .find(|p| p.role == role)
            .map(|p| p.chip.as_str())
    };
    if let Some(chip) = chip(Role::Motion) {
        names.extend(stm32f103::board_names(chip, link));
    }
    if let Some(chip) = chip(Role::Navigation) {
        names.extend(allwinner_r16::board_names(chip));
    }
    names
}

#[cfg(test)]
mod tests {
    use super::*;

    fn of(id: &str) -> BTreeMap<&'static str, String> {
        board_names(&crate::description::resolve_value(id).unwrap().robot)
    }

    #[test]
    fn a_wired_board_is_named_by_its_description() {
        let s50 = of("roborock_s50");
        let want = [
            ("clock", "72"),
            ("console", "USART1"),
            ("exti", "EXTI"),
            ("gpio", "GPIO"),
            ("imu", "SPI2"),
            ("imu_maker", "Bosch"),
            ("lamp", "TIM2 CH3"),
            ("lamp_timer", "TIM2"),
            ("left_encoder", "PE9"),
            ("left_motor", "TIM3"),
            ("link", "USART2"),
            ("link_dma", "DMA"),
            ("link_rx", "CH6"),
            ("link_tx", "CH7"),
            ("linux_port", "UART0"),
            ("mcu_core", "Cortex-M3"),
            ("mcu_flash_kib", "256"),
            ("mcu_ram_kib", "64"),
            ("motor_timer", "TIM3"),
            ("ready", "EXTI15"),
            ("right_encoder", "PE11"),
            ("right_motor", "TIM3"),
        ];
        assert_eq!(s50, want.map(|(k, v)| (k, v.to_owned())).into());
    }

    #[test]
    fn a_board_without_a_described_wiring_has_no_names() {
        for id in ["xiaomi_mijia_g1_mjstg1", "roborock_s6_pure"] {
            assert!(of(id).is_empty(), "{id}: {:?}", of(id));
        }
    }
}
