// SPDX-License-Identifier: Apache-2.0
//! The serial and SPI registers an MCU alone is read by.

use crate::{processor::stm32f103::serial_base, McuHalf};

/// SR, BRR and CR1 to CR3 of the service console's and the link's serial
/// ports, then SR, CR1 and CR2 of the IMU's SPI: each by name, with its value
/// while the chip is loaded and can be read without changing it.
pub(crate) fn peripheral_words(bench: &McuHalf, loaded: bool) -> Vec<(String, Option<u32>)> {
    const SERIAL: [(&str, u32); 5] = [("sr", 0), ("brr", 8), ("cr1", 12), ("cr2", 16), ("cr3", 20)];
    const SPI: [(&str, u32); 3] = [("sr", 8), ("cr1", 0), ("cr2", 4)];
    let port = |number| (format!("usart{number}"), serial_base(number), &SERIAL[..]);
    [
        port(bench.pinout.service_console.number),
        port(bench.pinout.application_link.number),
        ("spi2".into(), 0x4000_3800, &SPI[..]),
    ]
    .into_iter()
    .flat_map(|(name, base, registers)| {
        registers.iter().map(move |&(register, offset)| {
            let value = loaded
                .then(|| bench.chip.mcu.periph_peek(base + offset))
                .flatten();
            (format!("{name}.{register}"), value)
        })
    })
    .collect()
}
