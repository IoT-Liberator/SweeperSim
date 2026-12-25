// SPDX-License-Identifier: Apache-2.0
//! The MCU alone as a line of JSON: the text an app reads at each sample, pause
//! and input, and the serial and SPI registers it names.

use crate::{processor::stm32f103::serial_base, McuHalf};
use std::fmt::Write as _;

pub(crate) fn quoted(value: &str, out: &mut String) {
    out.push('"');
    for c in value.chars() {
        match c {
            '"' | '\\' => {
                out.push('\\');
                out.push(c);
            }
            c if c.is_control() => write!(out, "\\u{:04x}", c as u32).unwrap(),
            _ => out.push(c),
        }
    }
    out.push('"');
}

/// SR, BRR and CR1 to CR3 of the service console's and the link's serial
/// ports, then SR, CR1 and CR2 of the IMU's SPI: each by name, with its value
/// while the chip is loaded and can be read without changing it.
pub(crate) fn peripheral_words(bench: &McuHalf, loaded: bool) -> Vec<(String, Option<u32>)> {
    const SERIAL: [(&str, u32); 5] = [("sr", 0), ("brr", 8), ("cr1", 12), ("cr2", 16), ("cr3", 20)];
    const SPI: [(&str, u32); 3] = [("sr", 8), ("cr1", 0), ("cr2", 4)];
    let port = |number| (format!("usart{number}"), serial_base(number), &SERIAL[..]);
    [port(bench.pinout.service_console.number), port(bench.pinout.application_link.number), ("spi2".into(), 0x4000_3800, &SPI[..])]
        .into_iter()
        .flat_map(|(name, base, registers)| {
            registers.iter().map(move |&(register, offset)| {
                let value = loaded.then(|| bench.chip.mcu.periph_peek(base + offset)).flatten();
                (format!("{name}.{register}"), value)
            })
        })
        .collect()
}

pub(crate) fn snapshot(
    bench: &McuHalf,
    loaded: bool,
    error: Option<&str>,
    worker_snapshot: Option<&crate::physics::Snapshot>,
    out: &mut String,
) {
    let (regs, vtor, hclk, data) = if loaded {
        (
            bench.chip.mcu.live_regs(),
            bench.chip.mcu.periph_read(0xe000_ed08, 4),
            bench.chip.mcu.rcc_clocks_hz()[1],
            bench.imu_data_bytes(),
        )
    } else {
        (vec![0; 23], 0, 0, 0)
    };
    let edges = bench.imu_edges();
    out.clear();
    write!(out, "{{\"ticks\":{},\"regs\":[", bench.ticks).unwrap();
    for (i, reg) in regs.iter().enumerate() {
        if i > 0 {
            out.push(',');
        }
        write!(out, "{reg}").unwrap();
    }
    out.push_str("],\"peripherals\":[");
    for (i, (_, value)) in peripheral_words(bench, loaded).into_iter().enumerate() {
        if i > 0 {
            out.push(',');
        }
        match value {
            Some(value) => write!(out, "{value}").unwrap(),
            None => out.push_str("null"),
        }
    }
    // The first lamp's compare value. Only valid when the board is loaded.
    let led_pwm_pct = loaded.then(|| crate::s50_wiring::lamps::first_compare_pct(&bench.chip, &bench.pinout)).flatten();
    write!(out, "],\"vtor\":{vtor},\"hclk\":{hclk},\"ready\":{},\"version\":{},\"replies\":{},\"dataBytes\":{data},\"edges\":{},",
        bench.ready.is_some(), bench.version, bench.replies, edges).unwrap();
    match led_pwm_pct {
        Some(pct) => write!(out, "\"ledPwmPct\":{pct:.1},").unwrap(),
        None => out.push_str("\"ledPwmPct\":null,"),
    }
    let panel = if loaded { crate::s50_wiring::lamps::high_pct(&bench.chip, &bench.pinout) } else { [None; 4] };
    out.push_str("\"panelHighPct\":[");
    for (i, pct) in panel.into_iter().enumerate() {
        if i > 0 { out.push(','); }
        match pct {
            Some(pct) => write!(out, "{pct:.1}").unwrap(),
            None => out.push_str("null"),
        }
    }
    write!(out, "],\"serviceInactiveRX\":{},\"events\":[", bench.service.inactive).unwrap();
    for (i, [tick, channel, a, b]) in bench.events.iter().enumerate() {
        if i > 0 {
            out.push(',');
        }
        write!(out, "[{tick},{channel},{a},{b}]").unwrap();
    }
    out.push(']');
    if !bench.resets.is_empty() || bench.rx_inactive != 0 {
        write!(out, r#","inactiveRX":{},"resets":["#, bench.rx_inactive).unwrap();
        for (i, (tick, cause)) in bench.resets.iter().enumerate() {
            if i != 0 {
                out.push(',');
            }
            write!(out, r#"[{tick},"{cause}"]"#).unwrap();
        }
        out.push(']');
    }
    if let Some(m) = &bench.motion {
        m.describe(&bench.world, out);
        m.inputs.describe(&bench.robot.cliff, out);
        if let (true, Some(snap)) = (bench.world.has_room(), worker_snapshot) {
            out.push_str(&snap.lidar_json);
            write!(out, ",\"contact\":{}", snap.contact).unwrap();
        }
    }
    out.push_str(",\"error\":");
    if let Some(message) = error {
        quoted(message, out);
    } else {
        out.push_str("null");
    }
    // ldsBumper: the spring-suspended top-turret contact.
    // Compression and the timed command are independent sources.
    write!(
        out,
        ",\"ldsBumper\":{{\"pressed\":{},\"count\":{},\"releaseAt\":{}}}",
        bench.world.switches.cap(),
        bench.world.switches.count,
        bench.world.switches.release_at.map_or_else(|| "null".to_string(), |t| t.to_string()),
    )
    .unwrap();
    // button: panel key summary (KeyA Start, KeyB Home, KeyC Spot).
    // "button PER_MS" and "key A|B|C PER_MS" drive momentary presses.
    write!(
        out,
        ",\"button\":{{\"anyPressed\":{},\"keyCount\":{},\"lastKey\":{}}}",
        bench.world.switches.any_key_pressed(),
        bench.world.switches.key_count,
        bench.world.switches.last_key.map_or("null".to_string(), |n| format!("\"{}\"", n)),
    )
    .unwrap();
    out.push_str("}\n");
}
