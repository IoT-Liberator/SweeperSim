// SPDX-License-Identifier: Apache-2.0
//! What the STM32F103 puts on its pins, decoded from its GPIO, timer and
//! clock registers without touching them.

use super::place::{Pin, TimerOut};
use crate::processor::Value;
use cortexsim_core::Mcu;

const APB2: u32 = 0x4002_1018;
const APB1: u32 = APB2 + 4;

/// Look into the register block at `address`, found once, without touching it.
/// [`Mcu::periph_peek`] searches the whole map for every register.
fn block<T>(mcu: &Mcu, address: u32, look: impl FnOnce(&dyn Fn(u32) -> u32) -> T) -> Option<T> {
    let bus = mcu.sys().p.bus.try_borrow().ok()?;
    let slot = bus.get(address)?;
    let peripheral = slot.peripheral.try_borrow().ok()?;
    let at = address - slot.start;
    Some(look(&|offset| peripheral.peek(at + offset).unwrap_or_default()))
}

pub(super) fn peek(mcu: &Mcu, address: u32) -> u32 {
    block(mcu, address, |register| register(0)).unwrap_or_default()
}

/// The four configuration bits of a pin.
fn config(mcu: &Mcu, at: Pin) -> u32 {
    (peek(mcu, at.register(4 * (at.pin / 8))) >> (4 * (at.pin % 8))) & 15
}

fn latch(mcu: &Mcu, at: Pin) -> bool {
    peek(mcu, at.register(0x0c)) & (1 << at.pin) != 0
}

fn routed(mcu: &Mcu, out: TimerOut, at: Pin) -> bool {
    mcu.tim_chan_pin(out.timer, out.channel as u8 - 1) == (at.port << 4 | at.pin) as i32
}

/// The level on a pin now. An output drives it, from a timer when it has the
/// alternate function; on an input what the board puts there wins over the
/// pull that the output register selects.
pub(super) fn level(mcu: &Mcu, at: Pin) -> Value {
    let mut gpio = mcu.sys().p.gpio.borrow_mut();
    if let Some(latched) = gpio.output_level([at.port, at.pin]) {
        drop(gpio);
        // Alternate function, push-pull.
        return Value::Level(match config(mcu, at) {
            9..=11 => TimerOut::reaching(at).any(|out| high(mcu, out, at)),
            _ => latched,
        });
    }
    if let Some(code) = gpio.analog_pin_value(at.port as u8, at.pin as u8) {
        return Value::Share(f64::from(code) / 4096.);
    }
    let driven = gpio.read_pin_option(mcu.sys(), at.port as u8, at.pin as u8);
    drop(gpio);
    Value::Level(driven.unwrap_or_else(|| latch(mcu, at)))
}

/// Whether a timer output in PWM1 mode holds its pin high at this instant.
fn high(mcu: &Mcu, out: TimerOut, at: Pin) -> bool {
    let timer = |offset| peek(mcu, out.base() + offset);
    let channel = out.channel - 1;
    let enable = timer(0x20) >> (4 * channel);
    let mode = (timer(0x18 + channel / 2 * 4) >> (channel % 2 * 8)) & 0x73;
    if !routed(mcu, out, at) || timer(0x00) & 1 == 0 || enable & 1 == 0 || mode != 0x60 {
        return false;
    }
    (timer(0x24) < timer(0x34 + 4 * channel)) ^ (enable & 2 != 0)
}

/// The PWM fraction of a timer output; open while its timer is stopped or the
/// channel disconnected, which supplies no power.
pub(super) fn duty(mcu: &Mcu, out: TimerOut) -> Value {
    block(mcu, out.base(), |timer| {
        if timer(0) & 1 == 0 || timer(0x20) & (1 << (4 * (out.channel - 1))) == 0 {
            return Value::Open;
        }
        let period = f64::from(timer(0x2c)) + 1.0;
        Value::Share((f64::from(timer(0x30 + 4 * out.channel)) / period).min(1.0))
    })
    .unwrap_or(Value::Open)
}

/// The share of time the pin is high as it is configured, by GPIO or by the
/// timer output; open when neither drives it.
pub(super) fn mean(mcu: &Mcu, at: Pin, out: TimerOut) -> Value {
    mean_share(mcu, at, out).map_or(Value::Open, Value::Share)
}

fn mean_share(m: &Mcu, at: Pin, out: TimerOut) -> Option<f64> {
    // TIM8 is the advanced timer of APB2; the others are on APB1.
    let advanced = out.timer == 8;
    let enabled = if advanced { peek(m, APB2) & (1 << 13) != 0 } else { peek(m, APB1) & (1 << (out.timer - 2)) != 0 };
    // PB3 is a JTAG pin until the debug port is remapped.
    let jtag = (at.port, at.pin) == (1, 3);
    if peek(m, APB2) & (1 << (2 + at.port)) == 0 || (jtag && !matches!(m.sys().p.afio_swj_cfg(), 2 | 4)) {
        return None;
    }
    let bit = at.pin;
    let config = (peek(m, at.register(4 * (bit / 8))) >> (4 * (bit % 8))) & 15;
    if config & 3 == 0 {
        return None; // input
    }
    if config >> 2 == 0 {
        // Includes a loader's blink and a forced GPIO state.
        return Some(if peek(m, at.register(0x0c)) & (1 << bit) != 0 { 1. } else { 0. });
    }
    if config >> 2 != 2 || !enabled || !routed(m, out, at) {
        return None;
    }
    if advanced && peek(m, out.base() + 0x44) & (1 << 15) == 0 {
        return None; // main output gate
    }
    pwm(m, out.base(), out.channel - 1)
}

fn pwm(m: &Mcu, base: u32, ch: u32) -> Option<f64> {
    let cr1 = peek(m, base);
    let ccer = peek(m, base + 0x20) >> (ch * 4);
    let channel = peek(m, base + 0x18 + (ch / 2) * 4) >> (ch % 2 * 8);
    if cr1 & 1 == 0 || ccer & 1 == 0 || channel & 3 != 0 {
        return None;
    }
    let mode = (channel >> 4) & 7;
    let active = match mode {
        4 => 0.,
        5 => 1.,
        6 | 7 if cr1 & 0x70 == 0 => {
            // observed edge-aligned up-counting
            let arr = peek(m, base + 0x2c);
            if arr == 0 {
                return None;
            }
            let ccr = peek(m, base + 0x34 + 4 * ch);
            let duty = (f64::from(ccr) / (f64::from(arr) + 1.)).min(1.);
            if mode == 6 {
                duty
            } else {
                1. - duty
            }
        }
        _ => return None,
    };
    Some(if ccer & 2 == 0 { active } else { 1. - active })
}
