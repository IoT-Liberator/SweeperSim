// SPDX-License-Identifier: MIT OR Apache-2.0
//! Each peripheral through its registers at the real addresses, in the order
//! the mainline driver touches them.

use rockchip_rk3308::{I2cDevice, Pin, Pwm, Rk3308, SpiDevice};
use std::sync::{Arc, Mutex};

const GRF: u64 = 0xff00_0000;
const CRU: u64 = 0xff50_0000;
const I2C0: u64 = 0xff04_0000;
const UART2: u64 = 0xff0c_0000;
const SPI1: u64 = 0xff13_0000;
const PWM4: u64 = 0xff17_0000;
const SARADC: u64 = 0xff1e_0000;
const GPIO0: u64 = 0xff22_0000;

fn get(c: &mut Rk3308, at: u64) -> u32 {
    c.read(at, 4)
        .unwrap_or_else(|| panic!("nothing at {at:#x}"))
}

fn set(c: &mut Rk3308, at: u64, value: u32) {
    assert!(c.write(at, 4, value), "nothing at {at:#x}");
}

/// A write to a register whose upper half masks the lower.
fn masked(c: &mut Rk3308, at: u64, mask: u32, value: u32) {
    set(c, at, mask << 16 | value);
}

fn run_to_next(c: &mut Rk3308) {
    let at = c.next_event().expect("an event is due");
    c.advance(at);
}

#[test]
fn plls_lock_and_registers_take_only_masked_bits() {
    let c = &mut Rk3308::new();
    for pll in [0x00, 0x20, 0x40, 0x60] {
        assert_ne!(get(c, CRU + pll + 4) & 1 << 10, 0, "PLL at {pll:#x}");
        // Powered down, it does not lock.
        masked(c, CRU + pll + 4, 1 << 13, 1 << 13);
        assert_eq!(get(c, CRU + pll + 4) & 1 << 10, 0);
    }
    masked(c, CRU + 0x100, 0x00ff, 0x0012);
    masked(c, CRU + 0x100, 0x000f, 0x0005);
    assert_eq!(get(c, CRU + 0x100), 0x0015);
    assert_eq!(c.read(0xff30_0000, 4), None, "an unmodelled block is named");
}

#[test]
fn a_pin_follows_gpio_only_while_muxed_to_it() {
    let c = &mut Rk3308::new();
    let pin = Pin::new(0, 'A', 5);
    assert_eq!(c.pin(pin), None, "an input drives nothing");
    set(c, GPIO0 + 0x04, 1 << 5);
    set(c, GPIO0, 1 << 5);
    assert_eq!(c.pin(pin), Some(true));
    assert_ne!(get(c, GPIO0 + 0x50) & 1 << 5, 0);
    // GPIO0A5 to function 1.
    masked(c, GRF, 3 << 10, 1 << 10);
    assert_eq!(c.pin_function(pin), 1);
    assert_eq!(c.pin(pin), None);
    // A recalculated field: GPIO1B6 sits at 0x28, bits 15:12.
    masked(c, GRF + 0x28, 0xf << 12, 2 << 12);
    assert_eq!(c.pin_function(Pin::new(1, 'B', 6)), 2);
}

#[test]
fn an_input_reads_its_pull_and_then_whoever_drives_it() {
    let c = &mut Rk3308::new();
    let bit = 1 << 9; // GPIO0B1
    let pin = Pin::new(0, 'B', 1);
    assert_eq!(get(c, GPIO0 + 0x50) & bit, 0);
    // Pull-up: bank 0, group B, two bits per pin.
    masked(c, GRF + 0xa4, 3 << 2, 1 << 2);
    assert_ne!(get(c, GPIO0 + 0x50) & bit, 0);
    c.drive(pin, Some(false));
    assert_eq!(get(c, GPIO0 + 0x50) & bit, 0);
    assert_eq!(get(c, GPIO0 + 0x78), 0, "the first GPIO version");
}

#[test]
fn gpio_interrupts_by_edge_and_by_level() {
    let c = &mut Rk3308::new();
    let pin = Pin::new(0, 'A', 2);
    let bit = 1 << 2;
    c.drive(pin, Some(false));
    set(c, GPIO0 + 0x38, bit); // edge
    set(c, GPIO0 + 0x3c, bit); // rising
    set(c, GPIO0 + 0x30, bit);
    assert!(!c.irq(40));
    c.drive(pin, Some(true));
    c.drive(pin, Some(false));
    assert!(c.irq(40), "the edge is latched");
    assert_eq!(get(c, GPIO0 + 0x40), bit);
    set(c, GPIO0 + 0x34, bit);
    assert!(!c.irq(40), "masked");
    set(c, GPIO0 + 0x34, 0);
    set(c, GPIO0 + 0x4c, bit);
    assert!(!c.irq(40));
    set(c, GPIO0 + 0x38, 0); // level
    set(c, GPIO0 + 0x3c, 0); // low
    assert!(c.irq(40));
    c.drive(pin, Some(true));
    assert!(!c.irq(40));
}

#[test]
fn a_uart_sends_receives_and_interrupts_as_a_16550() {
    let c = &mut Rk3308::new();
    let reg = |n: u64| UART2 + n * 4;
    // What the DesignWare driver asks before it fixes the port type.
    assert_ne!(get(c, UART2 + 0xf4) & 0x00ff_0000, 0, "FIFOs");
    set(c, reg(3), 0x80);
    set(c, reg(0), 13);
    set(c, reg(1), 0);
    set(c, reg(3), 0x03);
    set(c, reg(2), 0x07);
    set(c, reg(0), u32::from(b'h'));
    assert_eq!(c.uart_take(2), [(0, b'h')], "the divisor was not sent");
    assert_eq!(get(c, reg(5)) & 0x61, 0x60);
    set(c, reg(1), 0x02);
    assert!(c.irq(20));
    assert_eq!(get(c, reg(2)) & 0x0f, 0x02);
    assert!(!c.irq(20), "read once");
    assert!(!c.uart_listening(2));
    set(c, reg(1), 0x01);
    assert!(c.uart_listening(2));
    c.uart_receive(2, b"ok");
    assert!(c.irq(20));
    assert_eq!(get(c, reg(2)) & 0x0f, 0x04);
    assert_eq!(get(c, UART2 + 0x84), 2);
    assert_eq!(get(c, reg(5)) & 1, 1);
    assert_eq!(get(c, reg(0)), u32::from(b'o'));
    assert_eq!(get(c, reg(0)), u32::from(b'k'));
    assert!(!c.irq(20));
    // Loopback, which the driver uses to test a port.
    set(c, reg(4), 0x1a);
    assert_eq!(get(c, reg(6)) & 0xf0, 0x90);
    set(c, reg(0), 0x55);
    assert_eq!(get(c, reg(0)), 0x55);
    assert!(c.uart_take(2).is_empty());
}

#[test]
fn a_pwm_channel_reports_its_waveform_in_nanoseconds() {
    let c = &mut Rk3308::new();
    // PWM5 on GPIO0C1, function 2; its clock from the 24 MHz crystal.
    let pwm5 = PWM4 + 0x10;
    // CLKSEL_CON74 selects and divides SCLK_PWM1.
    masked(c, CRU + 0x100 + 74 * 4, 0xc07f, 2 << 14);
    set(c, pwm5 + 0x04, 1200); // 50 us
    set(c, pwm5 + 0x08, 300);
    set(c, pwm5 + 0x0c, 0x0b); // enable, continuous, positive
    assert!(!c.pwm(5).enabled, "not on its pin yet");
    masked(c, GRF + 0x10, 3 << 2, 2 << 2);
    assert_eq!(
        c.pwm(5),
        Pwm {
            enabled: true,
            period_ns: 50_000,
            duty_ns: 12_500,
            inverted: false
        }
    );
    set(c, pwm5 + 0x0c, 0x13);
    assert!(c.pwm(5).inverted);
    set(c, pwm5 + 0x0c, 0);
    assert!(!c.pwm(5).enabled);
}

#[test]
fn the_saradc_converts_the_channel_asked_for_and_interrupts() {
    let c = &mut Rk3308::new();
    c.set_adc(0, 1800);
    c.set_adc(3, 900);
    c.advance(1_000);
    set(c, SARADC + 0x0c, 8);
    set(c, SARADC + 0x08, 0x28 | 3);
    assert!(!c.irq(37), "a conversion takes time");
    assert_ne!(get(c, SARADC + 0x04), 0, "busy");
    run_to_next(c);
    assert!(c.irq(37));
    assert_eq!(get(c, SARADC + 0x04), 0);
    assert_eq!(get(c, SARADC), 512);
    set(c, SARADC + 0x08, 0);
    assert!(!c.irq(37));
}

/// A register file behind a one-byte address, and what was done to it.
#[derive(Default)]
struct Sensor {
    registers: std::collections::BTreeMap<u8, u8>,
    at: u8,
    addressed: bool,
    log: Arc<Mutex<Vec<String>>>,
}

impl I2cDevice for Sensor {
    fn start(&mut self, read: bool) {
        self.addressed = false;
        self.log.lock().unwrap().push(format!("start {read}"));
    }
    fn write(&mut self, byte: u8, _now: u64) -> bool {
        if self.addressed {
            self.registers.insert(self.at, byte);
            self.at = self.at.wrapping_add(1);
        } else {
            self.at = byte;
            self.addressed = true;
        }
        true
    }
    fn read(&mut self, _now: u64) -> u8 {
        let value = self.registers.get(&self.at).copied().unwrap_or(0);
        self.at = self.at.wrapping_add(1);
        value
    }
    fn stop(&mut self) {
        self.log.lock().unwrap().push("stop".into());
    }
}

/// CON = enable, mode, start, stop on NACK; then the START interrupt.
fn i2c_start(c: &mut Rk3308, mode: u32) {
    set(c, I2C0 + 0x18, 1 << 4);
    set(c, I2C0, 1 | mode << 1 | 1 << 3 | 1 << 6);
    run_to_next(c);
    assert!(c.irq(11));
    set(c, I2C0 + 0x1c, 1 << 4);
    set(c, I2C0, 1 | mode << 1 | 1 << 6);
}

fn i2c_stop(c: &mut Rk3308) {
    set(c, I2C0 + 0x18, 1 << 5);
    set(c, I2C0, 1 | 1 << 4);
    run_to_next(c);
    assert!(c.irq(11));
    set(c, I2C0 + 0x1c, 1 << 5);
}

#[test]
fn i2c_writes_reads_back_and_reports_an_absent_address() {
    let c = &mut Rk3308::new();
    let mut sensor = Sensor::default();
    sensor.registers.insert(0x75, 0x67);
    let log = sensor.log.clone();
    c.attach_i2c(0, 0x68, Box::new(sensor));
    set(c, I2C0 + 0x04, 0x000a_000a);

    // Write 0xab to register 0x20: address, register, value.
    i2c_start(c, 0);
    set(c, I2C0 + 0x18, 1 << 2 | 1 << 6);
    set(c, I2C0 + 0x100, 0x00ab_20d0);
    set(c, I2C0 + 0x10, 3);
    run_to_next(c);
    assert_eq!(get(c, I2C0 + 0x1c) & 0x44, 0x04, "all sent");
    set(c, I2C0 + 0x1c, 1 << 2);
    i2c_stop(c);
    assert_eq!(*log.lock().unwrap(), ["start false", "stop"]);

    // The combined form: the controller sends address and register itself.
    for (register, expected) in [(0x20, 0xab), (0x75, 0x67)] {
        set(c, I2C0 + 0x08, 0x0100_00d0);
        set(c, I2C0 + 0x0c, 0x0100_0000 | register);
        i2c_start(c, 1);
        set(c, I2C0 + 0x18, 1 << 3 | 1 << 6);
        set(c, I2C0 + 0x14, 2);
        run_to_next(c);
        assert_eq!(get(c, I2C0 + 0x1c) & 0x48, 0x08);
        assert_eq!(get(c, I2C0 + 0x200) & 0xff, expected);
        set(c, I2C0 + 0x1c, 1 << 3);
        i2c_stop(c);
    }

    // Nobody at 0x10.
    i2c_start(c, 0);
    set(c, I2C0 + 0x18, 1 << 2 | 1 << 6);
    set(c, I2C0 + 0x100, 0x20);
    set(c, I2C0 + 0x10, 1);
    run_to_next(c);
    assert_eq!(get(c, I2C0 + 0x1c) & 0x44, 0x40, "not acknowledged");
    assert!(c.irq(11));
}

/// Answers each word with the one before it.
struct Shift {
    last: u16,
    selected: Arc<Mutex<Vec<bool>>>,
}

impl SpiDevice for Shift {
    fn select(&mut self, selected: bool) {
        self.selected.lock().unwrap().push(selected);
    }
    fn transfer(&mut self, word: u16, _now: u64) -> u16 {
        std::mem::replace(&mut self.last, word)
    }
}

#[test]
fn spi_exchanges_words_and_interrupts_at_the_threshold() {
    let c = &mut Rk3308::new();
    let selected = Arc::new(Mutex::new(Vec::new()));
    c.attach_spi(
        1,
        0,
        Box::new(Shift {
            last: 0x9f,
            selected: selected.clone(),
        }),
    );
    // The driver finds the FIFO depth by writing thresholds until one does
    // not read back.
    let depth = (1..256).find(|&n| {
        set(c, SPI1 + 0x14, n);
        get(c, SPI1 + 0x14) != n
    });
    assert_eq!(depth, Some(64));
    set(c, SPI1, 0x0001); // 8 bit, transmit and receive
    set(c, SPI1 + 0x0c, 1);
    set(c, SPI1 + 0x18, 2); // interrupt above two words
    set(c, SPI1 + 0x08, 1);
    set(c, SPI1 + 0x400, 0x01);
    set(c, SPI1 + 0x400, 0x02);
    set(c, SPI1 + 0x2c, 0x10);
    assert!(!c.irq(16));
    set(c, SPI1 + 0x400, 0x03);
    assert!(c.irq(16));
    assert_eq!(get(c, SPI1 + 0x20), 3);
    let got: Vec<u32> = (0..3).map(|_| get(c, SPI1 + 0x800)).collect();
    assert_eq!(got, [0x9f, 0x01, 0x02]);
    assert_ne!(get(c, SPI1 + 0x24) & 1 << 3, 0, "empty again");
    set(c, SPI1 + 0x08, 0);
    set(c, SPI1 + 0x0c, 0);
    assert_eq!(*selected.lock().unwrap(), [true, false]);

    // Receive only: CTRLR1 + 1 words are clocked in without a write.
    set(c, SPI1, 0x0001 | 2 << 18);
    set(c, SPI1 + 0x04, 99);
    set(c, SPI1 + 0x0c, 1);
    set(c, SPI1 + 0x08, 1);
    let mut got = 0;
    while get(c, SPI1 + 0x20) > 0 {
        get(c, SPI1 + 0x800);
        got += 1;
    }
    assert_eq!(got, 100);
}
