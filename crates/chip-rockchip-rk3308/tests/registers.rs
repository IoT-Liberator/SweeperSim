// SPDX-License-Identifier: MIT OR Apache-2.0
//! Each peripheral through its registers at the real addresses, in the order
//! the mainline driver touches them.

use std::sync::{Arc, Mutex};
use sweepersim_chip_rockchip_rk3308::{I2cDevice, Pin, Pwm, Rk3308, Signal, SpiDevice};

const GRF: u64 = 0xff00_0000;
const CRU: u64 = 0xff50_0000;
const I2C0: u64 = 0xff04_0000;
const UART2: u64 = 0xff0c_0000;
const SPI1: u64 = 0xff13_0000;
const PWM4: u64 = 0xff17_0000;
const SARADC: u64 = 0xff1e_0000;
const GPIO0: u64 = 0xff22_0000;
const TSADC: u64 = 0xff1f_0000;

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
    assert_eq!(c.read(0xff2f_0000, 4), None, "an unmodelled block is named");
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

#[derive(Clone, Default)]
struct Sink(Arc<Mutex<Vec<u16>>>, Arc<Mutex<Vec<bool>>>);

impl SpiDevice for Sink {
    fn select(&mut self, selected: bool) {
        self.1.lock().unwrap().push(selected);
    }
    fn transfer(&mut self, word: u16, _now: u64) -> u16 {
        self.0.lock().unwrap().push(word);
        0
    }
}

#[test]
fn spi_transmit_only_keeps_nothing_it_receives() {
    let c = &mut Rk3308::new();
    let sink = Sink::default();
    c.attach_spi(0, 0, Box::new(sink.clone()));
    set(c, 0xff12_0000, 0x0001 | 1 << 18);
    set(c, 0xff12_0000 + 0x0c, 1);
    set(c, 0xff12_0000 + 0x08, 1);
    // The 4.4 driver writes while the FIFO has room and reads nothing back.
    for word in 0..200 {
        assert!(get(c, 0xff12_0000 + 0x1c) < 64, "stuck at word {word}");
        set(c, 0xff12_0000 + 0x400, word);
    }
    assert_eq!(sink.0.lock().unwrap().len(), 200);
    assert_eq!(get(c, 0xff12_0000 + 0x20), 0);
}

#[test]
fn the_grf_is_the_rk3308b_s() {
    let c = &mut Rk3308::new();
    assert_eq!(get(c, GRF + 0x800), 0x3308, "chip id");
    set(c, GRF + 0x800, 0);
    assert_eq!(get(c, GRF + 0x800), 0x3308);
    masked(c, GRF + 0x608, 1 << 7, 1 << 7);
    masked(c, GRF + 0x608, 1 << 1, 1 << 1);
    assert_eq!(get(c, GRF + 0x608), 0x82);

    // GPIO2A2: the old field until its select bit, then three bits.
    let pin = Pin::new(2, 'A', 2);
    masked(c, GRF + 0x40, 3 << 4, 2 << 4);
    masked(c, GRF + 0x608, 7, 5);
    assert_eq!(c.pin_function(pin), 2);
    masked(c, GRF + 0x608, 1 << 3, 1 << 3);
    assert_eq!(c.pin_function(pin), 5);
}

#[test]
fn pwm11_reaches_gpio2c0_through_the_three_bit_field() {
    let c = &mut Rk3308::new();
    let pwm11 = 0xff16_0000 + 0x30;
    set(c, pwm11 + 0x04, 100);
    set(c, pwm11 + 0x0c, 0x0b);
    assert!(!c.pwm(11).enabled);
    // SOC_CON15: select the field, function 4.
    masked(c, GRF + 0x610, 1 << 11 | 7 << 8, 1 << 11 | 4 << 8);
    assert_eq!(c.pin_function(Pin::new(2, 'C', 0)), 4);
    assert!(c.pwm(11).enabled);
}

#[test]
fn fraction_registers_are_whole_words() {
    let c = &mut Rk3308::new();
    // CLKSEL_CON18, UART2: 48/625.
    for select in [3, 9, 12, 18, 24, 47, 71] {
        let at = CRU + 0x100 + select * 4;
        set(c, at, 0x0030_0271);
        assert_eq!(get(c, at), 0x0030_0271, "CLKSEL_CON{select}");
    }
}

#[test]
fn waiting_bytes_are_counted() {
    let c = &mut Rk3308::new();
    c.uart_receive(1, b"abc");
    assert_eq!(c.uart_waiting(1), 3);
    get(c, 0xff0b_0000);
    assert_eq!(c.uart_waiting(1), 2);
}

#[test]
fn a_reset_keeps_what_is_wired_to_the_chip() {
    let c = &mut Rk3308::new();
    let sink = Sink::default();
    c.attach_spi(0, 0, Box::new(sink.clone()));
    c.attach_i2c(0, 0x68, Box::new(Sensor::default()));
    let input = Pin::new(0, 'A', 2);
    c.drive(input, Some(true));
    c.set_adc(0, 1800);
    c.advance(500);
    set(c, GPIO0 + 0x04, 1 << 5);
    set(c, 0xff12_0000 + 0x0c, 1);
    set(c, UART2, u32::from(b'x'));
    c.uart_receive(2, b"old");
    c.reset();
    assert_eq!(c.pin(Pin::new(0, 'A', 5)), None);
    assert_eq!(*sink.1.lock().unwrap(), [true, false], "select released");
    assert_eq!(c.uart_waiting(2), 0);
    assert_eq!(c.uart_take(2), [(500, b'x')], "already on the wire");
    assert_ne!(get(c, GPIO0 + 0x50) & 1 << 2, 0, "still driven outside");
    set(c, 0xff12_0000 + 0x08, 1);
    set(c, 0xff12_0000 + 0x0c, 1);
    set(c, 0xff12_0000 + 0x400, 7);
    assert_eq!(sink.0.lock().unwrap().len(), 1, "the device is still there");
    i2c_start(c, 0);
    set(c, I2C0 + 0x100, 0xd0);
    set(c, I2C0 + 0x10, 1);
    run_to_next(c);
    assert_eq!(get(c, I2C0 + 0x1c) & 0x44, 0x04);
}

#[test]
fn an_i2c_read_over_32_bytes_continues() {
    let c = &mut Rk3308::new();
    let mut sensor = Sensor::default();
    for register in 0..40 {
        sensor.registers.insert(register, register + 1);
    }
    c.attach_i2c(0, 0x68, Box::new(sensor));
    set(c, I2C0 + 0x08, 0x0100_00d0);
    set(c, I2C0 + 0x0c, 0x0100_0000);
    i2c_start(c, 1);
    set(c, I2C0 + 0x14, 32);
    run_to_next(c);
    assert_eq!(get(c, I2C0 + 0x200 + 28), 0x201f_1e1d);
    set(c, I2C0 + 0x1c, 1 << 3);
    // The driver goes to receive mode for the rest.
    set(c, I2C0, 1 | 2 << 1 | 1 << 5);
    set(c, I2C0 + 0x14, 8);
    run_to_next(c);
    assert_eq!(get(c, I2C0 + 0x200), 0x2423_2221);
}

#[test]
fn a_fractional_pll_sets_the_clock_it_feeds() {
    let c = &mut Rk3308::new();
    // DPLL: 24 MHz * (50 + 1/2) / 1 / (1 * 1), clocking PWM0 undivided.
    masked(c, CRU + 0x20, 0xffff, 50 | 1 << 12);
    masked(c, CRU + 0x24, 0x31ff, 1 | 1 << 6);
    set(c, CRU + 0x28, 1 << 23);
    set(c, 0xff18_0000 + 0x04, 1212);
    assert_eq!(c.pwm(0).period_ns, 1_000);
}

#[test]
fn the_timer_counts_down_once_or_periodically() {
    const TIMER: u64 = 0xff1a_0000;
    let c = &mut Rk3308::new();
    // As `timer-rockchip.c` sets the next event: 1 ms of 24 MHz cycles.
    set(c, TIMER + 0x10, 0);
    set(c, TIMER, 24_000 - 1);
    set(c, TIMER + 0x04, 0);
    set(c, TIMER + 0x10, 1 | 1 << 1 | 1 << 2);
    assert_eq!(c.next_event(), Some(1_000_000));
    c.advance(250_000);
    assert_eq!(get(c, TIMER + 0x08), 18_000 - 1);
    assert!(!c.irq(25));
    run_to_next(c);
    assert!(c.irq(25));
    assert_eq!(c.next_event(), None, "one shot");
    set(c, TIMER + 0x18, 1);
    assert!(!c.irq(25));
    // Periodic, masked and then not: it reloads without drifting.
    set(c, TIMER + 0x10, 1);
    run_to_next(c);
    assert!(!c.irq(25));
    assert_eq!(get(c, TIMER + 0x18), 1);
    set(c, TIMER + 0x10, 1 | 1 << 2);
    assert!(c.irq(25));
    assert_eq!(c.next_event(), Some(3_000_000));
    c.advance(10_500_000);
    assert_eq!(c.next_event(), Some(11_000_000));
    c.reset();
    assert!(!c.irq(25));
    assert_eq!(c.next_event(), None);
}

#[test]
fn the_grf_reports_which_plls_are_locked() {
    let c = &mut Rk3308::new();
    // SOC_STATUS0, which `clk-pll.c` of 4.4 polls: one bit per PLL.
    assert_eq!(get(c, GRF + 0x380), 0xf);
    set(c, GRF + 0x380, 0);
    masked(c, CRU + 0x24, 1 << 13, 1 << 13);
    assert_eq!(get(c, GRF + 0x380), 0xd, "DPLL powered down");
}

#[test]
fn blocks_nothing_needs_read_zero_and_are_named_once() {
    let c = &mut Rk3308::new();
    for at in [
        0xff00_8000, // USB PHY GRF
        0xff00_b000, // detect GRF
        0xff21_0000, // OTP
        0xff40_0000, // USB
        0xff32_0000, // an I2S
        0xff56_0000, // audio codec
    ] {
        set(c, at + 0x10, 0x1234);
        assert_eq!(get(c, at + 0x10), 0, "{at:#x}");
    }
    assert_eq!(
        c.take_stubbed(),
        [
            "USB PHY GRF",
            "detect GRF",
            "OTP",
            "USB",
            "audio interfaces",
            "audio codec"
        ]
    );
    get(c, 0xff21_0000);
    assert!(c.take_stubbed().is_empty(), "each only once");
    assert_eq!(c.read(0xff77_0000, 4), None);
}

#[test]
fn a_uart_below_its_trigger_level_reports_a_character_timeout() {
    let c = &mut Rk3308::new();
    let reg = |n: u64| UART2 + n * 4;
    // FIFOs on, trigger at half of 64 bytes.
    set(c, reg(2), 0x81);
    set(c, reg(1), 0x01);
    c.uart_receive(2, &[b'a'; 31]);
    assert_eq!(get(c, reg(2)) & 0x0f, 0x0c, "nothing more is coming");
    assert!(c.irq(20));
    c.uart_receive(2, b"b");
    assert_eq!(get(c, reg(2)) & 0x0f, 0x04);
}

#[test]
fn the_32_khz_clock_is_not_set_at_power_on() {
    let c = &mut Rk3308::new();
    assert_eq!(get(c, CRU + 0x108), 0);
    assert_eq!(get(c, CRU + 0x10c), 0);
}

/// High from 1000 ns until someone reads it away.
#[derive(Clone, Default)]
struct Alarm(Arc<Mutex<(u64, bool)>>);

impl Signal for Alarm {
    fn advance(&mut self, now: u64) {
        let mut state = self.0.lock().unwrap();
        if state.0 < 1000 && now >= 1000 {
            state.1 = true;
        }
        state.0 = now;
    }
    fn due(&self) -> Option<u64> {
        (self.0.lock().unwrap().0 < 1000).then_some(1000)
    }
    fn level(&self) -> Option<bool> {
        Some(self.0.lock().unwrap().1)
    }
}

#[test]
fn a_connected_signal_moves_its_pad_when_it_changes() {
    let c = &mut Rk3308::new();
    let alarm = Alarm::default();
    let pad = Pin::new(0, 'A', 2);
    c.connect(pad, Box::new(alarm.clone()));
    assert_eq!(c.next_event(), Some(1000), "the clock stops there");
    let level = |c: &mut Rk3308| get(c, GPIO0 + 0x50) >> 2 & 1;
    c.advance(999);
    assert_eq!(level(c), 0);
    c.advance(1000);
    assert_eq!(level(c), 1);
    assert_eq!(c.next_event(), None);
    // What a bus access changes shows with that access.
    alarm.0.lock().unwrap().1 = false;
    set(c, GPIO0 + 0x04, 0);
    assert_eq!(level(c), 0);
}

#[test]
fn an_empty_sdio_slot_lets_every_command_end() {
    const SDIO: u64 = 0xff4a_0000;
    let (control, mask, command) = (SDIO, SDIO + 0x24, SDIO + 0x2c);
    let (masked_status, raw) = (SDIO + 0x40, SDIO + 0x44);
    let c = &mut Rk3308::new();
    // The resets of the controller, the FIFO and the DMA end by themselves.
    set(c, control, 0b111 | 1 << 4);
    assert_eq!(get(c, control), 1 << 4);
    set(c, mask, 0xffff);
    // A clock update raises nothing.
    set(c, command, 1 << 31 | 1 << 21);
    assert_eq!(
        (get(c, command) >> 31, get(c, raw), c.irq(78)),
        (0, 0, false)
    );
    // A command without a response is done; one that expects it times out.
    for (expects, status) in [(0, 1 << 2), (1 << 6, 1 << 2 | 1 << 8)] {
        set(c, command, 1 << 31 | expects);
        assert_eq!(
            (get(c, command) >> 31, get(c, masked_status), c.irq(78)),
            (0, status, true)
        );
        set(c, raw, status);
        assert_eq!((get(c, raw), c.irq(78)), (0, false));
    }
}

/// What 31 °C reads on the chip's transfer curve.
const DIE_CODE: u32 = 431;

/// The TSADC's clock at 50 kHz, as the device tree asks for it.
fn tsadc(c: &mut Rk3308) {
    masked(c, CRU + 0x100 + 33 * 4, 0x07ff, 480 - 1);
    set(c, TSADC + 0x68, 1875); // automatic period
    set(c, TSADC + 0x6c, 50); // while too hot
}

#[test]
fn the_tsadc_converts_the_enabled_channels_every_period() {
    let c = &mut Rk3308::new();
    tsadc(c);
    // Alarms at 35 °C; a code of 0 would be passed at once.
    set(c, TSADC + 0x30, 440);
    set(c, TSADC + 0x34, 440);
    set(c, TSADC + 0x40, 659);
    set(c, TSADC + 0x44, 659);
    assert_eq!(c.next_event(), None);
    set(c, TSADC + 0x04, 1 | 1 << 4);
    assert_eq!(c.next_event(), Some(37_500_000), "1875 clocks of 20 us");
    assert_eq!(get(c, TSADC + 0x20), 0, "nothing converted yet");
    run_to_next(c);
    assert_eq!(get(c, TSADC + 0x20), DIE_CODE);
    assert_eq!(get(c, TSADC + 0x24), 0, "channel 1 is off");
    assert_eq!(c.next_event(), Some(75_000_000));
    set(c, TSADC + 0x04, 1 | 1 << 4 | 1 << 5);
    run_to_next(c);
    assert_eq!(get(c, TSADC + 0x24), DIE_CODE);
    set(c, TSADC + 0x04, 0);
    assert_eq!(c.next_event(), None);
}

#[test]
fn the_tsadc_compares_with_the_alarm_and_shutdown_codes() {
    let c = &mut Rk3308::new();
    tsadc(c);
    set(c, TSADC + 0x30, 440); // alarm at 35 °C
    set(c, TSADC + 0x40, 659); // shutdown at 120 °C
    set(c, TSADC + 0x08, 1 | 1 << 8);
    set(c, TSADC + 0x04, 1 | 1 << 4);
    run_to_next(c);
    assert_eq!((get(c, TSADC + 0x0c), c.irq(38)), (0, false));

    set(c, TSADC + 0x30, 429); // alarm at 30 °C
    run_to_next(c);
    assert_eq!((get(c, TSADC + 0x0c), c.irq(38)), (1, true));
    assert_eq!(c.next_event(), Some(76_000_000), "50 clocks while too hot");
    set(c, TSADC + 0x08, 0);
    assert!(!c.irq(38), "disabled");
    set(c, TSADC + 0x08, 1);
    set(c, TSADC + 0x30, 440);
    set(c, TSADC + 0x0c, 1);
    assert_eq!((get(c, TSADC + 0x0c), c.irq(38)), (0, false));

    // Shutdown is only reported, and raises no interrupt.
    set(c, TSADC + 0x40, 429);
    run_to_next(c);
    assert_eq!((get(c, TSADC + 0x0c), c.irq(38)), (1 << 4, false));
}

#[test]
fn the_tsadc_converts_one_channel_when_software_starts_it() {
    let c = &mut Rk3308::new();
    tsadc(c);
    // Channel 1, powered, started by software.
    set(c, TSADC, 1 | 1 << 3 | 1 << 4 | 1 << 5);
    assert_ne!(get(c, TSADC) & 1 << 12, 0, "busy");
    run_to_next(c);
    assert_eq!(get(c, TSADC) & 1 << 12, 0);
    assert_eq!(get(c, TSADC + 0x24), DIE_CODE);
    assert_eq!(c.next_event(), None);
}

/// What the outside does at a moment known ahead: not before it, and both
/// edges of a pulse when time has passed over them.
#[test]
fn a_pad_driven_ahead_changes_at_its_moment() {
    let c = &mut Rk3308::new();
    let pin = Pin::new(0, 'A', 2);
    let pad = |c: &mut Rk3308| get(c, GPIO0 + 0x50) >> 2 & 1;
    // An interrupt on the rising edge.
    set(c, GPIO0 + 0x38, 1 << 2);
    set(c, GPIO0 + 0x3c, 1 << 2);
    set(c, GPIO0 + 0x30, 1 << 2);
    c.drive_at(200, pin, Some(true));
    c.drive_at(100, pin, Some(false));
    c.drive_at(300, pin, Some(false));
    assert_eq!(c.next_event(), Some(100));
    c.advance(199);
    assert_eq!(pad(c), 0);
    assert_eq!(c.next_event(), Some(200));
    c.advance(200);
    assert_eq!(pad(c), 1);
    assert!(c.irq(40));
    c.advance(1_000);
    assert_eq!(pad(c), 0);
    assert_eq!(c.next_event(), None);
}
