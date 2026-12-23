// SPDX-License-Identifier: Apache-2.0
//! A stock AArch64 Linux kernel on the RK3308 machine, its own drivers using
//! the chip. Ignored: it creates a VM and needs files of yours.
//!
//! `VIRT_LINUX_IMAGE` and `VIRT_LINUX_INIT` are as for `linux.rs`. The kernel
//! needs the RK3308's clock, pin and 8250 drivers built in, as Debian's has.
//! `VIRT_RK3308_MODULES` is a directory with the uncompressed modules of the
//! same kernel named in [`MODULES`].

#![cfg(any(
    all(target_os = "macos", target_arch = "aarch64"),
    all(target_os = "linux", target_arch = "aarch64")
))]

use std::collections::VecDeque;
use std::time::Instant;
use sweepersim_chip_rockchip_rk3308::{I2cDevice, Pin, Pwm, SpiDevice};
use sweepersim_hypervisor_worker::fdt::{Node, Tree};
use sweepersim_hypervisor_worker::machine::{Machine, Stop};
use sweepersim_hypervisor_worker::parts::icm20608::Icm20608;
use sweepersim_hypervisor_worker::parts::vl6180::Vl6180;
use sweepersim_hypervisor_worker::{linux, rk3308, Native};

/// In the order their symbols need.
const MODULES: [&str; 16] = [
    "pl330",
    "fixed",
    "industrialio",
    "kfifo_buf",
    "industrialio-triggered-buffer",
    "rockchip_saradc",
    "gpio-rockchip",
    "i2c-rk3x",
    "i2c-dev",
    "spi-rockchip",
    "pwm-rockchip",
    "inv_sensors_timestamp",
    "i2c-mux",
    "inv-mpu6050",
    "inv-mpu6050-i2c",
    "vl6180",
];
const RAM: u64 = 256 << 20;

// Phandles.
const GIC: u32 = 1;
const XIN24M: u32 = 2;
const GRF: u32 = 3;
const CRU: u32 = 4;
const PULL_NONE: u32 = 5;
const I2C0_PINS: u32 = 6;
const PWM5_PIN: u32 = 7;
const VREF: u32 = 8;
const DMAC0: u32 = 9;
const GPIO4: u32 = 10;
// `include/dt-bindings/clock/rk3308-cru.h`.
const SCLK_UART1: u32 = 18;
const SCLK_UART2: u32 = 19;
const SCLK_I2C0: u32 = 22;
const SCLK_SPI0: u32 = 27;
const SCLK_SARADC: u32 = 37;
const SCLK_PWM1: u32 = 120;
const ACLK_DMAC0: u32 = 138;
const PCLK_UART1: u32 = 198;
const PCLK_UART2: u32 = 199;
const PCLK_I2C0: u32 = 202;
const PCLK_SPI0: u32 = 207;
const PCLK_SARADC: u32 = 210;
const PCLK_GPIO0: u32 = 215;
const PCLK_PWM1: u32 = 231;
const SRST_SARADC_P: u32 = 70;

/// A node with registers at `address` and a shared interrupt.
fn device<'a>(
    root: &'a mut Node,
    name: &str,
    compatible: &[&str],
    address: u32,
    size: u32,
    interrupt: Option<u32>,
) -> &'a mut Node {
    let node = root.child(&format!("{name}@{address:x}"));
    node.text("compatible", compatible)
        .cells("reg", &[0, address, 0, size]);
    if let Some(spi) = interrupt {
        node.cells("interrupts", &[0, spi, 4]);
    }
    node
}

fn clocked<'a>(node: &'a mut Node, clocks: [u32; 2], names: [&str; 2]) -> &'a mut Node {
    node.cells("clocks", &[CRU, clocks[0], CRU, clocks[1]])
        .text("clock-names", &names)
}

/// The part of `rk3308.dtsi` this test uses, with a device on each bus.
fn tree() -> Vec<u8> {
    let mut root = Node::default();
    root.text("compatible", &["sweepersim,rk3308-test", "rockchip,rk3308"])
        .cells("#address-cells", &[2])
        .cells("#size-cells", &[2])
        .cells("interrupt-parent", &[GIC]);
    let aliases = root.child("aliases");
    aliases
        .text("serial1", &["/serial@ff0b0000"])
        .text("serial2", &["/serial@ff0c0000"])
        .text("i2c0", &["/i2c@ff040000"])
        .text("spi0", &["/spi@ff120000"]);
    for bank in 0..5 {
        let path = format!("/pinctrl/gpio@{:x}", 0xff22_0000u32 + bank * 0x1_0000);
        aliases.text(&format!("gpio{bank}"), &[&path]);
    }
    root.child("chosen")
        .text("stdout-path", &["serial2:1500000n8"]);
    let cpus = root.child("cpus");
    cpus.cells("#address-cells", &[1])
        .cells("#size-cells", &[0]);
    cpus.child("cpu@0")
        .text("device_type", &["cpu"])
        .text("compatible", &["arm,cortex-a35"])
        .cells("reg", &[0])
        .text("enable-method", &["psci"]);
    root.child("psci")
        .text("compatible", &["arm,psci-1.0"])
        .text("method", &["smc"]);
    root.child("timer")
        .text("compatible", &["arm,armv8-timer"])
        .cells(
            "interrupts",
            &[1, 13, 0x104, 1, 14, 0x104, 1, 11, 0x104, 1, 10, 0x104],
        );
    root.child("xin24m")
        .text("compatible", &["fixed-clock"])
        .cells("#clock-cells", &[0])
        .cells("clock-frequency", &[24_000_000])
        .text("clock-output-names", &["xin24m"])
        .cells("phandle", &[XIN24M]);
    root.child("interrupt-controller@ff581000")
        .text("compatible", &["arm,gic-400"])
        .cells(
            "reg",
            &[0, 0xff58_1000, 0, 0x1000, 0, 0xff58_2000, 0, 0x2000],
        )
        .cells("interrupt-controller", &[])
        .cells("#interrupt-cells", &[3])
        .cells("phandle", &[GIC]);
    device(
        &mut root,
        "grf",
        &["rockchip,rk3308-grf", "syscon", "simple-mfd"],
        0xff00_0000,
        0x8000,
        None,
    )
    .cells("phandle", &[GRF]);
    device(
        &mut root,
        "clock-controller",
        &["rockchip,rk3308-cru"],
        0xff50_0000,
        0x1000,
        None,
    )
    .cells("clocks", &[XIN24M])
    .text("clock-names", &["xin24m"])
    .cells("rockchip,grf", &[GRF])
    .cells("#clock-cells", &[1])
    .cells("#reset-cells", &[1])
    .cells("phandle", &[CRU]);

    let pinctrl = root.child("pinctrl");
    pinctrl
        .text("compatible", &["rockchip,rk3308-pinctrl"])
        .cells("rockchip,grf", &[GRF])
        .cells("#address-cells", &[2])
        .cells("#size-cells", &[2])
        .cells("ranges", &[]);
    for bank in 0..5 {
        let gpio = device(
            pinctrl,
            "gpio",
            &["rockchip,gpio-bank"],
            0xff22_0000 + bank * 0x1_0000,
            0x100,
            Some(40 + bank),
        )
        .cells("clocks", &[CRU, PCLK_GPIO0 + bank])
        .cells("gpio-controller", &[])
        .cells("#gpio-cells", &[2])
        .cells("interrupt-controller", &[])
        .cells("#interrupt-cells", &[2]);
        if bank == 4 {
            gpio.cells("phandle", &[GPIO4]);
        }
    }
    pinctrl
        .child("pcfg-pull-none")
        .cells("bias-disable", &[])
        .cells("phandle", &[PULL_NONE]);
    // GPIO1D0 and D1, function 2; GPIO0C1, function 2.
    pinctrl
        .child("i2c0")
        .child("i2c0-xfer")
        .cells("rockchip,pins", &[1, 24, 2, PULL_NONE, 1, 25, 2, PULL_NONE])
        .cells("phandle", &[I2C0_PINS]);
    pinctrl
        .child("pwm5")
        .child("pwm5-pin")
        .cells("rockchip,pins", &[0, 17, 2, PULL_NONE])
        .cells("phandle", &[PWM5_PIN]);

    let uart = device(
        &mut root,
        "serial",
        &["rockchip,rk3308-uart", "snps,dw-apb-uart"],
        0xff0c_0000,
        0x100,
        Some(20),
    );
    clocked(uart, [SCLK_UART2, PCLK_UART2], ["baudclk", "apb_pclk"])
        .cells("reg-shift", &[2])
        .cells("reg-io-width", &[4]);
    // A second port, whose driver gets DMA channels once PL330 is loaded.
    let uart = device(
        &mut root,
        "serial",
        &["rockchip,rk3308-uart", "snps,dw-apb-uart"],
        0xff0b_0000,
        0x100,
        Some(19),
    );
    clocked(uart, [SCLK_UART1, PCLK_UART1], ["baudclk", "apb_pclk"])
        .cells("reg-shift", &[2])
        .cells("reg-io-width", &[4])
        .cells("dmas", &[DMAC0, 6, DMAC0, 7])
        .text("dma-names", &["tx", "rx"]);
    let dmac = device(
        &mut root,
        "dma-controller",
        &["arm,pl330", "arm,primecell"],
        0xff2c_0000,
        0x4000,
        None,
    );
    dmac.cells("interrupts", &[0, 0, 4, 0, 1, 4])
        .cells("clocks", &[CRU, ACLK_DMAC0])
        .text("clock-names", &["apb_pclk"])
        .cells("arm,pl330-periph-burst", &[])
        .cells("#dma-cells", &[1])
        .cells("phandle", &[DMAC0]);
    let i2c = device(
        &mut root,
        "i2c",
        &["rockchip,rk3308-i2c", "rockchip,rk3399-i2c"],
        0xff04_0000,
        0x1000,
        Some(11),
    );
    clocked(i2c, [SCLK_I2C0, PCLK_I2C0], ["i2c", "pclk"])
        .text("pinctrl-names", &["default"])
        .cells("pinctrl-0", &[I2C0_PINS])
        .cells("#address-cells", &[1])
        .cells("#size-cells", &[0]);
    // Its interrupt on GPIO4 D0, level high.
    i2c.child("imu@69")
        .text("compatible", &["invensense,icm20608"])
        .cells("reg", &[0x69])
        .cells("interrupt-parent", &[GPIO4])
        .cells("interrupts", &[24, 4]);
    i2c.child("range@29")
        .text("compatible", &["st,vl6180"])
        .cells("reg", &[0x29]);
    let spi = device(
        &mut root,
        "spi",
        &["rockchip,rk3308-spi", "rockchip,rk3066-spi"],
        0xff12_0000,
        0x1000,
        Some(15),
    );
    clocked(spi, [SCLK_SPI0, PCLK_SPI0], ["spiclk", "apb_pclk"])
        .cells("dmas", &[DMAC0, 0, DMAC0, 1])
        .text("dma-names", &["tx", "rx"])
        .cells("#address-cells", &[1])
        .cells("#size-cells", &[0]);
    // A name `spidev` binds to.
    spi.child("spidev@0")
        .text("compatible", &["rohm,dh2228fv"])
        .cells("reg", &[0])
        .cells("spi-max-frequency", &[1_000_000]);
    let pwm = device(
        &mut root,
        "pwm",
        &["rockchip,rk3308-pwm", "rockchip,rk3328-pwm"],
        0xff17_0010,
        0x10,
        None,
    );
    clocked(pwm, [SCLK_PWM1, PCLK_PWM1], ["pwm", "pclk"])
        .text("pinctrl-names", &["default"])
        .cells("pinctrl-0", &[PWM5_PIN])
        .cells("#pwm-cells", &[3]);
    root.child("vref")
        .text("compatible", &["regulator-fixed"])
        .text("regulator-name", &["vref"])
        .cells("regulator-min-microvolt", &[1_800_000])
        .cells("regulator-max-microvolt", &[1_800_000])
        .cells("phandle", &[VREF]);
    let adc = device(
        &mut root,
        "saradc",
        &["rockchip,rk3308-saradc", "rockchip,rk3399-saradc"],
        0xff1e_0000,
        0x100,
        Some(37),
    );
    clocked(adc, [SCLK_SARADC, PCLK_SARADC], ["saradc", "apb_pclk"])
        .cells("#io-channel-cells", &[1])
        .cells("resets", &[CRU, SRST_SARADC_P])
        .text("reset-names", &["saradc-apb"])
        .cells("vref-supply", &[VREF]);
    Tree {
        reserve: Vec::new(),
        root,
    }
    .to_bytes()
}

/// Register 0x75 holds 0x71.
#[derive(Default)]
struct Sensor(u8);

impl I2cDevice for Sensor {
    fn start(&mut self, _read: bool) {}
    fn write(&mut self, byte: u8, _now: u64) -> bool {
        self.0 = byte;
        true
    }
    fn read(&mut self, _now: u64) -> u8 {
        if self.0 == 0x75 {
            0x71
        } else {
            0
        }
    }
    fn stop(&mut self) {}
}

/// Keeps what is written and gives it back to a reader clocking zeros.
#[derive(Default)]
struct Store(VecDeque<u16>);

impl SpiDevice for Store {
    fn select(&mut self, _selected: bool) {}
    fn transfer(&mut self, word: u16, _now: u64) -> u16 {
        if word == 0 {
            self.0.pop_front().unwrap_or(0)
        } else {
            self.0.push_back(word);
            0
        }
    }
}

struct Run {
    machine: Machine<Native>,
    chip: rk3308::Chip,
    console: String,
    began: Instant,
}

impl Run {
    fn slice(&mut self) -> Stop {
        let stop = self
            .machine
            .run_for(self.machine.hz() / 100)
            .unwrap_or_else(|e| panic!("{e}\n{}", self.console));
        let bytes = self.chip.lock().unwrap().uart_take(2);
        let text: Vec<u8> = bytes.iter().map(|&(_, b)| b).collect();
        self.console.push_str(&String::from_utf8_lossy(&text));
        stop
    }

    /// Run until the console shows `text` after `from`; the rest of its line.
    fn until(&mut self, from: usize, text: &str) -> String {
        loop {
            if let Some(at) = self.console[from..].find(text) {
                let rest = &self.console[from + at + text.len()..];
                if let Some(end) = rest.find('\n') {
                    return rest[..end].trim().to_owned();
                }
            }
            let stop = self.slice();
            let seconds = self.machine.now() / self.machine.hz();
            assert!(
                matches!(stop, Stop::Deadline | Stop::Idle)
                    && seconds < 120
                    && self.began.elapsed().as_secs() < 600,
                "no {text:?} ({stop:?}, guest {seconds} s):\n{}",
                self.console
            );
        }
    }

    fn command(&mut self, line: &str) -> String {
        let from = self.console.len();
        let typed = format!("{line}\n");
        self.chip.lock().unwrap().uart_receive(2, typed.as_bytes());
        let answer = self.until(from, "init: = ");
        println!("{line} -> {answer}");
        answer
    }
}

impl Run {
    /// How often the DMA controller has interrupted.
    fn dma_interrupts(&mut self) -> u64 {
        self.interrupts("ff2c0000.dma-controller")
    }

    /// How often the handler named `name` has been interrupted.
    fn interrupts(&mut self, name: &str) -> u64 {
        let listing = self.command("cat /proc/interrupts");
        let words: Vec<&str> = listing.split_whitespace().collect();
        // A line ends: count, controller, number, trigger, name.
        words
            .windows(5)
            .filter(|line| line[4] == name)
            .map(|line| line[0].parse::<u64>().expect("a count"))
            .sum()
    }
}

fn file(path: &str) -> Vec<u8> {
    std::fs::read(path).unwrap_or_else(|e| panic!("{path}: {e}"))
}

fn variable(name: &str) -> String {
    std::env::var(name).unwrap_or_else(|_| panic!("set {name}"))
}

#[test]
#[ignore = "creates a VM and needs VIRT_LINUX_IMAGE, VIRT_LINUX_INIT and VIRT_RK3308_MODULES"]
fn stock_linux_drivers_use_the_chip() {
    let modules: Vec<(String, Vec<u8>)> = MODULES
        .iter()
        .map(|name| {
            let directory = variable("VIRT_RK3308_MODULES");
            (
                format!("{name}.ko"),
                file(&format!("{directory}/{name}.ko")),
            )
        })
        .collect();
    let files: Vec<(&str, &[u8])> = modules
        .iter()
        .map(|(name, bytes)| (name.as_str(), bytes.as_slice()))
        .collect();
    let initrd = linux::initramfs(&file(&variable("VIRT_LINUX_INIT")), &files);

    let (mut machine, chip) = rk3308::machine(
        Native::new().expect("a VM (run through sign-run.sh)"),
        RAM as usize,
    )
    .unwrap();
    let imu = Icm20608::new();
    imu.set_motion([0.0, 0.0, 9.806_65], [0.0, 0.0, 100_f64.to_radians()]);
    {
        let mut chip = chip.lock().unwrap();
        chip.attach_i2c(0, 0x68, Box::new(Sensor::default()));
        chip.attach_i2c(0, 0x69, Box::new(imu.clone()));
        chip.connect(Pin::new(4, 'D', 0), Box::new(imu));
        let range = Vl6180::new();
        range.set_range(Some(57));
        chip.attach_i2c(0, 0x29, Box::new(range));
        chip.attach_spi(0, 0, Box::new(Store::default()));
        chip.set_adc(3, 900);
    }
    linux::load_with_tree(
        &mut machine,
        0..RAM,
        &file(&variable("VIRT_LINUX_IMAGE")),
        &tree(),
        Some(&initrd),
        "earlycon console=ttyS2,1500000 rdinit=/init",
    )
    .unwrap();
    let mut run = Run {
        machine,
        chip: chip.clone(),
        console: String::new(),
        began: Instant::now(),
    };
    run.until(0, "init: ready, ");
    // The tty asks for receive interrupts once init reads it.
    while !chip.lock().unwrap().uart_listening(2) {
        run.slice();
    }

    for name in MODULES {
        assert_eq!(run.command(&format!("load /{name}.ko")), "loaded", "{name}");
    }
    for (driver, devices) in [
        ("dw-apb-uart", &["ff0c0000.serial"][..]),
        ("rockchip-pinctrl", &["pinctrl"]),
        (
            "rockchip-gpio",
            &["ff220000.gpio", "ff230000.gpio", "ff260000.gpio"],
        ),
        ("rk3x-i2c", &["ff040000.i2c"]),
        ("rockchip-spi", &["ff120000.spi"]),
        ("rockchip-pwm", &["ff170010.pwm"]),
        ("rockchip-saradc", &["ff1e0000.saradc"]),
    ] {
        let bound = run.command(&format!("ls /sys/bus/platform/drivers/{driver}"));
        for device in devices {
            assert!(bound.contains(device), "{driver}: {bound}\n{}", run.console);
        }
    }

    // GPIO0: A5 an output, A2 an input.
    let chips = run.command("ls /sys/class/gpio");
    let base: u32 = chips
        .split(' ')
        .filter_map(|name| name.strip_prefix("gpiochip"))
        .find(|n| run.command(&format!("cat /sys/class/gpio/gpiochip{n}/label")) == "gpio0")
        .and_then(|n| n.parse().ok())
        .expect("a chip labelled gpio0");
    let (input, output) = (base + 2, base + 5);
    for n in [input, output] {
        run.command(&format!("put /sys/class/gpio/export {n}"));
    }
    run.command(&format!("put /sys/class/gpio/gpio{output}/direction out"));
    for level in [true, false] {
        let value = u8::from(level);
        run.command(&format!("put /sys/class/gpio/gpio{output}/value {value}"));
        let pin = chip.lock().unwrap().pin(Pin::new(0, 'A', 5));
        assert_eq!(pin, Some(level));
        chip.lock().unwrap().drive(Pin::new(0, 'A', 2), Some(level));
        let read = run.command(&format!("cat /sys/class/gpio/gpio{input}/value"));
        assert_eq!(read, value.to_string());
    }

    run.command("put /sys/class/pwm/pwmchip0/export 0");
    run.command("put /sys/class/pwm/pwmchip0/pwm0/period 50000");
    run.command("put /sys/class/pwm/pwmchip0/pwm0/duty_cycle 12500");
    // The reset value of the control register reads as inverted polarity.
    run.command("put /sys/class/pwm/pwmchip0/pwm0/polarity normal");
    run.command("put /sys/class/pwm/pwmchip0/pwm0/enable 1");
    assert_eq!(
        chip.lock().unwrap().pwm(5),
        Pwm {
            enabled: true,
            period_ns: 50_000,
            duty_ns: 12_500,
            inverted: false
        }
    );

    assert_eq!(
        run.command("cat /sys/bus/iio/devices/iio:device0/in_voltage3_raw"),
        "512"
    );
    assert_eq!(run.command("i2c /dev/i2c-0 68 75"), "0x71");
    assert_eq!(run.command("exchange /dev/spidev0.0 robot"), "726f626f74");

    // Nothing has needed the DMA controller so far.
    assert_eq!(run.dma_interrupts(), 0);
    // More than the FIFOs hold: by DMA.
    let long = "0123456789".repeat(20);
    let echoed: String = long.bytes().map(|b| format!("{b:02x}")).collect();
    let answer = run.command(&format!("exchange /dev/spidev0.0 {long}"));
    assert_eq!(answer, echoed);
    let after_spi = run.dma_interrupts();
    assert!(after_spi > 0, "SPI went without DMA\n{}", run.console);
    run.command(&format!("put /dev/ttyS1 {long}"));
    let sent = chip.lock().unwrap().uart_take(1);
    let sent: Vec<u8> = sent.iter().map(|&(_, byte)| byte).collect();
    assert_eq!(String::from_utf8_lossy(&sent), long);
    assert!(
        run.dma_interrupts() > after_spi,
        "the port went without DMA\n{}",
        run.console
    );

    // The IMU: one sample through its data registers at the driver's ranges,
    // +/-2 g and +/-2000 degrees a second, then a stream through its FIFO.
    let imu = "/sys/bus/iio/devices/iio:device1";
    assert_eq!(run.command(&format!("cat {imu}/name")), "icm20608");
    assert_eq!(run.command(&format!("cat {imu}/in_accel_z_raw")), "16384");
    assert_eq!(run.command(&format!("cat {imu}/in_anglvel_z_raw")), "1640");
    for axis in ["x", "y", "z"] {
        run.command(&format!("put {imu}/scan_elements/in_accel_{axis}_en 1"));
    }
    run.command(&format!("put {imu}/buffer/enable 1"));
    let name = "inv_mpu";
    let before = run.interrupts(name);
    let start = run.machine.now();
    while run.machine.now() - start < run.machine.hz() {
        run.slice();
    }
    let after = run.interrupts(name);
    assert!(
        after - before > 20,
        "{before} then {after}\n{}",
        run.console
    );

    let range = "/sys/bus/iio/devices/iio:device2";
    assert_eq!(run.command(&format!("cat {range}/name")), "vl6180");
    assert_eq!(run.command(&format!("cat {range}/in_distance_raw")), "57");

    chip.lock().unwrap().uart_receive(2, b"poweroff\n");
    while run.slice() != Stop::PowerOff {
        assert!(
            run.machine.now() / run.machine.hz() < 120,
            "no power off:\n{}",
            run.console
        );
    }
    if let Ok(path) = std::env::var("VIRT_LINUX_CONSOLE") {
        std::fs::write(path, &run.console).unwrap();
    }
}
