// SPDX-License-Identifier: Apache-2.0
use super::{
    allwinner_r16::{Options, R16},
    stm32f103::F103,
    Circuit, Happened, PointKind, Processor, Reading, ResetCause, Value,
};
use crate::{processor::stm32f103::VDDA, tick::PER_MS};

/// Our own F103 image: enable USART2 and PB0, then for every received byte
/// echo it and toggle PB0.
pub(crate) fn guest() -> Vec<u8> {
    let mut image = 0x2001_0000u32.to_le_bytes().to_vec();
    image.extend(0x0800_0009u32.to_le_bytes());
    for op in [
        0x480cu16, 0x490d, 0x6001, // RCC_APB1ENR = USART2EN
        0x480d, 0x2108, 0x6001, // RCC_APB2ENR = IOPBEN
        0x480c, 0x2102, 0x6001, // GPIOB_CRL = PB0 push-pull output
        0x4d0c, // r5 = GPIOB_ODR
        0x480c, 0x2107, 0x6081, 0x490c, 0x60c1, // USART2 BRR, then UE|TE|RE
        0x2300, // r3 = 0
        0x6801, 0x0689, 0xd5fc, // wait for RXNE
        0x6841, 0x6041, // echo
        0x2201, 0x4053, 0x602b, // toggle PB0
        0xe7f6, 0xbf00,
    ] {
        image.extend(op.to_le_bytes());
    }
    for word in [
        0x4002_101cu32,
        1 << 17,
        0x4002_1018,
        0x4001_0c00,
        0x4001_0c0c,
        0x4000_4400,
        0x200c,
    ] {
        image.extend(word.to_le_bytes());
    }
    image
}

/// Our own R16 program: drive PG13 low, enable UART2's receive interrupt, then
/// for every received byte echo it and toggle PG13.
fn linux_guest() -> Vec<u8> {
    [
        0xE308_1800u32, // movw r1, #0x8800
        0xE340_11C2,    // movt r1, #0x01c2: UART2
        0xE300_28DC,    // movw r2, #0x08dc
        0xE340_21C2,    // movt r2, #0x01c2: PG configuration 1
        0xE3A0_3000,    // mov r3, #0
        0xE582_300C,    // str r3, [r2, #0xc]: PG data low
        0xE3A0_0601,    // mov r0, #1 << 20
        0xE582_0000,    // str r0, [r2]: PG13 is an output
        0xE3A0_0001,    // mov r0, #1
        0xE581_0004,    // str r0, [r1, #4]: receive interrupt enable
        0xE591_0014,    // loop: ldr r0, [r1, #0x14]
        0xE310_0001,    // tst r0, #1
        0x0AFF_FFFC,    // beq loop
        0xE591_0000,    // ldr r0, [r1]
        0xE581_0000,    // str r0, [r1]: echo
        0xE223_3A02,    // eor r3, r3, #1 << 13
        0xE582_300C,    // str r3, [r2, #0xc]
        0xEAFF_FFF7,    // b loop
    ]
    .iter()
    .flat_map(|op| op.to_le_bytes())
    .collect()
}

/// Run `ticks` on from `now` in slices of at most `slice`, as a board does.
fn run(chip: &mut dyn Processor, now: &mut u64, ticks: u64, slice: u64, out: &mut Vec<Happened>) {
    let end = *now + ticks;
    while *now < end {
        chip.begin(end.min(*now + slice)).unwrap();
        *now = chip.finish(out).unwrap();
    }
}

pub(super) fn any_chip_echoes_and_toggles(
    chip: &mut dyn Processor,
    slice: u64,
    port: &str,
    pin: &str,
) {
    let port = chip.point(port, PointKind::Serial).unwrap();
    let pin = chip.point(pin, PointKind::Pin).unwrap();
    let mut out = Vec::new();
    for round in 0..2 {
        let mut now = chip.now();
        assert_eq!(now == 0, round == 0);
        run(chip, &mut now, PER_MS, slice, &mut out);
        assert_eq!(chip.get(port), Value::Level(true));
        for (i, byte) in [0x41, 0x7a, 0x00].into_iter().enumerate() {
            assert!(chip.send(port, byte).unwrap());
            out.clear();
            run(chip, &mut now, PER_MS, slice, &mut out);
            assert_eq!(chip.waiting(port), 0);
            let echoed: Vec<u8> = out
                .iter()
                .filter_map(|h| match h {
                    Happened::Byte {
                        port: from, byte, ..
                    } if *from == port => Some(*byte),
                    _ => None,
                })
                .collect();
            assert_eq!(echoed, [byte]);
            assert_eq!(chip.get(pin), Value::Level(i % 2 == 0));
        }
        // After its reset the chip starts the same program over.
        chip.reset(ResetCause::Software).unwrap();
        assert_eq!(chip.get(port), Value::Level(false));
    }
}

#[test]
fn the_f103_echoes_and_toggles() {
    let mut chip = F103::default();
    chip.boot(&guest(), 64);
    any_chip_echoes_and_toggles(&mut chip, 128, "USART2", "PB0");
    // Its receiver is off after the reset: the byte is lost.
    assert!(!chip
        .send(chip.point("USART2", PointKind::Serial).unwrap(), 1)
        .unwrap());
    assert_eq!(chip.registers().len(), 23);
    // An address, without the Thumb bit that a vector carries.
    assert!(chip
        .registers()
        .iter()
        .any(|&(name, pc)| name == "pc" && pc % 2 == 0 && pc >= 0x0800_0000));
    assert_eq!(
        &*chip.read(0x0800_0000, 4).unwrap(),
        0x2001_0000u32.to_le_bytes()
    );
    assert!(chip.read(0x1000_0000, 4).is_err());
}

fn circuit(line: &str) -> Circuit {
    line.parse().unwrap()
}

/// What firmware does to give the charger its two set points, in one I²C1
/// write.
fn program_charger(chip: &F103) {
    let mcu = &chip.mcu;
    for (register, bit) in [(0x4002_1018, 6), (0x4002_101c, 21)] {
        mcu.periph_write(register, 4, mcu.periph_read(register, 4) | (1 << bit));
    }
    mcu.periph_write(0x4000_5400, 4, 1 | (1 << 8));
    mcu.periph_read(0x4000_5414, 4);
    mcu.periph_write(0x4000_5410, 4, 0x6a << 1);
    mcu.periph_read(0x4000_5414, 4);
    mcu.periph_read(0x4000_5418, 4);
    for byte in [10]
        .into_iter()
        .chain(1472_u16.to_le_bytes())
        .chain(16480_u16.to_le_bytes())
    {
        mcu.periph_write(0x4000_5410, 4, u32::from(byte));
    }
    mcu.periph_write(0x4000_5400, 4, 1 | (1 << 9));
}

/// What firmware does to read the identity of the IMU on SPI2, selected by
/// PB12.
fn imu_identity(chip: &F103) -> u32 {
    let mcu = &chip.mcu;
    mcu.periph_write(0x4002_1018, 4, mcu.periph_read(0x4002_1018, 4) | (1 << 3));
    mcu.periph_write(0x4002_101c, 4, mcu.periph_read(0x4002_101c, 4) | (1 << 14));
    mcu.periph_write(0x4001_0c04, 4, 0x4443_4444);
    mcu.periph_write(0x4001_0c10, 4, 1 << 12);
    mcu.periph_write(0x4000_3800, 2, 0x0344);
    mcu.periph_write(0x4001_0c14, 4, 1 << 12);
    mcu.periph_write(0x4000_380c, 2, 0x80);
    mcu.periph_read(0x4000_380c, 2);
    mcu.periph_write(0x4000_380c, 2, 0);
    let identity = mcu.periph_read(0x4000_380c, 2);
    mcu.periph_write(0x4001_0c10, 4, 1 << 12);
    identity
}

#[test]
fn a_charge_limit_is_a_point() {
    let mut chip = F103::default();
    chip.boot(&guest(), 64);
    chip.attach(&circuit("charger bq24773 I2C1 0x6a")).unwrap();
    let [current, voltage] = ["charger.charge_current", "charger.charge_voltage"]
        .map(|name| chip.point(name, PointKind::Circuit).unwrap());
    assert_eq!(chip.get(current).number(), Some(0.));
    program_charger(&chip);
    assert_eq!(chip.get(current).number(), Some(1.472));
    assert_eq!(chip.get(voltage).number(), Some(16.48));
    // The charger runs from the pack: a reset of the chip leaves it programmed
    // and on its bus.
    chip.reset(ResetCause::Software).unwrap();
    assert_eq!(chip.get(current).number(), Some(1.472));
    program_charger(&chip);
}

#[test]
fn a_circuit_answers_however_early_it_was_attached_and_after_a_reset() {
    let switch = circuit("switch 4052 PA0 select=PB5,PB6");
    for before in [true, false] {
        let mut chip = F103::default();
        let parts = [
            circuit("imu bmi160 SPI2 PB12 int=PA15"),
            circuit("charger bq24773 I2C1 0x6a"),
            switch.clone(),
        ];
        if !before {
            chip.boot(&guest(), 64);
        }
        parts.iter().for_each(|c| chip.attach(c).unwrap());
        if before {
            chip.boot(&guest(), 64);
        }
        let source = chip.point("switch.in0", PointKind::Circuit).unwrap();
        chip.set(source, Value::Numbers(vec![VDDA / 2.]));
        let output = chip.point("PA0", PointKind::Analog).unwrap();
        let current = chip
            .point("charger.charge_current", PointKind::Circuit)
            .unwrap();
        for round in 0..2 {
            assert_eq!(imu_identity(&chip), 0xd1, "{before} {round}");
            program_charger(&chip);
            assert_eq!(chip.get(current).number(), Some(1.472));
            // The select lines as outputs, both low: the first input.
            chip.mcu.periph_write(
                0x4002_1018,
                4,
                chip.mcu.periph_read(0x4002_1018, 4) | (1 << 3),
            );
            chip.mcu.periph_write(0x4001_0c00, 4, 0x4224_4444);
            assert_eq!(chip.get(output), Value::Share(0.5), "{before} {round}");
            chip.reset(ResetCause::Software).unwrap();
        }
    }
}

#[test]
fn circuits_that_cannot_be_are_refused_with_a_sentence() {
    let mut chip = F103::default();
    chip.attach(&circuit("imu bmi160 SPI2 PB12")).unwrap();
    chip.attach(&circuit("imu bmi160 SPI2 PB12")).unwrap();
    for (line, why) in [
        ("imu bmi160 SPI1 PA4", "two parts called imu"),
        ("other bmi160 SPI2 PB12", "other: two parts on SPI2 PB12"),
        ("x icm43600 SPI1 PA4", "x: there is no part called icm43600"),
        ("x bmi160 SPI4 PA4", "x: the STM32F103 has no SPI4 for it"),
        ("x bq24773 I2C1", "x: bq24773 needs more places"),
    ] {
        assert_eq!(chip.attach(&circuit(line)).unwrap_err().to_string(), why);
    }
    // A second IMU on a select line of its own works.
    chip.attach(&circuit("second bmi160 SPI2 PB11")).unwrap();
    assert!(chip.point("second.accel", PointKind::Circuit).is_ok());
    for name in ["charger.charge_voltage", "imu.motion"] {
        assert_eq!(
            chip.point(name, PointKind::Circuit)
                .unwrap_err()
                .to_string(),
            format!("no point called {name}")
        );
    }
}

#[test]
fn a_slice_behind_the_chips_time_runs_nothing_and_it_stops_at_or_past_the_mark() {
    let mut chip = F103::default();
    chip.boot(&guest(), 64);
    let mut out = Vec::new();
    chip.begin(1000).unwrap();
    let stopped = chip.finish(&mut out).unwrap();
    assert!(stopped >= 1000);
    for mark in [stopped, 100] {
        assert!(chip.begin(mark).unwrap() <= chip.now());
        assert_eq!(chip.finish(&mut out).unwrap(), stopped);
    }
    assert_eq!((chip.now(), out.len()), (stopped, 0));
}

#[test]
fn open_takes_away_what_the_board_put_there() {
    let mut chip = F103::default();
    chip.boot(&guest(), 64);
    let pin = chip.point("PB5", PointKind::Pin).unwrap();
    for value in [Value::Level(true), Value::Share(0.5), Value::Level(true)] {
        chip.set(pin, value.clone());
        assert_eq!(chip.get(pin), value);
    }
    chip.set(pin, Value::Open);
    // Floating, never written: low.
    assert_eq!(chip.get(pin), Value::Level(false));
    assert!(!chip.mcu.gpio_read_output(1, 5));
}

#[test]
fn a_fault_keeps_its_time() {
    // The reset vector leads to an undefined instruction.
    let mut image = 0x2001_0000u32.to_le_bytes().to_vec();
    image.extend(0x0800_0009u32.to_le_bytes());
    image.extend(
        [0xbf00u16, 0xbf00, 0xffff, 0xffff]
            .into_iter()
            .flat_map(u16::to_le_bytes),
    );
    let mut chip = F103::default();
    chip.boot(&image, 64);
    chip.begin(128).unwrap();
    let why = chip.finish(&mut Vec::new()).unwrap_err();
    assert!(why.to_string().starts_with("CPU fault"), "{why}");
    assert!(chip.now() > 0 && chip.now() < 128, "{}", chip.now());
}

#[test]
fn a_reset_the_program_asks_for_leaves_the_slice() {
    let mut image = 0x2001_0000u32.to_le_bytes().to_vec();
    image.extend(0x0800_0009u32.to_le_bytes());
    // AIRCR = VECTKEY | SYSRESETREQ, then wait.
    for op in [0x4802u16, 0x4903, 0x6001, 0xe7fe, 0xbf00, 0xbf00] {
        image.extend(op.to_le_bytes());
    }
    for word in [0xe000_ed0cu32, 0x05fa_0004] {
        image.extend(word.to_le_bytes());
    }
    let mut chip = F103::default();
    chip.boot(&image, 64);
    chip.begin(128).unwrap();
    let mut out = Vec::new();
    chip.finish(&mut out).unwrap();
    assert_eq!(
        out,
        [Happened::Reset {
            cause: ResetCause::Software
        }]
    );
}

#[test]
fn places_that_cannot_be_are_refused_when_looked_up() {
    let chip = F103::default();
    for (name, kind, why) in [
        (
            "PB5/TIM2_CH1",
            PointKind::PwmPin,
            "TIM2_CH1 does not reach PB5",
        ),
        ("PE0", PointKind::Analog, "PE0 has no ADC input"),
        ("USART2", PointKind::Pin, "\"USART2\" is not a place for it"),
        (
            "GPIO4_D6",
            PointKind::Pin,
            "\"GPIO4_D6\" is not a place for it",
        ),
    ] {
        assert_eq!(chip.point(name, kind).unwrap_err().to_string(), why);
    }
}

/// An R16 running `program`, on the worker as cargo builds it beside this test
/// and the patched Unicorn of `SWEEPERSIM_UNICORN_DIR`.
fn r16(program: Vec<u8>, options: Options) -> R16 {
    let worker = std::env::var_os("SWEEPERSIM_UNICORN_WORKER")
        .map(Into::into)
        .unwrap_or_else(|| {
            let name = format!("sweepersim-unicorn-worker{}", std::env::consts::EXE_SUFFIX);
            let file = crate::test_files::build_dir().join(name);
            assert!(file.is_file(), "build the worker first");
            file
        });
    let dir = std::path::PathBuf::from(
        std::env::var_os("SWEEPERSIM_UNICORN_DIR").expect("set SWEEPERSIM_UNICORN_DIR"),
    );
    let library = dir.join(if cfg!(windows) {
        "unicorn.dll"
    } else {
        "libunicorn.2.dylib"
    });
    R16::program(worker, library, dir, program, options).unwrap()
}

#[test]
#[ignore = "needs SWEEPERSIM_UNICORN_DIR with the patched Unicorn and its shims, and the built worker"]
fn the_r16_echoes_and_toggles() {
    let mut chip = r16(linux_guest(), Options::default());
    any_chip_echoes_and_toggles(&mut chip, PER_MS, "UART2", "PG13");
    assert_eq!(chip.registers().len(), 2);
    assert_eq!(
        &*chip.read(0x4000_8000, 4).unwrap(),
        0xE308_1800u32.to_le_bytes()
    );
    assert!(chip.read(0x1000_0000, 4).is_err());
}

/// Turn the MMU on with RAM also where a kernel has its linear map, go there,
/// arm the timer 2 ms ahead and wait for it with interrupts masked. The timer's
/// instructions are a kernel's own: its value from r0, its control from r3.
fn idle_guest() -> Vec<u8> {
    [
        0xE304_0000u32, // movw r0, #0x4000
        0xE344_0000,    // movt r0, #0x4000: the translation table
        0xE300_1C02,    // movw r1, #0x0c02
        0xE344_1000,    // movt r1, #0x4000: a section of RAM, read and write
        0xE301_2000,    // movw r2, #0x1000
        0xE780_1002,    // str r1, [r0, r2]: at 0x40000000
        0xE303_2000,    // movw r2, #0x3000
        0xE780_1002,    // str r1, [r0, r2]: and at 0xc0000000
        0xEE02_0F10,    // mcr p15, 0, r0, c2, c0, 0: TTBR0
        0xE3A0_3001,    // mov r3, #1
        0xEE03_3F10,    // mcr p15, 0, r3, c3, c0, 0: domain 0 is a client
        0xEE11_3F10,    // mrc p15, 0, r3, c1, c0, 0
        0xE383_3001,    // orr r3, r3, #1
        0xEE01_3F10,    // mcr p15, 0, r3, c1, c0, 0: MMU on
        0xE308_4044,    // movw r4, #0x8044
        0xE34C_4000,    // movt r4, #0xc000
        0xE12F_FF14,    // bx r4
        0xE30B_0B80,    // at 0xc0008044: movw r0, #48000
        0xEE0E_0F12,    // mcr p15, 0, r0, c14, c2, 0: the timer's value
        0xE3A0_3001,    // mov r3, #1
        0xEE0E_3F32,    // mcr p15, 0, r3, c14, c2, 1: armed
        0xE320_F003,    // wfi
        0xEAFF_FFFD,    // b back to it
    ]
    .iter()
    .flat_map(|op| op.to_le_bytes())
    .collect()
}

#[test]
#[ignore = "needs SWEEPERSIM_UNICORN_DIR with the patched Unicorn and its shims, and the built worker"]
fn the_r16_promises_nothing_while_its_guest_may_sleep() {
    for beside in [false, true] {
        let options = Options {
            beside,
            ..Options::default()
        };
        let mut chip = r16(idle_guest(), options);
        let mut out = Vec::new();
        assert_eq!(chip.begin(PER_MS / 2).unwrap(), PER_MS / 2, "it runs code");
        // The timer's instructions cost a few ticks of their own.
        assert!(chip.finish(&mut out).unwrap() >= PER_MS / 2);
        let slept = chip.point("cpu.slept", PointKind::Circuit).unwrap();
        assert_eq!(chip.get(slept), Value::Open);
        assert_eq!(chip.begin(PER_MS).unwrap(), chip.now(), "it may sleep");
        let stopped = chip.finish(&mut out).unwrap();
        // The timer wakes it, 2 ms after it was armed in the first 0.5 ms.
        assert!(stopped > 2 * PER_MS && stopped < 3 * PER_MS, "{stopped}");
        assert!(chip
            .get(slept)
            .number()
            .is_some_and(|skipped| skipped > 0.0));
    }
}

#[test]
#[ignore = "needs SWEEPERSIM_UNICORN_DIR with the patched Unicorn and its shims, and the built worker"]
fn the_r16_says_that_its_worker_died_and_keeps_its_time() {
    let mut chip = r16(linux_guest(), Options::default());
    chip.begin(PER_MS).unwrap();
    chip.finish(&mut Vec::new()).unwrap();
    let pid = chip
        .report()
        .describe
        .split_once("pid=")
        .unwrap()
        .1
        .split(' ')
        .next()
        .unwrap()
        .to_owned();
    let kill = if cfg!(windows) {
        ("taskkill", ["/F", "/PID"])
    } else {
        ("kill", ["-9", "--"])
    };
    assert!(std::process::Command::new(kill.0)
        .args(kill.1)
        .arg(pid)
        .status()
        .unwrap()
        .success());
    // Posting may still succeed; the end of the slice cannot.
    let why = chip
        .begin(2 * PER_MS)
        .err()
        .or_else(|| chip.finish(&mut Vec::new()).err())
        .unwrap();
    assert!(why.to_string().contains("exited unexpectedly"), "{why}");
    assert_eq!(chip.now(), PER_MS);
}
