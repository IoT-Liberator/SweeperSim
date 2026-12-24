// SPDX-License-Identifier: Apache-2.0
use super::*;
use crate::processor::Processor;

/// Bridges on, both wheels forward at `duty` of TIM3's period.
fn power(mcu: &s50_stm32::Mcu, duty: f64) {
    mcu.periph_write(0x4002_1018, 4, mcu.periph_read(0x4002_1018, 4) | (1 << 2) | (1 << 6));
    mcu.periph_write(0x4002_101c, 4, mcu.periph_read(0x4002_101c, 4) | (1 << 1));
    mcu.periph_write(0x4001_080c, 4, 1 << 11);
    mcu.periph_write(0x4000_042c, 4, 999);
    mcu.periph_write(0x4000_0420, 4, (1 << 12) | (1 << 8));
    mcu.periph_write(0x4000_0440, 4, (duty * 1000.0) as u32);
    mcu.periph_write(0x4000_043c, 4, (duty * 1000.0) as u32);
    mcu.periph_write(0x4001_180c, 4, 0x80);
    mcu.periph_write(0x4000_0400, 4, 1);
}

#[test]
fn robot_live_dock_masks_follow_visibility_and_clear_on_detach() {
    let mut b = McuHalf::default();
    b.chip.boot(&[], 64);
    let mut sample = |x: f64, yaw: f64, attached: bool| {
        let spec = if attached { crate::dock::fixture([1., 1.5, 0.]) } else { Default::default() };
        b.attach_scene((120, 60, 0.05), &".".repeat(7200), [1.+x, 1.5, yaw], None, &spec).unwrap();
        let end = b.ticks + physics::SPAN;
        run(&mut b, end);
        let row = b.take_robot_live().unwrap();
        assert_eq!(row.size, 184);
        assert_eq!(row.abi, 1);
        assert!(b.take_robot_live().is_none());
        row.flags & 0x0fff_1000
    };
    use std::f64::consts::PI;
    assert_eq!(sample(0.60, PI, true), 0x0231_1000);
    assert_eq!(sample(0.60, 0., true), 0x0030_1000);
    assert_eq!(sample(4., PI, true), latest_io::HAS_DOCK_IR);
    assert_eq!(sample(0.60, PI, false), 0);
}

#[test]
fn robot_live_dock_contact_pilot_and_current_are_independent() {
    let mut b = McuHalf::default();
    b.chip.boot(&[], 64);
    let grid = ".".repeat(3600);
    let pose = [1.232, 1.5, std::f64::consts::PI];
    let station = crate::dock::fixture([1., 1.5, 0.]);
    b.attach_scene((60, 60, 0.05), &grid, pose, None, &station).unwrap();
    let sample = |b: &mut McuHalf, ms: u64| {
        run(b, ms * PER_MS);
        let row = b.take_robot_live().unwrap();
        let battery = &b.world.charging.as_ref().unwrap().battery;
        let fields = row.flags & 0x3000_e000;
        let ir = row.flags & 0x0fff_1000;
        eprintln!("t={ms} ms dock={fields:08x} ir={ir:08x} A={:.6} SOC={:.10}", battery.cell_a, battery.soc);
        (fields, ir, battery.cell_a, battery.soc)
    };
    let pilot = sample(&mut b, 100);
    assert_eq!((pilot.0, pilot.1), (0x0000_e000, 0x0231_1000));
    let rated = sample(&mut b, 200);
    assert_eq!((rated.0, rated.1), (0x1000_6000, pilot.1));
    assert!(rated.2 < 0.); // detector high but supply gate off

    // Bare MCU only. Program the model's charger DACs through I2C1,
    // then close the S50 supply gate through GPIOE. Do not patch the
    // contact, charger state, sampled current or generated live flags.
    let mcu = &b.chip.mcu;
    for (reg, bit) in [(0x4002_1018, 6), (0x4002_101c, 21)] {
        mcu.periph_write(reg, 4, mcu.periph_read(reg, 4) | (1 << bit));
    }
    mcu.periph_write(0x4000_5400, 4, 1 | (1 << 8));
    assert_eq!(mcu.periph_read(0x4000_5414, 4), 1);
    mcu.periph_write(0x4000_5410, 4, 0x6a << 1);
    assert_eq!(mcu.periph_read(0x4000_5414, 4), 2);
    mcu.periph_read(0x4000_5418, 4);
    for byte in [10].into_iter().chain(1472_u16.to_le_bytes()).chain(16480_u16.to_le_bytes()) {
        mcu.periph_write(0x4000_5410, 4, u32::from(byte));
    }
    mcu.periph_write(0x4000_5400, 4, 1 | (1 << 9));
    let crh = mcu.periph_read(0x4001_1804, 4);
    mcu.periph_write(0x4001_1804, 4, (crh & !(15 << 16)) | (2 << 16));
    mcu.periph_write(0x4001_1810, 4, 1 << 12);
    assert!(mcu.gpio_read_output(4, 12));
    let charging = sample(&mut b, 250);
    assert_eq!((charging.0, charging.1), (0x3000_6000, pilot.1));
    assert!(charging.2 > 0. && charging.3 > rated.3);

    // Move the scene away while the same MCU and charger remain on.
    b.attach_scene((60, 60, 0.05), &grid, [1.6, pose[1], pose[2]], None, &station).unwrap();
    let separated = sample(&mut b, 300);
    assert_eq!((separated.0, separated.1), (0x0000_2000, pilot.1));
    assert!(separated.2 < 0. && separated.3 < charging.3);
    b.attach_scene((60, 60, 0.05), &grid, pose, None, &Default::default()).unwrap();
    let absent = sample(&mut b, 350);
    assert_eq!((absent.0, absent.1), (0, 0));
}

#[test]
fn observing_dock_ir_does_not_change_the_pin_timeline() {
    let trial = |observe: bool| {
        let mut b = McuHalf::default();
        b.chip.boot(&[], 64);
        b.attach_scene(
            (60, 60, 0.05), &".".repeat(3600), [1.232, 1.5, std::f64::consts::PI],
            None, &crate::dock::fixture([1., 1.5, 0.]),
        ).unwrap();
        let mut pins = Vec::new();
        let end = 320 * PER_MS;
        while b.ticks < end {
            b.advance_motion(true);
            if observe {
                if let Some(row) = b.take_robot_live() {
                    assert_eq!(row.flags & 0x0fff_1000, 0x0231_1000);
                }
            }
            let levels = [(2, 6), (4, 0), (1, 5), (4, 3)].map(|(p, n)| b.chip.mcu.gpio_read_input(p, n));
            let adc = [2, 5, 6].map(|n| b.chip.mcu.sys().p.gpio.borrow().analog_pin_value(0, n));
            pins.push((b.ticks, levels, adc));
            b.ticks = b.deadline(end);
        }
        pins
    };
    let observed = trial(true);
    assert!(observed.iter().any(|(_, pins, _)| *pins == [false, false, true, true]));
    assert!(observed.iter().any(|(_, pins, _)| *pins == [true, false, false, true]));
    assert_eq!(observed, trial(false));
}

#[test]
fn cold_bench_has_idle_shunts_before_first_drive() {
    let mut b = McuHalf::default();
    b.chip.boot(&[], 64);
    b.connect_power();
    assert!(b.motion.is_none());
    let gpio = b.chip.mcu.sys().p.gpio.borrow();
    let levels = [(2, 1), (2, 2), (2, 0), (2, 3), (0, 3)].map(|(p, n)| gpio.analog_pin_value(p, n));
    assert_eq!(levels, [Some(0); 5]);
}

#[test]
fn adc3_motor_currents_follow_the_powered_bridges() {
    let mut b = McuHalf::default();
    b.chip.boot(&[], 64);
    b.drive(0.0, 0.0);
    let sample = |b: &mut McuHalf| {
        run(b, b.ticks + physics::SPAN);
        let gpio = b.chip.mcu.sys().p.gpio.borrow();
        // ADC3 regular ranks 1..5, left, right, fan, main, side.
        [(2, 1), (2, 2), (2, 0), (2, 3), (0, 3)].map(|(p, n)| gpio.analog_pin_value(p, n))
    };
    assert_eq!(sample(&mut b), [Some(0); 5]);
    power(&b.chip.mcu, 0.5);
    let m = &b.chip.mcu;
    m.periph_write(0x4002_101c, 4, 0b1110); // TIM3/4/5
    m.periph_write(0x4001_180c, 4, 4); // PE2 fan power, left wheel reversed
    m.periph_write(0x4000_043c, 4, 250);
    for timer in [0x4000_0800, 0x4000_0c00] {
        m.periph_write(timer + 0x2c, 4, 99);
        m.periph_write(timer + 0x20, 4, 0x110);
        m.periph_write(timer, 4, 1);
    }
    m.periph_write(0x4000_0838, 4, 75);
    m.periph_write(0x4000_083c, 4, 25);
    m.periph_write(0x4000_0c38, 4, 50);
    // The previous span was at rest. The wheel current belongs to
    // the duty applied by physics, one span behind the sampled bridge.
    let cold = sample(&mut b);
    assert_eq!(&cold[..2], &[Some(0), Some(0)]);
    // All three cleaning shafts start from rest at the same tick.
    // Current initially exceeds the former steady PWM curves.
    for (i, code) in [1300, 672, 196].into_iter().enumerate() {
        assert!(cold[i + 2] > Some(code));
    }
    let v = b.world.charging.as_ref().unwrap().battery.terminal_v;
    let startup = sample(&mut b);
    for i in 2..5 {
        assert!(startup[i] > Some(0) && startup[i] < cold[i]);
    }
    // Starting from rest: |I| = |d| V / R at each shunt.
    for (i, duty) in [0.5, 0.25].into_iter().enumerate() {
        let code = (duty * v / 12. * 4096. / 1.32).round() as u16;
        assert!(startup[i].unwrap().abs_diff(code) <= 1);
    }
    b.chip.mcu.periph_write(0x4000_0820, 4, 0x100); // disable main only
    b.chip.mcu.periph_write(0x4000_083c, 4, 100);
    b.chip.mcu.periph_write(0x4000_0c00, 4, 0); // stop fan timer
    let turning = sample(&mut b);
    assert_eq!(&turning[2..4], &[Some(0), Some(0)]);
    assert!(turning[4] > startup[4]);
    // Same PWM but moving wheels now generate opposing EMF.
    assert!(turning[0] < startup[0] && turning[1] < startup[1]);
    b.chip.mcu.periph_write(0x4000_0c00, 4, 1);
    b.chip.mcu.periph_write(0x4001_080c, 4, 0); // PA11 drops both bridges
    let last = sample(&mut b);
    assert_eq!(&last[3..], &[Some(0), Some(0)]);
    assert!(last[2] > Some(0));
    let fan_only = sample(&mut b);
    assert!(fan_only[2] > Some(0));
    assert_eq!(fan_only, [Some(0), Some(0), fan_only[2], Some(0), Some(0)]);
    b.chip.mcu.periph_write(0x4001_180c, 4, 0);
    assert_eq!(sample(&mut b), [Some(0); 5]);
}

#[test]
fn fan_pulses_reach_tim8_and_reset_between_spans() {
    let mut b = McuHalf::default();
    b.chip.boot(&[], 64);
    b.drive(0.0, 0.0);
    let m = &b.chip.mcu;
    m.periph_write(0x4002_1018, 4, (1 << 13) | (1 << 6) | (1 << 4));
    m.periph_write(0x4002_101c, 4, 1 << 3);
    m.periph_write(0x4001_180c, 4, 4);
    m.periph_write(0x4000_0c2c, 4, 99);
    m.periph_write(0x4000_0c20, 4, 1 << 4);
    m.periph_write(0x4000_0c00, 4, 1);
    m.periph_write(0x4001_341c, 4, 1 << 8); // TIM8 CH4, every rising edge
    m.periph_write(0x4001_3420, 4, 1 << 12);
    m.periph_write(0x4001_3400, 4, 1);
    let captures = |b: &mut McuHalf, duty| {
        b.chip.mcu.periph_write(0x4000_0c38, 4, duty);
        let end = b.ticks + 10 * PER_MS;
        let mut pulses = 0;
        let mut events = Vec::new();
        while b.ticks < end {
            b.advance_motion(true);
            let next = b.deadline(end).min(b.ticks + 128);
            b.chip.mcu.step_batch((next - b.ticks) as u32);
            b.ticks = next;
            b.chip.mcu.take_events_into(&mut events);
            pulses += events.iter().filter(|e| matches!(e, s50_stm32::system::VmEvent::TimCapture { tim: 8, ch: 3, .. })).count();
        }
        pulses
    };
    assert_eq!(captures(&mut b, 0), 0);
    let startup = captures(&mut b, 50);
    for _ in 0..80 { captures(&mut b, 50); }
    let half = captures(&mut b, 50);
    assert!(half > startup);
    for _ in 0..80 { captures(&mut b, 100); }
    let full = captures(&mut b, 100);
    let speed = b.world.motors.fan_hz;
    assert!(full > half && (full as f64 - f64::from(speed) / 100.).abs() <= 1.);
    // Change diagnostic capture prescaler with the rotor still turning.
    b.chip.mcu.periph_write(0x4001_3420, 4, 0);
    assert_eq!(captures(&mut b, 100), 0);
    b.chip.mcu.periph_write(0x4001_341c, 4, 0x0d00);
    b.chip.mcu.periph_write(0x4001_3420, 4, 1 << 12);
    assert!(captures(&mut b, 100).abs_diff(full / 8) <= 1);
    let rotor = b.world.motors.rotor_speed;
    b.ticks += PER_MS / 3;
    b.chip.boot(&[], 64);
    b.restart_motion();
    assert_eq!(b.world.motors.rotor_speed, rotor);
    assert!(rotor[0] > 0.);
    assert!(!b.chip.mcu.gpio_read_input(2, 9));
    assert_eq!(b.chip.mcu.sys().p.gpio.borrow().analog_pin_value(2, 0), Some(0));
}

/// Keep a close right-wall return throughout a complete current window.
/// The stock controller drives the wheels. Add the three cleaning commands
/// on the same UART and check actual CRC-validated replies from the MCU.
#[test]
#[ignore = "20 virtual minutes with a private M4.0.0 image at SWEEPERSIM_FIRMWARE"]
fn cleaning_at_a_close_wall_has_no_motor_errors() {
    let run_ticks = 1_210_000 * PER_MS;
    let opts = crate::Options {
        external: false, trace: false, trace_duty: false,
        image: std::env::var_os("SWEEPERSIM_FIRMWARE").unwrap().into(), ram_kib: 64,
    };
    let mut b = McuHalf::load(&opts, crate::robot::s50().clone()).unwrap();
    b.drive(0.05, 0.0);
    let mut wire = sweepersim_s50_serial_link::Decoder::default();
    let (mut close, mut running) = (0, 0);
    let mut status = [0u8; 5];
    let mut reports = [0u32; 4];
    for ms in (0..run_ticks / PER_MS).step_by(20) {
        // Inject a 12 mm return at the ray boundary. PD9/PD11 still select PA0.
        b.motion.as_mut().unwrap().wall.set(2759);
        if ms >= 4000 && ms % 500 == 0 {
            for (kind, percent) in [(0xc1, 60), (0xc3, 70), (0xc4, 83)] {
                let bytes = b.motion.as_mut().unwrap().message(kind, &[percent, 0]);
                b.enqueue(b.ticks, bytes);
            }
        }
        while b.ticks < (ms + 20) * PER_MS {
            b.advance_batch(&opts, (ms + 20) * PER_MS).unwrap();
        }
        // Keep observing through minute 19 even if an earlier timeout occurred.
        for [_, channel, byte, _] in b.events.drain(..) {
            if channel != 2 { continue; }
            let Some(frame) = wire.push(byte as u8) else { continue };
            for field in frame.tlvs() {
                let v = field.value;
                if field.kind == 0x40 && v == [12, 0] { close += 1; }
                if !(0x50..=0x53).contains(&field.kind) { continue; }
                let i = usize::from(field.kind - 0x50);
                reports[i] += 1;
                if field.kind == 0x51 {
                    status[1] |= v[6];
                    status[4] |= v[7];
                } else {
                    status[i] |= v[4];
                }
                if field.kind == 0x52 && v[5] != 0 && v[2..4] != [0, 0] {
                    let gpio = b.chip.mcu.sys().p.gpio.borrow();
                    if gpio.analog_pin_value(2, 0) > Some(0) && gpio.analog_pin_value(0, 3) > Some(0) {
                        running += 1;
                    }
                }
            }
        }
    }
    eprintln!("motor reports={reports:?} status={status:?} close={close} driven={running}");
    assert_eq!(status, [0; 5]);
    assert!(reports.iter().all(|n| *n > 0) && close >= 60_000 && running >= 60_000);
}

/// A bench driving at a wall 0.25 m ahead, without firmware.
fn bench() -> McuHalf {
    bench_tracing(false)
}

fn bench_tracing(trace_duty: bool) -> McuHalf {
    let mut bench = McuHalf::default();
    bench.world.trace_duty = trace_duty;
    bench.chip.boot(&[], 64);
    bench.drive(0.0, 0.0);
    let grid: String = (0..40)
        .flat_map(|j| (0..40).map(move |i| (i, j)))
        .map(|(i, j)| if i == 0 || j == 0 || i == 39 || j == 39 { '#' } else { '.' })
        .collect();
    bench
        .attach_scene((40, 40, 0.05), &grid, [1.95 - 0.1765 - 0.25, 1.0, 0.0], None, &Default::default())
        .unwrap();
    power(&bench.chip.mcu, 0.6);
    assert!(crate::s50_wiring::motors::read_drive(&bench.chip, &bench.pinout) == [0.6; 2]);
    bench
}

/// Run the bench to `end` as advance_batch does, minus the CPU: act at
/// every deadline.
fn run(bench: &mut McuHalf, end: u64) {
    while bench.ticks < end {
        bench.advance_motion(true);
        let deadline = bench.deadline(end);
        assert!(deadline > bench.ticks);
        bench.ticks = deadline;
    }
}

#[test]
fn robot_live_tracks_bridge_commands_delivered_edges_and_pressed_bumper() {
    let mut bench = bench();
    run(&mut bench, 80 * physics::SPAN);
    // A change exactly at the boundary distinguishes the electrical
    // command from the preceding span's mean used to drive the solver.
    bench.chip.mcu.periph_write(0x4000_0440, 4, 125);
    bench.advance_motion(true);
    let row = bench.take_robot_live().unwrap();
    assert!(bench.take_robot_live().is_none());
    assert_eq!(row.ticks, bench.ticks);
    assert_eq!(row.duty, [0.125, 0.6]);
    assert_eq!(row.duty, crate::s50_wiring::motors::read_drive(&bench.chip, &bench.pinout));
    assert_eq!(bench.world.body.as_ref().unwrap().duty, [0.6; 2]);
    assert!(row.rim.iter().all(|v| *v > 0.0) && row.velocity[0] > 0.0);
    assert_eq!(row.bumper, 0);
    assert_eq!(row.flags & latest_io::IMU_VALID, 0);
    for (i, count) in row.pulses.into_iter().enumerate() {
        let rises = bench.events.iter().filter(|e| e[1] == 6 + i as u64 && e[2] == 1).count();
        assert!(rises > 0);
        assert_eq!(count, rises as u64);
    }
    bench.chip.mcu.periph_write(0x4000_0440, 4, 600);
    run(&mut bench, 800 * physics::SPAN);
    bench.advance_motion(true);
    let row = bench.take_robot_live().unwrap();
    assert_eq!(row.bumper, 0b11);
    for (i, pin) in [8, 10].into_iter().enumerate() {
        assert_eq!(row.bumper & (1 << i) != 0, bench.chip.mcu.gpio_read_input(3, pin));
    }
    let physics::Reply::Snapshot(s) = bench.world.physics.as_ref().unwrap().send(physics::Request::Snapshot) else {
        panic!()
    };
    assert!(row.travel_mm >= 4.5);
    assert!((row.travel_mm - s.compression[0].max(s.compression[1])).abs() < 1e-9);
}

/// The IMU of the description beside the bench's chip, as `start_mcu` puts it.
fn fit_imu(bench: &mut McuHalf) {
    let circuit = bench.pinout.circuits.iter().find(|c| c.part == "bmi160").unwrap().clone();
    bench.chip.attach(&circuit).unwrap();
    bench.points = crate::s50_wiring::circuits::Points::of(&bench.chip, &bench.pinout.circuits);
}

#[test]
fn robot_live_turn_matches_drdy_and_all_six_spi2_registers() {
    let mut bench = bench();
    // Opposed bridges, left reverse and right forward: positive yaw.
    bench.chip.mcu.periph_write(0x4001_180c, 4, 0);
    fit_imu(&mut bench);
    // A fresh device is suspended. Exercise the same SPI interface as
    // the MCU, configuring two normal, co-timed streams on INT1.
    let mcu = &bench.chip.mcu;
    mcu.periph_write(0x4001_0c04, 4, 0x4443_4444);
    mcu.periph_write(0x4001_0c10, 4, 1 << 12);
    mcu.periph_write(0x4000_3800, 2, 0x0344);
    for (reg, value) in [(0x51, 0x10), (0x53, 0x0a), (0x56, 0x80), (0x7e, 0x11), (0x7e, 0x15)] {
        mcu.periph_write(0x4001_0c14, 4, 1 << 12);
        mcu.periph_write(0x4000_380c, 2, reg);
        mcu.periph_write(0x4000_380c, 2, value);
        mcu.periph_write(0x4001_0c10, 4, 1 << 12);
    }
    mcu.step_batch((56 * PER_MS) as u32);
    // No slice ran, so the part is told here that its bus was talked to.
    let since = mcu.sys().effective_instruction_count();
    let name = bench.pinout.circuits.iter().find(|c| c.part == "bmi160").unwrap().name.clone();
    bench.chip.with_imu(&name, |imu| imu.transaction(0, since));
    let run_ticks = 160 * physics::SPAN;
    let opts = crate::Options {
        external: true, trace: false, trace_duty: false,
        image: Default::default(), ram_kib: 64, 
    };
    // Exercise the real latch and DRDY scheduler without running a CPU.
    while bench.ticks < run_ticks {
        bench.inject(&opts).unwrap();
        bench.ticks = bench.deadline(run_ticks);
        bench.chip.skip_to(bench.ticks);
    }
    bench.advance_motion(true);
    let row = bench.take_robot_live().unwrap();
    assert_ne!(row.flags & latest_io::IMU_VALID, 0);
    let rises: Vec<_> = bench.events.iter()
        .filter(|e| e[1] == 5 && e[2] == 1).map(|e| e[0]).collect();
    // One a period from the configuration on, short of the run's last tick.
    assert_eq!(rises.len(), 39);
    assert_eq!(row.imu_hz, 100);
    assert!(rises.windows(2).all(|p| (p[1] - p[0]) * u64::from(row.imu_hz) == 1000 * PER_MS));
    assert_eq!(row.duty, [-0.6, 0.6]);
    assert!(row.rim[0] < 0.0 && row.rim[1] > 0.0 && row.velocity[1] > 0.0);
    assert!(row.raw_gyro[2] > 0);
    // The test alone selects the BMI160 on PB12 and clocks out 0x0c..17.
    let mcu = &bench.chip.mcu;
    mcu.periph_write(0x4001_0c04, 4, 0x4443_4444);
    mcu.periph_write(0x4001_0c10, 4, 1 << 12);
    mcu.periph_write(0x4000_3800, 2, 0x0344);
    mcu.periph_write(0x4001_0c14, 4, 1 << 12);
    let exchange = |byte| {
        mcu.periph_write(0x4000_380c, 2, byte);
        mcu.periph_read(0x4000_380c, 2) as u8
    };
    exchange(0x8c);
    for word in row.raw_gyro.into_iter().chain(row.raw_accel) {
        assert_eq!(word, i16::from_le_bytes([exchange(0), exchange(0)]));
    }
}

/// The duties the spans of a free robot were integrated with, in order,
/// when the left wheel's compare register is `pulse` for `length` ticks
/// from `at` (full duty on the left only) and zero before and after.
/// The loop stops at every edge and at most 128 ticks apart, as the
/// board's does.
fn applied(at: u64, length: u64, spans: u64) -> Vec<[f64; 2]> {
    const CCR4: u32 = 0x4000_0440;
    let mut bench = McuHalf::default();
    bench.chip.boot(&[], 64);
    bench.drive(0.0, 0.0);
    power(&bench.chip.mcu, 0.0);
    let end = spans * physics::SPAN;
    let mut seen = Vec::new();
    let mut last = None;
    while bench.ticks < end {
        if bench.ticks == at {
            bench.chip.mcu.periph_write(CCR4, 4, 1000);
        }
        if bench.ticks == at + length {
            bench.chip.mcu.periph_write(CCR4, 4, 0);
        }
        bench.advance_motion(true);
        let body = bench.world.body.as_ref().unwrap();
        if body.next != last {
            last = body.next;
            seen.push(body.duty);
        }
        let edges = [at, at + length].into_iter().filter(|&t| t > bench.ticks);
        let deadline = edges.fold(bench.deadline(end).min(bench.ticks + 128), u64::min);
        assert!(deadline > bench.ticks);
        bench.ticks = deadline;
    }
    seen
}

#[test]
fn a_short_pulse_drives_by_its_length_wherever_it_falls_against_the_grid() {
    const PULSE: u64 = 43_200; // 0.6 ms
    let wanted = PULSE as f64 / physics::SPAN as f64;
    let grid = 10 * physics::SPAN;
    for offset in [0, 1_000, 72_000, 100_000, physics::SPAN - PULSE, physics::SPAN - PULSE + 1, 150_000, physics::SPAN - 1] {
        let seen = applied(grid + offset, PULSE, 14);
        let sum: f64 = seen.iter().map(|d| d[0]).sum();
        assert!((sum - wanted).abs() < 1e-12, "offset {offset}: {sum} vs {wanted}, {seen:?}");
        assert!(seen.iter().all(|d| d[1] == 0.0 && d[0] >= 0.0 && d[0] <= wanted + 1e-12));
        // At most two spans see it: the one after the span that holds
        // the pulse, and the one after that when it straddles a boundary.
        let driven: Vec<usize> = (0..seen.len()).filter(|&k| seen[k][0] != 0.0).collect();
        let first = 11 + usize::from(offset + PULSE > physics::SPAN && offset < physics::SPAN);
        let straddles = offset + PULSE > physics::SPAN;
        assert_eq!(driven, if straddles { vec![first - 1, first] } else { vec![first] }, "offset {offset}: {seen:?}");
    }
}

#[test]
fn a_pulse_across_a_boundary_is_split_by_time_in_the_bench() {
    const PULSE: u64 = 43_200;
    let before = 14_400; // 0.2 ms before the boundary at 11 spans
    let seen = applied(11 * physics::SPAN - before, PULSE, 14);
    let part = |ticks: u64| ticks as f64 / physics::SPAN as f64;
    // Spans start at boundary k; the pulse lies in spans 10 and 11 and
    // is applied one span later.
    assert_eq!(seen[11][0], part(before));
    assert!((seen[12][0] - part(PULSE - before)).abs() < 1e-15);
    assert!(seen.iter().enumerate().all(|(k, d)| matches!(k, 11 | 12) || *d == [0.0; 2]));
}

/// A sink the test can read back.
#[derive(Clone, Default)]
struct Sink(std::sync::Arc<std::sync::Mutex<Vec<u8>>>);

impl std::io::Write for Sink {
    fn write(&mut self, bytes: &[u8]) -> std::io::Result<usize> {
        self.0.lock().unwrap().extend_from_slice(bytes);
        Ok(bytes.len())
    }
    fn flush(&mut self) -> std::io::Result<()> {
        Ok(())
    }
}

#[test]
fn robot_live_concurrent_reader_changes_no_board_events_or_output_bytes() {
    use std::{sync::mpsc, thread};

    let trial = |slot: Option<&latest_io::Slot>| {
        let mut bench = bench_tracing(true);
        fit_imu(&mut bench);
        let sink = Sink::default();
        bench.world.body.as_mut().unwrap().trace.as_mut().unwrap().out = Box::new(sink.clone());
        let mut text = String::new();
        let end = 800 * physics::SPAN;
        while bench.ticks < end {
            bench.advance_motion(true);
            if bench.ticks % (4 * physics::SPAN) == 0 {
                let (g, a) = bench.world.imu().unwrap().0;
                bench.chip.with_imu("imu", |imu| imu.load(g, a));
            }
            if let Some(slot) = slot {
                if let Some(row) = bench.take_robot_live() {
                    if row.sequence == 1 {
                        slot.begin(row.run);
                    }
                    slot.publish(row);
                }
            }
            bench.watch_pins();
            if bench.ticks % (40 * physics::SPAN) == 0 {
                let m = bench.motion.as_ref().unwrap();
                m.describe(&bench.world, &mut text);
                m.inputs.describe(&crate::robot::s50().cliff, &mut text);
            }
            bench.ticks = bench.deadline(end);
        }
        assert_eq!(bench.motion.as_ref().unwrap().inputs.bumper(), 3);
        let trace = sink.0.lock().unwrap().clone();
        (bench.events, text, trace)
    };

    let without = trial(None);
    // A private slot keeps other tests' simultaneous workers independent.
    let slot = &latest_io::Slot::default();
    let with = thread::scope(|scope| {
        let (hold, done) = mpsc::channel::<()>();
        let reader = scope.spawn(move || {
            let mut copies = 0;
            while let Err(mpsc::TryRecvError::Empty) = done.try_recv() {
                if let Some(row) = slot.read() {
                    assert_eq!(row.ticks, (row.sequence - 1) * physics::SPAN);
                    copies += 1;
                }
            }
            copies
        });
        let output = trial(Some(slot));
        drop(hold);
        assert!(reader.join().unwrap() > 0);
        output
    });
    assert_eq!(slot.read().unwrap().sequence, 800);
    assert_eq!(with, without);
}

#[test]
fn the_duty_trace_belongs_to_its_bench() {
    let (mut traced, mut quiet) = (bench_tracing(true), bench_tracing(false));
    let sink = Sink::default();
    let other = Sink::default();
    traced.world.body.as_mut().unwrap().trace.as_mut().unwrap().out = Box::new(sink.clone());
    assert!(quiet.world.body.as_ref().unwrap().trace.is_none());
    // A second traced bench with its own sink must not see these lines.
    let mut third = bench_tracing(true);
    third.world.body.as_mut().unwrap().trace.as_mut().unwrap().out = Box::new(other.clone());
    run(&mut traced, 30 * physics::SPAN);
    run(&mut quiet, 30 * physics::SPAN);
    let text = String::from_utf8(sink.0.lock().unwrap().clone()).unwrap();
    assert!(text.starts_with("DUTY_TRACE v1 "), "{text}");
    assert!(text.lines().nth(1).unwrap().starts_with("DUTY_FIRST tick=0"));
    assert!(text.lines().filter(|l| l.starts_with("S ")).count() >= 25, "{text}");
    assert!(other.0.lock().unwrap().is_empty());
    // The untraced bench ran the same physics: same pose as the traced.
    let pose = |b: &McuHalf| b.world.body.as_ref().unwrap().pose.pose;
    assert_eq!(pose(&traced), pose(&quiet));
    assert!(quiet.world.body.as_ref().unwrap().trace.is_none());
}

/// A bench without a scene whose drive registers follow `writes`
/// (tick, address, value), traced, run to `end`; the trace it printed.
fn recorded(writes: &[(u64, u32, u32)], end: u64) -> String {
    let mut bench = bench_tracing(true);
    // Without a scene, bench() has attached none: this is the bench as
    // `applied` has it, with the left bridge at 0.
    power(&bench.chip.mcu, 0.0);
    let sink = Sink::default();
    bench.world.body.as_mut().unwrap().trace.as_mut().unwrap().out = Box::new(sink.clone());
    let mut pending = writes.iter().peekable();
    while bench.ticks < end {
        while pending.peek().is_some_and(|w| w.0 <= bench.ticks) {
            let &(_, address, value) = pending.next().unwrap();
            bench.chip.mcu.periph_write(address, 4, value);
        }
        bench.advance_motion(true);
        let edge = pending.peek().map_or(end, |w| w.0);
        let deadline = bench.deadline(end).min(bench.ticks + 128).min(edge.max(bench.ticks + 1));
        bench.ticks = deadline;
    }
    let text = String::from_utf8(sink.0.lock().unwrap().clone()).unwrap();
    text
}

/// Two 0.6 ms pulses with the wheels turning against each other, as the
/// dock's: one inside a span and one across a boundary, then about
/// a second of driving that changes its duty.
fn scenario() -> (Vec<(u64, u32, u32)>, u64) {
    const CCR3: u32 = 0x4000_043c;
    const CCR4: u32 = 0x4000_0440;
    const ODR: u32 = 0x4001_180c;
    let span = physics::SPAN;
    let mut writes = Vec::new();
    for start in [10 * span + 40_000, 30 * span - 14_400] {
        writes.extend([(start, ODR, 0x90), (start, CCR3, 1000), (start, CCR4, 1000)]);
        writes.extend([(start + 43_200, CCR3, 0), (start + 43_200, CCR4, 0), (start + 43_200, ODR, 0x80)]);
    }
    let drive = [(50, 500, 500), (150, 700, 400), (250, 200, 200), (310, 0, 0)];
    for (span_no, left, right) in drive {
        writes.extend([(span_no * span + 5_000, CCR4, left), (span_no * span + 5_000, CCR3, right)]);
    }
    (writes, 340 * span)
}

/// The fixture: `SWEEPERSIM_WRITE_DUTY_FIXTURE=FILE cargo test ... -- --ignored`
/// records the scenario into FILE; the committed one has no private data.
#[test]
#[ignore]
fn write_the_duty_trace_fixture() {
    let path = std::env::var("SWEEPERSIM_WRITE_DUTY_FIXTURE").expect("SWEEPERSIM_WRITE_DUTY_FIXTURE=FILE");
    let (writes, end) = scenario();
    std::fs::write(path, recorded(&writes, end)).unwrap();
}

#[test]
fn a_recorded_trace_replays_to_the_printed_pose() {
    let (writes, end) = scenario();
    let trace = recorded(&writes, end);
    let report = crate::physics::duty_replay::replay(&trace, None, crate::robot::s50().clone()).unwrap();
    assert_eq!(report.mismatches, 0, "{report:?}");
    assert!(report.spans >= 330 && report.elided > 0, "{report:?}");
    // The pose does move: the pulses twist the robot, the drive moves it.
    let last = trace.lines().filter(|l| l.starts_with("S ")).last().unwrap();
    let f: Vec<&str> = last.split(' ').collect();
    assert!(f[4].parse::<f64>().unwrap().abs() > 0.05, "{last}");
    // Different duty, different poses.
    // Change an applied duty, not the next window's diagnostic mean.
    let line = trace.lines().find(|line| {
        let mut fields = line.split_ascii_whitespace();
        fields.next() == Some("S") && fields.nth(1) == Some("0.7") && fields.next() == Some("0.4")
    }).unwrap();
    let other = trace.replacen(line, &line.replacen(" 0.7 0.4 ", " 0.7 0.41 ", 1), 1);
    assert_ne!(other, trace);
    assert!(crate::physics::duty_replay::replay(&other, None, crate::robot::s50().clone()).unwrap().mismatches > 0);
}

#[test]
#[cfg_attr(
    debug_assertions,
    ignore = "fixture recorded with the release profile: unoptimised builds differ in the last printed digit (sin_cos is lowered differently); run with --release"
)]
fn the_committed_trace_replays_to_the_printed_pose() {
    let trace = include_str!("../../../../../testdata/duty-trace-bench.txt");
    let report = crate::physics::duty_replay::replay(trace, None, crate::robot::s50().clone()).unwrap();
    #[cfg(not(any(
        all(target_arch = "x86_64", target_os = "windows", target_env = "msvc"),
        all(target_arch = "x86_64", target_os = "linux", target_env = "gnu")
    )))]
    assert_eq!(report.mismatches, 0, "{report:?}");
    #[cfg(all(target_arch = "x86_64", target_os = "windows", target_env = "msvc"))]
    {
        // Exact pose text from the same trace on the original engine
        // under MSVC. Also bound drift from the macOS recording (m, rad).
        assert_eq!(report.printed_poses, 0x4cef_b9c9_b753_c989, "{report:?}");
        let [x, y, yaw] = report.max_deviation;
        assert!(x < 1.1e-6 && y < 0.71e-6 && yaw < 5e-6, "{report:?}");
    }
    #[cfg(all(target_arch = "x86_64", target_os = "linux", target_env = "gnu"))]
    {
        // Same reference file and exact printed-pose check on Fedora x86_64.
        assert_eq!(report.printed_poses, 0xfe17_337c_ef79_1744, "{report:?}");
        let [x, y, yaw] = report.max_deviation;
        assert!(x < 0.61e-6 && y < 0.56e-6 && yaw < 5.6e-6, "{report:?}");
    }
    assert!(report.spans >= 330, "{report:?}");
    // What the fixture covers: both pulses and the drive.
    let spans: Vec<Vec<&str>> =
        trace.lines().filter(|l| l.starts_with("S ")).map(|l| l.split(' ').collect()).collect();
    assert!(spans.iter().any(|f| f[1] == "1800000" || f[1].starts_with("1800")), "pulse 1");
    assert!(spans.iter().filter(|f| f[2] != "0" && f[2] != "-1").count() > 200, "drive");
}

#[test]
fn a_constant_duty_reaches_the_physics_unchanged() {
    let mut bench = bench();
    let mut seen = Vec::new();
    let mut last = None;
    while bench.ticks < 40 * physics::SPAN {
        bench.advance_motion(true);
        let body = bench.world.body.as_ref().unwrap();
        if body.next != last {
            last = body.next;
            seen.push(body.duty);
        }
        let deadline = bench.deadline(40 * physics::SPAN).min(bench.ticks + 128);
        bench.ticks = deadline;
    }
    assert!(seen.len() >= 40 && seen.iter().all(|d| *d == [0.6; 2]), "{seen:?}");
}

fn pending(bench: &McuHalf) -> (Vec<physics::Event>, Vec<physics::Event>) {
    let phy = bench.world.physics.as_ref().unwrap();
    let physics::Reply::Snapshot(snap) = phy.send(physics::Request::LidarFlushSnapshot(bench.ticks)) else {
        panic!()
    };
    let body = bench.world.body.as_ref().unwrap();
    (body.pending.iter().copied().collect(), snap.pending)
}

#[test]
fn queued_inputs_apply_at_their_ticks_across_interval_ends() {
    const END: u64 = 800 * physics::SPAN;
    let mut whole = bench();
    run(&mut whole, END);
    let mut cut = bench();
    // Interval ends at arbitrary ticks, some inside spans, some on
    // queued ticks, a few of a single tick.
    let mut state = 0x9E37_79B9_7F4A_7C15_u64;
    let mut ends = 0;
    while cut.ticks < END {
        state ^= state << 13;
        state ^= state >> 7;
        state ^= state << 17;
        let length = match state % 4 {
            0 => 1,
            1 => state % 2_000,
            _ => state % 500_000,
        };
        let end = (cut.ticks + length.max(1)).min(END);
        run(&mut cut, end);
        let (queue, snapshot) = pending(&cut);
        assert_eq!(queue, snapshot, "at {}", cut.ticks);
        ends += 1;
    }
    let (w, c) = (whole.motion.as_ref().unwrap(), cut.motion.as_ref().unwrap());
    // Encoder edges as the bench logged them, at their own ticks.
    assert_eq!(whole.events, cut.events);
    assert_eq!(w.inputs.changes, c.inputs.changes);
    assert_eq!((w.pulses, w.inputs.bumper()), (c.pulses, c.inputs.bumper()));
    let edges = whole.events.iter().filter(|e| e[1] == 6 && e[2] == 1).count() as u64;
    println!(
        "{ends} interval ends; {edges} left pulses, switches {:02b}, changes {:?}",
        w.inputs.bumper(),
        w.inputs.changes
    );
    assert!(edges > 100 && edges == w.pulses[0]);
    assert_eq!(w.inputs.bumper(), 0b11, "the robot reached the wall");
}

#[test]
fn a_restart_drops_the_queue_and_keeps_the_schedule() {
    let mut bench = bench();
    // Into the wall, then stop at an instant inside a span with
    // changes still queued.
    run(&mut bench, 700 * physics::SPAN);
    power(&bench.chip.mcu, 0.0);
    run(&mut bench, 760 * physics::SPAN + 12_345);
    let grid = |b: &McuHalf| b.world.body.as_ref().map(|b| (b.next, b.started)).unwrap();
    let before = grid(&bench);
    assert_eq!(bench.motion.as_ref().unwrap().inputs.bumper(), 0b11);
    bench.restart_motion();
    let (queue, snapshot) = pending(&bench);
    // Only the switches and the wall code, again, for the restarted board.
    let switch = |side| physics::Event {
        tick: bench.ticks,
        signal: physics::Signal::Bumper { side, closed: true },
    };
    let wall = physics::Event {
        tick: bench.ticks,
        signal: physics::Signal::Wall { level: 1023. / 4096. },
    };
    assert_eq!(queue, [switch(0), switch(1), wall]);
    assert_eq!(snapshot, queue);
    let m = bench.motion.as_ref().unwrap();
    assert_eq!((grid(&bench), m.inputs.bumper()), (before, 0));
    run(&mut bench, 800 * physics::SPAN);
    assert_eq!(bench.motion.as_ref().unwrap().inputs.bumper(), 0b11);
}

/// One stop of the bench: its tick and the board's PD8 / PD10 pins as they
/// read after delivery.
struct Stop {
    tick: u64,
    pins: [bool; 2],
}

/// Run the bench as `run` does, stopping at every deadline, until
/// `until` holds or `end`; the bumper events seen in the queue (each
/// once, with the span it came from) and every stop.
fn watch(
    bench: &mut McuHalf,
    end: u64,
    until: impl Fn(&McuHalf) -> bool,
) -> (Vec<(u64, physics::Event)>, Vec<Stop>) {
    let mut events: Vec<(u64, physics::Event)> = Vec::new();
    let mut stops = Vec::new();
    while bench.ticks < end && !until(bench) {
        bench.advance_motion(true);
        let body = bench.world.body.as_ref().unwrap();
        let span = body.next.unwrap() - physics::SPAN;
        for e in &body.pending {
            if matches!(e.signal, physics::Signal::Bumper { .. }) && !events.iter().any(|(_, seen)| seen == e) {
                events.push((span, *e));
            }
        }
        stops.push(Stop {
            tick: bench.ticks,
            pins: [bench.chip.mcu.gpio_read_input(3, 8), bench.chip.mcu.gpio_read_input(3, 10)],
        });
        let deadline = bench.deadline(end);
        assert!(deadline > bench.ticks);
        bench.ticks = deadline;
    }
    (events, stops)
}

/// The pins at the last stop before `tick` and at the stop at `tick`.
fn pins_around(stops: &[Stop], tick: u64, side: usize) -> (bool, bool) {
    let at = stops.iter().position(|s| s.tick == tick).unwrap_or_else(|| panic!("no stop at {tick}"));
    assert!(at > 0);
    (stops[at - 1].pins[side], stops[at].pins[side])
}

/// A bumper press the physics produced reaches PD8 / PD10 at the tick it
/// is stamped with, inside the span it was computed for and not at the
/// span's boundary; backing away releases it the same way.
#[test]
fn a_bumper_contact_reaches_the_pins_at_its_stamped_tick() {
    const ODR: u32 = 0x4001_180c;
    let mut bench = bench();
    // Into the wall until both switches have closed.
    let (events, stops) = watch(&mut bench, 1200 * physics::SPAN, |b| b.motion.as_ref().unwrap().inputs.bumper() == 0b11);
    assert_eq!(bench.motion.as_ref().unwrap().inputs.bumper(), 0b11, "the robot reached the wall");
    let mut pressed = [0u64; 2];
    for side in 0..2 {
        let presses: Vec<_> = events
            .iter()
            .filter(|(_, e)| matches!(e.signal, physics::Signal::Bumper { side: k, closed: true } if k == side))
            .collect();
        assert_eq!(presses.len(), 1, "side {side}: {events:?}");
        let &(span, event) = presses[0];
        // (a) Queued with a tick inside the span in which contact happened.
        assert!(event.tick > span && event.tick < span + physics::SPAN, "{event:?} in span {span}");
        // (b) The pin is open at every stop before the tick, closed from it.
        let (before, at) = pins_around(&stops, event.tick, side);
        assert!(!before && at, "side {side}: {before} {at}");
        assert!(stops.iter().filter(|s| s.tick < event.tick).all(|s| !s.pins[side]));
        assert!(stops.iter().filter(|s| s.tick >= event.tick).all(|s| s.pins[side]));
        // Not at a span boundary: the tick lies strictly inside the span,
        // and the bench stopped there (it is a batch deadline).
        assert_ne!(event.tick % physics::SPAN, 0);
        pressed[side] = event.tick;
    }
    // (c) Back away: both wheels reverse. The releases arrive the same way.
    bench.chip.mcu.periph_write(ODR, 4, 0x10);
    assert_eq!(crate::s50_wiring::motors::read_drive(&bench.chip, &bench.pinout), [-0.6; 2]);
    let from = bench.ticks;
    let (events, stops) = watch(&mut bench, from + 1200 * physics::SPAN, |b| b.motion.as_ref().unwrap().inputs.bumper() == 0);
    assert_eq!(bench.motion.as_ref().unwrap().inputs.bumper(), 0, "the robot backed off the wall");
    for side in 0..2 {
        let releases: Vec<_> = events
            .iter()
            .filter(|(_, e)| matches!(e.signal, physics::Signal::Bumper { side: k, closed: false } if k == side))
            .collect();
        assert_eq!(releases.len(), 1, "side {side}: {events:?}");
        let &(span, event) = releases[0];
        assert!(event.tick > pressed[side] && event.tick >= from);
        assert!(event.tick > span && event.tick < span + physics::SPAN, "{event:?} in span {span}");
        let (before, at) = pins_around(&stops, event.tick, side);
        assert!(before && !at, "side {side}: {before} {at}");
        assert!(stops.iter().filter(|s| s.tick < event.tick).all(|s| s.pins[side]));
        assert!(stops.iter().filter(|s| s.tick >= event.tick).all(|s| !s.pins[side]));
    }
    println!("pressed at {pressed:?}, bumper changes {:?}", bench.motion.as_ref().unwrap().inputs.changes);
}

#[test]
fn attach_clearance_uses_the_board_profiles_collision_height() {
    let soft = std::env::temp_dir().join(format!("clearance-{}.xml", std::process::id()));
    std::fs::write(&soft, r#"<soft><upholstery center="1.5 1.5 0.20" size="1 1 0.10"/></soft>"#).unwrap();
    let ground = crate::scene::geometry_files::GroundSpec { soft: Some(soft.clone()), ..Default::default() };
    let attach = |robot| {
        let mut b = McuHalf::for_robot(robot).unwrap();
        b.chip.boot(&[], 64);
        b.attach_scene((3, 3, 1.), ".........", [1.5, 1.5, 0.], None, &ground)
    };
    // A 15 cm gap admits the regular body. Raise only the test profile's
    // collision volume, retaining the same radius, start and room.
    let mut high = crate::robot::resolve_value("roborock_s50").unwrap().robot;
    high.model.links[0].pose[2] += 0.12;
    let result = attach(high.into());
    let regular = attach(crate::robot::s50().clone());
    std::fs::remove_file(soft).unwrap();
    regular.unwrap();
    assert_eq!(result.unwrap_err(), "scene start overlaps obstacle or boundary");
}

#[test]
fn a_scene_with_a_mesh_is_refused_where_the_body_has_no_room() {
    let dir = std::env::temp_dir().join(format!("sweepersim attach mesh {}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let grid = ".".repeat(40 * 40);
    // A 2 m floor and a box 0.5 m wide, 0.2 m high, from x = 1.25 m.
    let quad = |a: [f64; 3], b: [f64; 3], c: [f64; 3], d: [f64; 3]| {
        [[a, b, c], [a, c, d]].map(|t| t.iter().flatten().map(|v| v.to_string()).collect::<Vec<_>>().join(" "))
    };
    let floor = quad([0., 0., 0.], [2., 0., 0.], [2., 2., 0.], [0., 2., 0.]);
    let (x0, x1, y0, y1, h) = (1.25, 1.75, 0.75, 1.25, 0.2);
    let mut walls = Vec::new();
    walls.extend(quad([x0, y0, 0.], [x0, y1, 0.], [x0, y1, h], [x0, y0, h]));
    walls.extend(quad([x1, y0, 0.], [x1, y0, h], [x1, y1, h], [x1, y1, 0.]));
    walls.extend(quad([x0, y0, 0.], [x0, y0, h], [x1, y0, h], [x1, y0, 0.]));
    walls.extend(quad([x0, y1, 0.], [x1, y1, 0.], [x1, y1, h], [x0, y1, h]));
    walls.extend(quad([x0, y0, h], [x0, y1, h], [x1, y1, h], [x1, y0, h]));
    let mesh = dir.join("box.mesh");
    std::fs::write(&mesh, format!("mesh1 40 40 0.05 {grid}\n2\n{}\n{}\n{}\n0\n", floor.join("\n"), walls.len(), walls.join("\n")))
        .unwrap();
    let ground = crate::scene::geometry_files::GroundSpec { mesh: Some(mesh), surface: None, soft: None, dock: None };
    let mut bench = McuHalf::default();
    bench.chip.boot(&[], 64);
    bench.drive(0.0, 0.0);
    // The shell would reach into the box.
    let refused = bench.attach_scene((40, 40, 0.05), &grid, [1.1, 1.0, 0.0], None, &ground).unwrap_err();
    assert_eq!(refused, "scene start overlaps obstacle or boundary");
    assert!(!bench.world.has_room());
    // Clear of it, the scene attaches; the grid alone has no such check.
    bench.attach_scene((40, 40, 0.05), &grid, [0.6, 1.0, 0.0], None, &ground).unwrap();
    assert!(bench.world.has_room());
    bench.attach_scene((40, 40, 0.05), &grid, [1.1, 1.0, 0.0], None, &Default::default()).unwrap();
    std::fs::remove_dir_all(&dir).unwrap();
}
