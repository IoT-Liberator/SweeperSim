// SPDX-License-Identifier: Apache-2.0
//! Motor currents, the fan and its errors.
use super::*;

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
    // What is written between two samples then falls where the time that a
    // span's duty is the mean over begins.
    run(&mut b, physics::SPAN - crate::world::ACTUATION_LEAD);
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
            pulses += events
                .iter()
                .filter(|e| {
                    matches!(
                        e,
                        cortexsim_core::system::VmEvent::TimCapture { tim: 8, ch: 3, .. }
                    )
                })
                .count();
        }
        pulses
    };
    assert_eq!(captures(&mut b, 0), 0);
    let startup = captures(&mut b, 50);
    for _ in 0..80 {
        captures(&mut b, 50);
    }
    let half = captures(&mut b, 50);
    assert!(half > startup);
    for _ in 0..80 {
        captures(&mut b, 100);
    }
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
    assert_eq!(
        b.chip.mcu.sys().p.gpio.borrow().analog_pin_value(2, 0),
        Some(0)
    );
}

/// Keep a close right-wall return throughout a complete current window.
/// The stock controller drives the wheels. Add the three cleaning commands
/// on the same UART and check actual CRC-validated replies from the MCU.
#[test]
#[ignore = "20 virtual minutes with a private M4.0.0 image at SWEEPERSIM_FIRMWARE"]
fn cleaning_at_a_close_wall_has_no_motor_errors() {
    let run_ticks = 1_210_000 * PER_MS;
    let opts = crate::Options {
        external: false,
        image: std::env::var_os("SWEEPERSIM_FIRMWARE").unwrap().into(),
        ram_kib: 64,
    };
    let mut b = McuHalf::load(&opts, crate::description::s50().clone()).unwrap();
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
            if channel != 2 {
                continue;
            }
            let Some(frame) = wire.push(byte as u8) else {
                continue;
            };
            for field in frame.tlvs() {
                let v = field.value;
                if field.kind == 0x40 && v == [12, 0] {
                    close += 1;
                }
                if !(0x50..=0x53).contains(&field.kind) {
                    continue;
                }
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
                    if gpio.analog_pin_value(2, 0) > Some(0)
                        && gpio.analog_pin_value(0, 3) > Some(0)
                    {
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
