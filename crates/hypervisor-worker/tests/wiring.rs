// SPDX-License-Identifier: Apache-2.0
//! The board text: wiring mistakes are refused, and points reach their parts.

use sweepersim_chip_rockchip_rk3308::Rk3308;
use sweepersim_hypervisor_worker::wiring::Wiring;
use sweepersim_worker_link::proto::Value;

fn refused(lines: &[&str]) -> String {
    let (mut chip, mut wiring) = (Rk3308::new(), Wiring::default());
    let (last, before) = lines.split_last().unwrap();
    for line in before {
        wiring.add(&mut chip, line).unwrap();
    }
    wiring.add(&mut chip, last).unwrap_err()
}

#[test]
fn mistakes_name_what_is_wrong() {
    for (lines, what) in [
        (&["a vl6180 I2C9 0x29"][..], "I2C9"),
        (&["a vl6180 I2C1 0x99"], "0x99"),
        (&["a pulses GPIO4_E2"], "GPIO4_E2"),
        (&["a reflective SARADC_IN0 dark=0.2"], "emitter="),
        (
            &["a vl6180 I2C1 0x29", "a vl6180 I2C1 0x2a"],
            "two parts called a",
        ),
        (&["a vl6180 I2C1 0x29", "b vl6180 I2C1 0x29"], "I2C1 0x29"),
        (&["a pulses GPIO4_B2", "b pulses GPIO4_B2"], "GPIO4_B2"),
    ] {
        let why = refused(lines);
        assert!(why.contains(what), "{lines:?}: {why}");
    }
}

#[test]
fn a_point_takes_only_its_kind() {
    let (mut chip, mut wiring) = (Rk3308::new(), Wiring::default());
    wiring
        .add(&mut chip, "imu icm43600 I2C2 0x69 int=GPIO4_D0")
        .unwrap();
    let accel = wiring.point("imu.accel").unwrap();
    assert!(wiring
        .set(&mut chip, accel, &Value::Numbers(vec![0.0, 0.0, 9.8]))
        .is_ok());
    for wrong in [Value::Numbers(vec![9.8]), Value::Share(0.5)] {
        assert!(wiring.set(&mut chip, accel, &wrong).is_err());
    }
    assert!(wiring.point("imu.range").is_err());
    let pad = wiring.point("GPIO0_A6").unwrap();
    assert_eq!(wiring.point("GPIO0_A6"), Ok(pad));
    assert!(wiring.set(&mut chip, pad, &Value::Level(false)).is_ok());
}
