// SPDX-License-Identifier: Apache-2.0
use super::*;
const S50: &str = include_str!("../../../../../robots/s50/robot.sdf");

fn parse(xml: &str) -> Result<Option<Config>, sweepersim_error::Error> {
    let doc = roxmltree::Document::parse(xml).unwrap();
    Config::parse(doc.descendants().find(|n| n.has_tag_name("model")).unwrap())
}

const CHARGE: ChargeLimits = ChargeLimits {
    charge_a: 1.5,
    voltage_v: 16.480,
    input_a: None,
};
const IDLE: ChargeLimits = ChargeLimits {
    charge_a: 0.,
    ..CHARGE
};

fn pack() -> Battery {
    Battery::new(parse(S50).unwrap().unwrap())
}

/// The S50's thermistor, current and voltage lines of the pack.
fn pins(battery: &Battery) -> [u16; 3] {
    let circuit = crate::description::s50().power_circuit.as_ref().unwrap();
    let [voltage, current, temperature] = circuit.pack(battery);
    [temperature, current, voltage]
}

#[test]
fn pilot_divider_is_optional_and_cannot_amplify() {
    let tag = "<sim:pilot_divider>4</sim:pilot_divider>";
    let undivided = parse(&S50.replace(tag, "")).unwrap().unwrap();
    assert!(undivided.pilot_divider.is_none());
    for value in ["0", "0.5", "NaN"] {
        let xml = S50.replace(
            tag,
            &format!("<sim:pilot_divider>{value}</sim:pilot_divider>"),
        );
        assert!(parse(&xml).is_err());
    }
}

#[test]
fn feedback_is_optional_and_uses_the_model() {
    assert_eq!(
        parse(include_str!("../../../../../robots/s6-pure/robot.sdf")).map_err(|e| e.to_string()),
        Ok(None)
    );
    assert!(parse(&S50.replace("<sim:knee_v>15.665", "<sim:knee_v>13")).is_err());
    let mut battery = pack();
    battery.sample(0., None, 0., IDLE);
    assert_eq!(battery.soc, 0.85);
    let [ntc, current, voltage] = pins(&battery);
    assert_eq!(ntc, 2048);
    assert!((150..170).contains(&(u32::from(current) * 3300 / 4096 * 25 / 4)));
    assert!((15600..15650).contains(&(u32::from(voltage) * 17679 / 4096)));
}

#[test]
fn motor_load_causes_sag_heating_and_faster_discharge() {
    let mut idle = pack();
    let mut running = pack();
    idle.sample(300., None, 0., CHARGE);
    let [cold, low, high] = pins(&idle);
    running.sample(300., None, 1800., CHARGE);
    let [warm, current, voltage] = pins(&running);
    assert!(running.soc < idle.soc && idle.soc < idle.cfg.initial_soc);
    // Housekeeping also draws more current at the loaded voltage.
    assert!(idle.soc - running.soc > 150. / 5200.);
    let amps = (running.cfg.initial_soc - running.soc) * 5.2 * 12.;
    let v = running.cfg.open_circuit_v(running.cfg.initial_soc) - amps * running.cfg.resistance_ohm;
    assert!(((amps - 1.8) * v - running.cfg.idle_w).abs() < 1e-10);
    assert!(voltage < high && current > low && warm < cold);
}

#[test]
fn dock_supply_obeys_charge_inhibit_current_voltage_and_power() {
    let mut b = pack();
    let dock = Some([20., 1.8]);
    let start = b.soc;
    b.sample(60., dock, 0., IDLE);
    assert_eq!(b.soc, start);
    assert_eq!(pins(&b)[1], 0);
    b.sample(60., dock, 0., CHARGE);
    assert!((b.soc - start - 25. / 5200.).abs() < 1e-12);
    let cc = pins(&b)[1];
    assert!((1495..=1505).contains(&(u32::from(cc) * 3300 / 4096 * 5)));
    let cv_mv = b.cfg.open_circuit_v(b.soc) * 1000. + 120.;
    b.sample(
        0.,
        dock,
        0.,
        ChargeLimits {
            voltage_v: cv_mv / 1000.,
            ..CHARGE
        },
    );
    assert!(pins(&b)[1] < cc && pins(&b)[1] > 0);
    b.sample(0., Some([20., 0.3]), 0., CHARGE);
    assert!((b.input_a - 0.3).abs() < 1e-10);
    let before = b.soc;
    b.sample(1., None, 0., CHARGE);
    assert!(b.soc < before);
}

#[test]
fn the_supply_values_follow_the_dock() {
    let mut b = pack();
    assert_eq!((b.input_v, b.input_a), (0.0, 0.0));
    b.sample(0., Some([20., 1.8]), 0., CHARGE);
    assert_eq!(b.input_v, 20.0);
    assert!(b.input_a > 0.);
    b.sample(0., None, 0., CHARGE);
    assert_eq!((b.input_v, b.input_a), (0.0, 0.0));
}

#[test]
fn zero_charge_disconnects_once_and_a_powered_dock_can_recover() {
    let mut b = pack();
    b.soc = 0.;
    for _ in 0..2 {
        b.sample(60., None, 1000., CHARGE);
        assert!(b.cut);
        assert_eq!(b.soc, 0.);
        assert_eq!(b.terminal_v, 0.);
        assert_eq!(pins(&b)[1..], [0, 0]);
    }
    b.sample(60., Some([20., 1.8]), 0., CHARGE);
    assert!(!b.cut && b.soc > 0. && b.terminal_v > b.cfg.cutoff_v);
    b.sample(1., None, 2000., CHARGE);
    assert!(b.cut && b.soc > 0.); // sag reaches cutoff before exhausted
    b.sample(1., None, 0., CHARGE);
    assert!(b.cut);
}

#[test]
fn overprogramming_cannot_bypass_taper_or_fill_beyond_capacity() {
    let mut b = pack();
    let charge = ChargeLimits {
        voltage_v: 17.,
        ..CHARGE
    };
    let mut previous = u16::MAX;
    for soc in [0.85, 0.98, 0.999, 1.] {
        b.soc = soc;
        b.sample(0., Some([20., 1.8]), 0., charge);
        let current = pins(&b)[1];
        assert!(current < previous && b.terminal_v <= b.cfg.charged_v);
        previous = current;
    }
    b.sample(300., Some([20., 1.8]), 0., charge);
    assert_eq!((b.soc, pins(&b)[1]), (1., 0));
    assert!(b.input_a > 0.);
}

#[test]
fn adapter_limit_can_require_battery_supplement() {
    let mut b = pack();
    let dock = Some([20., 1.8]);
    let limited = ChargeLimits {
        input_a: Some(0.256),
        ..CHARGE
    };
    b.sample(1., dock, 0., limited);
    assert!(b.soc > b.cfg.initial_soc);
    assert!((b.input_a - 0.256).abs() < 1e-12);
    b.sample(10., dock, 1000., limited);
    assert!(b.soc < b.cfg.initial_soc);
    assert!((b.input_a - 0.256).abs() < 1e-12);
}

#[test]
fn board_profile_controls_the_curve_breakpoint() {
    let xml = S50.replace("<sim:nominal_soc>0.5", "<sim:nominal_soc>0.4");
    let b = Battery::new(parse(&xml).unwrap().unwrap());
    assert_eq!(b.cfg.open_circuit_v(0.4), b.cfg.nominal_v);
}

#[test]
fn a_pack_charges_without_a_chip() {
    let mut pack = pack();
    let before = pack.soc;
    let limits = ChargeLimits {
        charge_a: 1.5,
        voltage_v: 16.480,
        input_a: None,
    };
    for _ in 0..1000 {
        pack.sample(1.0, Some([20.0, 2.0]), 0., limits);
    }
    assert!(pack.soc > before && pack.cell_a > 0.);
}
