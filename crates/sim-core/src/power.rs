// SPDX-License-Identifier: Apache-2.0
//! Battery, charge sensing and thermistor. The physical pack survives scene
//! changes. The MCU independently estimates charge and produces reports.

use s50_stm32::ext_devices::bq24773::Limits;
use roxmltree::Node;
use s50_stm32::Mcu;

/// Call after board reset, before the MCU starts its ADC scan.
pub fn init_adc(mcu: &Mcu) {
    // Assume a board-wide settling time constant of four ADC cycles.
    // With 41 cycles per ADC1 conversion, tau=4 leaves <0.15 LSB from
    // the preceding rank even at full scale (PA7 floor LED response -> PA5).
    mcu.adc_set_rc_tau(4);
}

/// Legacy operating point for robots without a pack model.
pub fn init(mcu: &Mcu) {
    init_adc(mcu);
    // Replay one off-dock triplet from the pilot UART2 log. Current,
    // voltage and temperature stay fixed as the simulated wheels turn.
    const PORT_A: u32 = 0;
    mcu.gpio_set_analog(PORT_A, 5, 106); // ADC1 rank 5, pack current
    mcu.gpio_set_analog(PORT_A, 6, 3608); // ADC1 rank 6, pack voltage
    mcu.gpio_set_analog(PORT_A, 2, 2070); // ADC3 rank 7, thermistor
}

/// Optional electrical description. SI units except nameplate mAh and °C.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Config {
    pub rtc_epoch: u32,
    pub rtc_hz: u32,
    pub rtc_marker: u16,
    pub contact: [u32; 2],
    pub gate: [u32; 2],
    pub pilot_divider: Option<f64>,
    pub mux_pin: [u32; 2],
    pub selects: [[u32; 2]; 2],
    /// In order: wall, pack ID, adapter current and adapter voltage.
    pub phases: [[bool; 2]; 4],
    pub bus: u32,
    pub address: u8,
    pub(crate) temperature_pin: [u32; 2],
    pub(crate) current_pin: [u32; 2],
    pub(crate) voltage_pin: [u32; 2],
    nominal_soc: f64,
    pub(crate) capacity_mah: f64,
    idle_w: f64,
    initial_soc: f64,
    knee_soc: f64,
    cutoff_v: f64,
    nominal_v: f64,
    knee_v: f64,
    pub(crate) charged_v: f64,
    resistance_ohm: f64,
    efficiency: f64,
    ambient_c: f64,
    thermal_k_per_w: f64,
    thermal_tau_s: f64,
    ntc_beta_k: f64,
    pack_id_v: f64,
    adc_v: f64,
    pack_scale_v: f64,
    discharge_a_per_v: f64,
    charge_a_per_v: f64,
    input_scale_v: f64,
    input_scale_a: f64,
}

fn child<'a, 'b>(n: Node<'a, 'b>, name: &str) -> Option<Node<'a, 'b>> {
    n.children()
        .find(|c| c.has_tag_name(("urn:iot-liberator:sim", name)))
}

impl Config {
    pub(crate) fn parse(model: Node<'_, '_>) -> Result<Option<Self>, String> {
        let Some(pack) = child(model, "power_and_battery") else {
            return Ok(None);
        };
        let Some(e) = child(pack, "battery_feedback") else {
            return Ok(None);
        };
        let read = |n, name: &str| {
            child(n, name)
                .and_then(|v| v.text())
                .and_then(|s| s.trim().parse::<f64>().ok())
                .filter(|v| v.is_finite())
                .ok_or_else(|| format!("power_and_battery/{name}: missing or invalid"))
        };
        let num = |name| read(e, name);
        let load = child(pack, "power_consumption_watts")
            .ok_or("power_and_battery: missing power_consumption_watts")?;
        let integer = |tag: &str| {
            child(e, tag)
                .and_then(|n| n.text())
                .and_then(|s| match s.trim().strip_prefix("0x") {
                    Some(hex) => u32::from_str_radix(hex, 16).ok(),
                    None => s.trim().parse::<u32>().ok(),
                })
                .ok_or_else(|| format!("invalid {tag}"))
        };
        let pin = |tag: &str| {
            let pair = crate::dock::numbers::<2>(e, tag)?;
            let [port, pin] = pair.map(|v| v as u32);
            if [port, pin].map(f64::from) != pair || port > 6 || pin > 15 {
                return Err(format!("invalid GPIO in {tag}"));
            }
            Ok([port, pin])
        };
        let phase = |tag| {
            let pair = crate::dock::numbers::<2>(e, tag)?;
            if pair.iter().any(|&v| v != 0. && v != 1.) {
                return Err(format!("invalid selector levels in {tag}"));
            }
            Ok(pair.map(|v| v != 0.))
        };
        let cfg = Self {
            rtc_marker: integer("rtc_marker")?
                .try_into()
                .map_err(|_| "invalid rtc_marker")?,
            temperature_pin: pin("temperature_pin")?,
            current_pin: pin("current_pin")?,
            voltage_pin: pin("voltage_pin")?,
            contact: pin("contact_pin")?,
            gate: pin("supply_gate")?,
            pilot_divider: child(e, "pilot_divider").map(|_| num("pilot_divider")).transpose()?,
            mux_pin: pin("mux_pin")?,
            selects: [pin("selector_0")?, pin("selector_1")?],
            phases: [
                phase("wall_phase")?,
                phase("id_phase")?,
                phase("current_phase")?,
                phase("voltage_phase")?,
            ],
            bus: integer("charger_bus")?,
            address: integer("charger_address")?
                .try_into()
                .map_err(|_| "invalid charger_address")?,
            nominal_soc: num("nominal_soc")?,
            rtc_epoch: integer("rtc_epoch")?,
            rtc_hz: integer("rtc_hz")?,
            capacity_mah: read(pack, "capacity_mah")?,
            idle_w: read(load, "idle_standby")?,
            initial_soc: num("initial_soc")?,
            knee_soc: num("knee_soc")?,
            cutoff_v: read(pack, "voltage_cutoff")?,
            nominal_v: read(pack, "voltage_nominal")?,
            knee_v: num("knee_v")?,
            charged_v: num("charged_v")?,
            resistance_ohm: num("resistance_ohm")?,
            efficiency: num("charger_efficiency")?,
            ambient_c: num("ambient_c")?,
            thermal_k_per_w: num("thermal_k_per_w")?,
            thermal_tau_s: num("thermal_tau_s")?,
            ntc_beta_k: num("ntc_beta_k")?,
            pack_id_v: num("pack_id_v")?,
            adc_v: num("adc_v")?,
            pack_scale_v: num("pack_scale_v")?,
            discharge_a_per_v: num("discharge_a_per_v")?,
            charge_a_per_v: num("charge_a_per_v")?,
            input_scale_v: num("input_scale_v")?,
            input_scale_a: num("input_scale_a")?,
        };
        if cfg
            .phases
            .iter()
            .enumerate()
            .any(|(i, v)| cfg.phases[..i].contains(v))
            || cfg.selects[0] == cfg.selects[1]
            || !matches!(cfg.bus, 1 | 2)
            || cfg.address > 127
            || cfg.rtc_hz == 0
        {
            return Err("battery_feedback: invalid mux, I2C bus, address or RTC rate".into());
        }
        if !(0.0..=1.0).contains(&cfg.initial_soc)
            || cfg.nominal_soc <= 0.
            || cfg.knee_soc <= cfg.nominal_soc
            || cfg.knee_soc >= 1.0
            || !(0.0 < cfg.cutoff_v
                && cfg.cutoff_v < cfg.nominal_v
                && cfg.nominal_v < cfg.knee_v
                && cfg.knee_v < cfg.charged_v
                && cfg.charged_v <= read(pack, "voltage_full")?)
            || cfg.idle_w < 0.0
            || cfg.efficiency > 1.0
            || cfg.ambient_c <= -273.15
            || cfg.pack_id_v > cfg.adc_v
            || cfg.pilot_divider.is_some_and(|ratio| ratio < 1.)
            || cfg.thermal_k_per_w < 0.0
            || [
                cfg.capacity_mah,
                cfg.resistance_ohm,
                cfg.efficiency,
                cfg.thermal_tau_s,
                cfg.ntc_beta_k,
                cfg.pack_id_v,
                cfg.adc_v,
                cfg.pack_scale_v,
                cfg.discharge_a_per_v,
                cfg.charge_a_per_v,
                cfg.input_scale_v,
                cfg.input_scale_a,
            ]
            .iter()
            .any(|&v| v <= 0.0)
        {
            return Err("power_and_battery: invalid pack curve, load or conversion scale".into());
        }
        Ok(Some(cfg))
    }

    fn open_circuit_v(&self, soc: f64) -> f64 {
        let (lo, hi, a, b) = if soc < self.nominal_soc {
            (0., self.nominal_soc, self.cutoff_v, self.nominal_v)
        } else if soc < self.knee_soc {
            (self.nominal_soc, self.knee_soc, self.nominal_v, self.knee_v)
        } else {
            (self.knee_soc, 1., self.knee_v, self.charged_v)
        };
        a + (b - a) * (soc - lo) / (hi - lo)
    }
}

/// 12-bit sample, with full scale saturating at the highest representable code.
fn adc(fraction: f64) -> u16 {
    (fraction * 4096.).round().clamp(0., 4095.) as u16
}

pub(crate) struct Battery {
    pub cfg: Config,
    pub terminal_v: f64,
    /// Contact voltage present at the detector while the power path is open.
    pub detector_v: Option<f64>,
    pub(crate) cut: bool,
    pub(crate) soc: f64,
    /// Signed current from the last pack solve, positive while charging.
    pub(crate) cell_a: f64,
    pub(crate) temp_c: f64,
    pub(crate) input_v: f64,
    pub(crate) input_a: f64,
}

impl Battery {
    pub(crate) fn new(cfg: Config) -> Self {
        Self {
            terminal_v: cfg.open_circuit_v(cfg.initial_soc),
            detector_v: None,
            cut: false,
            cell_a: 0.,
            soc: cfg.initial_soc,
            temp_c: cfg.ambient_c,
            cfg,
            input_v: 0.,
            input_a: 0.,
        }
    }

    /// One physics span. The dock powers housekeeping first. Excess power
    /// reaches the cells only if requested by the charger's current and
    /// voltage registers. The series resistance gives both sag and CV taper.
    pub(crate) fn sample(
        &mut self,
        mcu: &Mcu,
        seconds: f64,
        supply: Option<[f64; 2]>,
        motors_ma: f64,
        limits: Limits,
    ) {
        let c = &self.cfg;
        let ocv = c.open_circuit_v(self.soc);
        let motor_a = motors_ma / 1000.;
        let [v, rated_a] = supply.unwrap_or_default();
        let max_a = limits.input_a.map_or(rated_a, |a| a.min(rated_a));
        // Positive cell current charges. At the loaded terminal voltage U:
        //   (I + I_motors) U + P_idle = P_available,  U = OCV + I R.
        // Use the higher-voltage root in both directions. The charger can
        // draw less than its input ceiling once a DAC or CV limit binds.
        let net_w = v * max_a * c.efficiency - c.idle_w;
        let r = c.resistance_ohm;
        let e = ocv - motor_a * r;
        let discriminant = e * e + 4. * r * net_w;
        let loaded_v = (e + discriminant.max(0.).sqrt()) * 0.5;
        let cv = (limits.voltage_v.min(c.charged_v) - ocv) / r;
        let mut amps = ((loaded_v - ocv) / r).min(limits.charge_a).min(cv.max(0.));
        let next_soc = (self.soc + amps * seconds / (3.6 * c.capacity_mah)).clamp(0., 1.);
        let depleted = next_soc == 0. || c.open_circuit_v(next_soc) + amps * r <= c.cutoff_v;
        // A collapsed or depleted pack disconnects until a supply can
        // support the load. The guest still runs, so it can observe zero
        // volts. Actual rail shutdown belongs to the board power model.
        if discriminant < 0.
            || (amps < 0. && (depleted || self.cut))
            || (amps == 0. && self.soc == 0. && v == 0.)
        {
            if !self.cut {
                eprintln!("BATTERY_CUTOFF soc={:.6} loaded_v={:.3} cells disconnected, guest still running", self.soc, loaded_v);
                self.soc = next_soc;
            }
            self.cut = true;
            amps = 0.;
            self.terminal_v = 0.;
        } else {
            self.cut = false;
            self.soc = next_soc;
            self.terminal_v = (c.open_circuit_v(self.soc) + amps * r).min(c.charged_v);
        }
        self.cell_a = amps;
        self.input_v = v;
        self.input_a = if v > 0. {
            let load_w = c.idle_w + (motor_a + amps) * (ocv + amps * r);
            (load_w / (c.efficiency * v)).clamp(0., max_a)
        } else {
            0.
        };
        let equilibrium = c.ambient_c + amps * amps * r * c.thermal_k_per_w;
        self.temp_c += (equilibrium - self.temp_c) * (1. - (-seconds / c.thermal_tau_s).exp());

        // The NTC and pull-up have equal resistance at 25 °C. Only the ratio
        // is needed. The firmware uses different current gains on and off supply.
        let ratio = (c.ntc_beta_k * (1. / (self.temp_c + 273.15) - 1. / 298.15)).exp();
        let gain = if v > 0. {
            c.charge_a_per_v
        } else {
            c.discharge_a_per_v
        };
        let drive =
            |[port, pin]: [u32; 2], value| mcu.gpio_set_analog(port, pin, adc(value).into());
        drive(c.temperature_pin, ratio / (1. + ratio));
        drive(c.current_pin, amps.abs() / (c.adc_v * gain));
        drive(c.voltage_pin, self.terminal_v / c.pack_scale_v);
    }

    /// The pre-switch saturation is an inferred detector response.
    /// The wall receiver supplies the remaining phase.
    pub(crate) fn mux(&self, select: [bool; 2], switched: bool) -> Option<u16> {
        let c = &self.cfg;
        let [_, id, current, voltage] = c.phases;
        if select == id {
            Some(adc(c.pack_id_v / c.adc_v))
        } else if select == current {
            Some(adc(self.input_a / c.input_scale_a))
        } else if select == voltage {
            let v = self.detector_v.unwrap_or(self.input_v);
            Some(adc(if switched {
                v / c.input_scale_v
            } else if let Some((v, divider)) = self.detector_v.zip(c.pilot_divider) {
                v / (divider * c.adc_v)
            } else {
                // Legacy stations present the full supply immediately.
                f64::from(v > 0.)
            }))
        } else {
            None
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    const S50: &str = include_str!("../../../robots/roborock-s50.sdf");

    fn parse(xml: &str) -> Result<Option<Config>, String> {
        let doc = roxmltree::Document::parse(xml).unwrap();
        Config::parse(doc.descendants().find(|n| n.has_tag_name("model")).unwrap())
    }

    const CHARGE: Limits = Limits {
        charge_a: 1.5,
        voltage_v: 16.480,
        input_a: None,
    };
    const IDLE: Limits = Limits {
        charge_a: 0.,
        ..CHARGE
    };

    fn pack() -> Battery {
        Battery::new(parse(S50).unwrap().unwrap())
    }

    fn board() -> Mcu {
        let mut mcu = Mcu::default();
        mcu.init();
        init(&mcu);
        mcu
    }

    fn pins(mcu: &Mcu) -> [u16; 3] {
        let gpio = mcu.sys().p.gpio.borrow();
        [2, 5, 6].map(|pin| gpio.analog_pin_value(0, pin).unwrap())
    }

    #[test]
    fn pilot_divider_is_optional_and_cannot_amplify() {
        let tag = "<sim:pilot_divider>4</sim:pilot_divider>";
        let legacy = parse(&S50.replace(tag, "")).unwrap().unwrap();
        assert!(legacy.pilot_divider.is_none());
        for value in ["0", "0.5", "NaN"] {
            let xml = S50.replace(tag, &format!("<sim:pilot_divider>{value}</sim:pilot_divider>"));
            assert!(parse(&xml).is_err());
        }
    }

    #[test]
    fn feedback_is_optional_and_uses_the_model() {
        assert_eq!(
            parse(include_str!("../../../robots/roborock-s6-pure.sdf")),
            Ok(None)
        );
        assert!(parse(&S50.replace("<sim:knee_v>15.665", "<sim:knee_v>13")).is_err());
        let mut battery = pack();
        let mcu = board();
        assert_eq!(pins(&mcu), [2070, 106, 3608]);
        battery.sample(&mcu, 0., None, 0., IDLE);
        assert_eq!(battery.soc, 0.85);
        let [ntc, current, voltage] = pins(&mcu);
        assert_eq!(ntc, 2048);
        assert!((150..170).contains(&(u32::from(current) * 3300 / 4096 * 25 / 4)));
        assert!((15600..15650).contains(&(u32::from(voltage) * 17679 / 4096)));
    }

    #[test]
    fn motor_load_causes_sag_heating_and_faster_discharge() {
        let mcu = board();
        let mut idle = pack();
        let mut running = pack();
        idle.sample(&mcu, 300., None, 0., CHARGE);
        let [cold, low, high] = pins(&mcu);
        running.sample(&mcu, 300., None, 1800., CHARGE);
        let [warm, current, voltage] = pins(&mcu);
        assert!(running.soc < idle.soc && idle.soc < idle.cfg.initial_soc);
        // Housekeeping also draws more current at the loaded voltage.
        assert!(idle.soc - running.soc > 150. / 5200.);
        let amps = (running.cfg.initial_soc - running.soc) * 5.2 * 12.;
        let v =
            running.cfg.open_circuit_v(running.cfg.initial_soc) - amps * running.cfg.resistance_ohm;
        assert!(((amps - 1.8) * v - running.cfg.idle_w).abs() < 1e-10);
        assert!(voltage < high && current > low && warm < cold);
    }

    #[test]
    fn dock_supply_obeys_charge_inhibit_current_voltage_and_power() {
        let mcu = board();
        let mut b = pack();
        let dock = Some([20., 1.8]);
        let start = b.soc;
        b.sample(&mcu, 60., dock, 0., IDLE);
        assert_eq!(b.soc, start);
        assert_eq!(pins(&mcu)[1], 0);
        b.sample(&mcu, 60., dock, 0., CHARGE);
        assert!((b.soc - start - 25. / 5200.).abs() < 1e-12);
        let cc = pins(&mcu)[1];
        assert!((1495..=1505).contains(&(u32::from(cc) * 3300 / 4096 * 5)));
        let cv_mv = b.cfg.open_circuit_v(b.soc) * 1000. + 120.;
        b.sample(
            &mcu,
            0.,
            dock,
            0.,
            Limits {
                voltage_v: cv_mv / 1000.,
                ..CHARGE
            },
        );
        assert!(pins(&mcu)[1] < cc && pins(&mcu)[1] > 0);
        b.sample(&mcu, 0., Some([20., 0.3]), 0., CHARGE);
        assert!((b.input_a - 0.3).abs() < 1e-10);
        let before = b.soc;
        b.sample(&mcu, 1., None, 0., CHARGE);
        assert!(b.soc < before);
    }

    #[test]
    fn mux_is_passive_and_leaves_the_wall_phase_alone() {
        let mcu = board();
        let mut b = pack();
        let voltage = [true, true];
        let current = [true, false];
        assert_eq!(b.mux([false, false], false), None);
        let id = b.mux([false, true], false).unwrap();
        assert!((2651..=2920).contains(&(u32::from(id) * 3300 / 4096)));
        assert_eq!(b.mux(voltage, false), Some(0));
        assert_eq!(b.mux(current, false), Some(0));
        b.sample(&mcu, 0., Some([20., 1.8]), 0., CHARGE);
        assert_eq!(b.mux(voltage, false), Some(4095));
        assert_eq!(b.mux([false, true], true), Some(id));
        let input_mv = u32::from(b.mux(voltage, true).unwrap()) * 36780 / 4096;
        assert!((19990..=20010).contains(&input_mv));
        assert!(b.mux(current, true).unwrap() > 0);
        b.sample(&mcu, 0., None, 0., CHARGE);
        assert_eq!(b.mux(voltage, true), Some(0));
        assert_eq!(b.mux(current, true), Some(0));
    }

    #[test]
    fn zero_charge_disconnects_once_and_a_powered_dock_can_recover() {
        let mcu = board();
        let mut b = pack();
        b.soc = 0.;
        for _ in 0..2 {
            b.sample(&mcu, 60., None, 1000., CHARGE);
            assert!(b.cut);
            assert_eq!(b.soc, 0.);
            assert_eq!(b.terminal_v, 0.);
            assert_eq!(pins(&mcu)[1..], [0, 0]);
        }
        b.sample(&mcu, 60., Some([20., 1.8]), 0., CHARGE);
        assert!(!b.cut && b.soc > 0. && b.terminal_v > b.cfg.cutoff_v);
        b.sample(&mcu, 1., None, 2000., CHARGE);
        assert!(b.cut && b.soc > 0.); // sag reaches cutoff before exhausted
        b.sample(&mcu, 1., None, 0., CHARGE);
        assert!(b.cut);
    }

    #[test]
    fn overprogramming_cannot_bypass_taper_or_fill_beyond_capacity() {
        let mcu = board();
        let mut b = pack();
        let charge = Limits {
            voltage_v: 17.,
            ..CHARGE
        };
        let mut previous = u16::MAX;
        for soc in [0.85, 0.98, 0.999, 1.] {
            b.soc = soc;
            b.sample(&mcu, 0., Some([20., 1.8]), 0., charge);
            let current = pins(&mcu)[1];
            assert!(current < previous && b.terminal_v <= b.cfg.charged_v);
            previous = current;
        }
        b.sample(&mcu, 300., Some([20., 1.8]), 0., charge);
        assert_eq!((b.soc, pins(&mcu)[1]), (1., 0));
        assert!(b.input_a > 0.);
    }

    #[test]
    fn adapter_limit_can_require_battery_supplement() {
        let mcu = board();
        let mut b = pack();
        let dock = Some([20., 1.8]);
        let limited = Limits {
            input_a: Some(0.256),
            ..CHARGE
        };
        b.sample(&mcu, 1., dock, 0., limited);
        assert!(b.soc > b.cfg.initial_soc);
        assert!((b.input_a - 0.256).abs() < 1e-12);
        b.sample(&mcu, 10., dock, 1000., limited);
        assert!(b.soc < b.cfg.initial_soc);
        assert!((b.input_a - 0.256).abs() < 1e-12);
    }

    #[test]
    fn board_profile_controls_pins_phases_and_curve_breakpoint() {
        let xml = S50
            .replace("<sim:voltage_pin>0 6", "<sim:voltage_pin>0 1")
            .replace("<sim:nominal_soc>0.5", "<sim:nominal_soc>0.4")
            .replace("<sim:id_phase>0 1", "<sim:id_phase>1 0");
        assert!(parse(&xml).is_err());
        let xml = xml.replace("<sim:current_phase>1 0", "<sim:current_phase>0 1");
        let mut b = Battery::new(parse(&xml).unwrap().unwrap());
        assert_eq!(b.cfg.open_circuit_v(0.4), b.cfg.nominal_v);
        assert_eq!(b.mux([false, true], false), Some(0));
        assert!(b.mux([true, false], false).unwrap() > 0);
        let mcu = board();
        b.sample(&mcu, 0., None, 0., IDLE);
        assert_eq!(pins(&mcu)[2], 3608);
        assert!(mcu.sys().p.gpio.borrow().analog_pin_value(0, 1).unwrap() > 0);
    }
}
