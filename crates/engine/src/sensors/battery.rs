// SPDX-License-Identifier: Apache-2.0
//! Battery, charge sensing and thermistor. The physical pack survives scene
//! changes. The board's firmware estimates the charge by itself. What the
//! sense circuits put out comes as 12-bit readings.

use roxmltree::Node;

/// What the charger allows.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct ChargeLimits {
    pub charge_a: f64,
    pub voltage_v: f64,
    /// None without an input current limit of its own.
    pub input_a: Option<f64>,
}

/// Readings of the pack's sense circuits.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub(crate) struct Sensed {
    pub temperature: u16,
    pub current: u16,
    pub voltage: u16,
}

/// Optional electrical description. SI units except nameplate mAh and °C.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Config {
    pub pilot_divider: Option<f64>,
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

pub(crate) fn child<'a, 'b>(n: Node<'a, 'b>, name: &str) -> Option<Node<'a, 'b>> {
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
        let cfg = Self {
            pilot_divider: child(e, "pilot_divider").map(|_| num("pilot_divider")).transpose()?,
            nominal_soc: num("nominal_soc")?,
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
        seconds: f64,
        supply: Option<[f64; 2]>,
        motors_ma: f64,
        limits: ChargeLimits,
    ) -> Sensed {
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
        Sensed {
            temperature: adc(ratio / (1. + ratio)),
            current: adc(amps.abs() / (c.adc_v * gain)),
            voltage: adc(self.terminal_v / c.pack_scale_v),
        }
    }

    pub(crate) fn pack_id(&self) -> u16 {
        adc(self.cfg.pack_id_v / self.cfg.adc_v)
    }

    pub(crate) fn supply_current(&self) -> u16 {
        adc(self.input_a / self.cfg.input_scale_a)
    }

    /// The supply's voltage, before or behind the supply switch. The
    /// saturation before the switch is an inferred detector response.
    pub(crate) fn supply_voltage(&self, switched: bool) -> u16 {
        let c = &self.cfg;
        let v = self.detector_v.unwrap_or(self.input_v);
        adc(if switched {
            v / c.input_scale_v
        } else if let Some((v, divider)) = self.detector_v.zip(c.pilot_divider) {
            v / (divider * c.adc_v)
        } else {
            // Legacy stations present the full supply immediately.
            f64::from(v > 0.)
        })
    }
}

#[cfg(test)]
mod tests;
