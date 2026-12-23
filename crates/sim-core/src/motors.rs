// SPDX-License-Identifier: Apache-2.0
//! S50 M4.0.0 drive boundary. Inputs are ordinary simulated UART2 bytes.
//! Readback uses peripheral state only. Channels follow TLV7 counter order.
use s50_stm32::Mcu;

const TIM3: u32 = 0x4000_0400;
const PE_ODR: u32 = 0x4001_180c;

pub(crate) use s50_protocol::encode;

/// Chassis PublishSpeed requests forward encoder counts per 20 ms, yaw rate
/// in rad/s, and the unasserted optional flag. The caller owns sequence 1..=255.
/// `pitch` is the rim travel per encoder pulse in metres.
pub fn command(seq: u8, v_mps: f32, omega_rad_s: f32, pitch: f64) -> Vec<u8> {
    let counts = (f64::from(v_mps) / pitch / 50.0) as f32;
    let mut payload = [0; 18];
    payload[..6].copy_from_slice(&[0xd0, 2, 0, seq, 0xc0, 12]);
    payload[6..10].copy_from_slice(&counts.to_le_bytes());
    payload[10..14].copy_from_slice(&omega_rad_s.to_le_bytes());
    encode(&payload)
}

/// PA11 enables the common motor rail. An unpowered bridge is open.
pub fn bridge_enabled(mcu: &Mcu) -> bool {
    mcu.periph_peek(0x4001_080c).unwrap_or_default() & (1 << 11) != 0
}

/// Signed TIM3 PWM fractions at the two OEM wheel outputs. This is an
/// electrical command, not actual wheel speed. Interoperability analysis of
/// M4.0.0: the drive outputs are CCR4/PB1 and CCR3/PB0, and the direction
/// bits match the encoder interrupts.
pub fn read_drive(mcu: &Mcu) -> [f64; 2] {
    let periph_peek = |addr| mcu.periph_peek(addr);
    let peek = |offset| periph_peek(TIM3 + offset).unwrap_or_default();
    // Shared power on PA11 is inferred from OEM enable/disable order.
    if !bridge_enabled(mcu) || peek(0) & 1 == 0 {
        return [0.0; 2];
    }
    let period = f64::from(peek(0x2c)) + 1.0;
    let enabled = peek(0x20);
    let direction = periph_peek(PE_ODR).unwrap_or_default();
    let duty = |offset: u32, shift: u32, forward: bool| {
        if enabled & (1u32 << shift) == 0u32 {
            return 0.0;
        }
        let fraction = (f64::from(peek(offset)) / period).min(1.0);
        if forward {
            fraction
        } else {
            -fraction
        }
    };
    [
        duty(0x40, 12, direction & 0x80 != 0),
        duty(0x3c, 8, direction & 0x10 == 0),
    ]
}

/// The other three outputs use PWM magnitude, including when a brush
/// reverses. A disabled timer or disconnected channel supplies no power.
fn pwm(mcu: &Mcu, timer: u32, channel: u32) -> f64 {
    let peek = |offset| mcu.periph_peek(timer + offset).unwrap_or_default();
    if peek(0) & 1 == 0 || peek(0x20) & (1 << (4 * (channel - 1))) == 0 {
        return 0.0;
    }
    let period = f64::from(peek(0x2c)) + 1.0;
    (f64::from(peek(0x30 + 4 * channel)) / period).min(1.0)
}

/// One equivalent DC motor at its output shaft. R comes from stall current.
/// Equal back-EMF and torque constants conserve power. Scale the drag to
/// match the SDF full-duty shunt at rated speed and reference voltage.
/// The returned amperes are winding current and input rail draw respectively.
fn rotor_step(
    speed: &mut f64, spec: &crate::robot::CleaningDrives, index: usize,
    [idle, full]: [f64; 2], duty: f64, supply: f64, contact: f64,
) -> (f64, f64) {
    let rated = spec.speed[index];
    let r = spec.reference_v / spec.stall_a[index];
    let k = (spec.reference_v - full * r) / rated;
    let driven = supply > 0. && duty != 0.;
    let voltage = duty * supply;
    let (dry, viscous, air) = if index == 0 {
        (k * idle, 0., k * (full - idle) * (1. - spec.restriction) / rated.powi(2))
    } else {
        (k * idle + spec.drag[index - 1], k * (full - idle) * contact / rated, 0.)
    };
    // Implicit Euler with Coulomb friction. Solve for the magnitude first
    // so a stationary or obstructed rotor can stick without changing sign.
    let inertia = spec.inertia[index] / crate::dynamics::DT;
    let mut linear = inertia + viscous;
    let mut torque = inertia * *speed;
    if driven {
        linear += k * k / r;
        torque += k * voltage / r;
    }
    let net = (torque.abs() - dry).max(0.);
    *speed = torque.signum() * 2. * net / (linear + (linear * linear + 4. * air * net).sqrt());
    // No bridge current during coast. Dissipate braking power locally,
    // consistent with the wheel path. ADC saturation affects sensing only.
    let amps = if driven { (voltage - k * *speed) / r } else { 0. };
    (amps, (duty * amps).max(0.))
}

/// Current sources sampled on the physics grid. PC9 is a faster signal,
/// sampled by the board at every MCU batch, with phase in virtual ticks.
#[derive(Default)]
pub struct Feedback {
    pub(crate) robot: super::robot::BoardRobot,
    pub(crate) fan_hz: u32,
    pub(crate) load_ma: f64,
    // Keep the commands and source values used at this boundary. Reading
    // telemetry must not sample another PWM period or consume ADC data.
    pub(crate) auxiliary: [f64; 3],
    pub(crate) winding_a: Option<[f64; 2]>,
    pub(crate) shunts: [u32; 5],
    /// Signed shaft speeds in rad/s for fan, main and side, in ADC order.
    pub(crate) rotor_speed: [f64; 3],
    phase: u64,
    last_tick: u64,
    high: bool,
}

impl Feedback {
    /// A reset can fall between physics boundaries. Present the new drive
    /// levels before the first conversion, even if the span grid survives.
    #[cfg(test)]
    pub fn new(mcu: &Mcu, now: u64) -> Self {
        Self::for_robot(mcu, now, Default::default())
    }

    pub fn for_robot(mcu: &Mcu, now: u64, robot: super::robot::BoardRobot) -> Self {
        let mut feedback = Self { robot, last_tick: now, ..Self::default() };
        if feedback.robot.motor_feedback.is_some() {
            mcu.gpio_set_input(2, 9, false);
            feedback.sample(mcu, read_drive(mcu), None);
        }
        feedback
    }

    pub fn sample(&mut self, mcu: &Mcu, duty: [f64; 2], winding_a: Option<[f64; 2]>) {
        self.sample_loaded(mcu, duty, winding_a, None, [1.; 2]);
    }

    pub fn sample_loaded(
        &mut self, mcu: &Mcu, duty: [f64; 2], winding_a: Option<[f64; 2]>,
        pack_v: Option<f64>, brush_contact: [f64; 2],
    ) {
        let Some(model) = &self.robot.motor_feedback else { return };
        const TIM4: u32 = 0x4000_0800;
        const TIM5: u32 = 0x4000_0c00;
        let brushes = bridge_enabled(mcu);
        let fan_on = mcu.periph_peek(PE_ODR).unwrap_or_default() & (1 << 2) != 0;
        let fan = if fan_on { pwm(mcu, TIM5, 2) } else { 0.0 };
        let brush = |channel| if brushes { pwm(mcu, TIM4, channel) } else { 0.0 };
        let curve = |d: f64, [idle, full]: [f64; 2]| {
            if d == 0. { 0 } else { (idle + d.abs() * (full - idle)).round() as u32 }
        };
        self.load_ma = 0.;
        self.winding_a = winding_a;
        // The shunts see winding magnitude. An ideal averaged PWM bridge
        // draws duty * I from the rail. Braking energy is dissipated locally.
        for i in 0..2 {
            let level = if let Some(amps) = winding_a {
                let scale = model.current_ma.expect("motor shunt scales")[i];
                self.load_ma += (duty[i] * amps[i]).max(0.) * 1000.;
                (amps[i].abs() * 1000. * 4096. / scale).round().min(4095.) as u32
            } else {
                let code = model.wheel_counts.map_or(0, |c| curve(duty[i], c));
                if let Some(scale) = model.current_ma {
                    self.load_ma += f64::from(code) * scale[i] / 4096.;
                }
                code
            };
            self.shunts[i] = level;
            mcu.gpio_set_analog(2, 1 + i as u32, level);
        }
        let drives = [fan, brush(2), brush(3)];
        self.auxiliary = drives;
        let dynamic = model.cleaning.as_ref().zip(model.current_ma);
        // Positive is defined by a low direction output. Brush shunts
        // still read magnitude in both directions.
        let reverse = |port: u32, pin: u32| mcu.periph_peek(port + 12).unwrap_or_default() & (1 << pin) != 0;
        let signs = if dynamic.is_some() {
            [false, reverse(0x4001_0800, 8), reverse(0x4001_1000, 12)]
        } else { [false; 3] };
        for (i, (port, pin)) in [(2, 0), (2, 3), (0, 3)].into_iter().enumerate() {
            let level = if let Some((spec, scales)) = dynamic {
                let per_code = scales[i + 2] / 4096. / 1000.;
                let signed = if signs[i] { -drives[i] } else { drives[i] };
                let contact = if i == 0 { 0. } else { brush_contact[i - 1] };
                let (amps, draw) = rotor_step(&mut self.rotor_speed[i], spec, i,
                    model.counts[i].map(|n| n * per_code), signed, pack_v.unwrap_or(spec.reference_v), contact);
                self.load_ma += draw * 1000.;
                (amps.abs() / per_code).round().min(4095.) as u32
            } else {
                let level = curve(drives[i], model.counts[i]);
                if let Some(scale) = model.current_ma {
                    self.load_ma += f64::from(level) * scale[i + 2] / 4096.;
                }
                level
            };
            self.shunts[i + 2] = level;
            mcu.gpio_set_analog(port, pin, level);
        }
        self.fan_hz = match dynamic {
            Some((spec, _)) if fan_on && pack_v.unwrap_or(spec.reference_v) > 0. => {
                (self.rotor_speed[0].abs() * spec.pulses_per_turn / std::f64::consts::TAU).round() as u32
            }
            Some(_) => 0,
            None => (fan * model.fan_tach_hz).round() as u32,
        };
        if self.fan_hz == 0 {
            self.phase = 0;
            if self.high {
                mcu.gpio_set_input(2, 9, false);
                self.high = false;
            }
        }
    }

    pub fn tach(&mut self, mcu: &Mcu, now: u64) {
        const HZ: u64 = 1000 * super::MS;
        let dt = now - self.last_tick;
        self.last_tick = now;
        if self.fan_hz == 0 { return; }
        self.phase = (self.phase + dt * u64::from(self.fan_hz)) % HZ;
        let high = self.phase >= HZ / 2;
        if high != self.high {
            mcu.gpio_set_input(2, 9, high); // TIM8 CH4
            self.high = high;
        }
    }
}

/// Time-weighted mean of the sampled drive duty over the physics span that
/// ends at each boundary. The MCU has no write hook on the drive outputs,
/// so the caller samples [`read_drive`] at every point where the bench
/// stops (at most 128 ticks apart) and each sample holds until the next:
/// a change is placed at the sample that first shows it, at most one
/// batch late. The duty is signed per wheel, and a bridge that is off,
/// braked or coasting reads as zero, so the mean is the signed mean of
/// those numbers (see [`read_drive`]).
#[derive(Debug, Default)]
pub struct DutyMean {
    /// Start of the window being accumulated: the last boundary. None until
    /// the first boundary, and after a restart of the board.
    since: Option<u64>,
    held: [f64; 2],
    held_at: u64,
    /// The duty the window started with, and whether it never left it.
    base: [f64; 2],
    uniform: bool,
    /// Sum of duty × ticks over the closed part of the window.
    acc: [f64; 2],
    changes: u32,
}

/// What a closed window held.
#[derive(Debug, PartialEq)]
pub struct Window {
    /// The mean duty over the window. None when there was no window: the
    /// first boundary.
    pub mean: Option<[f64; 2]>,
    /// How many sampled changes of the duty fell inside the window.
    pub changes: u32,
}

impl DutyMean {
    /// Close the segment the held duty has run since `held_at`.
    fn close(&mut self, now: u64) {
        if now > self.held_at {
            let ticks = (now - self.held_at) as f64;
            for (acc, held) in self.acc.iter_mut().zip(self.held) {
                *acc += held * ticks;
            }
            if self.held != self.base {
                self.uniform = false;
            }
        }
        self.held_at = now;
    }

    /// The duty `duty` as the bench saw it at tick `now`. A sample equal to
    /// the held duty adds nothing, so a constant stretch is one product.
    pub fn sample(&mut self, now: u64, duty: [f64; 2]) {
        if duty != self.held {
            if self.since.is_some() {
                self.close(now);
                self.changes += 1;
            }
            self.held = duty;
            self.held_at = now;
        }
    }

    /// Close the window that ends at the boundary `now`, where the duty
    /// is `duty`, and start the next one with it. A window of constant duty
    /// returns that value exactly, not through a division.
    pub fn boundary(&mut self, now: u64, duty: [f64; 2]) -> Window {
        self.sample(now, duty);
        let window = match self.since {
            Some(since) if now > since => {
                self.close(now);
                Window {
                    mean: Some(if self.uniform {
                        self.base
                    } else {
                        let ticks = (now - since) as f64;
                        self.acc.map(|sum| sum / ticks)
                    }),
                    changes: self.changes,
                }
            }
            _ => Window { mean: None, changes: 0 },
        };
        self.since = Some(now);
        self.base = duty;
        self.held = duty;
        self.held_at = now;
        self.uniform = true;
        self.acc = [0.0; 2];
        self.changes = 0;
        window
    }
}

/// Four optical returns in ADC1 rank order, refreshed on PD15 transitions.
/// Ambient and reflected levels are synthetic ADC counts for a test surface.
#[derive(Default)]
pub struct Floor {
    last: Option<[bool; 4]>,
}

impl Floor {
    /// PD15 is a GPIO strobe normally. The wheel service sequence selects
    /// remapped TIM4_CH4, active during the PWM1 high half of each period.
    fn illumination(mcu: &Mcu) -> bool {
        let config = mcu.periph_peek(0x4001_1404).unwrap_or_default() >> 28;
        if !(9..=11).contains(&config) {
            return mcu.periph_peek(0x4001_140c).unwrap_or_default() & (1 << 15) != 0;
        }
        let tim4 = |offset| mcu.periph_peek(0x4000_0800u32 + offset).unwrap_or_default();
        let enable = tim4(0x20) >> 12;
        let mode = (tim4(0x1c) >> 8) & 0x73;
        if mcu.tim_chan_pin(4, 3) != 0x3f || tim4(0x00) & 1 == 0 || enable & 1 == 0 || mode != 0x60 {
            return false;
        }
        (tim4(0x24) < tim4(0x40)) ^ (enable & 2 != 0)
    }

    /// Update once per board batch. A false element represents missing ground.
    pub fn update(&mut self, mcu: &Mcu, ground: [bool; 4]) {
        let illuminated = Self::illumination(mcu);
        let returns = ground.map(|present| present && illuminated);
        if self.last == Some(returns) {
            return;
        }
        self.last = Some(returns);
        for ((port, pin), reflected) in [(2, 5), (0, 4), (2, 4), (0, 7)].into_iter().zip(returns) {
            let code = if reflected { 2300 } else { 300 };
            mcu.gpio_set_analog(port, pin, code);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use s50_protocol::{frames, VERSION_REQUEST};

    fn cleaning_mcu() -> Mcu {
        let mut m = Mcu::default();
        m.init();
        m.periph_write(0x4002_1018, 4, (1 << 2) | (1 << 4) | (1 << 6));
        m.periph_write(0x4002_101c, 4, 0b1100);
        m.periph_write(0x4001_080c, 4, 1 << 11);
        m.periph_write(PE_ODR, 4, 4);
        for timer in [0x4000_0800, 0x4000_0c00] {
            m.periph_write(timer + 0x2c, 4, 99);
            m.periph_write(timer + 0x20, 4, 0x110);
            m.periph_write(timer + 0x38, 4, 60);
            m.periph_write(timer + 0x3c, 4, 60);
            m.periph_write(timer, 4, 1);
        }
        m
    }

    #[test]
    fn fan_spins_up_then_coasts_with_powered_tach_and_zero_off_current() {
        let m = cleaning_mcu();
        let mut f = Feedback::default();
        f.sample(&m, [0.; 2], None);
        let startup = f.fan_hz;
        for _ in 0..400 { f.sample(&m, [0.; 2], None); }
        let steady = f.fan_hz;
        assert!(startup > 0 && startup < steady, "startup={startup} steady={steady}");
        m.periph_write(0x4000_0c38, 4, 0);
        f.sample(&m, [0.; 2], None);
        assert!(f.fan_hz > 0 && f.fan_hz < steady);
        assert_eq!(f.shunts[2], 0);
    }

    #[test]
    fn brush_reversal_draws_more_than_steady_running() {
        let m = cleaning_mcu();
        let mut f = Feedback::default();
        for _ in 0..400 { f.sample(&m, [0.; 2], None); }
        let steady = f.shunts;
        m.periph_write(0x4001_080c, 4, (1 << 11) | (1 << 8));
        m.periph_write(0x4001_100c, 4, 1 << 12);
        f.sample(&m, [0.; 2], None);
        assert!(f.shunts[3] > steady[3] && f.shunts[4] > steady[4],
            "reversed={:?} steady={steady:?}", f.shunts);
        assert!(f.rotor_speed[1] > 0. && f.rotor_speed[2] > 0.);
        for _ in 0..400 { f.sample(&m, [0.; 2], None); }
        assert!(f.rotor_speed[1] < 0. && f.rotor_speed[2] < 0.);
        assert_eq!(f.shunts[3..], steady[3..]);
        assert_eq!(f.auxiliary, [0.6; 3]);
    }

    #[test]
    fn shaft_energy_obeys_voltage_under_load_and_when_disabled() {
        let m = cleaning_mcu();
        let mut f = Feedback::default();
        let c = crate::robot::active().motor_feedback.as_ref().unwrap().cleaning.unwrap();
        let energy = |speed: [f64; 3]| (0..3).map(|i| 0.5 * c.inertia[i] * speed[i].powi(2)).sum::<f64>();
        let mut trial = |v, contact| {
            for _ in 0..500 {
                let before = energy(f.rotor_speed);
                f.sample_loaded(&m, [0.; 2], None, Some(v), contact);
                let work = f.load_ma / 1000. * v * crate::dynamics::DT;
                assert!(energy(f.rotor_speed) - before <= work + 1e-12);
            }
            (f.rotor_speed, f.shunts, f.load_ma)
        };
        let nominal = trial(c.reference_v, [1.; 2]);
        let lifted = trial(c.reference_v, [0.; 2]);
        for i in 1..3 {
            assert!(lifted.0[i] > nominal.0[i]);
            assert!(lifted.1[i+2] < nominal.1[i+2]);
        }
        let low = trial(c.reference_v * 0.75, [1.; 2]);
        assert!((0..3).all(|i| low.0[i] < nominal.0[i]));
        let no_supply = trial(0., [1.; 2]);
        assert_eq!((no_supply.1, no_supply.2), ([0; 5], 0.));
        m.periph_write(PE_ODR, 4, 0);
        m.periph_write(0x4001_080c, 4, 0);
        let disabled = trial(c.reference_v, [1.; 2]);
        assert_eq!((disabled.1, disabled.2), ([0; 5], 0.));
        assert_eq!(f.auxiliary, [0.; 3]);
        assert_eq!(f.fan_hz, 0);
    }

    #[test]
    fn shaft_stall_recovery_and_fan_airflow_use_separate_loads() {
        let model = crate::robot::active().motor_feedback.as_ref().unwrap();
        let mut c = model.cleaning.unwrap();
        for i in 0..3 {
            let rated = model.counts[i].map(|n| n * model.current_ma.unwrap()[i+2] / 4096. / 1000.);
            let mut speed = 0.;
            let mut run = |spec: &crate::robot::CleaningDrives, duty| {
                let mut amps = 0.;
                for _ in 0..1200 {
                    amps = rotor_step(&mut speed, spec, i, rated, duty, spec.reference_v, 1.).0;
                }
                (speed, amps)
            };
            let nominal = run(&c, 1.);
            assert!((nominal.0 / c.speed[i] - 1.).abs() < 1e-5);
            assert!((nominal.1 / rated[1] - 1.).abs() < 1e-5);
            if i == 0 {
                c.restriction = 0.75;
                let restricted = run(&c, 1.);
                assert!(restricted.0 > nominal.0 && restricted.1 < nominal.1);
            } else {
                c.drag[i-1] = 1.;
                let jammed = run(&c, 1.);
                assert_eq!(jammed.0, 0.);
                assert!((jammed.1 - c.stall_a[i]).abs() < 1e-10);
                c.drag[i-1] = 0.;
                let recovered = run(&c, -1.);
                assert!((nominal.0 + recovered.0).abs() < 1e-6);
            }
        }
    }

    #[test]
    fn pd15_service_pwm_follows_remap_and_yields_to_gpio() {
        let mut mcu = Mcu::default();
        mcu.init();
        let mut floor = Floor::default();
        let mut levels = || {
            floor.update(&mcu, [true, false, true, true]);
            [(2, 5), (0, 4)].map(|(port, pin)| mcu.sys().p.gpio.borrow().analog_pin_value(port, pin).unwrap())
        };
        // TIM4_CH4, 400 Hz in board ticks. ODR remains low during PWM.
        const TIM4: u32 = 0x4000_0800;
        mcu.periph_write(0x4001_1404, 4, 0xb444_4444);
        for (off, value) in [(0x28, 99), (0x2c, 1799), (0x40, 900),
                             (0x1c, 6 << 12), (0x20, 1 << 12), (0, 1)] {
            mcu.periph_write(TIM4 + off, 4, value);
        }
        assert_eq!(levels(), [300, 300]); // still on PB9
        mcu.periph_write(0x4001_0004, 4, 1 << 12);
        assert_eq!(levels(), [2300, 300]);
        mcu.step_batch(89_999);
        assert_eq!(levels(), [2300, 300]);
        mcu.step_batch(1);
        assert_eq!(levels(), [300, 300]);
        mcu.step_batch(90_000);
        assert_eq!(levels(), [2300, 300]);
        mcu.periph_write(TIM4 + 0x20, 4, 0);
        assert_eq!(levels(), [300, 300]);
        mcu.periph_write(0x4001_1404, 4, 0x3444_4444);
        mcu.periph_write(0x4001_140c, 4, 1 << 15);
        assert_eq!(levels(), [2300, 300]);
    }

    const SPAN: u64 = 180_000;
    /// 0.6 ms in MCU ticks.
    const PULSE: u64 = 43_200;

    /// The window `[SPAN, 2 SPAN)` for a duty that follows `edges` (tick,
    /// duty), seen as the bench sees it: sampled every 64 ticks and at the
    /// two boundaries, each sample holding until the next.
    fn window_of(edges: &[(u64, [f64; 2])]) -> Window {
        let mut mean = DutyMean::default();
        let level_at = |t: u64| edges.iter().rev().find(|(at, _)| *at <= t).map_or([0.0; 2], |e| e.1);
        let mut times: Vec<u64> = (0..=2 * SPAN).step_by(64).chain([SPAN, 2 * SPAN]).collect();
        times.sort();
        times.dedup();
        for t in times {
            match t {
                0 | SPAN => {
                    mean.boundary(t, level_at(t));
                }
                t if t == 2 * SPAN => return mean.boundary(t, level_at(t)),
                t => mean.sample(t, level_at(t)),
            }
        }
        unreachable!()
    }

    #[test]
    fn a_constant_duty_is_returned_exactly() {
        for d in [0.6, -0.35, 0.1 + 0.2, 1.0 / 3.0, 0.0] {
            let mut mean = DutyMean::default();
            assert_eq!(mean.boundary(0, [d, -d]).mean, None);
            for k in 1..50u64 {
                for t in (0..SPAN).step_by(127) {
                    mean.sample((k - 1) * SPAN + t, [d, -d]);
                }
                let w = mean.boundary(k * SPAN, [d, -d]);
                assert_eq!(w, Window { mean: Some([d, -d]), changes: 0 });
            }
        }
    }

    #[test]
    fn a_short_pulse_has_the_same_weight_wherever_it_lies_in_the_span() {
        let wanted = 0.8 * PULSE as f64 / SPAN as f64;
        let mut first = None;
        // Within the span, touching its start, touching its end, off the
        // 64-tick sampling grid.
        for at in [0, 1, 1_000, 64 * 700 + 17, 90_000, SPAN - PULSE - 64, SPAN - PULSE] {
            let start = SPAN + at;
            let w = window_of(&[(start, [0.8, 0.0]), (start + PULSE, [0.0; 2])]);
            let got = w.mean.unwrap();
            // The edges are seen on the sampling grid: up to 64 ticks late
            // at each end, which can move the pulse but not its length by
            // more than the grid.
            assert!((got[0] - wanted).abs() <= 64.0 / SPAN as f64 * 0.8, "at {at}: {got:?} vs {wanted}");
            assert_eq!(got[1], 0.0);
            // Both edges, except the start edge that is the boundary sample
            // itself, which belongs to this window's base.
            assert_eq!(w.changes, if at == 0 { 1 } else { 2 }, "{w:?}");
            first.get_or_insert(got[0]);
        }
        // On the grid the weight is the same to the last bit.
        let on_grid: Vec<f64> = [0, 64 * 100, 64 * 1000, SPAN - PULSE - 128]
            .into_iter()
            .map(|at| {
                let start = (SPAN / 64 + 1) * 64 + at - at % 64;
                window_of(&[(start, [0.8, 0.0]), (start + PULSE, [0.0; 2])]).mean.unwrap()[0]
            })
            .collect();
        assert!(on_grid.windows(2).all(|w| w[0] == w[1]), "{on_grid:?}");
        assert_eq!(on_grid[0], wanted);
    }

    #[test]
    fn a_pulse_across_the_boundary_is_split_by_time() {
        // 0.2 ms of the pulse before the boundary at 2 SPAN, 0.4 ms after.
        let before = 14_400;
        let mut mean = DutyMean::default();
        mean.boundary(0, [0.0; 2]);
        mean.boundary(SPAN, [0.0; 2]);
        mean.sample(2 * SPAN - before, [0.5, -0.5]);
        let first = mean.boundary(2 * SPAN, [0.5, -0.5]);
        mean.sample(2 * SPAN + PULSE - before, [0.0; 2]);
        let second = mean.boundary(3 * SPAN, [0.0; 2]);
        let part = |ticks: u64| ticks as f64 / SPAN as f64 * 0.5;
        assert_eq!(first.mean, Some([part(before), -part(before)]));
        assert_eq!(second.mean, Some([part(PULSE - before), -part(PULSE - before)]));
        // One edge in each of the windows (the first at its start edge, the
        // boundary sample that already shows the pulse is not a change of
        // the window that follows).
        assert_eq!((first.changes, second.changes), (1, 1));
        // The impulses add up to the pulse's.
        let sum = first.mean.unwrap()[0] + second.mean.unwrap()[0];
        assert!((sum - part(PULSE)).abs() < 1e-15);
    }

    #[test]
    fn driven_braked_and_coasting_time_average_as_signed_numbers() {
        // A quarter of the span forward at 0.8, a quarter in reverse at
        // 0.4, a quarter braked (read as 0) and a quarter off (0).
        let q = SPAN / 4;
        let mut mean = DutyMean::default();
        mean.boundary(0, [0.0; 2]);
        mean.sample(0, [0.8, 0.0]);
        mean.sample(q, [-0.4, 0.0]);
        mean.sample(2 * q, [0.0; 2]);
        mean.sample(3 * q, [0.0; 2]);
        let w = mean.boundary(SPAN, [0.0; 2]);
        let [left, right] = w.mean.unwrap();
        assert!((left - (0.8 - 0.4) / 4.0).abs() < 1e-15, "{left}");
        assert_eq!(right, 0.0);
        // Forward, reverse, off.
        assert_eq!(w.changes, 3);
    }

    #[test]
    fn host_frames_match_version_and_speed_layout() {
        assert_eq!(encode(&[0x80, 0]), VERSION_REQUEST);
        for seq in [1, 0xa9, 0xaa, 255] {
            let packet = command(seq, -0.22, 0.6, 0.22 / 262.0);
            let frame = frames(&packet).next().unwrap();
            let mut fields = frame.tlvs();
            let seq_tlv = fields.next().unwrap();
            assert_eq!(seq_tlv.kind, 0xd0);
            assert_eq!(seq_tlv.value, [0, seq]);
            let speed = fields.next().unwrap();
            assert_eq!(speed.kind, 0xc0);
            assert_eq!(speed.value.len(), 12);
            assert_eq!(&speed.value[..4], &(-5.24f32).to_le_bytes());
            assert_eq!(&speed.value[4..8], &0.6f32.to_le_bytes());
            assert_eq!(&speed.value[8..], &[0; 4]);
            assert_eq!(fields.next(), None);
        }
    }
}
