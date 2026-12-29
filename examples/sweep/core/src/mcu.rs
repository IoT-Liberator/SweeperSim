// SPDX-License-Identifier: Apache-2.0
//! Motor half: odometry counting, wheel speed loop, the safety reflexes that
//! must not depend on navigation, motor faults, brushes, fan and charger, and
//! a watchdog on the link.
use crate::dock::DockIr;
use crate::geom::fabsf;
use crate::io::*;
use crate::proto::{self, fault, flag, Command, Decoder, Message, Status};
use crate::robot::{Body, Pack, Wheel};

/// Without a valid command for this long, everything that moves stops.
const COMMAND_TIMEOUT_US: u64 = 100_000;
const STATUS_PERIOD_US: u64 = 10_000;
/// A driven wheel without a pulse for this long is faulty.
const NO_PULSE_MS: u32 = 600;

pub struct Mcu {
    body: Body,
    wheel: Wheel,
    pack: Pack,
    decoder: Decoder,
    command: Command,
    command_seq: u16,
    command_at: Option<u64>,
    seq: u16,
    status_at: u64,
    ir: DockIr,
    keys: u32,
    presses: [u8; 3],
    last_pulses: Option<[u64; 2]>,
    signed: [i32; 2],
    yaw_rad: f64,
    /// Direction each wheel is taken to turn in, and for how long it has been
    /// driven the other way.
    dir: [i32; 2],
    reverse_ms: [u32; 2],
    speed: [f32; 2],
    integral: [f32; 2],
    silent_ms: [u32; 2],
    faults: u8,
    both_drop_ms: u32,
}

impl Mcu {
    /// See [`DockIr::listen_for`].
    pub fn station_codes(&mut self, codes: [u8; 4]) {
        self.ir.listen_for(codes);
    }

    pub fn new(body: Body, wheel: Wheel, pack: Pack) -> Self {
        Mcu {
            body,
            wheel,
            pack,
            decoder: Decoder::new(),
            command: Command::default(),
            command_seq: 0,
            command_at: None,
            seq: 0,
            status_at: 0,
            ir: DockIr::new(),
            keys: 0,
            presses: [0; 3],
            last_pulses: None,
            signed: [0; 2],
            yaw_rad: 0.0,
            dir: [1; 2],
            reverse_ms: [0; 2],
            speed: [0.0; 2],
            integral: [0.0; 2],
            silent_ms: [0; 2],
            faults: 0,
            both_drop_ms: 0,
        }
    }

    /// Bytes from the navigation half.
    pub fn receive(&mut self, t_us: u64, bytes: &[u8]) {
        for &b in bytes {
            let Some(Message { seq, body: proto::Body::Command(c), .. }) = self.decoder.push(b) else {
                continue;
            };
            // Old or duplicated commands are ignored, unless we heard nothing for a while.
            if self.linked(t_us) && !proto::newer(seq, self.command_seq) {
                continue;
            }
            if c.clear != self.command.clear {
                self.faults = 0;
                self.silent_ms = [0; 2];
            }
            self.command = c;
            self.command_seq = seq;
            self.command_at = Some(t_us);
        }
    }

    pub fn linked(&self, t_us: u64) -> bool {
        self.command_at.is_some_and(|at| t_us.saturating_sub(at) <= COMMAND_TIMEOUT_US)
    }

    pub fn faults(&self) -> u8 {
        self.faults
    }

    pub fn step(&mut self, s: &McuInput) -> McuOutput {
        let mut out = McuOutput::default();
        self.measure(s);
        // Charging is the motor controller's own business: it goes on even
        // with a silent application processor.
        if s.dock_present {
            out.charge_a = self.pack.charge_a;
        }
        out.led = if s.charging { 0.5 } else { 0.0 };
        self.drive(s, &mut out);
        if s.t_us.saturating_sub(self.status_at) >= STATUS_PERIOD_US {
            self.status_at = s.t_us;
            self.seq = self.seq.wrapping_add(1);
            let body = proto::Body::Status(self.status(s));
            out.tx = Some(proto::encode(&Message { seq: self.seq, ack: self.command_seq, body }));
        }
        out
    }

    fn measure(&mut self, s: &McuInput) {
        self.ir.feed(&s.ir[..s.ir_count]);
        let pressed = s.keys & !self.keys;
        self.keys = s.keys;
        for (i, count) in self.presses.iter_mut().enumerate() {
            *count = count.wrapping_add((pressed >> i & 1) as u8);
        }
        self.yaw_rad += (s.gyro_z * s.dt) as f64;
        let last = self.last_pulses.replace(s.pulses).unwrap_or(s.pulses);
        for i in 0..2 {
            let n = s.pulses[i].wrapping_sub(last[i]) as i32;
            self.signed[i] = self.signed[i].wrapping_add(n * self.dir[i]);
            // first-order filter of the pulse rate, 30 ms
            let now = (n * self.dir[i]) as f32 * self.body.pulse_m / s.dt.max(1e-4);
            self.speed[i] += (now - self.speed[i]) * (s.dt / 0.03).min(1.0);
        }
    }

    fn drive(&mut self, s: &McuInput, out: &mut McuOutput) {
        let both = s.wheel_drop[0] && s.wheel_drop[1];
        self.both_drop_ms = if both { self.both_drop_ms + 1 } else { 0 };
        if !self.linked(s.t_us) || self.both_drop_ms > 60 || self.faults != 0 {
            self.integral = [0.0; 2];
            return;
        }
        if self.command.clean {
            (out.main_brush, out.side_brush, out.fan) = (1.0, 0.8, 0.6);
        }
        let mut v = self.command.linear_mm_s as f32 * 1e-3;
        let w = self.command.angular_mrad_s as f32 * 1e-3;
        // No forward motion into a drop or against the bumper.
        if (s.cliff != 0 || s.bumper != 0) && v > 0.0 {
            v = 0.0;
        }
        let half = self.body.track / 2.0;
        let target = [v - w * half, v + w * half];
        for i in 0..2 {
            if fabsf(target[i]) < 0.005 {
                self.integral[i] = 0.0;
                self.silent_ms[i] = 0;
                continue;
            }
            // Take the encoder's pulses to turn the other way only once the
            // motor has had time to reverse.
            let wanted = if target[i] > 0.0 { 1 } else { -1 };
            self.reverse_ms[i] = if wanted != self.dir[i] { self.reverse_ms[i] + 1 } else { 0 };
            if self.reverse_ms[i] > 40 || fabsf(self.speed[i]) < 0.03 {
                self.dir[i] = wanted;
            }
            let err = target[i] - self.speed[i];
            self.integral[i] = (self.integral[i] + err * s.dt).clamp(-0.09, 0.09);
            let duty = (target[i] / self.wheel.full_duty_m_s + 1.5 * err + 8.0 * self.integral[i]).clamp(-1.0, 1.0);
            out.duty[i] = duty;
            let no_pulse = self.last_pulses.is_some() && fabsf(self.speed[i]) < 0.002;
            self.silent_ms[i] = if no_pulse && fabsf(duty) > 0.15 { self.silent_ms[i] + 1 } else { 0 };
            if self.silent_ms[i] > NO_PULSE_MS {
                let open = s.wheel_current.is_some_and(|a| fabsf(a[i]) < self.wheel.open_a);
                self.faults |= if open { fault::OPEN[i] } else { fault::NO_PULSES[i] };
            }
        }
        if self.faults != 0 {
            out.duty = [0.0; 2];
        }
    }

    fn status(&self, s: &McuInput) -> Status {
        let bit = |on: bool, bit: u8| if on { bit } else { 0 };
        let mm = |v: f32| (v * 1000.0) as i16;
        Status {
            pulses: self.signed,
            yaw_urad: (self.yaw_rad * 1e6) as i64 as i32,
            gyro_mrad: mm(s.gyro_z),
            wheel_mm_s: self.speed.map(mm),
            accel_mm_s2: [mm(s.accel[0]), mm(s.accel[1])],
            bumper: s.bumper as u8,
            cliff: s.cliff as u8,
            flags: bit(s.wheel_drop[0], flag::DROP_LEFT)
                | bit(s.wheel_drop[1], flag::DROP_RIGHT)
                | bit(s.dock_present, flag::DOCK_PRESENT)
                | bit(s.charging, flag::CHARGING)
                | bit(s.bin_removed, flag::BIN_REMOVED)
                | bit(s.cap_pressed, flag::CAP_PRESSED),
            faults: self.faults,
            keys: self.presses,
            current_ma: s.wheel_current.unwrap_or_default().map(|a| (fabsf(a) * 1000.0) as u16),
            ir: self.ir.heard(s.t_us),
            battery_mv: (s.battery_volts * 1000.0) as u16,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn input(ms: u64) -> McuInput {
        McuInput { t_us: ms * 1000, dt: 0.001, ..McuInput::default() }
    }

    fn command(m: &mut Mcu, ms: u64, seq: u16, c: Command) {
        let frame = proto::encode(&Message { seq, ack: 0, body: proto::Body::Command(c) });
        m.receive(ms * 1000, frame.bytes());
    }

    fn ahead() -> Command {
        Command { linear_mm_s: 200, clean: true, ..Command::default() }
    }

    /// Drive for `ms`, the wheels moving (or not) and drawing `current`.
    fn run(m: &mut Mcu, ms: u64, turning: bool, current: f32) -> McuOutput {
        let mut out = McuOutput::default();
        let mut pulses = [0; 2];
        for t in 1..=ms {
            command(m, t, t as u16, ahead());
            if turning && t % 4 == 0 {
                pulses = pulses.map(|p| p + 1);
            }
            out = m.step(&McuInput { pulses, wheel_current: Some([current; 2]), ..input(t) });
        }
        out
    }

    #[test]
    fn stops_when_the_commands_stop() {
        let mut m = Mcu::new(Body::example(), Wheel::example(), Pack::example());
        command(&mut m, 1, 1, ahead());
        assert!(m.step(&input(1)).duty[0] > 0.0);
        let o = m.step(&input(200));
        assert_eq!((o.duty, o.fan), ([0.0; 2], 0.0));
    }

    #[test]
    fn never_drives_forward_over_a_cliff() {
        let mut m = Mcu::new(Body::example(), Wheel::example(), Pack::example());
        command(&mut m, 1, 1, ahead());
        assert_eq!(m.step(&McuInput { cliff: 1, ..input(1) }).duty, [0.0; 2]);
    }

    #[test]
    fn without_a_current_measurement_a_silent_wheel_is_not_called_an_open_winding() {
        let mut m = Mcu::new(Body::example(), Wheel::example(), Pack::example());
        for t in 1..=1000 {
            command(&mut m, t, t as u16, ahead());
            m.step(&McuInput { wheel_current: None, ..input(t) });
        }
        assert_eq!(m.faults(), fault::NO_PULSES[0] | fault::NO_PULSES[1]);
    }

    #[test]
    fn a_slower_wheel_is_given_more_duty_for_the_same_speed() {
        let duty = |full_duty_m_s| {
            let mut m = Mcu::new(Body::example(), Wheel { full_duty_m_s, ..Wheel::example() }, Pack::example());
            command(&mut m, 1, 1, ahead());
            m.step(&input(1)).duty[0]
        };
        // the feed forward alone: the loop has not measured or summed anything
        assert!(duty(0.34) - duty(0.4) > 0.08, "{} {}", duty(0.34), duty(0.4));
    }

    #[test]
    fn what_counts_as_an_open_winding_is_the_motors_own_figure() {
        for (open_a, bits) in [(0.03, fault::OPEN), (0.02, fault::NO_PULSES)] {
            let mut m = Mcu::new(Body::example(), Wheel { open_a, ..Wheel::example() }, Pack::example());
            run(&mut m, 1000, false, 0.025);
            assert_eq!(m.faults(), bits[0] | bits[1], "open below {open_a} A");
        }
    }

    #[test]
    fn turning_wheels_raise_no_fault() {
        let mut m = Mcu::new(Body::example(), Wheel::example(), Pack::example());
        assert!(run(&mut m, 2000, true, 0.2).duty[0] > 0.0);
        assert_eq!(m.faults(), 0);
    }

    #[test]
    fn an_open_winding_and_a_lost_encoder_latch_a_stop() {
        for (current, bits) in [(0.0, fault::OPEN), (0.2, fault::NO_PULSES)] {
            let mut m = Mcu::new(Body::example(), Wheel::example(), Pack::example());
            assert_eq!(run(&mut m, 1000, false, current).duty, [0.0; 2]);
            assert_eq!(m.faults(), bits[0] | bits[1]);
            // cleared only when the command says so
            command(&mut m, 1001, 1001, Command { clear: 1, ..ahead() });
            assert_eq!(m.faults(), 0);
        }
    }
}
