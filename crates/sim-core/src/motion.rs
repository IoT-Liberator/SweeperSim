// SPDX-License-Identifier: Apache-2.0
//! Closed loop: a synthetic controller talks to the stock MCU via USART2.
//! Only observed TIM3/GPIO outputs enter the physics. Reports originate in
//! the firmware UART, and are decoded after wire framing and CRC validation.
//!
//! Physics computation (dynamics, contact, encoder edges, IMU sampling,
//! LiDAR ray-casting) runs on the persistent `s50-physics` worker thread.
//! This module keeps the MCU-side bookkeeping: sequence numbers, TLV
//! reports, and the queue of input changes the worker has computed ahead.
//! All `s50_stm32` peripheral writes happen here on the MCU thread, never
//! on the worker.
//!
//! At each 2.5 ms boundary the worker integrates the span that starts there
//! with the duties held, which are the time-weighted means of the drive
//! outputs over the span that ended at that boundary (see
//! [`motors::DutyMean`]): a pulse shorter than a span acts through its
//! length, wherever it falls, and the actuation stays one span behind the
//! MCU. Every input change it returns carries its own tick
//! inside that span; the queue applies it exactly at that tick, the bench
//! making that tick a batch deadline.
use super::{encoder, lidar, motors, physics, robot, robot_live, Bench, MS};
use s50_stm32::Mcu;
use s50_protocol::Tlv7;
use std::collections::VecDeque;
use std::fmt::Write as _;
use std::io::Write as _;

/// The opt-in trace of the duty per physics span (`--trace-duty`), one line each:
///
/// `S start al ar x y yaw n ml mr [volts]`: the span that starts at tick `start`
/// was integrated with the duties `al ar` (left, right), left the axle at
/// `x y` (m) and `yaw` (rad) in the robot's frame, and the sampled duty
/// changed `n` times inside it, with the time-weighted means `ml mr` over
/// it (the duty the span after it is integrated with). Lines of a span with duty 0 0, no change inside, means 0 0 and a
/// pose equal to the last printed one are left out; the header says so.
struct DutyTrace {
    /// Where the lines go: stderr, each line in one write, unless the owner
    /// of the bench gives another sink. Benches that trace at the same time
    /// in one process (the CLI runs one) write unmarked lines to the same
    /// stderr; an owner that runs several gives each its own sink.
    out: Box<dyn std::io::Write + Send>,
    started: bool,
    /// The span integrated at the previous boundary, not yet printed: its
    /// changes and means are known at the next one.
    pending: Option<(u64, [f64; 2], [f64; 3], Option<f64>)>,
    last_enabled: Option<bool>,
    last_pose: Option<String>,
}

/// The pose as the trace prints it: x and y to the micrometre, yaw to
/// 10 nrad. The settling of a robot at rest moves the last digits of the
/// double around.
pub(crate) fn pose_text(pose: [f64; 3]) -> String {
    let fixed = |v: f64, scale: f64| (v * scale).round() as i64 as f64 / scale;
    format!("{:.6} {:.6} {:.8}", fixed(pose[0], 1e6), fixed(pose[1], 1e6), fixed(pose[2], 1e8))
}

impl Default for DutyTrace {
    fn default() -> Self {
        Self {
            out: Box::new(std::io::stderr()),
            started: false,
            pending: None,
            last_pose: None,
            last_enabled: None,
        }
    }
}

impl DutyTrace {
    fn first(&mut self, now: u64) {
        if !self.started {
            self.started = true;
            let _ = writeln!(
                self.out,
                "DUTY_TRACE v1 span={} fields=S,start,left,right,x,y,yaw,changes,mean_left,mean_right[,volts] \
                 elided=spans with duty 0 0, no change inside, mean 0 0 and pose equal to the last printed (x y to 1 um, yaw to 10 nrad)",
                physics::SPAN
            );
            let _ = writeln!(self.out, "DUTY_FIRST tick={now}");
        }
    }

    /// Print the pending span with what the window that just closed held.
    fn close(&mut self, changes: u32, mean: [f64; 2]) {
        let Some((start, duty, pose, supply_v)) = self.pending.take() else { return };
        let at = pose_text(pose);
        let quiet = duty == [0.0; 2] && mean == [0.0; 2] && changes == 0;
        let enabled = supply_v.map(|v| v > 0.);
        if quiet && self.last_enabled == enabled && self.last_pose.as_deref() == Some(&at) {
            return;
        }
        // `+ 0.0` turns a negative zero, a reversed bridge at no duty, into 0.
        let [d0, d1, m0, m1] = [duty[0], duty[1], mean[0], mean[1]].map(|v| v + 0.0);
        let volts = supply_v.map_or_else(String::new, |v| format!(" {v}"));
        let _ = writeln!(self.out, "S {start} {d0} {d1} {at} {changes} {m0} {m1}{volts}");
        self.last_enabled = enabled;
        self.last_pose = Some(at);
    }
}

/// A single analog switch serves the wall receiver and the battery board.
/// Changes to physical sources update its table. GPIO writes select the
/// live cell directly, including writes between two CPU batch boundaries.
pub struct Wall {
    response: Option<robot::WallResponse>,
    code: Option<u16>,
    dirty: bool,
}

impl Default for Wall {
    fn default() -> Self {
        Self::new(None)
    }
}

impl Wall {
    pub(super) fn for_robot(robot: &robot::Robot) -> Self {
        Self::new(robot.model.sensors.iter().find_map(|s| s.wall.clone()))
    }

    pub fn new(response: Option<robot::WallResponse>) -> Self {
        Self { response, code: None, dirty: true }
    }

    pub fn set(&mut self, code: u16) {
        self.dirty |= self.code != Some(code);
        self.code = Some(code);
    }

    pub(super) fn update(&mut self, mcu: &Mcu, board: Option<&crate::dock::Board>) {
        use s50_stm32::peripherals::gpio::AnalogMux;
        let response = self.response.as_ref();
        let (output, select, bank, phase, wall) = if let Some(b) = board {
            let c = &b.battery.cfg;
            (c.mux_pin, c.selects, Some(c.gate), c.phases[0],
             self.code.or_else(|| response.map(|r| r.miss)))
        } else if let Some(r) = response {
            (r.pin, r.selects, None, r.select, self.code)
        } else {
            return;
        };
        let levels = [false, true].map(|gate| {
            std::array::from_fn(|i| {
                let pair = [i & 2 != 0, i & 1 != 0];
                if pair == phase { wall } else { board.and_then(|b| b.battery.mux(pair, gate)) }
            })
        });
        mcu.sys().p.gpio.borrow_mut().analog_mux = Some(AnalogMux { output, select, bank, levels });
        self.dirty = false;
    }
}

impl Bench {
    /// Real boots start here before the first instruction. Synthetic
    /// benches that create an MCU by hand also enter on their first drive.
    pub(super) fn connect_power(&mut self) {
        // A standalone bench can run conversions before drive() sets up
        // motion. Present the idle shunts and tach level from power-on.
        motors::Feedback::for_robot(&self.mcu, self.ticks, self.robot.clone());
        if let Some(side) = &self.robot.charging {
            let board = self.power.get_or_insert_with(||
                crate::dock::Board::with_pins(side.power.clone(), side.receivers.pins));
            board.connect(&self.mcu, self.ticks);
            Wall::for_robot(&self.robot).update(&self.mcu, Some(board));
        } else {
            super::power::init(&self.mcu);
        }
    }
}

#[cfg(test)]
mod wall_tests {
    use super::*;

    const GPIOD_CRH: u32 = 0x4001_1404;
    const GPIOD_BSRR: u32 = 0x4001_1410;

    fn response() -> robot::WallResponse {
        robot::active().model.sensors.iter().find_map(|s| s.wall.clone()).unwrap()
    }

    /// What PA0 carries: the analog source, none when unwired.
    fn pin(mcu: &Mcu) -> Option<u16> {
        mcu.sys().p.gpio.borrow().analog_pin_value(0, 0)
    }

    /// The MCU's select outputs, as the firmware's phase writes put them:
    /// GPIOD clocked, PD9 and PD11 push-pull outputs at `select`.
    fn select(mcu: &Mcu, pd9: bool, pd11: bool) {
        mcu.periph_write(0x4002_1018, 4, mcu.periph_read(0x4002_1018, 4) | (1 << 5));
        mcu.periph_write(GPIOD_CRH, 4, (mcu.periph_read(GPIOD_CRH, 4) & !0xf0f0) | 0x2020);
        let bit = |level: bool, pin: u32| if level { 1 << pin } else { 1 << (pin + 16) };
        mcu.periph_write(GPIOD_BSRR, 4, bit(pd9, 9) | bit(pd11, 11));
    }

    #[test]
    fn mux_changes_on_gpio_writes_without_an_intervening_batch() {
        let mut b = Bench::default();
        b.mcu.init();
        b.attach_scene((60, 60, 0.05), &".".repeat(3600),
            [1.232, 1.5, std::f64::consts::PI], None, &crate::dock::fixture([1., 1.5, 0.])).unwrap();
        b.advance_motion(true);
        assert!(b.power.as_ref().unwrap().seated);
        let mcu = &b.mcu;
        b.motion.as_mut().unwrap().wall.set(2759);
        b.motion.as_mut().unwrap().wall.update(mcu, b.power.as_ref());
        select(mcu, false, false);
        assert_eq!(pin(mcu), Some(2759));
        select(mcu, false, true);
        let id = pin(mcu).unwrap();
        assert!((3400..=3600).contains(&id));
        select(mcu, true, false);
        assert_eq!(pin(mcu), Some(0)); // pilot cannot feed the load
        select(mcu, true, true);
        assert_eq!(pin(mcu), Some(1303));
        let board = b.power.as_mut().unwrap();
        board.sample(mcu, 150 * MS, 0.);
        let wall = &mut b.motion.as_mut().unwrap().wall;
        wall.update(mcu, Some(board));
        assert_eq!(pin(mcu), Some(4095));
        mcu.periph_write(0x4002_1018, 4, mcu.periph_read(0x4002_1018, 4) | (1 << 6));
        mcu.periph_write(0x4001_1804, 4, 0x4442_4444);
        mcu.periph_write(0x4001_1810, 4, 1 << 12);
        assert!((2220..=2230).contains(&pin(mcu).unwrap()));
        board.sample(mcu, 153 * MS, 0.);
        wall.update(mcu, Some(board));
        select(mcu, true, false);
        assert!(matches!(pin(mcu), Some(1..=4094)));
        select(mcu, false, false);
        assert_eq!(pin(mcu), Some(2759));
        mcu.periph_write(GPIOD_CRH, 4, 0x4444_4444);
        assert_eq!(pin(mcu), None);
        assert_eq!(mcu.sys().instruction_count(), 0);
    }

    #[test]
    fn a_scene_changes_the_supply_but_never_reseeds_the_pack_or_the_clock() {
        let mut b = Bench::default();
        b.mcu.init();
        b.drive(0., 0.);
        let adc = |b: &Bench| b.mcu.sys().p.gpio.borrow().analog_pin_value(0, 6).unwrap();
        let initial = adc(&b);
        let grid = ".".repeat(3600);
        let at = [1.232, 1.5, std::f64::consts::PI];
        let station = crate::dock::fixture([1., 1.5, 0.]);
        b.mcu.periph_write(0x4000_7000, 4, 1 << 8); // DBP
        b.mcu.periph_write(0x4000_6c04, 2, 0x4321);
        b.mcu.periph_write(0x4000_2804, 2, 1 << 4); // CNF
        b.mcu.periph_write(0x4000_281c, 2, 0x2468);
        b.mcu.periph_write(0x4000_2804, 2, 0);
        // Accumulate a readily observable amount of discharge without
        // stepping the CPU. Sampling earlier must not undo elapsed time.
        b.ticks = 300_000 * MS;
        let board = b.power.as_mut().unwrap();
        board.sample(&b.mcu, b.ticks, 1200.);
        board.sample(&b.mcu, b.ticks - 1, 0.);
        let drained = adc(&b);
        assert!(drained < initial);
        for spec in [&station, &Default::default(), &station, &Default::default()] {
            b.attach_scene((60, 60, 0.05), &grid, at, None, spec).unwrap();
            b.deliver(b.ticks);
            assert_eq!(b.mcu.periph_read(0x4000_6c04, 2), 0x4321);
            assert_eq!(b.mcu.periph_read(0x4000_281c, 2), 0x2468);
            assert_eq!(b.power.as_ref().unwrap().seated, spec.dock.is_some());
            assert!(!b.mcu.gpio_read_input(4, 3)); // fresh pilot or no station
            if spec.dock.is_none() {
                assert_eq!(adc(&b), drained);
                assert!(b.power.as_ref().unwrap().ir.next.is_none());
                for [p, n] in [[2, 6], [4, 0], [1, 5]] {
                    assert!(b.mcu.gpio_read_input(p, n));
                }
                for sel in [[true, false], [true, true]] {
                    select(&b.mcu, sel[0], sel[1]);
                    assert_eq!(pin(&b.mcu), Some(0));
                }
            }
        }
    }

    #[test]
    fn the_code_is_on_the_pin_only_in_the_wall_phase() {
        let mut mcu = Mcu::default();
        mcu.init();
        let mut wall = Wall::new(Some(response()));
        // No code yet: nothing to apply.
        select(&mcu, false, false);
        wall.update(&mcu, None);
        assert_eq!(pin(&mcu), None);
        wall.set(1794);
        // The MCU's three-way selector and the fourth combination, in the
        // firmware's order and out of it.
        for (pd9, pd11, want) in [
            (false, false, Some(1794)),
            (true, false, None),
            (true, true, None),
            (false, true, None),
            (false, false, Some(1794)),
            (true, true, None),
        ] {
            select(&mcu, pd9, pd11);
            wall.update(&mcu, None);
            assert_eq!(pin(&mcu), want, "PD9 {pd9} PD11 {pd11}");
        }
        // A new code while in the phase is applied at once, and held after
        // the next update with the same inputs.
        select(&mcu, false, false);
        wall.set(1500);
        wall.update(&mcu, None);
        wall.update(&mcu, None);
        assert_eq!(pin(&mcu), Some(1500));
        // The pins as inputs, as at reset: the MCU drives no select.
        mcu.periph_write(GPIOD_CRH, 4, 0x4444_4444);
        wall.update(&mcu, None);
        assert_eq!(pin(&mcu), None);
    }

    #[test]
    fn a_model_without_the_response_leaves_the_pin_alone() {
        let mut mcu = Mcu::default();
        mcu.init();
        mcu.gpio_set_analog(0, 0, 777);
        let mut wall = Wall::new(None);
        wall.set(1794);
        for (pd9, pd11) in [(false, false), (true, false), (true, true), (false, true)] {
            select(&mcu, pd9, pd11);
            wall.update(&mcu, None);
            assert_eq!(pin(&mcu), Some(777));
        }
    }

    /// Run the bench to `end` as advance_batch does, minus the CPU: act at
    /// every deadline, on batches of at most 128 ticks like the board's.
    fn run(bench: &mut Bench, end: u64) {
        while bench.ticks < end {
            bench.advance_motion(true);
            let deadline = bench.deadline(end).min(bench.ticks + 128);
            assert!(deadline > bench.ticks);
            bench.ticks = deadline;
        }
    }

    #[test]
    fn the_ray_reaches_pa0_through_the_events_in_the_wall_phase() {
        let mut bench = Bench::default();
        bench.mcu.init();
        bench.drive(0.0, 0.0);
        let grid: String = (0..40)
            .flat_map(|j| (0..40).map(move |i| (i, j)))
            .map(|(i, j)| if i == 0 || j == 0 || i == 39 || j == 39 { '#' } else { '.' })
            .collect();
        // The south wall's face at y = 0.05, 10 mm from the shell.
        bench
            .attach_scene((40, 40, 0.05), &grid, [1.0, 0.05 + 0.1765 + 0.010, 0.0], None, &Default::default())
            .unwrap();
        select(&bench.mcu, true, false);
        run(&mut bench, 20 * physics::SPAN);
        // The code is in the MCU thread, the pin waits for the phase.
        let held = bench.motion.as_ref().unwrap().wall.code.unwrap();
        assert!((i32::from(held) - 2278).abs() <= 1, "{held}");
        assert_eq!(pin(&bench.mcu), Some(0));
        select(&bench.mcu, false, false);
        run(&mut bench, 21 * physics::SPAN);
        assert_eq!(pin(&bench.mcu), Some(held));
        select(&bench.mcu, true, true);
        run(&mut bench, 22 * physics::SPAN);
        assert_eq!(pin(&bench.mcu), Some(0));
        // A board that restarted holds nothing until the worker reports the
        // code again.
        bench.mcu.init();
        bench.restart_motion();
        assert_eq!(bench.motion.as_ref().unwrap().wall.code, None);
        select(&bench.mcu, false, false);
        run(&mut bench, 40 * physics::SPAN);
        assert_eq!(pin(&bench.mcu), bench.motion.as_ref().unwrap().wall.code);
        assert!(pin(&bench.mcu).is_some());
    }

    #[test]
    fn robot_live_ledge_and_wall_match_the_analog_pins_in_both_phases() {
        let mut bench = Bench::default();
        bench.mcu.init();
        let grid: String = (0..40 * 40)
            .map(|n| if n < 40 { '#' } else { '.' })
            .collect();
        // South wall 10 mm from the shell, pit 5 mm behind the front pair.
        bench.attach_scene(
            (40, 40, 0.05), &grid, [1.0, 0.05 + 0.1765 + 0.010, 0.0],
            Some([1.15, 0.05, 1.15, 1.5]), &Default::default(),
        ).unwrap();
        for (tick, lit, want) in [
            (0, true, [300, 300, 2300, 2300]),
            (physics::SPAN, false, [300; 4]),
        ] {
            select(&bench.mcu, !lit, false);
            bench.mcu.periph_write(GPIOD_BSRR, 4, if lit { 1 << 15 } else { 1 << 31 });
            run(&mut bench, tick + 1);
            let row = bench.take_robot_live().unwrap();
            assert_eq!(row.ticks, tick);
            assert_eq!(row.cliff, 0b0011);
            assert_ne!(row.flags & robot_live::CLIFF_ADC, 0);
            assert_eq!(row.cliff_adc, want);
            let gpio = bench.mcu.sys().p.gpio.borrow();
            let pins = [(2, 5), (0, 4), (2, 4), (0, 7)];
            assert_eq!(pins.map(|(p, n)| gpio.analog_pin_value(p, n)), want.map(Some));
            assert_ne!(row.flags & robot_live::HAS_WALL, 0);
            assert_ne!(row.flags & robot_live::WALL_VALID, 0);
            assert_eq!(row.flags & robot_live::WALL_SELECTED != 0, lit);
            assert!(row.wall.abs_diff(2278) <= 1, "wall code {}", row.wall);
            assert_eq!(pin(&bench.mcu), Some(if lit { row.wall as u16 } else { 0 }));
        }
    }
}

#[derive(Default)]
pub struct Motion {
    pub command: [f32; 2],
    /// The robot as the latest snapshot saw it.
    pub body: physics::Body,
    /// Duties applied over the current span: the means of the previous one.
    pub duty: [f64; 2],
    /// The drive outputs sampled between boundaries.
    mean: motors::DutyMean,
    trace: Option<DutyTrace>,
    /// Rim speeds at the latest snapshot, m/s.
    pub wheels: [f64; 2],
    /// Rising encoder edges applied, and the encoder levels.
    pub pulses: [u64; 2],
    pub levels: [bool; 2],
    #[cfg(test)]
    pub(crate) unplug_encoder: [bool; 2],
    floor: motors::Floor,
    feedback: motors::Feedback,
    pub wall: Wall,
    pub inputs: super::contact::Inputs,
    /// Input changes computed ahead, in tick order, not yet applied. This
    /// is state: it outlives the end of any interval the bench runs.
    pub pending: VecDeque<physics::Event>,
    /// Next physics boundary, and the first one: the span grid.
    pub next: Option<u64>,
    pub started: Option<u64>,
    /// First boundary at or after the firmware reported ready: the origin
    /// of the synthetic controller's schedule.
    controller: Option<u64>,
    seq: u8,
    pub accel: [f64; 3],
    pub gyro: [f64; 3],
    /// Last pair returned for the SPI2 latch. None before the first DRDY
    /// after startup or a board reset, even if the body is at rest.
    pub(super) imu_sample: Option<([i16; 3], [i16; 3])>,
    /// Only the mechanical half is known when the step returns. Finish it
    /// after the board applies all input changes due at this tick.
    live: Option<robot_live::RobotLiveV1>,
    captured: Option<Box<physics::Captured>>,
    pub reports: Vec<(u64, Tlv7)>,
    pub received: u64,
}

impl Motion {
    fn seq(&mut self) -> u8 {
        self.seq = if self.seq == 255 { 1 } else { self.seq + 1 };
        self.seq
    }
    pub(crate) fn message(&mut self, kind: u8, payload: &[u8]) -> Vec<u8> {
        let mut bytes = vec![0xd0, 2, 0, self.seq(), kind, payload.len() as u8];
        bytes.extend(payload);
        motors::encode(&bytes)
    }
    pub fn acknowledge(&mut self, sequence: u8) -> Vec<u8> {
        self.message(0xd1, &[sequence])
    }
    pub fn record(&mut self, tick: u64, report: Tlv7) {
        self.received += 1;
        self.reports.push((tick, report));
    }
    /// Request an IMU sample from the physics worker.
    pub fn sensors(&mut self, phy: &physics::PhysicsHandle) -> ([i16; 3], [i16; 3]) {
        match phy.send(physics::Request::Imu) {
            physics::Reply::Imu { raw, accel, gyro } => {
                self.accel = accel;
                self.gyro = gyro;
                self.imu_sample = Some(raw);
                raw
            }
            _ => unreachable!(),
        }
    }
    /// Take the robot's state from a worker snapshot for the next report.
    pub fn observe(&mut self, snap: &physics::Snapshot) {
        self.body = physics::Body {
            pose: snap.pose,
            z: snap.z,
            roll: snap.roll,
            pitch: snap.pitch,
            ..self.body
        };
        self.wheels = snap.wheels;
        self.inputs.set_compression(snap.compression);
    }
    /// Queue input changes, keeping tick order; changes at the same tick
    /// keep the order they arrived in.
    pub fn queue(&mut self, events: impl IntoIterator<Item = physics::Event>) {
        self.pending.extend(events);
        self.pending.make_contiguous().sort_by_key(|e| e.tick);
    }
    pub fn describe(&self, out: &mut String) {
        let b = &self.body;
        write!(out,",\"motion\":{{\"command\":{:?},\"duty\":{:?},\"wheels\":{:?},\"pose\":{:?},\"z\":{:?},\"roll\":{:?},\"pitch\":{:?},\"pulses\":{:?},\"imuA\":{:?},\"imuG\":{:?},\"received\":{},\"reports\":[",
            self.command,self.duty,self.wheels,b.pose,b.z,b.roll,b.pitch,self.pulses,self.accel,self.gyro,self.received).unwrap();
        for (i, (tick, r)) in self.reports.iter().enumerate() {
            if i > 0 {
                out.push(',')
            }
            write!(
                out,
                "{{\"tick\":{tick},\"ms\":{},\"wheels\":{:?},\"values\":[",
                r.mcu_ms, r.wheels
            )
            .unwrap();
            for (n, v) in r
                .accel_xyz
                .iter()
                .chain(&r.gyro_xyz)
                .chain(&r.quaternion_xyzw)
                .chain([&r.filtered_mean_counts])
                .enumerate()
            {
                if n > 0 {
                    out.push(',')
                }
                if v.is_finite() {
                    write!(out, "{v}").unwrap();
                } else {
                    out.push_str("null")
                }
            }
            out.push_str("]}");
        }
        out.push_str("]}");
    }
}

impl Bench {
    pub fn drive(&mut self, v: f32, w: f32) {
        if self.motion.is_none() {
            if self.power.is_none() { self.connect_power(); }
            encoder::init(&self.mcu);
            self.button.restore(&self.mcu);
            if self.physics.is_none() {
                self.physics = Some(match &self.robot.0 {
                    Some(robot) => physics::PhysicsHandle::with_robot(robot.clone(), self.standalone_bench),
                    None => physics::PhysicsHandle::with_source(self.standalone_bench),
                });
            }
            self.motion = Some(Motion {
                trace: self.trace_duty.then(DutyTrace::default),
                feedback: motors::Feedback::for_robot(&self.mcu, self.ticks, self.robot.clone()),
                wall: Wall::for_robot(&self.robot),
                ..Motion::default()
            });
        }
        self.motion.as_mut().unwrap().command = [v, w];
    }

    /// Attach a V6 floor plan to the current chassis frame, also when the
    /// robot has already driven on the empty plane: the scene's `at` is
    /// where the robot stands now. Starts motion when there is none.
    /// `ground` is the geometry the scene names beside the grid.
    pub fn attach_scene(
        &mut self,
        (width, height, cell): (usize, usize, f64),
        grid: &str,
        at: [f64; 3],
        edge: Option<[f64; 4]>,
        ground: &crate::ground::GroundSpec,
    ) -> Result<(), String> {
        let pose = match &self.physics {
            Some(phy) => match phy.send(physics::Request::LidarFlushSnapshot(self.ticks)) {
                physics::Reply::Snapshot(snap) => snap.pose,
                _ => unreachable!(),
            },
            None => [0.0; 3],
        };
        let yaw = at[2] - pose[2];
        let (sin, cos) = yaw.sin_cos();
        let transform = [
            at[0] - cos * pose[0] + sin * pose[1],
            at[1] - sin * pose[0] - cos * pose[1],
            yaw,
        ];
        let scan = lidar::Lidar::new(width, height, cell, grid, transform, self.ticks, pose)?
            .with_sensor(self.robot.scanner());
        let scan = match &self.robot.0 {
            Some(robot) => scan.with_ground_for(ground, robot)?,
            None => scan.with_ground(ground)?,
        };
        // In a scene with a mesh the body needs room where the scene puts it,
        // as a native session's start does; nothing changes otherwise. A
        // refused scene leaves the bench as it was.
        let robot = &self.robot;
        if scan.dock.is_some() || scan.mesh_frame().is_some() || !scan.furnishings.is_empty() {
            let shell = robot.shell(pose);
            let clear = match &robot.0 {
                Some(profile) => scan.can_place_for(shell, profile.radius, &profile.model),
                None => scan.can_place(shell, robot.radius),
            };
            if !clear {
                return Err("scene start overlaps obstacle or boundary".into());
            }
        }
        if self.motion.is_none() {
            self.drive(0.0, 0.0);
        }
        let m = self.motion.as_mut().expect("started above");
        m.pending.retain(|e| !matches!(e.signal, physics::Signal::Dock { .. } | physics::Signal::DockIr { .. }));
        if let Some(board) = &mut self.power {
            board.sample(&self.mcu, self.ticks, m.feedback.load_ma);
            board.place(&self.mcu, scan.dock.as_ref());
            board.sample(&self.mcu, self.ticks, m.feedback.load_ma);
            m.wall.update(&self.mcu, Some(board));
        }
        m.inputs.edge = edge;
        let phy = self.physics.as_ref().expect("physics worker");
        phy.send(physics::Request::SetEdge(edge));
        phy.send(physics::Request::LoadLidar(Box::new(scan.clone())));
        // The new scene may change what the sensors see right now.
        match phy.send(physics::Request::ContactUpdate(self.ticks)) {
            physics::Reply::ContactUpdate(events) => m.queue(events),
            _ => unreachable!(),
        }
        self.lidar = Some(scan);
        Ok(())
    }

    /// After the board restarted. The robot goes on moving through the
    /// restart, on the same span grid; the changes queued for the old
    /// board are dropped, and since the new one's inputs start at rest,
    /// every input is reported again.
    pub fn restart_motion(&mut self) {
        let previous = self.motion.take();
        self.drive(0.0, 0.0);
        if let (Some(m), Some(old)) = (&mut self.motion, previous) {
            if let Some(board) = &mut self.power {
                m.wall.update(&self.mcu, Some(board));
            }
            m.body = old.body;
            // A board-only reset removes power, while the rotors keep moving.
            m.feedback.rotor_speed = old.feedback.rotor_speed;
            m.wheels = old.wheels;
            m.pulses = old.pulses;
            m.next = old.next;
            m.started = old.started;
            m.inputs.edge = old.inputs.edge;
            m.received = old.received;
            m.reports = old.reports;
            m.trace = old.trace;
            if let Some(phy) = &self.physics {
                phy.send(physics::Request::Reset {
                    keep: true,
                    edge: m.inputs.edge,
                });
                if let physics::Reply::ContactUpdate(events) =
                    phy.send(physics::Request::ContactUpdate(self.ticks))
                {
                    m.queue(events);
                }
            }
        }
    }

    /// A bin command is a mechanical change at this exact board tick.
    /// A stationary standalone bench may not have started physics yet.
    pub(super) fn set_bin_removed(&mut self, removed: bool) {
        if let Some(m) = &mut self.motion {
            m.queue([physics::Event {
                tick: self.ticks,
                signal: physics::Signal::Bin { removed },
            }]);
            self.deliver(self.ticks);
        } else {
            self.button.bin(&self.mcu, removed);
        }
    }

    /// A change to the world or a fault. Switches the board owns are set
    /// here, everything physical goes to the physics worker.
    pub(super) fn disturb(&mut self, d: crate::disturb::Disturbance) {
        use crate::disturb::Disturbance::{Bin, Cap};
        match d {
            Bin { removed } => self.set_bin_removed(removed),
            Cap { pressed: true } => self.button.press(&self.mcu, self.ticks, u32::MAX.into()),
            Cap { pressed: false } => {
                self.button.release_at = Some(self.ticks);
                self.button.advance(&self.mcu, self.ticks);
            }
            other => {
                if let Some(phy) = &self.physics {
                    phy.send(physics::Request::Disturb(other));
                }
            }
        }
    }

    /// The pack's charge now, as if it had been fitted so.
    pub(super) fn set_battery_soc(&mut self, soc: f64) {
        if let Some(board) = &mut self.power {
            board.battery.soc = soc;
            board.sample(&self.mcu, self.ticks, 0.0);
        }
    }

    /// What stands at the board's pins, for a viewer.
    pub(super) fn board_signals(&self) -> Vec<(&'static str, &'static str, f64)> {
        let Some(m) = &self.motion else { return Vec::new() };
        let switched = crate::sense::Switched {
            bin_removed: self.button.bin_removed,
            cap: self.button.cap(),
            wheel_drop: self.button.lifted,
        };
        let view = crate::sense::view(
            &self.mcu, self.ticks, self.power.as_ref(), m.wall.code, switched,
            m.feedback.winding_a.unwrap_or_default(), m.feedback.fan_hz,
        );
        let led = crate::panel::high_pct(&self.mcu).map(|p| p.unwrap_or(0.0) / 100.0);
        let pulses = self.power.as_ref().map_or([0; 3], |b| b.ir.falls);
        crate::sense::signals(&view, m.feedback.auxiliary, led, pulses)
    }

    /// Apply the queued input changes due at the current tick.
    fn deliver(&mut self, now: u64) {
        let Some(m) = &mut self.motion else { return };
        let (bumper, cliff) = (m.inputs.bumper(), m.inputs.cliff());
        while let Some(event) = m.pending.front().copied() {
            if event.tick > now {
                break;
            }
            // The bench reaches every queued tick as a batch deadline.
            debug_assert_eq!(event.tick, now, "input change applied late");
            m.pending.pop_front();
            match event.signal {
                physics::Signal::Encoder { wheel, high } => {
                    // A board that restarted holds its inputs low; the disc
                    // may already be past a rising edge.
                    #[cfg(test)]
                    if m.unplug_encoder[wheel] { continue; }
                    if m.levels[wheel] != high {
                        m.levels[wheel] = high;
                        m.pulses[wheel] += u64::from(high);
                        encoder::set_level(&self.mcu, wheel, high);
                        self.events.push([now, 6 + wheel as u64, high.into(), 0]);
                    }
                }
                physics::Signal::Drop { side, lifted } => {
                    self.button.wheel(&self.mcu, side, lifted);
                    m.inputs.changes.push((now, format!("wheel {side} lifted {lifted}")));
                }
                physics::Signal::Cap { pressed } => {
                    self.button.compression(&self.mcu, pressed);
                    m.inputs.changes.push((now, format!("cap compressed {pressed}")));
                }
                physics::Signal::Bin { removed } => {
                    self.button.bin(&self.mcu, removed);
                    m.inputs.changes.push((now, format!("bin removed {removed}")));
                }
                physics::Signal::Bumper { side, closed } => {
                    m.inputs.set_bumper(side, closed);
                    self.mcu.gpio_set_input(3, [8, 10][side], closed);
                }
                physics::Signal::Floor { sensor, missing } => {
                    m.inputs.set_cliff(sensor, missing);
                }
                physics::Signal::Wall { code } => m.wall.set(code),
                physics::Signal::Dock { seated, masks } => {
                    if let Some(board) = &mut self.power {
                        board.seated = seated;
                        board.ir.receive(masks);
                        board.sample(&self.mcu, now, m.feedback.load_ma);
                        m.wall.dirty = true;
                    }
                }
                physics::Signal::DockIr { masks } => {
                    if let Some(board) = &mut self.power { board.ir.receive(masks); }
                }
            }
        }
        if m.wall.dirty { m.wall.update(&self.mcu, self.power.as_ref()); }
        if let Some(board) = &mut self.power {
            // At a span boundary Step may still supply visibility for this tick.
            if m.next.is_some_and(|t| t > now) { board.ir.drive(&self.mcu, now); }
        }
        if m.inputs.bumper() != bumper {
            let mask = m.inputs.bumper();
            m.inputs
                .changes
                .push((now, format!("PD8/10  {} {}", mask & 1, mask >> 1)));
        }
        if m.inputs.cliff() != cliff {
            m.floor.update(&self.mcu, m.inputs.ground());
            let missing = m.inputs.cliff();
            m.inputs.changes.push((
                now,
                format!(
                    "ADC  LF RF LB RB  {} {} {} {}",
                    missing & 1,
                    (missing >> 1) & 1,
                    (missing >> 2) & 1,
                    missing >> 3
                ),
            ));
        }
    }

    pub fn advance_motion(&mut self, external: bool) {
        let now = self.ticks;
        if self.motion.is_none() {
            return;
        }
        self.deliver(now);
        let ready = self.ready.is_some();
        let Some(m) = &mut self.motion else { return };
        m.floor.update(&self.mcu, m.inputs.ground());
        // The drive outputs have no write hook: look at them at every stop
        // of the bench, for the mean over the span.
        let sampled = motors::read_drive(&self.mcu);
        m.mean.sample(now, sampled);
        m.feedback.tach(&self.mcu, now);
        let start = *m.started.get_or_insert(now);
        if m.next.is_some_and(|t| t > now) {
            return;
        }
        // The deadlines keep every boundary on the grid of the first one.
        assert_eq!((now - start) % physics::SPAN, 0, "physics boundary off its grid");
        m.next = Some(now + physics::SPAN);
        // Integrate the elapsed load first. The next span consumes this
        // terminal voltage, never an observer's last velocity snapshot.
        if let Some(board) = &mut self.power {
            board.sample(&self.mcu, now, m.feedback.load_ma);
            m.wall.dirty = true;
        }
        // Real firmware initialization and speed commands. No Linux process.
        let mut request = None;
        if !external && ready {
            let t = now - *m.controller.get_or_insert(now);
            match t {
                n if n == 50 * MS => request = Some(m.message(0xb0, b"sys_md\0\0")),
                n if n == 100 * MS => request = Some(m.message(0xb1, &[255; 4])),
                n if n == 700 * MS => request = Some(m.message(0x82, &[])),
                n if n >= 1100 * MS && n % (20 * MS) == 0 => {
                    let [v, w] = m.command;
                    request = Some(motors::command(m.seq(), v, w, self.robot.pitch));
                }
                n if n % (100 * MS) == 75 * MS => {
                    request = Some(m.message(0xd3, &[0; 4]));
                }
                _ => {}
            }
        }
        // The span that starts here is driven with the mean duty over the
        // span that ends here, which is the one known: the physics runs a
        // span ahead of the MCU. The first boundary has no span before it
        // and takes the duty it finds.
        let window = m.mean.boundary(now, sampled);
        let duty = window.mean.unwrap_or(sampled);
        if let Some(trace) = &mut m.trace {
            trace.first(now);
            trace.close(window.changes, duty);
        }
        let illuminated = self.mcu.periph_peek(0x4001_140c).unwrap_or_default() & (1 << 15) != 0;
        let phy = self.physics.as_ref().expect("physics worker");
        // Preserve a pulse that just ended at a grid boundary. With no
        // applied pulse, PA11 distinguishes open circuit from braking.
        let supply_v = self.robot.model.wheel_motor.map(|motor| {
            if duty == [0.; 2] && !motors::bridge_enabled(&self.mcu) {
                0.
            } else {
                self.power.as_ref().map_or(motor.reference_v, |b| b.battery.terminal_v)
            }
        });
        match phy.send(physics::Request::Step {
            supply_v,
            now,
            duty,
            illuminated,
        }) {
            physics::Reply::Step(stimuli) => {
                m.duty = duty;
                let pack_v = self.power.as_ref().map(|b| b.battery.terminal_v);
                m.feedback.sample_loaded(&self.mcu, duty, stimuli.winding_a, pack_v, stimuli.brush_contact);
                if let Some(board) = &mut self.power {
                    // New loads cause immediate sag, without integrating time twice.
                    board.sample(&self.mcu, now, m.feedback.load_ma);
                }
                m.captured = stimuli.captured;
                m.live = stimuli.live.map(|mut row| {
                    // The electrical command at this tick. The time-weighted
                    // duty applied to the dynamics belongs to the last span.
                    row.duty = sampled;
                    row
                });
                m.queue(stimuli.events);
            }
            _ => unreachable!(),
        }
        if let Some(trace) = &mut m.trace {
            let physics::Reply::Pose(pose) = phy.send(physics::Request::Pose) else { unreachable!() };
            trace.pending = Some((now, duty, pose, supply_v));
        }
        // Changes stamped with this very tick apply now.
        self.deliver(now);
        if let Some(bytes) = request {
            self.enqueue(now, bytes);
        }
    }

    /// At most one frame per physics boundary. Read the levels already
    /// delivered, never the events queued ahead or a fresh IMU sample.
    fn take_robot_live(&mut self) -> Option<robot_live::RobotLiveV1> {
        let m = self.motion.as_mut()?;
        let mut row = m.live.take()?;
        row.pulses = m.pulses;
        row.bumper = m.inputs.bumper().into();
        row.cliff = m.inputs.cliff().into();
        // The analog source array is passive. Reading an ADC register
        // instead could acknowledge a conversion. Rank order LF RF LB RB.
        let gpio = self.mcu.sys().p.gpio.borrow();
        let pins = [(2, 5), (0, 4), (2, 4), (0, 7)];
        let adc = pins.map(|(port, pin)| gpio.analog_pin_value(port, pin));
        if let [Some(lf), Some(rf), Some(lb), Some(rb)] = adc {
            row.cliff_adc = [lf, rf, lb, rb];
            row.flags |= robot_live::CLIFF_ADC;
        }
        if let Some(board) = self.power.as_ref().filter(|b| b.ir.active()) {
            row.flags |= robot_live::dock_flags(board.ir.masks);
            // active() tracks a configured station even with all beams dark.
            let [port, pin] = board.battery.cfg.contact;
            row.flags |= robot_live::dock_power_flags(
                board.seated, board.pilot_active, self.mcu.gpio_read_input(port, pin), board.battery.cell_a,
            );
        }
        if m.wall.response.is_some() {
            row.flags |= robot_live::HAS_WALL;
            if let Some(code) = m.wall.code {
                row.wall = code.into();
                row.flags |= robot_live::WALL_VALID;
            }
            if m.wall.code.is_some() && gpio.analog_mux.as_ref().is_some_and(|mux| {
                let phase = self.power.as_ref().map(|b| b.battery.cfg.phases[0])
                    .unwrap_or_else(|| m.wall.response.as_ref().unwrap().select);
                mux.select.map(|p| gpio.output_level(p)) == phase.map(Some)
            }) {
                row.flags |= robot_live::WALL_SELECTED;
            }
        }
        if let Some((gyro, accel)) = m.imu_sample {
            row.raw_gyro = gyro;
            row.raw_accel = accel;
            let stream = crate::bosch::stream(self.mcu.sys());
            let Some(period) = stream.period.filter(|_| !stream.starting) else { return Some(row); };
            row.imu_hz = (1000 * MS).div_ceil(period) as u32;
            row.flags |= robot_live::IMU_VALID;
        }
        Some(row)
    }

    pub(super) fn publish_robot_live(&mut self) {
        if let Some(row) = self.take_robot_live() {
            if let (Some(rec), Some(m)) = (&mut self.recording, &mut self.motion) {
                if let Some(pair) = m.captured.take() {
                    rec.sample(&pair.physics, &pair.truth, &row);
                    rec.power(row.ticks, m.duty, &m.feedback, self.power.as_ref(), &self.mcu);
                }
            }
            robot_live::publish(row);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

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
        let mut b = Bench::default();
        b.mcu.init();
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
        assert_eq!(sample(4., PI, true), robot_live::HAS_DOCK_IR);
        assert_eq!(sample(0.60, PI, false), 0);
    }

    #[test]
    fn robot_live_dock_contact_pilot_and_current_are_independent() {
        let mut b = Bench::default();
        b.mcu.init();
        let grid = ".".repeat(3600);
        let pose = [1.232, 1.5, std::f64::consts::PI];
        let station = crate::dock::fixture([1., 1.5, 0.]);
        b.attach_scene((60, 60, 0.05), &grid, pose, None, &station).unwrap();
        let sample = |b: &mut Bench, ms: u64| {
            run(b, ms * MS);
            let row = b.take_robot_live().unwrap();
            let battery = &b.power.as_ref().unwrap().battery;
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
        let mcu = &b.mcu;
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
            let mut b = Bench::default();
            b.mcu.init();
            b.attach_scene(
                (60, 60, 0.05), &".".repeat(3600), [1.232, 1.5, std::f64::consts::PI],
                None, &crate::dock::fixture([1., 1.5, 0.]),
            ).unwrap();
            let mut pins = Vec::new();
            let end = 320 * MS;
            while b.ticks < end {
                b.advance_motion(true);
                if observe {
                    if let Some(row) = b.take_robot_live() {
                        assert_eq!(row.flags & 0x0fff_1000, 0x0231_1000);
                    }
                }
                let levels = [(2, 6), (4, 0), (1, 5), (4, 3)].map(|(p, n)| b.mcu.gpio_read_input(p, n));
                let adc = [2, 5, 6].map(|n| b.mcu.sys().p.gpio.borrow().analog_pin_value(0, n));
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
        let mut b = Bench::default();
        b.mcu.init();
        b.connect_power();
        assert!(b.motion.is_none());
        let gpio = b.mcu.sys().p.gpio.borrow();
        let levels = [(2, 1), (2, 2), (2, 0), (2, 3), (0, 3)].map(|(p, n)| gpio.analog_pin_value(p, n));
        assert_eq!(levels, [Some(0); 5]);
    }

    #[test]
    fn adc3_motor_currents_follow_the_powered_bridges() {
        let mut b = Bench::default();
        b.mcu.init();
        b.drive(0.0, 0.0);
        let sample = |b: &mut Bench| {
            run(b, b.ticks + physics::SPAN);
            let gpio = b.mcu.sys().p.gpio.borrow();
            // ADC3 regular ranks 1..5, left, right, fan, main, side.
            [(2, 1), (2, 2), (2, 0), (2, 3), (0, 3)].map(|(p, n)| gpio.analog_pin_value(p, n))
        };
        assert_eq!(sample(&mut b), [Some(0); 5]);
        power(&b.mcu, 0.5);
        let m = &b.mcu;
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
        let v = b.power.as_ref().unwrap().battery.terminal_v;
        let startup = sample(&mut b);
        for i in 2..5 {
            assert!(startup[i] > Some(0) && startup[i] < cold[i]);
        }
        // Starting from rest: |I| = |d| V / R at each shunt.
        for (i, duty) in [0.5, 0.25].into_iter().enumerate() {
            let code = (duty * v / 12. * 4096. / 1.32).round() as u16;
            assert!(startup[i].unwrap().abs_diff(code) <= 1);
        }
        b.mcu.periph_write(0x4000_0820, 4, 0x100); // disable main only
        b.mcu.periph_write(0x4000_083c, 4, 100);
        b.mcu.periph_write(0x4000_0c00, 4, 0); // stop fan timer
        let turning = sample(&mut b);
        assert_eq!(&turning[2..4], &[Some(0), Some(0)]);
        assert!(turning[4] > startup[4]);
        // Same PWM but moving wheels now generate opposing EMF.
        assert!(turning[0] < startup[0] && turning[1] < startup[1]);
        b.mcu.periph_write(0x4000_0c00, 4, 1);
        b.mcu.periph_write(0x4001_080c, 4, 0); // PA11 drops both bridges
        let last = sample(&mut b);
        assert_eq!(&last[3..], &[Some(0), Some(0)]);
        assert!(last[2] > Some(0));
        let fan_only = sample(&mut b);
        assert!(fan_only[2] > Some(0));
        assert_eq!(fan_only, [Some(0), Some(0), fan_only[2], Some(0), Some(0)]);
        b.mcu.periph_write(0x4001_180c, 4, 0);
        assert_eq!(sample(&mut b), [Some(0); 5]);
    }

    #[test]
    fn fan_pulses_reach_tim8_and_reset_between_spans() {
        let mut b = Bench::default();
        b.mcu.init();
        b.drive(0.0, 0.0);
        let m = &b.mcu;
        m.periph_write(0x4002_1018, 4, (1 << 13) | (1 << 6) | (1 << 4));
        m.periph_write(0x4002_101c, 4, 1 << 3);
        m.periph_write(0x4001_180c, 4, 4);
        m.periph_write(0x4000_0c2c, 4, 99);
        m.periph_write(0x4000_0c20, 4, 1 << 4);
        m.periph_write(0x4000_0c00, 4, 1);
        m.periph_write(0x4001_341c, 4, 1 << 8); // TIM8 CH4, every rising edge
        m.periph_write(0x4001_3420, 4, 1 << 12);
        m.periph_write(0x4001_3400, 4, 1);
        let captures = |b: &mut Bench, duty| {
            b.mcu.periph_write(0x4000_0c38, 4, duty);
            let end = b.ticks + 10 * MS;
            let mut pulses = 0;
            while b.ticks < end {
                b.advance_motion(true);
                let next = b.deadline(end).min(b.ticks + 128);
                b.mcu.step_batch((next - b.ticks) as u32);
                b.ticks = next;
                b.mcu.take_events_into(&mut b.batch);
                pulses += b.batch.iter().filter(|e| matches!(e, crate::VmEvent::TimCapture { tim: 8, ch: 3, .. })).count();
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
        let speed = b.motion.as_ref().unwrap().feedback.fan_hz;
        assert!(full > half && (full as f64 - f64::from(speed) / 100.).abs() <= 1.);
        // Change diagnostic capture prescaler with the rotor still turning.
        b.mcu.periph_write(0x4001_3420, 4, 0);
        assert_eq!(captures(&mut b, 100), 0);
        b.mcu.periph_write(0x4001_341c, 4, 0x0d00);
        b.mcu.periph_write(0x4001_3420, 4, 1 << 12);
        assert!(captures(&mut b, 100).abs_diff(full / 8) <= 1);
        let rotor = b.motion.as_ref().unwrap().feedback.rotor_speed;
        b.ticks += MS / 3;
        b.mcu.init();
        b.restart_motion();
        assert_eq!(b.motion.as_ref().unwrap().feedback.rotor_speed, rotor);
        assert!(rotor[0] > 0.);
        assert!(!b.mcu.gpio_read_input(2, 9));
        assert_eq!(b.mcu.sys().p.gpio.borrow().analog_pin_value(2, 0), Some(0));
    }

    /// Keep a close right-wall return throughout a complete current window.
    /// The stock controller drives the wheels. Add the three cleaning commands
    /// on the same UART and check actual CRC-validated replies from the MCU.
    #[test]
    #[ignore = "20 virtual minutes with a private M4.0.0 image at S50_FIRMWARE"]
    fn cleaning_at_a_close_wall_has_no_motor_errors() {
        let opts = crate::Options {
            live: true, external: false, imu: true, trace: false, trace_duty: false,
            image: std::env::var_os("S50_FIRMWARE").unwrap().into(), ram_kib: 64,
            end: 1_210_000 * MS,
        };
        let mut b = Bench::load(&opts).unwrap();
        b.drive(0.05, 0.0);
        let mut wire = s50_protocol::Decoder::default();
        let (mut close, mut running) = (0, 0);
        let mut status = [0u8; 5];
        let mut reports = [0u32; 4];
        for ms in (0..opts.end / MS).step_by(20) {
            // Inject a 12 mm return at the ray boundary. PD9/PD11 still select PA0.
            b.motion.as_mut().unwrap().wall.set(2759);
            if ms >= 4000 && ms % 500 == 0 {
                for (kind, percent) in [(0xc1, 60), (0xc3, 70), (0xc4, 83)] {
                    let bytes = b.motion.as_mut().unwrap().message(kind, &[percent, 0]);
                    b.enqueue(b.ticks, bytes);
                }
            }
            while b.ticks < (ms + 20) * MS {
                b.advance_batch(&opts, (ms + 20) * MS).unwrap();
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
                        let gpio = b.mcu.sys().p.gpio.borrow();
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
    fn bench() -> Bench {
        bench_tracing(false)
    }

    fn bench_tracing(trace_duty: bool) -> Bench {
        let mut bench = Bench::default();
        bench.trace_duty = trace_duty;
        bench.mcu.init();
        bench.drive(0.0, 0.0);
        let grid: String = (0..40)
            .flat_map(|j| (0..40).map(move |i| (i, j)))
            .map(|(i, j)| if i == 0 || j == 0 || i == 39 || j == 39 { '#' } else { '.' })
            .collect();
        bench
            .attach_scene((40, 40, 0.05), &grid, [1.95 - 0.1765 - 0.25, 1.0, 0.0], None, &Default::default())
            .unwrap();
        power(&bench.mcu, 0.6);
        assert!(motors::read_drive(&bench.mcu) == [0.6; 2]);
        bench
    }

    /// Run the bench to `end` as advance_batch does, minus the CPU: act at
    /// every deadline.
    fn run(bench: &mut Bench, end: u64) {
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
        bench.mcu.periph_write(0x4000_0440, 4, 125);
        bench.advance_motion(true);
        let row = bench.take_robot_live().unwrap();
        assert!(bench.take_robot_live().is_none());
        assert_eq!(row.ticks, bench.ticks);
        assert_eq!(row.duty, [0.125, 0.6]);
        assert_eq!(row.duty, motors::read_drive(&bench.mcu));
        assert_eq!(bench.motion.as_ref().unwrap().duty, [0.6; 2]);
        assert!(row.rim.iter().all(|v| *v > 0.0) && row.velocity[0] > 0.0);
        assert_eq!(row.bumper, 0);
        assert_eq!(row.flags & robot_live::IMU_VALID, 0);
        for (i, count) in row.pulses.into_iter().enumerate() {
            let rises = bench.events.iter().filter(|e| e[1] == 6 + i as u64 && e[2] == 1).count();
            assert!(rises > 0);
            assert_eq!(count, rises as u64);
        }
        bench.mcu.periph_write(0x4000_0440, 4, 600);
        run(&mut bench, 800 * physics::SPAN);
        bench.advance_motion(true);
        let row = bench.take_robot_live().unwrap();
        assert_eq!(row.bumper, 0b11);
        for (i, pin) in [8, 10].into_iter().enumerate() {
            assert_eq!(row.bumper & (1 << i) != 0, bench.mcu.gpio_read_input(3, pin));
        }
        let physics::Reply::Snapshot(s) = bench.physics.as_ref().unwrap().send(physics::Request::Snapshot) else {
            panic!()
        };
        assert!(row.travel_mm >= 4.5);
        assert!((row.travel_mm - s.compression[0].max(s.compression[1])).abs() < 1e-9);
    }

    #[test]
    fn robot_live_turn_matches_drdy_and_all_six_spi2_registers() {
        let mut bench = bench();
        // Opposed bridges, left reverse and right forward: positive yaw.
        bench.mcu.periph_write(0x4001_180c, 4, 0);
        crate::bosch::enable(bench.mcu.sys());
        // A fresh device is suspended. Exercise the same SPI interface as
        // the MCU, configuring two normal, co-timed streams on INT1.
        let mcu = &bench.mcu;
        mcu.periph_write(0x4001_0c04, 4, 0x4443_4444);
        mcu.periph_write(0x4001_0c10, 4, 1 << 12);
        mcu.periph_write(0x4000_3800, 2, 0x0344);
        for (reg, value) in [(0x51, 0x10), (0x53, 0x0a), (0x56, 0x80), (0x7e, 0x11), (0x7e, 0x15)] {
            mcu.periph_write(0x4001_0c14, 4, 1 << 12);
            mcu.periph_write(0x4000_380c, 2, reg);
            mcu.periph_write(0x4000_380c, 2, value);
            mcu.periph_write(0x4001_0c10, 4, 1 << 12);
        }
        mcu.step_batch((56 * MS) as u32);
        bench.next_sample = Some(6 * MS);
        let opts = crate::Options {
            live: true, external: true, imu: true, trace: false, trace_duty: false,
            image: Default::default(), ram_kib: 64, end: 160 * physics::SPAN,
        };
        // Exercise the real latch and DRDY scheduler without running a CPU.
        while bench.ticks < opts.end {
            bench.inject(&opts).unwrap();
            bench.ticks = bench.deadline(opts.end);
        }
        bench.advance_motion(true);
        let row = bench.take_robot_live().unwrap();
        assert_ne!(row.flags & robot_live::IMU_VALID, 0);
        let rises: Vec<_> = bench.events.iter()
            .filter(|e| e[1] == 5 && e[2] == 1).map(|e| e[0]).collect();
        assert_eq!(rises.len(), 40);
        assert_eq!(row.imu_hz, 100);
        assert!(rises.windows(2).all(|p| (p[1] - p[0]) * u64::from(row.imu_hz) == 1000 * MS));
        assert_eq!(row.duty, [-0.6, 0.6]);
        assert!(row.rim[0] < 0.0 && row.rim[1] > 0.0 && row.velocity[1] > 0.0);
        assert!(row.raw_gyro[2] > 0);
        // The test alone selects the BMI160 on PB12 and clocks out 0x0c..17.
        let mcu = &bench.mcu;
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
        let mut bench = Bench::default();
        bench.mcu.init();
        bench.drive(0.0, 0.0);
        power(&bench.mcu, 0.0);
        let end = spans * physics::SPAN;
        let mut seen = Vec::new();
        let mut last = None;
        while bench.ticks < end {
            if bench.ticks == at {
                bench.mcu.periph_write(CCR4, 4, 1000);
            }
            if bench.ticks == at + length {
                bench.mcu.periph_write(CCR4, 4, 0);
            }
            bench.advance_motion(true);
            let m = bench.motion.as_ref().unwrap();
            if m.next != last {
                last = m.next;
                seen.push(m.duty);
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

        let trial = |slot: Option<&robot_live::Slot>| {
            let mut bench = bench_tracing(true);
            let sink = Sink::default();
            bench.motion.as_mut().unwrap().trace.as_mut().unwrap().out = Box::new(sink.clone());
            let mut text = String::new();
            let end = 800 * physics::SPAN;
            while bench.ticks < end {
                bench.advance_motion(true);
                if bench.ticks % (4 * physics::SPAN) == 0 {
                    let m = bench.motion.as_mut().unwrap();
                    let (g, a) = m.sensors(bench.physics.as_ref().unwrap());
                    crate::bosch::load_sample(bench.mcu.sys(), g, a);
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
                    m.describe(&mut text);
                    m.inputs.describe(&mut text);
                }
                bench.ticks = bench.deadline(end);
            }
            assert_eq!(bench.motion.as_ref().unwrap().inputs.bumper(), 3);
            let trace = sink.0.lock().unwrap().clone();
            (bench.events, text, trace)
        };

        let without = trial(None);
        // A private slot keeps other tests' simultaneous workers independent.
        let slot = &robot_live::Slot::new();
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
        traced.motion.as_mut().unwrap().trace.as_mut().unwrap().out = Box::new(sink.clone());
        assert!(quiet.motion.as_ref().unwrap().trace.is_none());
        // A second traced bench with its own sink must not see these lines.
        let mut third = bench_tracing(true);
        third.motion.as_mut().unwrap().trace.as_mut().unwrap().out = Box::new(other.clone());
        run(&mut traced, 30 * physics::SPAN);
        run(&mut quiet, 30 * physics::SPAN);
        let text = String::from_utf8(sink.0.lock().unwrap().clone()).unwrap();
        assert!(text.starts_with("DUTY_TRACE v1 "), "{text}");
        assert!(text.lines().nth(1).unwrap().starts_with("DUTY_FIRST tick=0"));
        assert!(text.lines().filter(|l| l.starts_with("S ")).count() >= 25, "{text}");
        assert!(other.0.lock().unwrap().is_empty());
        // The untraced bench ran the same physics: same pose as the traced.
        let pose = |b: &Bench| b.motion.as_ref().unwrap().body.pose;
        assert_eq!(pose(&traced), pose(&quiet));
        assert!(quiet.motion.as_ref().unwrap().trace.is_none());
    }

    /// A bench without a scene whose drive registers follow `writes`
    /// (tick, address, value), traced, run to `end`; the trace it printed.
    fn recorded(writes: &[(u64, u32, u32)], end: u64) -> String {
        let mut bench = bench_tracing(true);
        // Without a scene, bench() has attached none: this is the bench as
        // `applied` has it, with the left bridge at 0.
        power(&bench.mcu, 0.0);
        let sink = Sink::default();
        bench.motion.as_mut().unwrap().trace.as_mut().unwrap().out = Box::new(sink.clone());
        let mut pending = writes.iter().peekable();
        while bench.ticks < end {
            while pending.peek().is_some_and(|w| w.0 <= bench.ticks) {
                let &(_, address, value) = pending.next().unwrap();
                bench.mcu.periph_write(address, 4, value);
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

    /// The fixture: `S50_WRITE_DUTY_FIXTURE=FILE cargo test ... -- --ignored`
    /// records the scenario into FILE; the committed one has no private data.
    #[test]
    #[ignore]
    fn write_the_duty_trace_fixture() {
        let path = std::env::var("S50_WRITE_DUTY_FIXTURE").expect("S50_WRITE_DUTY_FIXTURE=FILE");
        let (writes, end) = scenario();
        std::fs::write(path, recorded(&writes, end)).unwrap();
    }

    #[test]
    fn a_recorded_trace_replays_to_the_printed_pose() {
        let (writes, end) = scenario();
        let trace = recorded(&writes, end);
        let report = super::super::replay::replay(&trace, None).unwrap();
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
        assert!(super::super::replay::replay(&other, None).unwrap().mismatches > 0);
    }

    #[test]
    #[cfg_attr(
        debug_assertions,
        ignore = "fixture recorded with the release profile: unoptimised builds differ in the last printed digit (sin_cos is lowered differently); run with --release"
    )]
    fn the_committed_trace_replays_to_the_printed_pose() {
        let trace = include_str!("../testdata/duty-trace-bench.txt");
        let report = super::super::replay::replay(trace, None).unwrap();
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
            let m = bench.motion.as_ref().unwrap();
            if m.next != last {
                last = m.next;
                seen.push(m.duty);
            }
            let deadline = bench.deadline(40 * physics::SPAN).min(bench.ticks + 128);
            bench.ticks = deadline;
        }
        assert!(seen.len() >= 40 && seen.iter().all(|d| *d == [0.6; 2]), "{seen:?}");
    }

    fn pending(bench: &Bench) -> (Vec<physics::Event>, Vec<physics::Event>) {
        let phy = bench.physics.as_ref().unwrap();
        let physics::Reply::Snapshot(snap) = phy.send(physics::Request::LidarFlushSnapshot(bench.ticks)) else {
            panic!()
        };
        let m = bench.motion.as_ref().unwrap();
        (m.pending.iter().copied().collect(), snap.pending)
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
        power(&bench.mcu, 0.0);
        run(&mut bench, 760 * physics::SPAN + 12_345);
        let m = bench.motion.as_ref().unwrap();
        let (next, started) = (m.next, m.started);
        assert_eq!(m.inputs.bumper(), 0b11);
        bench.restart_motion();
        let (queue, snapshot) = pending(&bench);
        // Only the switches and the wall code, again, for the restarted board.
        let switch = |side| physics::Event {
            tick: bench.ticks,
            signal: physics::Signal::Bumper { side, closed: true },
        };
        let wall = physics::Event {
            tick: bench.ticks,
            signal: physics::Signal::Wall { code: 1023 },
        };
        assert_eq!(queue, [switch(0), switch(1), wall]);
        assert_eq!(snapshot, queue);
        let m = bench.motion.as_ref().unwrap();
        assert_eq!((m.next, m.started, m.inputs.bumper()), (next, started, 0));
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
        bench: &mut Bench,
        end: u64,
        until: impl Fn(&Bench) -> bool,
    ) -> (Vec<(u64, physics::Event)>, Vec<Stop>) {
        let mut events: Vec<(u64, physics::Event)> = Vec::new();
        let mut stops = Vec::new();
        while bench.ticks < end && !until(bench) {
            bench.advance_motion(true);
            let m = bench.motion.as_ref().unwrap();
            let span = m.next.unwrap() - physics::SPAN;
            for e in &m.pending {
                if matches!(e.signal, physics::Signal::Bumper { .. }) && !events.iter().any(|(_, seen)| seen == e) {
                    events.push((span, *e));
                }
            }
            stops.push(Stop {
                tick: bench.ticks,
                pins: [bench.mcu.gpio_read_input(3, 8), bench.mcu.gpio_read_input(3, 10)],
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
        bench.mcu.periph_write(ODR, 4, 0x10);
        assert_eq!(motors::read_drive(&bench.mcu), [-0.6; 2]);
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
        let ground = crate::ground::GroundSpec { soft: Some(soft.clone()), ..Default::default() };
        let attach = |robot| {
            let mut b = Bench::for_robot(robot);
            b.mcu.init();
            b.attach_scene((3, 3, 1.), ".........", [1.5, 1.5, 0.], None, &ground)
        };
        // A 15 cm gap admits the regular body. Raise only the test profile's
        // collision volume, retaining the same radius, start and room.
        let mut high = crate::robot::resolve_value("roborock_s50").unwrap().robot;
        high.model.links[0].pose[2] += 0.12;
        let result = attach(crate::robot::BoardRobot(Some(high.into())));
        let regular = attach(Default::default());
        std::fs::remove_file(soft).unwrap();
        regular.unwrap();
        assert_eq!(result.unwrap_err(), "scene start overlaps obstacle or boundary");
    }

    #[test]
    fn a_scene_with_a_mesh_is_refused_where_the_body_has_no_room() {
        let dir = std::env::temp_dir().join(format!("s50 attach mesh {}", std::process::id()));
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
        let ground = crate::ground::GroundSpec { mesh: Some(mesh), surface: None, soft: None, dock: None };
        let mut bench = Bench::default();
        bench.mcu.init();
        bench.drive(0.0, 0.0);
        // The shell would reach into the box.
        let refused = bench.attach_scene((40, 40, 0.05), &grid, [1.1, 1.0, 0.0], None, &ground).unwrap_err();
        assert_eq!(refused, "scene start overlaps obstacle or boundary");
        assert!(bench.lidar.is_none());
        // Clear of it, the scene attaches; the grid alone has no such check.
        bench.attach_scene((40, 40, 0.05), &grid, [0.6, 1.0, 0.0], None, &ground).unwrap();
        assert!(bench.lidar.is_some());
        bench.attach_scene((40, 40, 0.05), &grid, [1.1, 1.0, 0.0], None, &Default::default()).unwrap();
        std::fs::remove_dir_all(&dir).unwrap();
    }
}

#[cfg(test)]
mod reference {
    use super::*;
    #[test]
    #[ignore = "requires S50_FIRMWARE"]
    fn off_dock_source_and_pack_first_minute() {
        let opts = crate::Options {
            live: true, external: false, imu: true, trace: false, trace_duty: false,
            image: std::env::var_os("S50_FIRMWARE").unwrap().into(), ram_kib: 64,
            end: 60_000 * MS,
        };
        let mut b = Bench::load(&opts).unwrap();
        b.drive(0., 0.);
        let mut wire = s50_protocol::Decoder::default();
        let mut sources = Vec::new();
        let mut packs = Vec::new();
        let mut close = 0;
        for ms in (0..60_000).step_by(20) {
            b.motion.as_mut().unwrap().wall.set(2759);
            if ms == 59_000 {
                let bytes = b.motion.as_mut().unwrap().message(0x82, &[]);
                b.enqueue(b.ticks, bytes);
            }
            while b.ticks < (ms + 20) * MS {
                b.advance_batch(&opts, (ms + 20) * MS).unwrap();
            }
            for [tick, channel, byte, _] in b.events.drain(..) {
                if channel != 2 { continue; }
                let Some(frame) = wire.push(byte as u8) else { continue };
                for field in frame.tlvs() {
                    let v = field.value;
                    let word = |i| u16::from_le_bytes([v[i], v[i+1]]);
                    match field.kind {
                        0x20 => sources.push((tick,word(0))),
                        0x08 => packs.push((tick,word(0),word(2),v[4],v[5..].to_vec())),
                        0x40 if word(0) == 12 => close += 1,
                        _ => {}
                    }
                }
            }
        }
        eprintln!("off dock ticks/source={sources:?} ticks/mV/mA/SOC/faults={packs:?} close={close}");
        assert!(!sources.is_empty() && sources.iter().all(|s| s.1 == 0));
        assert!(packs.len() >= 2 && packs.iter().all(|p| p.4 == [0; 5]));
        assert!(close > 2700 && b.resets.is_empty());
    }
}
