//! The board around a software-in-the-loop controller that asked for it (the
//! I/O extension). The microcontroller's peripheral block exists and no
//! instruction runs on it: the library's outputs are written to the same
//! registers the firmware would write, and the emulated board's own models
//! (station, pack, charger, motor feedback, floor receivers) act on them.
use sweepersim_sil::io::{self, IrEdge, Outputs};
use crate::{dock, sensors::motor_readback, physics, robot, sensors::board_pins, sil::names};
use s50_stm32::Mcu;
use std::{collections::VecDeque, sync::Arc};

const GPIOA: u32 = 0x4001_0800;
const GPIOC: u32 = 0x4001_1000;
const GPIOD: u32 = 0x4001_1400;
const GPIOE: u32 = 0x4001_1800;
const TIM4: u32 = 0x4000_0800;
const TIM5: u32 = 0x4000_0c00;
/// Counts per PWM period.
const PERIOD: f64 = 1000.0;

/// Make a pin a push-pull output, as board firmware does.
fn output(mcu: &Mcu, port: u32, pin: u32) {
    let reg = port + if pin < 8 { 0 } else { 4 };
    let shift = 4 * (pin % 8);
    let value = mcu.periph_read(reg, 4) & !(0xf << shift) | (0x2 << shift);
    mcu.periph_write(reg, 4, value);
}

fn set(mcu: &Mcu, port: u32, pin: u32, high: bool) {
    mcu.periph_write(port + 0x10, 4, if high { 1 << pin } else { 1 << (pin + 16) });
}

pub(crate) struct SilBoard {
    robot: Arc<robot::Robot>,
    mcu: Mcu,
    power: Option<dock::Board>,
    feedback: motor_readback::Feedback,
    floor: motor_readback::Floor,
    /// Station events the physics has computed ahead.
    queue: VecDeque<physics::Event>,
    wall: Option<u16>,
    pub switched: board_pins::Switched,
    /// The physical cap, apart from the panel's switch input.
    cap_physical: bool,
    edges: Vec<IrEdge>,
    /// Every edge the last sample took, for firmware, which has no limit.
    pub taken: Vec<IrEdge>,
    ir_levels: [bool; 3],
    winding_a: [f64; 2],
    applied: Outputs,
    /// The `io::NO_*` bits of a robot that is not the S50's board.
    absent: u32,
}

impl SilBoard {
    pub(crate) fn new(robot: Arc<robot::Robot>, station: Option<&dock::Dock>, soc: Option<f64>) -> Self {
        let mut mcu = Mcu::default();
        mcu.init();
        // AFIO and ports A-E; TIM4 and TIM5.
        mcu.periph_write(0x4002_1018, 4, mcu.periph_read(0x4002_1018, 4) | 0x7d);
        mcu.periph_write(0x4002_101c, 4, mcu.periph_read(0x4002_101c, 4) | 0x0c);
        for (port, pin) in [(GPIOA, 8), (GPIOA, 11), (GPIOC, 12), (GPIOE, 2), (GPIOD, 15)] {
            output(&mcu, port, pin);
        }
        // The floor emitters stay lit.
        set(&mcu, GPIOD, 15, true);
        for timer in [TIM4, TIM5] {
            mcu.periph_write(timer + 0x2c, 4, PERIOD as u32 - 1);
            mcu.periph_write(timer + 0x20, 4, if timer == TIM4 { 0x110 } else { 0x10 });
            mcu.periph_write(timer, 4, 1);
        }
        let feedback = motor_readback::Feedback::for_robot(&mcu, 0, robot.clone());
        let power = robot.charging.as_ref().map(|side| {
            let mut board = dock::Board::with_pins(side.power.clone(), side.receivers.pins);
            if let Some(soc) = soc {
                board.battery.soc = soc;
            }
            let [port, pin] = board.battery.cfg.gate;
            output(&mcu, [GPIOA, GPIOA + 0x400, GPIOC, GPIOD, GPIOE][port as usize % 5], pin);
            board.connect(&mcu, 0);
            board.place(&mcu, station);
            board.sample(&mcu, 0, 0.0);
            board
        });
        let mut absent = 0;
        if robot.topology() == sweepersim_sil::Topology::Direct {
            absent = io::NO_CLIFF_ADC | io::NO_WALL_ADC | io::NO_SCANNER_MOTOR;
            for (missing, bit) in [
                (power.is_none(), io::NO_DOCK_IR),
                (robot.model.wheel_motor.is_none(), io::NO_CURRENTS),
                (robot.motor_feedback.is_none(), io::NO_FAN_TACH),
                (robot.switches.is_none(), io::NO_BIN_SWITCH),
                (robot.model.lds_cap_trigger.is_none(), io::NO_CAP_SWITCH),
            ] {
                if missing {
                    absent |= bit;
                }
            }
        }
        Self {
            robot,
            absent,
            mcu,
            power,
            feedback,
            floor: Default::default(),
            queue: VecDeque::new(),
            wall: None,
            switched: Default::default(),
            cap_physical: false,
            edges: Vec::new(),
            taken: Vec::new(),
            ir_levels: [true; 3],
            winding_a: [0.0; 2],
            applied: Outputs::default(),
        }
    }

    /// The motor rail at this instant, V; a robot without a pack has its
    /// reference supply.
    pub(crate) fn supply_v(&self, motor: Option<robot::WheelMotor>) -> Option<f64> {
        motor.map(|m| self.power.as_ref().map_or(m.reference_v, |b| b.battery.terminal_v))
    }

    /// Drive the pins as the microcontroller would, from tick `now` on.
    pub(crate) fn drive(&mut self, now: u64, out: &Outputs) {
        self.applied = *out;
        let brushes = out.main_brush != 0.0 || out.side_brush != 0.0;
        set(&self.mcu, GPIOA, 11, brushes);
        // Direction outputs: a low one is forward.
        set(&self.mcu, GPIOA, 8, out.main_brush < 0.0);
        set(&self.mcu, GPIOC, 12, out.side_brush < 0.0);
        set(&self.mcu, GPIOE, 2, out.fan > 0.0);
        let counts = |duty: f64| (duty.abs() * PERIOD).round() as u32;
        self.mcu.periph_write(TIM4 + 0x38, 4, counts(out.main_brush));
        self.mcu.periph_write(TIM4 + 0x3c, 4, counts(out.side_brush));
        self.mcu.periph_write(TIM5 + 0x38, 4, counts(out.fan));
        if let Some(board) = &mut self.power {
            let enable = out.flags & io::CHARGE_ENABLE != 0;
            let [port, pin] = board.battery.cfg.gate;
            set(&self.mcu, [GPIOA, GPIOA + 0x400, GPIOC, GPIOD, GPIOE][port as usize % 5], pin, enable);
            board.program(&self.mcu, now, if enable { out.charge_current_a } else { 0.0 });
        }
    }

    /// Integrate the pack up to the physics boundary `now`, before the
    /// physics takes the span that starts there.
    pub(crate) fn before_step(&mut self, now: u64) {
        self.advance(now);
        if let Some(board) = &mut self.power {
            board.sample(&self.mcu, now, self.feedback.load_ma);
        }
    }

    /// Take what the step at `now` computed.
    pub(crate) fn after_step(&mut self, now: u64, duty: [f64; 2], reply: &physics::BoardStep) {
        let pack_v = self.power.as_ref().map(|b| b.battery.terminal_v);
        if let Some(winding) = reply.winding_a {
            self.winding_a = winding;
        }
        self.feedback.sample_loaded(&self.mcu, duty, reply.winding_a, pack_v, reply.brush_contact);
        if let Some(board) = &mut self.power {
            board.sample(&self.mcu, now, self.feedback.load_ma);
        }
        self.queue(&reply.events);
    }

    pub(crate) fn queue(&mut self, events: &[physics::Event]) {
        self.queue.extend(events.iter().copied().filter(|e| {
            matches!(e.signal, physics::Signal::Dock { .. } | physics::Signal::DockIr { .. } | physics::Signal::Cap { .. })
        }));
        self.queue.make_contiguous().sort_by_key(|e| e.tick);
    }

    /// Apply station events and receiver pulses through `now`, each at its
    /// own tick, noting the pin edges.
    pub(crate) fn advance(&mut self, now: u64) {
        loop {
            let event = self.queue.front().map(|e| e.tick).filter(|&t| t <= now);
            let pulse = self.power.as_ref().and_then(|b| b.ir.next).filter(|&t| t <= now);
            let Some(at) = event.into_iter().chain(pulse).min() else { break };
            if event == Some(at) {
                let signal = self.queue.pop_front().expect("peeked").signal;
                match (signal, &mut self.power) {
                    (physics::Signal::Dock { seated, masks }, Some(board)) => {
                        board.seated = seated;
                        board.ir.receive(masks);
                        board.sample(&self.mcu, at, self.feedback.load_ma);
                    }
                    (physics::Signal::DockIr { masks }, Some(board)) => board.ir.receive(masks),
                    (physics::Signal::Cap { pressed }, _) => self.cap_physical = pressed,
                    _ => {}
                }
            }
            if let Some(board) = &mut self.power {
                board.ir.drive(&self.mcu, at);
                self.note_edges(at);
            }
            self.feedback.tach(&self.mcu, at);
        }
        self.feedback.tach(&self.mcu, now);
    }

    fn note_edges(&mut self, tick: u64) {
        let Some(board) = &self.power else { return };
        for (i, [port, pin]) in board.ir.pins().into_iter().enumerate() {
            let level = self.mcu.gpio_read_input(port as _, pin as _);
            if level != self.ir_levels[i] {
                self.ir_levels[i] = level;
                self.edges.push(IrEdge { tick, receiver: i as u32, level: level.into() });
            }
        }
    }

    /// What stands at the pins at `now`; takes the edges since the last one.
    pub(crate) fn sample(&mut self, now: u64, cliff: u8, wall: Option<u16>, wheel_drop: [bool; 2], cap: bool) -> io::Board {
        self.wall = wall.or(self.wall);
        self.floor.update(&self.mcu, std::array::from_fn(|i| cliff & (1 << i) == 0));
        self.switched.wheel_drop = wheel_drop;
        self.switched.cap = cap || self.cap_physical;
        let mut view = self.view(now);
        // Keep the newest edges if a step ever holds more than fit.
        self.taken.clear();
        self.taken.append(&mut self.edges);
        let skip = self.taken.len().saturating_sub(view.ir_edges.len());
        for (slot, edge) in view.ir_edges.iter_mut().zip(self.taken.iter().copied().skip(skip)) {
            *slot = edge;
            view.edge_count += 1;
        }
        view
    }

    fn view(&self, now: u64) -> io::Board {
        let mut view =
            board_pins::view(&self.mcu, now, self.power.as_ref(), self.wall, self.switched, self.winding_a, self.feedback.fan_hz);
        if self.absent != 0 {
            view.flags |= self.absent;
            if self.absent & io::NO_CLIFF_ADC != 0 {
                view.cliff_adc = [0; 4];
            }
            if self.absent & io::NO_WALL_ADC != 0 {
                view.wall_adc = 0;
            }
            if self.absent & io::NO_CURRENTS != 0 {
                view.wheel_current_a = [0.0; 2];
            }
            if self.absent & io::NO_FAN_TACH != 0 {
                view.fan_tach_hz = 0;
            }
        }
        view
    }

    pub(crate) fn signals(&self, now: u64) -> Vec<names::Published> {
        let pulses = self.power.as_ref().map_or([0; 3], |b| b.ir.falls);
        names::published(&self.robot, &self.view(now), self.feedback.auxiliary, self.applied.led, pulses)
    }
}
