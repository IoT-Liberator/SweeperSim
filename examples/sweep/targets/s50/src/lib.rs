// SPDX-License-Identifier: Apache-2.0
//! The Roborock S50: a motion processor and an application processor with the
//! lidar, which share nothing but a serial line. One library serves both; the
//! port to the other one tells which half it is.
use sweep_core::{Pack, Wheel};
use sweep_interface::{Motor, Navigator};
use sweepersim_firmware::{firmware, Firmware, Port, Refusal, Robot, Step};

/// The S50's pack, as the simulator's model of it behaves: it disconnects near
/// 20 % charge, and 13.5 V under load is about 30 %.
const PACK: Pack = Pack { charge_a: 1.472, low_v: 13.5, charged_v: 16.0 };

/// The wheel motors as the simulator's model of them behaves under load; a
/// driven wheel of it never draws as little as this.
const WHEEL: Wheel = Wheel { full_duty_m_s: 0.4, open_a: 0.03 };

enum Half {
    Ap(Navigator),
    Mcu(Motor),
}

struct S50 {
    half: Half,
    /// The port to the other processor.
    peer: Port,
}

impl Firmware for S50 {
    fn start(robot: &Robot) -> Result<Self, Refusal> {
        let (half, peer) = match robot.find_port("ap") {
            Some(peer) => (Half::Mcu(Motor::new(robot, WHEEL, PACK)?), peer),
            None => (Half::Ap(Navigator::new(robot, PACK)?), robot.port("mcu")?),
        };
        Ok(Self { half, peer })
    }

    fn step(&mut self, step: &mut Step) -> Result<(), Refusal> {
        let received = step.received(self.peer);
        let frame = match &mut self.half {
            Half::Ap(ap) => ap.step(step, received),
            Half::Mcu(mcu) => mcu.step(step, received),
        };
        if let Some(frame) = frame {
            // A full port drops the message; the next one carries the same state.
            if step.room(self.peer) >= frame.bytes().len() {
                step.send(self.peer, frame.bytes());
            }
        }
        Ok(())
    }
}

firmware!(S50, name: "sweep", boards: "s50_mainboard", processors: "ap mcu");
