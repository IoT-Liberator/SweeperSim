// SPDX-License-Identifier: Apache-2.0
//! The SwitchBot K10+: one Linux processor does everything, so one library is
//! the whole robot. The two halves stand side by side and hand each other their
//! messages in memory.
use sweep_core::{Pack, Wheel};
use sweep_interface::{Motor, Navigator};
use sweepersim_firmware::{firmware, Firmware, Refusal, Robot, Step};

/// A four-cell pack and the current its charger gives, not measured.
const PACK: Pack = Pack { charge_a: 1.3, low_v: 13.5, charged_v: 16.0 };

/// 11.33 rad/s on a wheel of 30 mm, from its description; a wheel rolling free
/// there draws some 50 mA. Neither is measured.
const WHEEL: Wheel = Wheel { full_duty_m_s: 0.34, open_a: 0.02 };

/// The long cell of each of the station's four beams, which it sends together:
/// inner left and right, outer left and right (the station's description).
const STATION_CODES: [u8; 4] = [4, 2, 16, 8];

/// How far in front of the seat the strip that both inner beams of the station
/// light is about as wide as the front receivers are apart, m. Found by driving
/// up to the K10+'s station in the simulator.
const NARROWEST_M: f32 = 0.55;

struct K10Plus {
    motor: Motor,
    navigator: Navigator,
    /// What the motion half said in the last step.
    status: Option<sweep_core::proto::Frame>,
}

impl Firmware for K10Plus {
    fn start(robot: &Robot) -> Result<Self, Refusal> {
        let mut navigator = Navigator::new(robot, PACK)?;
        // The K10+ starts on its station with its rear to it.
        navigator.leave_forward(NARROWEST_M);
        let mut motor = Motor::new(robot, WHEEL, PACK)?;
        motor.station_codes(STATION_CODES);
        Ok(Self { motor, navigator, status: None })
    }

    fn step(&mut self, step: &mut Step) -> Result<(), Refusal> {
        let status = self.status.take();
        let command = self.navigator.step(step, status.as_ref().map_or(&[], |frame| frame.bytes()));
        self.status = self.motor.step(step, command.as_ref().map_or(&[], |frame| frame.bytes()));
        Ok(())
    }
}

firmware!(K10Plus, name: "sweep", boards: "k10_plus_mainboard", processors: "all linux");
