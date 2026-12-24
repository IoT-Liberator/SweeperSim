// SPDX-License-Identifier: Apache-2.0
//! A run of the S50's chips for the callers that speak in lines: its class,
//! driven by a session's loop on the caller's thread. It goes with the old C
//! functions, which the apps will leave for sessions.

use super::lines::Lines;
use crate::{
    host::{drive, Manner},
    library_runner::engine::SceneSpec,
    robot::Robot,
    robot_classes::{class_of, roborock_s50::Options, ClassOptions, Processors, Setup},
    processor::allwinner_r16::AP_CLOCK,
    robot_classes::roborock_s50::linux::KEY_HOLD,
    session::*,
    slam::AP_HZ,
};
use std::{collections::BTreeMap, io::Write, sync::Arc};

/// When an unattended run presses Start/Clean.
const PRESS_AT: VirtualTime = VirtualTime(120_000_000_000);

pub(super) struct BoardRun {
    pub robot: Arc<Robot>,
    /// What fills the two slots of the board.
    pub images: BTreeMap<String, SlotImage>,
    pub options: Options,
    /// Virtual seconds; `None` runs until `quit`.
    pub seconds: Option<f64>,
    /// Press Start/Clean at 120 s and check the service milestones at the end.
    pub unattended: bool,
    /// Never let committed time run ahead of the wall clock.
    pub realtime: bool,
    pub trace: bool,
    pub telemetry: Option<crate::observe::telemetry::Recorder>,
}

impl BoardRun {
    /// Run until the end or `quit`, the lines from `next` and the text to `out`.
    pub(super) fn run(
        self,
        next: impl FnMut() -> Option<String>,
        out: impl Write + Send + Clone + 'static,
    ) -> Result<(), String> {
        let end = match self.seconds {
            Some(s) if !s.is_finite() || !(0.0..=1e9).contains(&s) => return Err("invalid virtual duration".into()),
            seconds => seconds.map(|s| AP_CLOCK.tick((s * AP_HZ as f64) as u64)),
        };
        let scene = SceneSpec::parse(&self.options.scene)?;
        let config = SceneConfig { asset: Default::default(), start: StartPose::Dock };
        let scene_state = Arc::new(SceneState { revision: 0, config, objects: Vec::new() });
        let press = Input::Button { id: "start".into(), hold: KEY_HOLD };
        let scheduled = self.unattended.then(|| (u64::MAX, Injection { when: Landing::At(PRESS_AT), input: press }));
        let floors = self.robot.floor_names();
        let [_, motion] = crate::host::board_slots(&self.robot);
        let lines = Lines::new(next, out.clone(), floors, SlotId(motion), self.options.robot_map.clone());
        let class = class_of(self.robot.board.as_deref());
        let pace = if self.realtime { Pace::RealTime } else { Pace::Maximum };
        let setup = Setup {
            processors: Processors::Images { robot: self.robot, images: self.images, seed: 0 },
            scene,
            end,
            sample_ms: 200,
            scene_state,
            readouts: crate::observe::readouts::application(false),
            battery_soc: None,
            trace: self.trace,
            observer: Some(Box::new(out)),
            telemetry: self.telemetry,
            pace,
            scheduled: scheduled.into_iter().collect(),
            options: ClassOptions::RoborockS50(self.options),
        };
        drive(setup, class, Manner { backend: "emulated", self_paced: true, live_inputs: true }, lines)
    }
}
