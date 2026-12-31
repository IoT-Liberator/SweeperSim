// SPDX-License-Identifier: Apache-2.0
//! What the window's timer draws again: nothing while nothing changed. A click
//! or a key draws at once, from its handler.
use crate::panels::MODEL;
use crate::{get, Screen};
use naui_core::WindowState;
use naui_winui3::Microsoft::UI::Xaml::Controls::ScrollViewer;
use std::time::{Duration, Instant};
use sweepersim_gui_shared::refresh::{Due, Pace, Shown, Stands};
use sweepersim_gui_shared::robot_model::{self, Camera, Preview};
use sweepersim_gui_shared::scene_view::SceneView;
use windows_core::Result;

/// How long after a change the views are drawn again for a robot's model that
/// is still being read; a model that never arrives must not keep them drawing.
const READING: Duration = Duration::from_secs(10);

/// What the reader chose, and what else than the run changes the picture: a
/// change of any of these is drawn at once.
#[derive(PartialEq)]
pub(crate) struct Choices {
    /// The sessions shown so far.
    version: u64,
    run: Stands,
    view: usize,
    scene_view: SceneView,
    camera: Camera,
    preview: [bool; 3],
    physics_tick: u64,
    analyzer_cursor: u64,
    bus: usize,
    problem: String,
    /// A session is starting, or one failed to.
    standing: (bool, bool),
    can_stop: bool,
    /// The window's size, theme and contrast.
    frame: (u64, u64, bool, bool),
    /// The main window and those beside it that are on the screen.
    seen: [bool; 5],
    /// Where the consoles are scrolled to.
    consoles: [u64; 2],
}

/// The pace of the drawing and what it has to keep from one tick to the next.
#[derive(Default)]
pub(crate) struct Drawing {
    pace: Pace<Choices, Shown>,
    preview: Option<Preview>,
    /// The sessions shown so far.
    pub(crate) sessions: u64,
    /// When the numbers were last drawn: nothing changes without it.
    changed: Option<Instant>,
}

impl Drawing {
    /// Draw everything at the next tick, for what no choice shows.
    pub(crate) fn again(&mut self) {
        self.pace = Pace::default();
    }
}

impl Screen {
    /// The main window, the analyzer's, the inspector and the two map windows:
    /// open and not minimised.
    pub(crate) fn seen(&self) -> [bool; 5] {
        let [map, scope] = &self.map_windows;
        [
            self.win.state() != WindowState::Minimized,
            self.analyzer.as_ref().is_some_and(|w| w.shown()),
            self.inspector.as_ref().is_some_and(|w| w.shown()),
            map.as_ref().is_some_and(|w| w.shown()),
            scope.as_ref().is_some_and(|w| w.shown()),
        ]
    }

    fn choices(&self) -> Result<Choices> {
        let scrolled = |name| -> Result<u64> {
            let view = get::<ScrollViewer>(&self.root, name)?;
            Ok(view.VerticalOffset()?.to_bits())
        };
        Ok(Choices {
            version: self.drawing.sessions,
            run: Stands::of(&self.sim),
            view: self.view,
            scene_view: self.scene_view,
            camera: self.stage.camera,
            preview: [
                self.preview.enabled[0],
                self.preview.enabled[1],
                self.preview.slow,
            ],
            physics_tick: self.physics_cursor.tick,
            analyzer_cursor: self.analyzer_cursor.tick(),
            bus: self.bus,
            problem: self.warning().into_owned(),
            standing: (self.host.starting(), self.host.failure().is_some()),
            can_stop: self.host.can_stop(Some(&self.sim)),
            frame: (
                self.root.ActualWidth()?.to_bits(),
                self.root.ActualHeight()?.to_bits(),
                self.dark(),
                self.contrast(),
            ),
            seen: self.seen(),
            consoles: [scrolled("LinuxScroll")?, scrolled("McuScroll")?],
        })
    }

    /// The model of the robot in view is still being read.
    fn reading(&self) -> bool {
        let value = match self.view {
            MODEL => robot_model::drawn(self.stage.camera, Some(&self.sim)),
            _ => self.sim.config.robot_value(),
        };
        robot_model::reading(value)
    }

    /// What is to be drawn at this tick of the timer.
    pub(crate) fn due(&mut self, now: Instant) -> Result<Due> {
        // Nothing while no window of the program is on the screen; what changes
        // meanwhile is drawn when one is.
        if !self.seen().contains(&true) {
            return Ok(Due::default());
        }
        let choices = self.choices()?;
        let last = self.drawing.changed;
        let mut due = self.drawing.pace.due(choices, Shown::of(&self.sim), now);
        if due.rest {
            self.drawing.changed = Some(now);
        }
        // A preview turns its rollers without a run.
        let turning = Some(self.preview);
        due.scene |= self.view == MODEL && self.drawing.preview != turning;
        self.drawing.preview = turning;
        due.scene |= last.is_some_and(|at| now - at < READING) && self.reading();
        Ok(due)
    }
}
