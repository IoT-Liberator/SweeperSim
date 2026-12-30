// SPDX-License-Identifier: Apache-2.0
//! What an app holds around its run: the settings in force, those that wait for
//! the run to end, the session that is starting and what went wrong. The app
//! keeps the run and hands it in. Nothing here waits.
use crate::opening::{lacks_scene, play, Opened, Opening, Play};
use crate::robot_model::{self, Camera};
use crate::{choices, chosen::Chosen, Result, Session, Settings};
use std::borrow::Cow;

pub struct SessionHost {
    /// The settings last started with, also when they were refused.
    pub settings: Settings,
    /// What the app itself has to say, ahead of the run's fault.
    pub problem: String,
    /// What the settings form starts from; the app keeps it with its
    /// preferences.
    pub chosen: Chosen,
    pending: Option<Settings>,
    opening: Option<Opening>,
    closing: bool,
    /// The place in the speed list of the speed chosen, for every run.
    speed: usize,
    /// Whether the scene's display mesh is read with each start.
    mesh: bool,
    /// The last start failed for want of a scene.
    lacks_scene: bool,
    /// Why the last start failed.
    failure: Option<String>,
}

impl SessionHost {
    pub fn new(settings: Settings) -> Self {
        Self {
            settings,
            problem: String::new(),
            chosen: Chosen::default(),
            pending: None,
            opening: None,
            closing: false,
            speed: choices::real_time(),
            mesh: true,
            lacks_scene: false,
            failure: None,
        }
    }

    /// For an app that draws the scene its own way.
    pub fn without_mesh(mut self) -> Self {
        self.mesh = false;
        self
    }

    /// Choose the speed at `index` in the speed list: for the run in front and
    /// those that follow.
    pub fn set_speed(&mut self, index: usize, run: Option<&mut Session>) {
        if index < choices::speeds().len() {
            self.speed = index;
        }
        if let Some(run) = run {
            run.set_speed(index);
        }
    }

    /// The place in the speed list of the speed chosen.
    pub fn speed(&self) -> usize {
        self.speed
    }

    /// The settings the form shows.
    pub fn form(&self) -> Settings {
        self.chosen.form(&self.settings)
    }

    /// A run goes on or a session is starting.
    pub fn busy(&self, run: Option<&Session>) -> bool {
        self.starting() || run.is_some_and(Session::running)
    }

    pub fn starting(&self) -> bool {
        self.opening.is_some()
    }

    /// There is something Stop would end: a run that has not been asked to, a
    /// session that is starting, or one that waits for the run before it.
    pub fn can_stop(&self, run: Option<&Session>) -> bool {
        self.pending.is_some()
            || self.opening.as_ref().is_some_and(|o| !o.stopping())
            || run.is_some_and(Session::takes_commands)
    }

    /// The computer is to stay awake: a session is starting, or a run goes on
    /// and is not paused. The display may sleep.
    pub fn keeps_awake(&self, run: Option<&Session>) -> bool {
        self.opening.as_ref().is_some_and(|o| !o.stopping())
            || run.is_some_and(|run| run.takes_commands() && !run.paused)
    }

    /// End the run and the session that is starting; nothing waits any more.
    pub fn stop(&mut self, run: Option<&mut Session>) {
        self.pending = None;
        if let Some(opening) = &mut self.opening {
            opening.stop();
        }
        if let Some(run) = run {
            run.stop();
        }
    }

    /// End what goes on and start with `settings` once it has ended.
    pub fn restart(&mut self, settings: Settings, run: Option<&mut Session>) {
        self.stop(run);
        self.pending = Some(settings);
    }

    /// Start over, with the settings that wait for the run to end if any do.
    pub fn again(&mut self, run: Option<&mut Session>) {
        let next = self.pending.take();
        self.restart(next.unwrap_or_else(|| self.settings.repeat()), run);
    }

    /// The click on Run and Pause.
    pub fn play(&mut self, run: Option<&mut Session>) {
        let next = self.pending.is_some() || self.closing;
        match play(self.opening.as_ref(), run.as_deref(), next) {
            Play::Toggle => {
                if let Some(run) = run {
                    run.toggle();
                }
            }
            Play::Next => self.again(run),
            Play::Nothing => {}
        }
    }

    /// The window is to close once nothing goes on.
    pub fn close(&mut self, run: Option<&mut Session>) {
        self.closing = true;
        self.stop(run);
    }

    /// Nothing goes on and the window may close.
    pub fn closed(&self, run: Option<&Session>) -> bool {
        self.closing && !self.busy(run)
    }

    /// Start the session that waits, if nothing goes on any more; returns the
    /// settings it starts with.
    pub fn start_pending(&mut self, run: Option<&Session>) -> Option<Settings> {
        if self.busy(run) {
            return None;
        }
        let settings = self.pending.take()?;
        self.problem.clear();
        self.lacks_scene = false;
        self.failure = None;
        let begun = settings.repeat();
        self.opening = Some(Opening::for_app(settings, self.speed, self.mesh));
        Some(begun)
    }

    /// The session that was starting, or why there is none; once.
    pub fn take_opened(&mut self) -> Option<Result<Opened>> {
        let (settings, mut opened) = self.opening.as_ref()?.take()?;
        // Chosen anew while the session started.
        if let Ok(opened) = &mut opened {
            opened.session.set_speed(self.speed);
        }
        self.opening = None;
        self.settings = settings.repeat();
        if let Err(why) = &opened {
            self.lacks_scene = lacks_scene(why, &self.settings);
            self.failure = Some(why.clone());
            self.problem.clone_from(why);
        }
        Some(opened)
    }

    /// Why the last start failed.
    pub fn failure(&self) -> Option<&str> {
        self.failure.as_deref()
    }

    /// The last start failed for want of a scene, which is a state of its own.
    pub fn lacks_scene(&self) -> bool {
        self.lacks_scene
    }

    /// What went wrong, if anything did; `camera` is that of the 3D Model.
    pub fn warning<'a>(&'a self, run: Option<&'a Session>, camera: Camera) -> Cow<'a, str> {
        let said = match run {
            Some(run) if self.problem.is_empty() => &run.error,
            _ => &self.problem,
        };
        if !said.is_empty() {
            return said.into();
        }
        // A robot drawn without its mesh files.
        run.and_then(|run| robot_model::fault(run.config.robot_value()))
            .or_else(|| robot_model::fault(robot_model::drawn(camera, run)))
            .unwrap_or_default()
            .into()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::{path::PathBuf, thread, time::Duration};

    fn without_a_scene(name: &str) -> Settings {
        Settings {
            scene: PathBuf::from(name),
            ..Settings::example()
        }
    }

    fn opened(host: &mut SessionHost) -> Result<Opened> {
        std::iter::repeat_with(|| {
            thread::sleep(Duration::from_millis(10));
            host.take_opened()
        })
        .take(6000)
        .flatten()
        .next()
        .expect("the start never finished")
    }

    #[test]
    fn settings_wait_for_the_session_that_is_starting() {
        let mut host = SessionHost::new(Settings::default());
        host.restart(without_a_scene("first.json"), None);
        assert!(!host.busy(None));
        assert!(host.start_pending(None).is_some());
        host.restart(without_a_scene("second.json"), None);
        assert!(host.busy(None) && host.start_pending(None).is_none());

        assert!(opened(&mut host).is_err());
        assert_eq!(host.settings.scene, PathBuf::from("first.json"));
        assert!(host.lacks_scene() && host.failure() == Some(host.problem.as_str()));

        // Start over takes what waited, not what failed.
        host.again(None);
        let next = host.start_pending(None).expect("nothing goes on");
        assert_eq!(next.scene, PathBuf::from("second.json"));
        assert!(host.failure().is_none() && host.problem.is_empty());
    }

    #[test]
    fn stop_and_waking_follow_what_goes_on() {
        let mut host = SessionHost::new(Settings::default());
        assert!(!host.can_stop(None) && !host.keeps_awake(None));
        // Settings that wait can be dropped, but nothing runs yet.
        host.restart(without_a_scene("first.json"), None);
        assert!(host.can_stop(None) && !host.keeps_awake(None));
        assert!(host.start_pending(None).is_some());
        assert!(host.can_stop(None) && host.keeps_awake(None));
        // Asked to end, a starting session has nothing left to stop.
        host.stop(None);
        assert!(!host.can_stop(None) && !host.keeps_awake(None));
        assert!(opened(&mut host).is_err());
        assert!(!host.can_stop(None) && !host.keeps_awake(None));
    }

    #[test]
    fn stop_drops_what_waits_and_close_waits_for_the_start() {
        let mut host = SessionHost::new(Settings::default());
        host.restart(without_a_scene("first.json"), None);
        host.stop(None);
        assert!(host.start_pending(None).is_none());

        host.restart(without_a_scene("first.json"), None);
        assert!(host.start_pending(None).is_some());
        host.close(None);
        assert!(!host.closed(None));
        assert!(opened(&mut host).is_err());
        assert!(host.closed(None));
    }
}
