// SPDX-License-Identifier: Apache-2.0
//! What an app holds around its run: the settings in force, those that wait for
//! the run to end, the session that is starting and what went wrong. The app
//! keeps the run and hands it in. Nothing here waits.
use crate::opening::{lacks_scene, play, Opened, Opening, Play};
use crate::robot_model::{self, Camera};
use crate::{choices, chosen::Chosen, Result, Session, Settings};
use std::{borrow::Cow, path::PathBuf};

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
    /// A pause asked for while there was no run to take it yet.
    pause_asked: bool,
    /// The place in the speed list of the speed chosen, for every run.
    speed: usize,
    /// Whether the scene's display mesh is read with each start.
    mesh: bool,
    /// The last start failed for want of a scene.
    lacks_scene: bool,
    /// Why the last start failed.
    failure: Option<String>,
    /// What the first start opens where it fails, until it was asked for.
    built_in: Option<Settings>,
    /// Where chip IDs are kept; every start is told.
    chip_id_folder: Option<PathBuf>,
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
            pause_asked: false,
            speed: choices::real_time(),
            mesh: true,
            lacks_scene: false,
            failure: None,
            built_in: None,
            chip_id_folder: None,
        }
    }

    /// Where the first start fails, `built_in` opens and the warning says why.
    /// Only where that fails too is the start a failure.
    pub fn with_built_in(mut self, built_in: Settings) -> Self {
        self.built_in = Some(built_in);
        self
    }

    /// Keep the chip IDs of the settings in `folder`, and run with them.
    pub fn keep_chip_ids_in(&mut self, folder: PathBuf) {
        self.chip_id_folder = Some(folder);
    }

    /// Where the chip IDs are kept.
    pub fn chip_id_folder(&self) -> Option<&std::path::Path> {
        self.chip_id_folder.as_deref()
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
        self.pause_asked = false;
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
            // The run that is coming is paused, or let go again.
            Play::Nothing => self.pause_asked ^= !self.closing,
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

    /// Start over in `scene`, the other settings as they are: those that
    /// wait for the run to end if any do.
    pub fn open_scene(&mut self, scene: PathBuf, run: Option<&mut Session>) {
        let next = self.pending.take();
        let mut next = next.unwrap_or_else(|| self.settings.repeat());
        next.scene = scene;
        self.restart(next, run);
    }

    /// Start the session that waits, if nothing goes on any more: its settings
    /// are the ones in force from then on. True where one was started.
    pub fn start_pending(&mut self, run: Option<&Session>) -> bool {
        if self.busy(run) {
            return false;
        }
        let Some(mut settings) = self.pending.take() else {
            return false;
        };
        settings.chip_id_folder.clone_from(&self.chip_id_folder);
        self.problem.clear();
        self.lacks_scene = false;
        self.failure = None;
        self.settings = settings.repeat();
        let built_in = self.built_in.take();
        self.opening = Some(Opening::for_app(settings, built_in, self.speed, self.mesh));
        true
    }

    /// The session that was starting, or why there is none; once.
    pub fn take_opened(&mut self) -> Option<Result<Opened>> {
        let (settings, mut opened) = self.opening.as_ref()?.take()?;
        // Chosen anew while the session started.
        if let Ok(opened) = &mut opened {
            opened.session.set_speed(self.speed);
            if let Some(why) = &opened.instead_of {
                self.problem.clone_from(why);
            }
        }
        self.opening = None;
        // Unless it was asked of a start that still waits behind this one.
        let pause = self.pending.is_none() && std::mem::take(&mut self.pause_asked);
        if let (true, Ok(opened)) = (pause, &mut opened) {
            if !opened.session.paused {
                opened.session.toggle();
            }
        }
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
    use crate::opening::{Hook, Moment, HOOK};
    use std::{
        sync::{mpsc::channel, Arc, Mutex},
        thread,
        time::{Duration, Instant},
    };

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

    /// A built-in start that does: the examples, in a room of the sources.
    fn built_in() -> Settings {
        Settings {
            scene: PathBuf::from(env!("CARGO_MANIFEST_DIR"))
                .join("../../crates/engine/tests/fixtures/room.json"),
            ..Settings::example()
        }
    }

    #[test]
    fn a_first_start_that_fails_opens_the_built_in_one_and_says_why() {
        let gone = || without_a_scene("first.json");
        let mut host = SessionHost::new(Settings::default()).with_built_in(built_in());
        host.restart(gone(), None);
        assert!(host.start_pending(None));
        let run = opened(&mut host).expect("the built-in scene").session;
        assert_eq!(host.settings.scene, built_in().scene);
        assert!(host.problem.contains("first.json"), "{}", host.problem);
        assert!(host.failure().is_none());
        assert_eq!(run.config.scene, built_in().scene);

        // Only the first: a later one leaves the run before it, and fails.
        host.restart(gone(), None);
        assert!(
            host.start_pending(None),
            "the run was not polled, so it is over"
        );
        assert!(opened(&mut host).is_err());
        assert!(host.failure().is_some());
    }

    #[test]
    fn a_start_says_why_it_is_not_the_one_asked_for() {
        let mut host = SessionHost::new(Settings::default());
        host.restart(
            Settings {
                instead_of: Some("why".into()),
                ..built_in()
            },
            None,
        );
        assert!(host.start_pending(None));
        opened(&mut host).expect("the run");
        assert_eq!(host.problem, "why");
        assert!(host.failure().is_none());
        assert_eq!(host.settings.instead_of, None);
    }

    #[test]
    fn where_the_built_in_one_fails_too_the_first_reason_is_said() {
        let mut host =
            SessionHost::new(Settings::default()).with_built_in(without_a_scene("built-in.json"));
        host.restart(without_a_scene("first.json"), None);
        assert!(host.start_pending(None));
        let why = opened(&mut host).err().expect("no session");
        assert!(why.contains("first.json"), "{why}");
        assert_eq!(host.settings.scene, PathBuf::from("first.json"));
        assert!(host.lacks_scene() && host.failure() == Some(why.as_str()));
    }

    #[test]
    fn settings_wait_for_the_session_that_is_starting() {
        let mut host = SessionHost::new(Settings::default());
        host.restart(without_a_scene("first.json"), None);
        assert!(!host.busy(None));
        assert!(host.start_pending(None));
        host.restart(without_a_scene("second.json"), None);
        assert!(host.busy(None) && !host.start_pending(None));

        assert!(opened(&mut host).is_err());
        assert_eq!(host.settings.scene, PathBuf::from("first.json"));
        assert!(host.lacks_scene() && host.failure() == Some(host.problem.as_str()));

        // Start over takes what waited, not what failed.
        host.again(None);
        assert!(host.start_pending(None), "nothing goes on");
        assert_eq!(host.settings.scene, PathBuf::from("second.json"));
        assert!(host.failure().is_none() && host.problem.is_empty());
    }

    #[test]
    fn a_start_is_in_force_at_once_and_another_scene_keeps_what_waits() {
        let mut host = SessionHost::new(Settings::default());
        let chosen = Settings {
            robot: "switchbot_k10_plus".into(),
            ..without_a_scene("first.json")
        };
        host.restart(chosen, None);
        // Not started yet: the other scene is for the settings that wait.
        host.open_scene("second.json".into(), None);
        assert!(host.start_pending(None));
        assert_eq!(host.settings.robot, "switchbot_k10_plus");
        assert_eq!(host.settings.scene, PathBuf::from("second.json"));
        host.stop(None);
        assert!(opened(&mut host).is_err());
    }

    #[test]
    fn a_pause_asked_while_a_run_starts_holds_once_it_has() {
        // One click, and a second one that takes it back.
        for clicks in [1, 2] {
            let mut host = SessionHost::new(Settings::default());
            host.restart(built_in(), None);
            // Also while the settings still wait to be started.
            host.play(None);
            assert!(host.start_pending(None));
            for _ in 1..clicks {
                host.play(None);
            }
            let mut run = opened(&mut host).expect("the built-in scene").session;
            for _ in 0..50 {
                run.poll();
                thread::sleep(Duration::from_millis(10));
            }
            assert_eq!(run.paused, clicks == 1, "{clicks}");

            // A later start is not paused by what was asked of this one.
            host.restart(built_in(), Some(&mut run));
            while !host.start_pending(Some(&run)) {
                run.poll();
                thread::sleep(Duration::from_millis(1));
            }
            assert!(!opened(&mut host).expect("again").session.paused);
        }

        // Asked of a start that waits behind one that is to end.
        let mut host = SessionHost::new(Settings::default());
        host.restart(built_in(), None);
        assert!(host.start_pending(None));
        host.restart(built_in(), None);
        host.play(None);
        let _ = opened(&mut host);
        assert!(host.start_pending(None));
        assert!(opened(&mut host).expect("the second").session.paused);
    }

    #[test]
    fn stop_and_waking_follow_what_goes_on() {
        let mut host = SessionHost::new(Settings::default());
        assert!(!host.can_stop(None) && !host.keeps_awake(None));
        // Settings that wait can be dropped, but nothing runs yet.
        host.restart(without_a_scene("first.json"), None);
        assert!(host.can_stop(None) && !host.keeps_awake(None));
        assert!(host.start_pending(None));
        assert!(host.can_stop(None) && host.keeps_awake(None));
        // Asked to end, a starting session has nothing left to stop.
        host.stop(None);
        assert!(!host.can_stop(None) && !host.keeps_awake(None));
        assert!(opened(&mut host).is_err());
        assert!(!host.can_stop(None) && !host.keeps_awake(None));
    }

    /// Start a recorded run of libraries at the speed at `speed`, close the
    /// window when the start comes to `moment`, and look at the files as soon as
    /// the host says it is closed.
    fn close_at(moment: Moment, speed: usize) {
        let folder =
            std::env::temp_dir().join(format!("close-{}-{moment:?}-{speed}", std::process::id()));
        std::fs::create_dir(&folder).unwrap();
        let telemetry = folder.join("run.tlm");
        let (tell, reached) = channel();
        let (release, released) = channel::<()>();
        let released = Mutex::new(released);
        let hook: Hook = Arc::new(move |at, run| {
            if at != moment {
                return;
            }
            tell.send(()).unwrap();
            released.lock().unwrap().recv().unwrap();
            // The Stop beside the start has had its way before the start goes on.
            if let Some(run) = run {
                let begun = Instant::now();
                while run.ended().is_none() {
                    assert!(begun.elapsed() < Duration::from_secs(60), "not stopped");
                    thread::sleep(Duration::from_millis(1));
                }
            }
        });
        HOOK.set(Some(hook));
        let mut host = SessionHost::new(Settings::default());
        host.set_speed(speed, None);
        let room = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../crates/engine/tests/fixtures/room.json");
        let settings = Settings {
            scene: room,
            whole: crate::test_libraries::built("minimal_universal"),
            record: telemetry.clone(),
            ..Settings::default()
        };
        host.restart(settings, None);
        assert!(host.start_pending(None));
        HOOK.set(None);
        reached
            .recv_timeout(Duration::from_secs(60))
            .expect("the start did not come there");
        host.close(None);
        release.send(()).unwrap();

        let mut run: Option<Session> = None;
        let begun = Instant::now();
        while !host.closed(run.as_ref()) {
            assert!(begun.elapsed() < Duration::from_secs(60), "not closed");
            if let Some(run) = &mut run {
                run.poll();
            }
            match host.take_opened() {
                Some(Ok(opened)) => run = Some(opened.session),
                Some(Err(why)) => panic!("{moment:?} {speed}: a Stop is no fault: {why}"),
                None => thread::sleep(Duration::from_millis(1)),
            }
        }
        let events = std::fs::read_to_string(telemetry.with_extension("jsonl")).unwrap();
        let last = events.lines().last().unwrap_or_default();
        assert!(
            last.contains("\"exit_code\""),
            "{moment:?} {speed}: no summary: {last:.200}"
        );
        let rows = std::fs::read(&telemetry).unwrap();
        assert!(rows.ends_with(b"RSimIDX1"), "{moment:?} {speed}: no index");
        std::fs::remove_dir_all(&folder).unwrap();
    }

    #[test]
    fn closed_says_the_files_of_the_run_are_whole() {
        for moment in [
            Moment::Opening,
            Moment::Reachable,
            Moment::Loading,
            Moment::Started,
        ] {
            // 1× asks the run for no speed; another one does.
            for speed in [choices::real_time(), 0] {
                close_at(moment, speed);
            }
        }
    }

    #[test]
    fn stop_drops_what_waits_and_close_waits_for_the_start() {
        let mut host = SessionHost::new(Settings::default());
        host.restart(without_a_scene("first.json"), None);
        host.stop(None);
        assert!(!host.start_pending(None));

        host.restart(without_a_scene("first.json"), None);
        assert!(host.start_pending(None));
        host.close(None);
        assert!(!host.closed(None));
        assert!(opened(&mut host).is_err());
        assert!(host.closed(None));
    }
}
