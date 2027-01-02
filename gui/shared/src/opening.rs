// SPDX-License-Identifier: Apache-2.0
//! A session starting off the thread that draws.
use crate::{
    background::Pending, catalog, choices, next_session::Settings, scene, session::Session,
    strings as s, Result,
};
use std::{
    sync::{Arc, Mutex, MutexGuard},
    thread,
};
use sweepersim_engine::host::{stuck_library, AppSession};

/// A session that has started, and the display mesh of its scene, empty for an
/// app that draws the scene its own way.
pub struct Opened {
    pub session: Session,
    pub mesh: Result<scene::Display>,
    /// What to say of a start that is not the one asked for: why that one
    /// failed, or which chosen file it does without.
    pub instead_of: Option<String>,
}

/// What a click on Run and Pause does.
#[derive(PartialEq, Debug)]
pub(crate) enum Play {
    /// Pause the run or let it go on.
    Toggle,
    /// Start a run, once the one that is ending has ended.
    Next,
    /// A run is starting or waits for the one before it, and will run.
    Nothing,
}

/// The click of an app with the session that is starting, if any, and the one
/// it has, if any. `next` says that the app has what follows this run already:
/// other settings, or its own end.
pub(crate) fn play(opening: Option<&Opening>, run: Option<&Session>, next: bool) -> Play {
    match (opening, run) {
        _ if next => Play::Nothing,
        (Some(opening), _) if !opening.stop => Play::Nothing,
        (None, Some(run)) if run.takes_commands() => Play::Toggle,
        _ => Play::Next,
    }
}

/// The start failed for want of a scene, which is a state of its own.
pub(crate) fn lacks_scene(why: &str, settings: &Settings) -> bool {
    why == s::error_no_scene()
        || why == s::error_missing_file(&settings.scene.display().to_string())
}

/// The words over the scene while there is no run to show.
pub struct StandingWords {
    /// A session is starting; else one failed to.
    pub loading: bool,
    pub title: String,
    /// Why it failed; empty while it starts.
    pub why: String,
}

/// What stands over the scene while a session starts, or after `failure`:
/// whether it was for want of a scene, and why.
pub fn standing(loading: bool, failure: Option<(bool, &str)>) -> Option<StandingWords> {
    let (title, why) = match failure {
        _ if loading => (s::scene_loading(), ""),
        Some((true, why)) => (s::status_no_scene(), why),
        Some((false, why)) => (s::error_run_failed(), why),
        None => return None,
    };
    Some(StandingWords {
        loading,
        title,
        why: why.to_owned(),
    })
}

/// A moment of a start, for a test to act at.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Moment {
    /// Nothing is opened yet.
    Opening,
    /// The run is open and a Stop reaches it.
    Reachable,
    /// The run is about to load.
    Loading,
    /// The run has started and is not yet handed over.
    Started,
}

#[cfg(test)]
pub(crate) type Hook = Arc<dyn Fn(Moment, Option<&AppSession>) + Send + Sync>;

#[cfg(test)]
thread_local! {
    /// What the starts asked for on this thread call at each [`Moment`].
    pub(crate) static HOOK: std::cell::RefCell<Option<Hook>> = Default::default();
}

/// The run whose start is under way, for a Stop to reach beside it: a library
/// or a worker may never answer the start.
#[derive(Clone)]
pub(crate) struct Starting {
    beside: Arc<Mutex<Beside>>,
    #[cfg(test)]
    hook: Option<Hook>,
}

impl Default for Starting {
    fn default() -> Self {
        Self {
            beside: Default::default(),
            #[cfg(test)]
            hook: HOOK.with(|hook| hook.borrow().clone()),
        }
    }
}

#[derive(Default)]
struct Beside {
    asked: bool,
    run: Option<Arc<AppSession>>,
}

impl Starting {
    fn lock(&self) -> MutexGuard<'_, Beside> {
        self.beside
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner())
    }

    /// The start has come to `moment`.
    pub(crate) fn reached(&self, moment: Moment, run: Option<&AppSession>) {
        #[cfg(test)]
        if let Some(hook) = &self.hook {
            hook(moment, run);
        }
        #[cfg(not(test))]
        let _ = (moment, run);
    }

    /// A Stop has been asked.
    fn stopped(&self) -> bool {
        self.lock().asked
    }

    /// Stop the run that is starting, now or as soon as it starts.
    fn stop(&self) {
        let mut beside = self.lock();
        beside.asked = true;
        beside.run.iter().for_each(stop_aside);
    }

    /// Do `start`, during which `run` can be stopped.
    pub(crate) fn during<T>(&self, run: Arc<AppSession>, start: impl FnOnce() -> T) -> T {
        {
            let mut beside = self.lock();
            if beside.asked {
                stop_aside(&run);
            }
            beside.run = Some(run.clone());
        }
        self.reached(Moment::Reachable, Some(&run));
        let done = start();
        self.lock().run = None;
        done
    }
}

/// Stop `run` on a thread of its own: the call waits for what does not answer.
fn stop_aside(run: &Arc<AppSession>) {
    let run = run.clone();
    // Where no thread can start, the run is stopped once it has started.
    let _ = thread::Builder::new()
        .name("sweepersim-stop".into())
        .spawn(move || run.stop());
}

/// Read the robot and start a session with `cfg`, which is filled in.
fn open(cfg: &mut Settings, speed: usize, mesh: bool, beside: &Starting) -> Result<Opened> {
    catalog::read(cfg.robot_value())?;
    cfg.fill_offered();
    let session = Session::start_beside(cfg.clone(), speed, beside)?;
    let mesh = if mesh {
        scene::mesh(&session.config.scene, &session.scene)
    } else {
        Ok(Default::default())
    };
    Ok(Opened {
        session,
        mesh,
        instead_of: cfg.instead_of.take(),
    })
}

/// Start `cfg`, and where that fails `built_in` with the same robot, if it can
/// be read. Where both fail, the settings and the reason are the first ones.
///
/// Each app asks for a `built_in` at its first start:
/// - Windows, `start` in `gui/WinUI3/src/window.rs` through [`Opening::first`]:
///   where both fail it shows a message box and ends, its window being made
///   from the first session.
/// - Linux, `State::new` in `gui/GTK4/src/main.rs`, and macOS, `App::new` in
///   `gui/mac/src/app/mod.rs`, both through `SessionHost::with_built_in`: where
///   both fail the window stays and says why. The Mac app starts no run by
///   itself, so its first start is the first Run.
fn open_or(
    mut cfg: Settings,
    built_in: Option<Settings>,
    speed: usize,
    mesh: bool,
    beside: &Starting,
) -> (Settings, Result<Opened>) {
    let opened = open(&mut cfg, speed, mesh, beside);
    let (Err(why), Some(mut other)) = (&opened, built_in) else {
        return (cfg, opened);
    };
    // Stopped on purpose: nothing else is to start.
    if beside.stopped() {
        return (cfg, opened);
    }
    if catalog::robot(cfg.robot_value()).is_ok() {
        other.robot.clone_from(&cfg.robot);
    }
    match open(&mut other, speed, mesh, beside) {
        Ok(mut built_in) => {
            built_in.instead_of = Some(why.clone());
            (other, Ok(built_in))
        }
        Err(_) => (cfg, opened),
    }
}

/// A session starting off the thread that draws.
pub struct Opening {
    starting: Starting,
    work: Pending<(Settings, Result<Opened>)>,
    stop: bool,
}

impl Opening {
    /// Read the robots again, fill in the offered libraries and start.
    pub fn new(cfg: Settings) -> Self {
        Self::for_app(cfg, None, choices::real_time(), true)
    }
    /// As [`new`](Self::new), for an app's first start: where `cfg` does not
    /// start, `built_in` does, and [`Opened::instead_of`] says why.
    pub fn first(cfg: Settings, built_in: Settings) -> Self {
        Self::for_app(cfg, Some(built_in), choices::real_time(), true)
    }
    /// As [`new`](Self::new), for a run at the speed at `speed` in the list,
    /// with the scene's display mesh only where `mesh` asks for it.
    pub(crate) fn for_app(
        cfg: Settings,
        built_in: Option<Settings>,
        speed: usize,
        mesh: bool,
    ) -> Self {
        crate::robot_model::read_again();
        // No thread may start where a stuck library holds the loader.
        if let Some(why) = stuck_library() {
            let work = Pending::ready((cfg, Err(why.to_owned())));
            return Self {
                starting: Starting::default(),
                work,
                stop: false,
            };
        }
        let starting = Starting::default();
        let beside = starting.clone();
        let work = Pending::run(move || {
            beside.reached(Moment::Opening, None);
            open_or(cfg, built_in, speed, mesh, &beside)
        });
        Self {
            starting,
            work,
            stop: false,
        }
    }
    /// It has been asked to end.
    pub(crate) fn stopping(&self) -> bool {
        self.stop
    }
    /// The session is to end: at once if its start does not answer, else as
    /// soon as it has started.
    pub fn stop(&mut self) {
        self.stop = true;
        self.starting.stop();
    }
    /// The settings as they were started with and the session or why there is
    /// none, once; `None` while it starts.
    pub fn take(&self) -> Option<(Settings, Result<Opened>)> {
        let (cfg, mut opened) = self.work.take()?;
        if let (true, Ok(opened)) = (self.stop, &mut opened) {
            opened.session.stop();
        }
        Some((cfg, opened))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::PathBuf;

    #[test]
    fn a_stop_asked_before_the_start_ends_the_run_that_starts() {
        let scene = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../crates/engine/tests/fixtures/room.json");
        let library = sweepersim_engine::session::SlotImage::FirmwareLibrary {
            path: crate::test_libraries::built("minimal_universal"),
        };
        let slots = [(sweepersim_engine::session::SlotId("all".into()), library)];
        let config = AppSession::config("roborock_s50", scene, slots.into()).unwrap();
        let run = Arc::new(AppSession::open(config, Default::default(), None).unwrap());
        let starting = Starting::default();
        starting.stop();
        starting.during(run.clone(), || run.start()).unwrap();
        let ended = std::iter::repeat_with(|| {
            thread::sleep(std::time::Duration::from_millis(10));
            run.ended()
        })
        .take(3000)
        .flatten()
        .next();
        assert!(ended.is_some(), "the run was not stopped");
    }

    #[test]
    fn a_starting_session_hides_the_failure_before_it() {
        assert!(standing(false, None).is_none());
        let loading = standing(true, Some((true, "gone"))).unwrap();
        assert!(loading.loading && loading.why.is_empty());
        let failed = standing(false, Some((false, "gone"))).unwrap();
        assert_eq!(
            (failed.title, failed.why.as_str()),
            (s::error_run_failed(), "gone")
        );
    }

    #[test]
    fn a_missing_scene_is_told_apart_from_other_failures() {
        let cfg = Settings {
            scene: PathBuf::from("no-such-scene.json"),
            ..Settings::example()
        };
        assert!(lacks_scene(&cfg.check().unwrap_err(), &cfg));
        assert!(!lacks_scene("the firmware failed", &cfg));
    }

    #[test]
    fn a_session_that_cannot_start_says_why_and_has_its_libraries() {
        let opening = Opening::new(Settings {
            scene: PathBuf::from("no-such-scene.json"),
            ..Settings::default_scene()
        });
        let (cfg, opened) = std::iter::repeat_with(|| {
            thread::sleep(std::time::Duration::from_millis(10));
            opening.take()
        })
        .take(6000)
        .flatten()
        .next()
        .expect("the start never finished");
        assert!(opened.is_err());
        assert!(!cfg.offer);
    }
}
