// SPDX-License-Identifier: Apache-2.0
//! A session starting off the thread that draws.
use crate::{
    background::Pending, catalog, choices, scene, session::Session, settings::Settings,
    strings as s, Result,
};
use sweepersim_engine::host::stuck_library;

/// A session that has started, and the display mesh of its scene, empty for an
/// app that draws the scene its own way.
pub struct Opened {
    pub session: Session,
    pub mesh: Result<scene::Display>,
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

/// A session starting off the thread that draws.
pub struct Opening {
    work: Pending<(Settings, Result<Opened>)>,
    stop: bool,
}

impl Opening {
    /// Read the robots again, fill in the offered libraries and start.
    pub fn new(cfg: Settings) -> Self {
        Self::for_app(cfg, choices::real_time(), true)
    }
    /// As [`new`](Self::new), for a run at the speed at `speed` in the list,
    /// with the scene's display mesh only where `mesh` asks for it.
    pub(crate) fn for_app(mut cfg: Settings, speed: usize, mesh: bool) -> Self {
        crate::robot_model::read_again();
        // No thread may start where a stuck library holds the loader.
        if let Some(why) = stuck_library() {
            let work = Pending::ready((cfg, Err(why.to_owned())));
            return Self { work, stop: false };
        }
        let work = Pending::run(move || {
            let opened = catalog::read(cfg.robot_value()).and_then(|()| {
                cfg.fill_offered();
                let session = Session::start_at_speed(cfg.clone(), speed)?;
                let mesh = if mesh {
                    scene::mesh(&session.config.scene, &session.scene)
                } else {
                    Ok(Default::default())
                };
                Ok(Opened { session, mesh })
            });
            (cfg, opened)
        });
        Self { work, stop: false }
    }
    /// It has been asked to end.
    pub(crate) fn stopping(&self) -> bool {
        self.stop
    }
    /// The session is to end as soon as it has started.
    pub fn stop(&mut self) {
        self.stop = true;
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
    use std::{path::PathBuf, thread};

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
