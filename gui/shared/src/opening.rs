// SPDX-License-Identifier: Apache-2.0
//! A session starting off the thread that draws.
use crate::{
    background::Pending, catalog, scene, session::Session, settings::Settings, strings as s, Result,
};
use sweepersim_engine::host::stuck_library;

/// A session that has started, and the display mesh of its scene.
pub struct Opened {
    pub session: Session,
    pub mesh: Result<scene::Display>,
}

/// What a click on Run and Pause does.
#[derive(PartialEq, Debug)]
pub enum Play {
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
pub fn play(opening: Option<&Opening>, run: Option<&Session>, next: bool) -> Play {
    match (opening, run) {
        _ if next => Play::Nothing,
        (Some(opening), _) if !opening.stop => Play::Nothing,
        (None, Some(run)) if run.takes_commands() => Play::Toggle,
        _ => Play::Next,
    }
}

/// The start failed for want of a scene, which is a state of its own.
pub fn lacks_scene(why: &str, settings: &Settings) -> bool {
    why == s::error_no_scene()
        || why == s::error_missing_file(&settings.scene.display().to_string())
}

/// A session starting off the thread that draws.
pub struct Opening {
    work: Pending<(Settings, Result<Opened>)>,
    stop: bool,
}

impl Opening {
    /// Read the robots again, fill in the offered libraries and start.
    pub fn new(mut cfg: Settings) -> Self {
        crate::robot_model::read_again();
        // No thread may start where a stuck library holds the loader.
        if let Some(why) = stuck_library() {
            let work = Pending::ready((cfg, Err(why.to_owned())));
            return Self { work, stop: false };
        }
        let work = Pending::run(move || {
            let opened = catalog::read(cfg.robot_value()).and_then(|()| {
                cfg.fill_offered();
                let session = Session::start(cfg.clone())?;
                let mesh = scene::mesh(&session.config.scene, &session.scene);
                Ok(Opened { session, mesh })
            });
            (cfg, opened)
        });
        Self { work, stop: false }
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
