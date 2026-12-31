// SPDX-License-Identifier: Apache-2.0
//! What the apps remember for the person: the appearance, the window's size,
//! the last scene, the scenes opened from files, and the robot and files last
//! chosen. Reading and writing the file is not for the window's thread.
//!
//! The Linux and Windows apps keep all of it here. The Mac app keeps only
//! `chosen` here, through `gui/mac`. The rest it keeps in its user defaults,
//! which SwiftUI reads as it draws, without a session: the appearance
//! (`app/AppSettings.swift`), the scene list and the scene in use
//! (`scene/SceneLibrary.swift`) and the first run and the dock's height
//! (`app/WindowState.swift`); its windows' sizes macOS keeps.
use crate::{chosen::Chosen, err, next_session::scenes, root, Result};
use std::{
    fs,
    path::{Path, PathBuf},
    sync::{mpsc, Arc, Mutex},
    thread,
};

/// Opened scenes kept in the list, newest first.
const OPENED_LIMIT: usize = 12;

#[derive(Clone, Copy, Default, PartialEq, Debug, serde::Serialize, serde::Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Appearance {
    #[default]
    System,
    Light,
    Dark,
}

impl Appearance {
    /// In the order the lists offer them.
    pub const ALL: [Self; 3] = [Self::System, Self::Light, Self::Dark];
}

/// A scene opened from a file, by the name it had when it was last open.
#[derive(Clone, PartialEq, Debug, serde::Serialize, serde::Deserialize)]
pub struct Opened {
    pub path: PathBuf,
    pub name: String,
}

/// The window as it is to open again: its size when it is not maximised.
#[derive(Clone, Copy, PartialEq, Debug, serde::Serialize, serde::Deserialize)]
pub struct Frame {
    pub width: f64,
    pub height: f64,
    pub maximized: bool,
}

impl Frame {
    /// The frame for `screens`: a size that fits on one of them is kept, else it
    /// is cut to the largest. None without a screen or a size.
    pub fn within(self, screens: &[(f64, f64)]) -> Option<Self> {
        let sized = self.width >= 1. && self.height >= 1.;
        let fits = screens
            .iter()
            .any(|&(w, h)| self.width <= w && self.height <= h);
        let largest = screens
            .iter()
            .max_by(|a, b| (a.0 * a.1).total_cmp(&(b.0 * b.1)))?;
        Some(match fits {
            true => self,
            false => Self {
                width: self.width.min(largest.0),
                height: self.height.min(largest.1),
                ..self
            },
        })
        .filter(|_| sized)
    }
}

/// A line of the scene list.
#[derive(PartialEq, Debug)]
pub struct Listed {
    pub title: String,
    pub path: PathBuf,
    /// Opened from a file, so it can be taken off the list.
    pub removable: bool,
}

#[derive(Clone, Default, PartialEq, Debug, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct Preferences {
    pub appearance: Appearance,
    /// None until a window has been closed.
    pub window: Option<Frame>,
    /// A packaged scene's file relative to the scenes' folder, which an
    /// installation may move, else the whole path.
    last_scene: Option<PathBuf>,
    opened: Vec<Opened>,
    /// A has been pressed, or a robot has moved: the scene says no more what
    /// to press.
    pub used: bool,
    /// The robot last chosen and the files of each robot's processors.
    pub chosen: Chosen,
}

impl Preferences {
    /// Where they are kept in the app's own configuration folder.
    pub fn file_in(folder: &Path) -> PathBuf {
        folder.join("preferences.json")
    }
    /// A file that is absent or unreadable is nothing remembered. Looks for
    /// the remembered files: not for the window's thread.
    pub fn load(file: &Path) -> Self {
        let mut kept: Self = fs::read(file)
            .ok()
            .and_then(|bytes| serde_json::from_slice(&bytes).ok())
            .unwrap_or_default();
        kept.chosen.look();
        kept
    }
    /// The file is replaced whole, so that an app ended while it writes leaves
    /// the one before.
    pub fn save(&self, file: &Path) -> Result<()> {
        if let Some(folder) = file.parent() {
            fs::create_dir_all(folder).map_err(err)?;
        }
        let new = file.with_extension("new");
        fs::write(&new, serde_json::to_vec(self).map_err(err)?).map_err(err)?;
        fs::rename(new, file).map_err(err)
    }
    /// The scene of the last session, if its file is still there. Looks at the
    /// disk: not for the window's thread.
    pub fn start_scene(&self) -> Option<PathBuf> {
        self.last().filter(|path| path.is_file())
    }
    /// Where the last scene's file is to be.
    fn last(&self) -> Option<PathBuf> {
        let kept = self.last_scene.as_ref()?;
        // Joined part by part, as the list of packaged scenes writes them.
        Some(match kept.is_relative() {
            true => kept
                .iter()
                .fold(root().join("scenes"), |path, part| path.join(part)),
            false => kept.clone(),
        })
    }
    /// Note a scene that has just opened; the packaged ones are always listed.
    /// For another one, returns its whole path: a document of the person's, for
    /// the system's recent ones.
    pub fn remember(&mut self, path: &Path, name: Option<&str>) -> Option<PathBuf> {
        let whole = std::path::absolute(path).unwrap_or_else(|_| path.to_owned());
        let packaged = whole.strip_prefix(root().join("scenes"));
        let ours = packaged.is_ok() || scenes().iter().any(|scene| scene.1 == path);
        self.last_scene = Some(packaged.map_or(whole.clone(), Path::to_path_buf));
        if scenes().iter().any(|scene| scene.1 == path) {
            return None;
        }
        let name = name.filter(|name| !name.is_empty()).map(str::to_owned);
        let name = name.unwrap_or_else(|| {
            path.file_stem()
                .unwrap_or_default()
                .to_string_lossy()
                .into_owned()
        });
        self.opened.retain(|scene| scene.path != path);
        let path = path.to_owned();
        self.opened.insert(0, Opened { path, name });
        self.opened.truncate(OPENED_LIMIT);
        (!ours).then_some(whole)
    }
    /// Take a scene off the list; it does not open next time either.
    pub fn forget(&mut self, path: &Path) {
        self.opened.retain(|scene| scene.path != path);
        let whole = std::path::absolute(path).ok();
        if self.last_scene == whole {
            self.last_scene = None;
        }
    }
    /// The packaged scenes, then those opened before.
    pub fn scenes(&self) -> Vec<Listed> {
        let packaged = scenes().into_iter().map(|(title, path)| Listed {
            title,
            path,
            removable: false,
        });
        let opened = self.opened.iter().map(|scene| Listed {
            title: scene.name.clone(),
            path: scene.path.clone(),
            removable: true,
        });
        packaged.chain(opened).collect()
    }
}

/// Writes what is remembered on a thread of its own, in the order it was
/// given. Dropping it waits until the newest is written.
pub struct Saver {
    send: Mutex<Option<mpsc::Sender<Preferences>>>,
    writing: Mutex<Option<thread::JoinHandle<()>>>,
    failed: Arc<Mutex<Option<String>>>,
}

impl Saver {
    pub fn new(file: PathBuf) -> Self {
        let (send, receive) = mpsc::channel::<Preferences>();
        let failed = Arc::new(Mutex::new(None));
        let said = failed.clone();
        let writing = thread::spawn(move || {
            while let Ok(mut kept) = receive.recv() {
                kept = receive.try_iter().last().unwrap_or(kept);
                if let Err(why) = kept.save(&file) {
                    eprintln!("{why}");
                    *said.lock().unwrap() = Some(why);
                }
            }
        });
        Self {
            send: Mutex::new(Some(send)),
            writing: Mutex::new(Some(writing)),
            failed,
        }
    }
    pub fn save(&self, kept: &Preferences) {
        if let Some(send) = &*self.send.lock().unwrap() {
            let _ = send.send(kept.clone());
        }
    }
    /// Why a write failed; once.
    pub fn failure(&self) -> Option<String> {
        self.failed.lock().unwrap().take()
    }
    /// Wait until all is written; nothing is saved afterwards.
    pub fn finish(&self) {
        self.send.lock().unwrap().take();
        if let Some(writing) = self.writing.lock().unwrap().take() {
            let _ = writing.join();
        }
    }
}

impl Drop for Saver {
    fn drop(&mut self) {
        self.finish();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn listed(of: &Preferences) -> Vec<String> {
        let opened = of.scenes().into_iter().filter(|scene| scene.removable);
        opened.map(|scene| scene.title).collect()
    }

    #[test]
    fn opened_scenes_are_listed_newest_first_once_and_can_be_taken_off() {
        let mut kept = Preferences::default();
        kept.remember(Path::new("one/a.json"), None);
        kept.remember(Path::new("one/b.json"), Some("Kitchen"));
        kept.remember(Path::new("one/a.json"), None);
        assert_eq!(listed(&kept), ["a", "Kitchen"]);
        kept.forget(Path::new("one/a.json"));
        assert_eq!(listed(&kept), ["Kitchen"]);
        for n in 0..OPENED_LIMIT + 3 {
            kept.remember(Path::new(&format!("two/{n}.json")), None);
        }
        assert_eq!(listed(&kept).len(), OPENED_LIMIT);
    }

    #[test]
    fn a_scene_of_the_person_s_is_a_recent_document_and_ours_are_not() {
        let mut kept = Preferences::default();
        assert_eq!(kept.remember(&scenes()[0].1, None), None);
        let whole = std::path::absolute("one/a.json").unwrap();
        assert_eq!(kept.remember(Path::new("one/a.json"), None), Some(whole));
    }

    #[test]
    fn a_packaged_scene_is_not_added_twice() {
        let mut kept = Preferences::default();
        kept.remember(&scenes()[0].1, None);
        assert_eq!(listed(&kept), Vec::<String>::new());
        assert_eq!(kept.scenes().len(), scenes().len());
    }

    #[test]
    fn a_window_never_comes_back_larger_than_the_screen() {
        let frame = |width, height| Frame {
            width,
            height,
            maximized: true,
        };
        let screens = [(1920., 1080.), (2560., 1440.)];
        assert_eq!(
            frame(2000., 1200.).within(&screens),
            Some(frame(2000., 1200.))
        );
        assert_eq!(
            frame(3000., 1200.).within(&screens),
            Some(frame(2560., 1200.))
        );
        assert_eq!(
            frame(1440., 900.).within(&[(1280., 720.)]),
            Some(frame(1280., 720.))
        );
        assert_eq!(frame(1440., 900.).within(&[]), None);
        assert_eq!(frame(0., 900.).within(&screens), None);
    }

    #[test]
    fn the_last_scene_opens_again_while_its_file_is_there() {
        let mut kept = Preferences::default();
        assert_eq!(kept.start_scene(), None);
        // A packaged one is kept without where the program is.
        let packaged = scenes()[0].1.clone();
        kept.remember(&packaged, None);
        assert!(kept.last_scene.as_ref().unwrap().is_relative());
        assert_eq!(kept.last(), Some(packaged));

        let file = std::env::temp_dir().join(format!("scene-{}.json", std::process::id()));
        fs::write(&file, "{}").unwrap();
        kept.remember(&file, None);
        assert_eq!(kept.start_scene(), Some(file.clone()));
        fs::remove_file(&file).unwrap();
        assert_eq!(kept.start_scene(), None);
        kept.forget(&file);
        assert_eq!(kept.last_scene, None);
    }

    #[test]
    fn the_saver_has_written_the_newest_when_it_is_done() {
        let folder = std::env::temp_dir().join(format!("saver-{}", std::process::id()));
        let file = Preferences::file_in(&folder);
        let saver = Saver::new(file.clone());
        let mut kept = Preferences::default();
        saver.save(&kept);
        kept.appearance = Appearance::Light;
        saver.save(&kept);
        saver.finish();
        assert_eq!(Preferences::load(&file), kept);
        assert_eq!(saver.failure(), None);
        fs::remove_dir_all(folder).unwrap();
    }

    #[test]
    fn what_is_saved_is_read_back_and_a_bad_file_is_nothing() {
        let folder = std::env::temp_dir().join(format!("preferences-{}", std::process::id()));
        let file = folder.join("preferences.json");
        let mut kept = Preferences {
            appearance: Appearance::Dark,
            ..Preferences::default()
        };
        kept.remember(Path::new("one/a.json"), None);
        kept.save(&file).unwrap();
        assert_eq!(Preferences::load(&file), kept);
        fs::write(&file, b"{").unwrap();
        assert_eq!(Preferences::load(&file), Preferences::default());
        fs::remove_dir_all(folder).unwrap();
    }
}
