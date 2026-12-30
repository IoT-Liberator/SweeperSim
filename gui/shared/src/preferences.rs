// SPDX-License-Identifier: Apache-2.0
//! What the Linux and Windows apps remember for the person: the appearance and
//! the scenes opened from files. Reading and writing the file is not for the
//! window's thread.
use crate::{chosen::Chosen, err, settings::scenes, Result};
use std::{
    fs,
    path::{Path, PathBuf},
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
    opened: Vec<Opened>,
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
    pub fn save(&self, file: &Path) -> Result<()> {
        if let Some(folder) = file.parent() {
            fs::create_dir_all(folder).map_err(err)?;
        }
        fs::write(file, serde_json::to_vec(self).map_err(err)?).map_err(err)
    }
    /// Note a scene that has just opened; the packaged ones are always listed.
    pub fn remember(&mut self, path: &Path, name: Option<&str>) {
        if scenes().iter().any(|scene| scene.1 == path) {
            return;
        }
        let name = name.filter(|name| !name.is_empty()).map(str::to_owned);
        let name = name.unwrap_or_else(|| {
            path.file_stem()
                .unwrap_or_default()
                .to_string_lossy()
                .into_owned()
        });
        self.forget(path);
        let path = path.to_owned();
        self.opened.insert(0, Opened { path, name });
        self.opened.truncate(OPENED_LIMIT);
    }
    pub fn forget(&mut self, path: &Path) {
        self.opened.retain(|scene| scene.path != path);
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
    fn a_packaged_scene_is_not_added_twice() {
        let mut kept = Preferences::default();
        kept.remember(&scenes()[0].1, None);
        assert_eq!(listed(&kept), Vec::<String>::new());
        assert_eq!(kept.scenes().len(), scenes().len());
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
