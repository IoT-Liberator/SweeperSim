// SPDX-License-Identifier: Apache-2.0
//! What a file dialog asks for: the files it shows, the name it proposes and
//! the extension a new file gets.
use crate::{recording, setup, strings as s, Result};
use std::{
    fs,
    io::Write,
    path::{Path, PathBuf},
    time::{SystemTime, UNIX_EPOCH},
};

#[derive(Clone, Copy, PartialEq, Debug)]
pub enum FileDialog {
    Scene,
    Robot,
    /// A firmware or register library.
    Library,
    /// A flash image, a kernel or a boot folder, which have no one extension.
    Image,
    BootFolder,
    /// A new recording of a run.
    Recording,
    ScanCsv,
    TransfersCsv,
}

impl FileDialog {
    /// The dialog of a settings file row.
    pub fn of(file: setup::File) -> Self {
        use setup::File;
        match file {
            File::RobotLibrary | File::McuLibrary | File::NavigationLibrary => Self::Library,
            File::BootDirectory => Self::BootFolder,
            File::McuImage | File::Kernel | File::LinuxImage => Self::Image,
        }
    }

    /// It names a file to be written.
    pub fn saves(self) -> bool {
        matches!(self, Self::Recording | Self::ScanCsv | Self::TransfersCsv)
    }

    fn extension(self) -> Option<&'static str> {
        match self {
            Self::Scene => Some("json"),
            Self::Robot => Some("sdf"),
            Self::Library => Some(std::env::consts::DLL_EXTENSION),
            Self::Image | Self::BootFolder => None,
            Self::Recording => Some("tlm"),
            Self::ScanCsv | Self::TransfersCsv => Some("csv"),
        }
    }

    /// The name of the kind of file shown and its pattern; none shows all.
    pub fn filter(self) -> Option<(String, String)> {
        let name = match self {
            Self::Scene => s::dialog_scenes(),
            Self::Robot => s::dialog_robots(),
            Self::Library => s::dialog_libraries(),
            Self::Image | Self::BootFolder => return None,
            Self::Recording => s::dialog_recordings(),
            Self::ScanCsv | Self::TransfersCsv => s::dialog_csv(),
        };
        Some((name, format!("*.{}", self.extension()?)))
    }

    /// The name a new file is offered under. A recording's holds the time, so
    /// that the dialog does not offer to replace an earlier one, which a run
    /// would refuse.
    pub fn proposed_name(self) -> Option<String> {
        match self {
            Self::ScanCsv => Some("lidar.csv".into()),
            Self::TransfersCsv => Some("transfers.csv".into()),
            Self::Recording => {
                let now = SystemTime::now().duration_since(UNIX_EPOCH);
                Some(recording_name(now.map_or(0, |d| d.as_secs())))
            }
            _ => None,
        }
    }

    /// `path` with the extension of a new file added, if it has none.
    pub fn completed(self, path: PathBuf) -> PathBuf {
        match self.extension() {
            Some(extension) if self.saves() && path.extension().is_none() => {
                path.with_extension(extension)
            }
            _ => path,
        }
    }

    /// The recording chosen in the dialog, or why a run would refuse it. Reads
    /// the disk: not for the window's thread.
    pub fn chosen_recording(path: PathBuf) -> Result<PathBuf> {
        let path = Self::Recording.completed(path);
        recording::check_free(&path)?;
        Ok(path)
    }

    /// Write an export to the file chosen. The dialog has asked before it
    /// names a file that is there, but not about one that only the added
    /// extension names: that one is not replaced. Not for the window's thread.
    pub fn export(self, chosen: PathBuf, text: &str) -> Result<()> {
        let path = self.completed(chosen.clone());
        let written = if path == chosen {
            fs::write(&path, text)
        } else {
            fs::File::create_new(&path).and_then(|mut file| file.write_all(text.as_bytes()))
        };
        written.map_err(|e| s::error_csv(&describe(&path, &e)))
    }
}

fn describe(path: &Path, error: &std::io::Error) -> String {
    format!("{}: {error}", path.display())
}

/// `recording-YYYY-MM-DD-HHMMSS.tlm` for `seconds` after 1970, in UTC.
fn recording_name(seconds: u64) -> String {
    let (days, time) = (seconds / 86_400, seconds % 86_400);
    // The civil date of a day count, by Howard Hinnant's algorithm.
    let z = days + 719_468;
    let era = z / 146_097;
    let doe = z - era * 146_097;
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let day = doy - (153 * mp + 2) / 5 + 1;
    let month = if mp < 10 { mp + 3 } else { mp - 9 };
    let year = yoe + era * 400 + u64::from(month <= 2);
    let (h, m, s) = (time / 3600, time / 60 % 60, time % 60);
    format!("recording-{year}-{month:02}-{day:02}-{h:02}{m:02}{s:02}.tlm")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_new_file_gets_the_extension_left_off() {
        let completed = |dialog: FileDialog, name: &str| dialog.completed(name.into());
        let csv = FileDialog::ScanCsv;
        assert_eq!(completed(csv, "a/scan"), PathBuf::from("a/scan.csv"));
        assert_eq!(completed(csv, "a/scan.txt"), PathBuf::from("a/scan.txt"));
        assert_eq!(
            completed(FileDialog::Recording, "run"),
            PathBuf::from("run.tlm")
        );
        // Only what is written: an opened file is named as it is.
        assert_eq!(
            completed(FileDialog::Scene, "house"),
            PathBuf::from("house")
        );
    }

    #[test]
    fn dialogs_show_their_kind_and_saving_ones_propose_a_name() {
        let shown = |dialog: FileDialog| dialog.filter().map(|(_, pattern)| pattern);
        assert_eq!(shown(FileDialog::Scene).as_deref(), Some("*.json"));
        assert_eq!(shown(FileDialog::Image), None);
        assert_eq!(FileDialog::Scene.proposed_name(), None);
        assert_eq!(
            FileDialog::TransfersCsv.proposed_name().as_deref(),
            Some("transfers.csv")
        );
        assert_eq!(
            recording_name(1_798_632_612),
            "recording-2026-12-30-121012.tlm"
        );
        assert_eq!(recording_name(0), "recording-1970-01-01-000000.tlm");
        assert_eq!(
            recording_name(951_827_696),
            "recording-2000-02-29-123456.tlm"
        );
    }

    #[test]
    fn a_recording_that_is_there_is_not_taken_nor_a_file_replaced_unasked() {
        let folder = std::env::temp_dir().join(format!("file-dialog-{}", std::process::id()));
        fs::create_dir_all(&folder).unwrap();
        // The events file alone is enough to refuse.
        fs::write(folder.join("run.jsonl"), "").unwrap();
        assert!(FileDialog::chosen_recording(folder.join("run")).is_err());
        assert_eq!(
            FileDialog::chosen_recording(folder.join("other")),
            Ok(folder.join("other.tlm"))
        );
        let csv = FileDialog::ScanCsv;
        csv.export(folder.join("scan"), "a").unwrap();
        assert!(csv.export(folder.join("scan"), "b").is_err());
        // Named in full, the dialog has asked.
        csv.export(folder.join("scan.csv"), "c").unwrap();
        assert_eq!(fs::read_to_string(folder.join("scan.csv")).unwrap(), "c");
        fs::remove_dir_all(folder).unwrap();
    }
}
