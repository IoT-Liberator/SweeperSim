// SPDX-License-Identifier: Apache-2.0
//! How a processor that can be emulated or virtualised is run: the reader's
//! choice in the session settings, and what of it this computer has.
use crate::strings as s;
use serde::{Deserialize, Serialize};
use sweepersim_engine::host::CpuChoice;

#[derive(Clone, Copy, Default, PartialEq, Eq, Debug, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CpuEngine {
    /// Virtualised where this computer can, else emulated.
    #[default]
    Automatic,
    Virtualised,
    Emulated,
}

impl CpuEngine {
    fn title(self) -> String {
        match self {
            Self::Automatic => s::settings_cpu_automatic(),
            Self::Virtualised => s::settings_cpu_virtualised(),
            Self::Emulated => s::settings_cpu_emulated(),
        }
    }

    /// What is asked of the engine, where this computer can virtualise the
    /// processor or not: a saved "Virtualised" from another computer is not
    /// asked for where it cannot be had.
    pub fn within(self, can_virtualise: bool) -> Self {
        match self {
            Self::Virtualised if !can_virtualise => Self::Automatic,
            other => other,
        }
    }

    pub fn choice(self) -> CpuChoice {
        match self {
            Self::Automatic => CpuChoice::Auto,
            Self::Virtualised => CpuChoice::Virtualize,
            Self::Emulated => CpuChoice::Emulate,
        }
    }

    /// Whether a run that asks for this is emulated.
    pub fn emulates(self, can_virtualise: bool) -> bool {
        match self.within(can_virtualise) {
            Self::Automatic => !can_virtualise,
            Self::Virtualised => false,
            Self::Emulated => true,
        }
    }

    /// The choices this computer has, in the order they are listed.
    fn offered(can_virtualise: bool) -> Vec<Self> {
        [Self::Automatic, Self::Virtualised, Self::Emulated]
            .into_iter()
            .filter(|engine| engine.within(can_virtualise) == *engine)
            .collect()
    }
}

/// The choice as the session settings draw it.
pub struct Row {
    pub title: String,
    pub options: Vec<String>,
    pub selected: usize,
    /// What the choices mean.
    pub help: String,
    /// Why one of them is not listed.
    pub refused: Option<String>,
}

impl Row {
    pub(crate) fn of(chosen: CpuEngine, can_virtualise: bool) -> Self {
        let offered = CpuEngine::offered(can_virtualise);
        let chosen = chosen.within(can_virtualise);
        Self {
            title: s::settings_cpu_title(),
            selected: offered.iter().position(|&e| e == chosen).unwrap_or(0),
            options: offered.into_iter().map(CpuEngine::title).collect(),
            help: s::settings_cpu_help(),
            refused: (!can_virtualise).then(s::settings_cpu_not_virtualised),
        }
    }

    /// The choice at `line` of the list.
    pub(crate) fn at(line: usize, can_virtualise: bool) -> Option<CpuEngine> {
        CpuEngine::offered(can_virtualise).get(line).copied()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn what_a_computer_cannot_do_is_not_listed_and_says_why() {
        let row = Row::of(CpuEngine::Virtualised, false);
        assert_eq!(
            row.options,
            [s::settings_cpu_automatic(), s::settings_cpu_emulated()]
        );
        assert_eq!(row.selected, 0);
        assert!(row.refused.is_some());
        assert_eq!(Row::at(1, false), Some(CpuEngine::Emulated));
        let row = Row::of(CpuEngine::Virtualised, true);
        assert_eq!((row.options.len(), row.selected), (3, 1));
        assert_eq!(row.refused, None);
    }

    #[test]
    fn automatic_is_emulated_only_where_nothing_virtualises() {
        assert!(CpuEngine::Automatic.emulates(false));
        assert!(!CpuEngine::Automatic.emulates(true));
        assert!(CpuEngine::Emulated.emulates(true));
        assert!(!CpuEngine::Virtualised.emulates(true));
    }

    #[test]
    fn it_is_saved_by_name() {
        let said = serde_json::to_string(&CpuEngine::Emulated).unwrap();
        assert_eq!(said, "\"emulated\"");
    }
}
