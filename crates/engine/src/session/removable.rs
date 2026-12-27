// SPDX-License-Identifier: Apache-2.0
//! The parts of a robot that a hand takes off and puts on, each with a switch
//! that tells whether it is there.

/// A removable part. Which of them a robot has is its description's say.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Removable {
    DustBin,
    MopCloth,
    WaterTank,
}

impl Removable {
    pub const ALL: [Self; 3] = [Self::DustBin, Self::MopCloth, Self::WaterTank];

    /// The name inputs and the catalog use, and the fault's target.
    pub fn id(self) -> &'static str {
        match self {
            Self::DustBin => "bin",
            Self::MopCloth => "cloth",
            Self::WaterTank => "tank",
        }
    }

    /// The signal of its switch in `sim:wires`.
    pub(crate) fn signal(self) -> &'static str {
        match self {
            Self::DustBin => "bin_out",
            Self::MopCloth => "drag_cloth",
            Self::WaterTank => "water_tank",
        }
    }

    /// The fault that moves it, and whether that fault puts it on.
    pub(crate) fn fault(self) -> (&'static str, bool) {
        match self {
            Self::DustBin => ("bin_removed", false),
            Self::MopCloth => ("cloth_fitted", true),
            Self::WaterTank => ("tank_fitted", true),
        }
    }

    /// Whether its switch's signal is asserted: the bin's says that the bin is
    /// out, the others that the part is there. This also turns an asserted
    /// signal back into whether the part is fitted.
    pub(crate) fn asserted(self, fitted: bool) -> bool {
        fitted == self.fault().1
    }

    /// Whether a firmware library is told of it.
    pub fn read_by_libraries(self) -> bool {
        self == Self::DustBin
    }

    /// As a sentence names it.
    fn noun(self) -> &'static str {
        match self {
            Self::DustBin => "dust bin",
            Self::MopCloth => "mop cloth",
            Self::WaterTank => "water tank",
        }
    }

    /// Why a robot without its switch refuses it.
    pub(crate) fn absent(self) -> String {
        format!("this robot has no switch for a {}", self.noun())
    }

    /// Why a session of firmware libraries refuses it.
    pub(crate) fn unread_by_libraries(self) -> String {
        format!("a firmware library is not told of the {}", self.noun())
    }
}
