// SPDX-License-Identifier: Apache-2.0
//! SweeperSim's original, deterministic controller. One context per role.
//! Only the SIL boundary sees native platform layout. No wall clock, shared
//! mutable state, OS services or heap allocation in this crate.
#![no_std]
#[path = "../../../crates/sim-core/src/sil_contract.rs"]
pub mod abi;
mod motion;
pub use abi::stream;
use abi::{Actuation, Sensors, Topology, ABI, DIRECT, DUTY, MCU, NAVIGATION, VELOCITY};
use motion::{Drive, Navigator};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Board {
    S50,
    K10,
}
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Source {
    RemoteMcu,
    LocalAp,
}
#[derive(Debug, Clone, Copy)]
pub struct Profile {
    pub id: u32,
    pub topology: Topology,
    pub drive: Source,
    pub inertial: Source,
    pub lidar: Source,
    pub track_m: f64,
    pub unloaded_mps: f64,
    pub radius_m: f64,
}

impl Board {
    // The SIL model, not claims about physical electronics. The fourth K10+
    // ADC channel has no matching optical ray in the three-ray SDF.
    pub const fn profile(self) -> Profile {
        use Source::*;
        match self {
            Self::S50 => Profile {
                id: abi::S50_ID,
                topology: Topology::Distributed,
                drive: RemoteMcu,
                inertial: RemoteMcu,
                lidar: LocalAp,
                track_m: 0.239,
                unloaded_mps: 0.035 * 14.2857,
                radius_m: 0.1765,
            },
            Self::K10 => Profile {
                id: abi::K10_ID,
                topology: Topology::Direct,
                drive: LocalAp,
                inertial: LocalAp,
                lidar: LocalAp,
                track_m: 0.155,
                unloaded_mps: 0.030 * 11.3333,
                radius_m: 0.124,
            },
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Invalid {
    Header,
    Measurement,
    Command,
}

/// Data available to the planning task. No wheel PWM, pose, truth or map.
struct Observation<'a> {
    captured: u64,
    keys: u32,
    contact: bool,
    cliff: bool,
    rays: &'a [abi::Ray],
}
impl<'a> Observation<'a> {
    fn sample(s: &'a Sensors) -> Result<Self, Invalid> {
        let rays = s
            .rays
            .get(..s.ray_count as usize)
            .ok_or(Invalid::Measurement)?;
        if rays
            .iter()
            .any(|r| !r.angle.is_finite() || !r.metres.is_finite() || r.metres < 0.)
        {
            return Err(Invalid::Measurement);
        }
        Ok(Self {
            captured: s.tick,
            keys: s.keys,
            contact: s.bumper != 0 || s.lds_bumper != 0,
            cliff: s.cliff != 0,
            rays,
        })
    }
}
/// Synthetic wheel driver input common to the STM32 and direct AP paths.
struct Feedback {
    rim: [f64; 2],
    dt: f64,
    cliff: bool,
    contact: bool,
}
impl Feedback {
    fn sample(s: &Sensors) -> Result<Self, Invalid> {
        if !s.dt.is_finite() || s.dt <= 0. || !s.wheels.into_iter().all(f64::is_finite) {
            return Err(Invalid::Measurement);
        }
        Ok(Self {
            rim: s.wheels,
            dt: s.dt,
            cliff: s.cliff != 0,
            contact: s.bumper != 0 || s.lds_bumper != 0,
        })
    }
}
#[derive(Default)]
struct Tasks {
    navigation: Option<Navigator>,
    drive: Option<Drive>,
}

pub struct Controller {
    profile: Profile,
    tasks: Tasks,
}
impl Controller {
    pub fn new(board: Board, role: u32) -> Option<Self> {
        let profile = board.profile();
        let tasks = match (profile.topology, role) {
            (Topology::Distributed, NAVIGATION) => Tasks {
                navigation: Some(Navigator::default()),
                drive: None,
            },
            (Topology::Distributed, MCU) => Tasks {
                navigation: None,
                drive: Some(Drive::default()),
            },
            (Topology::Direct, DIRECT) => Tasks {
                navigation: Some(Navigator::default()),
                drive: Some(Drive::default()),
            },
            _ => return None,
        };
        Some(Self { profile, tasks })
    }
    pub fn step(&mut self, s: &Sensors, request: &Actuation) -> Result<Actuation, Invalid> {
        if s.abi != ABI || s.size as usize != core::mem::size_of::<Sensors>() {
            return Err(Invalid::Header);
        }
        if !request.valid() {
            return Err(Invalid::Command);
        }
        let feedback = self
            .tasks
            .drive
            .as_ref()
            .map(|_| Feedback::sample(s))
            .transpose()?;
        let mut out = Actuation::default();
        if let Some(nav) = &mut self.tasks.navigation {
            let (v, w) = nav.command(Observation::sample(s)?, request, self.profile);
            out.flags = VELOCITY;
            out.linear = v;
            out.angular = w;
        }
        if let (Some(drive), Some(fb)) = (&mut self.tasks.drive, feedback) {
            let command = if self.tasks.navigation.is_some() {
                &out
            } else {
                request
            };
            out.duty = drive.output(fb, command, self.profile);
            out.flags |= DUTY;
        }
        if !out.valid() {
            return Err(Invalid::Command);
        }
        Ok(out)
    }
}

/// A complete board for the Linux stream adapter. Both roles on the S50
/// remain isolated and share only the same v1 request as they do in SIL.
pub struct System {
    ap: Controller,
    mcu: Option<Controller>,
}
impl System {
    pub fn new(board: Board) -> Self {
        Self {
            ap: Controller::new(board, board.profile().topology.ap_role()).unwrap(),
            mcu: Controller::new(board, MCU),
        }
    }
    pub fn step(&mut self, s: &Sensors, request: &Actuation) -> Result<Actuation, Invalid> {
        let nav = self.ap.step(s, request)?;
        match &mut self.mcu {
            Some(drive) => drive.step(s, &nav),
            None => Ok(nav),
        }
    }
}
