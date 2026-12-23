// SPDX-License-Identifier: Apache-2.0
//! Parts that are wired to a chip's pins and buses and answer its firmware at
//! once. They know no robot: a board connects them.

pub mod camsense_x2;
pub mod icm43600;
pub mod pulses;
pub mod reflective;
pub mod sgm48752;
pub mod vl6180;
