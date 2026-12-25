// SPDX-License-Identifier: Apache-2.0
//! The S50's wiring: which pins and registers of its STM32F103 become the
//! values the parts take, and where the values the parts return arrive.

pub(crate) use crate::processor::stm32f103::code;

pub(crate) mod analog_switch;
pub(crate) mod circuits;
pub(crate) mod encoders;
pub(crate) mod floor;
mod imu;
pub(crate) mod lamps;
pub(crate) mod motors;
pub(crate) mod outputs;
pub(crate) mod pinout;
pub(crate) mod power;
pub(crate) mod switches;
pub(crate) mod view;
pub mod wall;
