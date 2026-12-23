// SPDX-License-Identifier: Apache-2.0
//! The S50's wiring: which pins and registers of its STM32F103 become the
//! values the parts take, and where the values the parts return arrive.

pub(crate) mod encoders;
pub(crate) mod floor;
pub(crate) mod motors;
pub(crate) mod power;
