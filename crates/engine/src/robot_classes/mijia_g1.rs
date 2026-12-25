// SPDX-License-Identifier: Apache-2.0
//! Xiaomi Mijia G1 (AM308S and ESP32): neither chip is emulated and its wiring
//! is not confirmed, so it runs firmware libraries.

use super::{library, Class};

pub(super) const CLASS: Class = library::class("g1_mainboard");
