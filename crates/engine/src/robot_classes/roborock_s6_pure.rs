// SPDX-License-Identifier: Apache-2.0
//! Roborock S6 Pure: its board's wiring is not known, so it runs firmware
//! libraries, which see what its description has.

use super::{library, Class};

pub(super) const CLASS: Class = library::class("s6_pure_mainboard");
