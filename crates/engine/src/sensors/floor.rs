// SPDX-License-Identifier: Apache-2.0
//! The four floor receivers, left front, right front, left side and right
//! side. The levels are synthetic 12-bit readings for a test surface.

#[derive(Default)]
pub(crate) struct Floor {
    last: Option<[bool; 4]>,
}

impl Floor {
    /// The receivers' readings, when they changed: `ground` says where there
    /// is floor under a sensor, `lit` whether the emitters shine. Without
    /// floor nothing returns.
    pub(crate) fn sample(&mut self, ground: [bool; 4], lit: bool) -> Option<[u32; 4]> {
        let returns = ground.map(|present| present && lit);
        if self.last == Some(returns) {
            return None;
        }
        self.last = Some(returns);
        Some(returns.map(|reflected| if reflected { 2300 } else { 300 }))
    }
}
