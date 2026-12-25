// SPDX-License-Identifier: Apache-2.0
//! Whether the gap between two processors' clocks says that the run lags.

/// 3 ms is six coupling quanta of 0.5 ms. Three reports in a row on the other
/// side enter or leave the warning.
#[derive(Default)]
pub(crate) struct Lag {
    lagging: bool,
    streak: u32,
}

impl Lag {
    pub(crate) fn observe(&mut self, gap_ms: f64) -> bool {
        if (gap_ms.abs() > 3.) == self.lagging {
            self.streak = 0;
        } else {
            self.streak += 1;
            if self.streak == 3 {
                (self.lagging, self.streak) = (!self.lagging, 0);
            }
        }
        self.lagging
    }

    pub(crate) fn lagging(&self) -> bool {
        self.lagging
    }
}
