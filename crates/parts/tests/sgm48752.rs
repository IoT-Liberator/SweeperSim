// SPDX-License-Identifier: MIT OR Apache-2.0
//! The analog switch as its select lines and outputs see it.

use sweepersim_parts::Sgm48752;

#[test]
fn the_select_lines_choose_the_input_of_each_output() {
    let mut part = Sgm48752::default();
    for input in 0..8 {
        part.set_input(input, Some(input as f64));
    }
    assert_eq!(part.volts(0, false, false), Some(0.0));
    assert_eq!(part.volts(1, false, false), Some(4.0));
    // The first select line is bit 0 of the choice.
    assert_eq!(part.volts(0, true, false), Some(1.0));
    assert_eq!(part.volts(0, false, true), Some(2.0));
    assert_eq!(part.volts(1, true, true), Some(7.0));
}
