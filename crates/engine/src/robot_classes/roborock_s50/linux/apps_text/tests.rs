// SPDX-License-Identifier: Apache-2.0
use super::*;
use crate::robot_classes::roborock_s50::linux::{Command, Pressed};

/// The apps and the run checks match these lines byte for byte.
#[test]
fn the_apps_text_is_unchanged() {
    let pressed = Pressed { acknowledged: true, any_pressed: false, count: 1, last: Some("KeyA") };
    for (report, text) in [
        (
            Report::CleanPressed { at: 120.000_5, outcome: Ok(pressed) },
            "EXPLORE_BUTTON t_abs=120.000500 acked=True btn_field={'anyPressed': False, 'keyCount': 1, \
             'lastKey': 'KeyA'} btn_error=None",
        ),
        (
            Report::CleanPressed { at: 1.0, outcome: Err("link closed".into()) },
            "EXPLORE_BUTTON t_abs=1.000000 acked=False btn_field=None btn_error=link closed",
        ),
        (Report::Pose { pose: [1.234_56, 2.0, -0.5], rays: 7 }, "POSE x=1.2346 y=2.0000 yaw=-0.5000 rays=7"),
        (Report::Panel { pct: [Some(50.0), None, Some(0.25), None], mcu_ticks: 9 }, "PANEL_HIGH_PCT PB10=50.0 PB3=- PC7=0.2 PB11=- tick=9"),
        (Report::McuReset { source: "IWDG", ticks: 72_000_000, count: 2, at: None }, "MCU_RESET IWDG t_mcu=1.000000s count=2"),
        (Report::Sense { mcu_ticks: 72, values: vec![("sense.wall.adc".into(), 3.0)], at: None }, "SENSE at_ns=1000 sense.wall.adc=3"),
        (Report::McuEvents { rows: vec![[1, 2, 3, 4], [5, 6, 7, 8]], epochs: None }, "MCU_EVENTS [[1,2,3,4],[5,6,7,8]]"),
        (Report::ExploreUnresolved(None), "R16_UNRESOLVED explore btn_error=None"),
        (Report::Refused { why: "expected pause-at NS".into() }, "CONTROL_ERROR expected pause-at NS"),
    ] {
        assert_eq!(line(&report), text);
    }
    assert_eq!(event_rows("[[1,2,3,4],[5,6,7,8]]"), Some(vec![[1, 2, 3, 4], [5, 6, 7, 8]]));
    assert_eq!(event_rows("[[1,2,3]]"), None);
}

#[test]
fn console_input_is_given_in_hexadecimal() {
    assert!(matches!(command("uart0 0a FF10"), Some(Ok(Command::Uart0 { bytes, .. })) if bytes == [0x0a, 0xff, 0x10]));
    for wrong in ["uart0", "uart0 0", "uart0 zz"] {
        assert_eq!(command(wrong).and_then(Result::err), Some("expected uart0 HEXBYTES".into()), "{wrong}");
    }
    assert!(command("  ").is_none());
}
