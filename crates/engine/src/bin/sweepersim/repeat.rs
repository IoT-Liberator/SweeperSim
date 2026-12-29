// SPDX-License-Identifier: Apache-2.0
//! `sweepersim repeat`: one cleaning under several noise seeds, so that runs
//! are compared by their spread. Every figure comes from a run's recording,
//! so a recording from elsewhere in the same format stands beside them.

use super::mcp::{library::Scene, record::Record};
use super::{exit, Exit};
use serde_json::{json, Value};
use std::sync::Arc;
use sweepersim_engine::host::RobotFacts;

/// What is compared of one run.
#[derive(Clone, Debug, PartialEq)]
struct Figures {
    /// Virtual length of the recording.
    length_s: f64,
    /// When the last phase began: the run's length is the `--for` given, so
    /// this says how long the robot took.
    end_at_s: Option<f64>,
    end: String,
    distance_m: f64,
    covered_m2: f64,
    pose_error_m: Option<f64>,
    bumps: f64,
}

fn figures(recording: &str, scene: Arc<Scene>, robot: &RobotFacts, start: [f64; 3]) -> Result<Figures, String> {
    todo!()
}

fn table(runs: &[(String, Figures)], beside: &[(String, Figures)]) -> String {
    todo!()
}

pub fn run(args: &[String]) -> Exit {
    todo!()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn measured(distance_m: f64, end: &str) -> Figures {
        Figures {
            length_s: 600.0,
            end_at_s: Some(distance_m * 10.0),
            end: end.into(),
            distance_m,
            covered_m2: 3.0,
            pose_error_m: None,
            bumps: 2.0,
        }
    }

    #[test]
    fn the_figures_are_those_the_recording_holds() {
        let truth = |ms: u64, x: f64| {
            format!(r#"{{"record":"event","type":"truth","t_ns":{ms}000000,"truth":{{"at_ns":{ms}000000,"pose":{{"x":{x},"y":1.0,"yaw":0.0}}}}}}"#)
        };
        let console = |ms: u64, text: &str| {
            format!(r#"{{"record":"event","type":"console","t_ns":{ms}000000,"text":"{text}"}}"#)
        };
        let bumper = r#"{"record":"event","type":"sensor","t_ns":1500000000,"sensor":{"sensor":"bumper.left","value":{"kind":"bumper","active":true}}}"#;
        let recording = [
            r#"{"record":"session","seed":1}"#.to_string(),
            truth(1000, 1.0),
            console(1000, "@phase clean"),
            bumper.into(),
            truth(2000, 1.5),
            console(2000, "@pose 0.8 0.0 0.0"),
            console(2500, "@phase docked"),
            r#"{"record":"summary","virtual_s":3.0}"#.into(),
        ]
        .join("\n");
        let scene = Scene::from_file(std::path::Path::new(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../scenes/bathroom/bathroom.json"
        )))
        .unwrap();
        let robot = sweepersim_engine::host::robot_facts("switchbot_k10_plus").unwrap();
        let got = figures(&recording, Arc::new(scene), &robot, [1.0, 1.0, 0.0]).unwrap();
        assert_eq!((got.length_s, got.end_at_s, got.end.as_str(), got.bumps), (3.0, Some(2.5), "docked", 1.0));
        assert!((got.distance_m - 0.5).abs() < 1e-9 && got.covered_m2 > 0.0);
        // Believed 0.8 m ahead of the start, truly 0.5 m.
        assert!((got.pose_error_m.unwrap() - 0.3).abs() < 1e-3);
    }

    #[test]
    fn the_table_gives_median_and_range_and_keeps_recordings_apart() {
        let runs = [3.0, 1.0, 5.0, 2.0].map(|d| (format!("seed {d}"), measured(d, "docked")));
        let text = table(&runs, &[("real".into(), measured(9.0, "stuck"))]);
        let row = |name: &str| {
            let line = text.lines().find(|l| l.starts_with(name)).unwrap_or_else(|| panic!("no {name}:\n{text}"));
            line.split_whitespace().map(String::from).collect::<Vec<_>>()
        };
        assert_eq!(row("median")[1..], ["600", "25", "2.50", "3.00", "-", "2", "docked", "4/4"]);
        assert_eq!(row("smallest")[1..5], ["600", "10", "1.00", "3.00"]);
        assert_eq!(row("largest")[1..4], ["600", "50", "5.00"]);
        // The recording is not one of the runs.
        assert_eq!(row("real")[1..4], ["600", "90", "9.00"]);
    }
}
