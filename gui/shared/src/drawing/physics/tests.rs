// SPDX-License-Identifier: Apache-2.0
use super::*;
use crate::physics::{Lane, Trace};

#[derive(Default)]
struct Drawn {
    texts: Vec<(P, String, Ink)>,
    lines: Vec<(Vec<P>, Ink)>,
}
impl Surface for Drawn {
    fn line(&mut self, _: P, _: P, _: Ink, _: f64) {}
    fn rect(&mut self, _: P, _: f64, _: f64, _: Ink) {}
    fn disc(&mut self, _: P, _: f64, _: Ink) {}
    fn polygon(&mut self, _: &[P], _: Ink) {}
    fn polyline(&mut self, points: &[P], c: Ink, _: f64) {
        self.lines.push((points.to_vec(), c));
    }
    fn text(&mut self, at: P, text: &str, _: f64, c: Ink, _: f64) {
        self.texts.push((at, text.to_owned(), c));
    }
    fn width(&mut self, text: &str, size: f64) -> f64 {
        text.chars().count() as f64 * size * 0.55
    }
}

/// Two lines alike, each with a loss in the middle.
fn lane(digital: bool, reading: f64) -> Lane {
    let trace = || Trace {
        segments: vec![vec![[0., 1.], [0.4, 1.]], vec![[0.6, 1.], [1., 1.]]],
        reading: Some(reading),
    };
    Lane {
        title: Some("Wheel".into()),
        names: vec![Some("L".into()), Some("R".into())],
        unit: "rpm",
        digital,
        scale: if digital { 1. } else { 1.5 },
        traces: vec![trace(), trace()],
    }
}

#[test]
fn every_lane_draws_both_lines_their_names_and_readings() {
    let plot = Physics {
        lanes: (0..11).map(|i| lane(i == 8, 1.)).collect(),
        span: 5 * HZ as u64,
        message: None,
        losses: vec![],
    };
    let mut drawn = Drawn::default();
    physics(&mut drawn, &plot, 1000., physics_height());
    // Two runs of two lines in each of eleven lanes.
    assert_eq!(drawn.lines.len(), 44);
    assert!(drawn.lines.iter().all(|(points, _)| {
        let x: Vec<f64> = points.iter().map(|p| p.0).collect();
        x[1] - x[0] < 0.5 * 700.
    }));
    let inks = |word: &str| {
        let of_word = drawn.texts.iter().filter(|t| t.1 == word);
        of_word.map(|t| t.2).collect::<Vec<_>>()
    };
    assert_eq!(inks("L"), [Blue; 11]);
    assert_eq!(inks("R"), [Gold; 11]);
    assert_eq!(inks("±1.5").len(), 10);
    assert_eq!(inks("1.000").len(), 20);
    assert_eq!(inks(&s::physics_yes()), [Blue, Gold]);
    for word in ["−5.00 s", "0 s", &s::physics_at_cursor()] {
        assert!(!inks(word).is_empty(), "{word}");
    }
    // Sides that are both slipping stay apart.
    let (blue, gold) = (&drawn.lines[32], &drawn.lines[34]);
    assert_eq!((blue.1, gold.1), (Blue, Gold));
    assert!(gold.0[0].1 - blue.0[0].1 >= 3.);
}

#[test]
fn no_heading_stands_over_one_value_column_as_its_name() {
    let plot = Physics {
        lanes: vec![lane(false, -123.456)],
        span: HZ as u64,
        message: None,
        losses: vec![],
    };
    let mut drawn = Drawn::default();
    physics(&mut drawn, &plot, 1000., 300.);
    let at = |word: &str| {
        let found = drawn.texts.iter().filter(|t| t.1 == word);
        found.map(|t| t.0 .0).collect::<Vec<_>>()
    };
    // "At cursor" heads both columns, and the rate is not above them.
    let columns = at("-123.456");
    let middle = 1000. - READINGS / 2.;
    assert_eq!(at(&s::physics_at_cursor()), [middle]);
    assert!(columns[0] < middle && middle < columns[1], "{columns:?}");
    assert!(at(&s::physics_rapier())[0] < NAMES);
}

#[test]
fn a_reading_stays_where_it_is() {
    let at = |value| {
        let plot = Physics {
            lanes: vec![lane(false, value)],
            span: HZ as u64,
            message: None,
            losses: vec![],
        };
        let mut drawn = Drawn::default();
        physics(&mut drawn, &plot, 900., 300.);
        let readings = drawn
            .texts
            .iter()
            .filter(|t| t.1.contains('.') && t.1.len() >= 5);
        readings.map(|t| t.0).collect::<Vec<_>>()
    };
    assert_eq!(at(0.001), at(-123.456));
    assert_eq!(reading(None, false), s::sensor_value_no_signal());
    assert_eq!(reading(Some(-0.0000001), false), "0.000");
}
