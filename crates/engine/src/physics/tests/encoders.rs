// SPDX-License-Identifier: Apache-2.0
//! The wheel encoders' edges.

use super::*;

#[test]
fn rocking_inside_a_gap_never_generates_a_count_and_reversal_retraces_the_edge() {
    let mut events = Vec::new();
    for i in 0..100 {
        let at = if i % 2 == 0 { 0.24 } else { -0.24 };
        assert_eq!(encoder_slots(0, i * SPAN, at, -at, &mut events), 0);
    }
    assert!(events.is_empty());
    assert_eq!(encoder_slots(0, 0, 0., 0.5, &mut events), 1);
    assert_eq!(encoder_slots(0, SPAN, 0.5, 0., &mut events), 0);
    assert_eq!(encoder_slots(0, 2 * SPAN, 0., -0.5, &mut events), 1);
    for (i, event) in events.iter().enumerate() {
        assert_eq!(event.tick, (i as u64) * SPAN + SPAN / 2);
        assert_eq!(
            event.signal,
            Signal::Encoder {
                wheel: 0,
                high: i != 1
            }
        );
    }
}

#[test]
fn powered_encoder_counts_follow_each_rotor_even_when_the_body_cannot_translate() {
    let mut w = Worker::new();
    w.handle(Request::NoTraction);
    w.handle(Request::BlockWheel {
        side: 1,
        blocked: true,
    });
    let start = w.dynamics.state().wheels;
    let mut rises = [0; 2];
    for i in 0..400 {
        let (events, ..) = w.integrate(i * SPAN, [1.; 2], Some(15.6));
        for e in events {
            if let Signal::Encoder { wheel, high: true } = e.signal {
                rises[wheel] += 1;
            }
        }
    }
    let state = w.dynamics.state();
    assert!(state.wheels[0].slipping && state.wheels[0].speed > 1.);
    assert!(state.axle[0].hypot(state.axle[1]) < 0.001);
    assert_eq!(rises[1], 0);
    assert_eq!(rises, w.pulses);
    for i in 0..2 {
        let pitches = (state.wheels[i].angle - start[i].angle) * w.fit.wheel[i] / w.fit.pitch[i];
        assert!((rises[i] as f64 - pitches).abs() < 1.);
    }
}

#[test]
fn encoder_edges_follow_the_wheel_in_both_directions() {
    let mut w = Worker::new();
    let (mut now, mut events) = (0, Vec::new());
    let mut travel = [0.0; 2];
    let mut angle = w.dynamics.state().wheels.map(|s| s.angle);
    let mut turned = [[false; 2]; 2];
    for (spans, duty) in [(400, [0.5, 0.3]), (400, [-0.5, -0.6]), (200, [0.0; 2])] {
        for _ in 0..spans {
            events.extend(steps(&mut w, &mut now, 1, duty));
            let next = w.dynamics.state().wheels.map(|s| s.angle);
            for i in 0..2 {
                travel[i] += (next[i] - angle[i]).abs() * w.fit.wheel[i];
                turned[i][usize::from(next[i] > angle[i])] = true;
            }
            angle = next;
        }
    }
    assert_eq!(turned, [[true; 2]; 2], "both wheels turn both ways");
    for i in 0..2 {
        let edges = channel(&events, |s| match *s {
            Signal::Encoder { wheel, high } if wheel == i => Some(high),
            _ => None,
        });
        // Rising and falling alternate, starting with a rising edge, at
        // strictly increasing ticks.
        assert!(edges.iter().enumerate().all(|(k, e)| e.1 == (k % 2 == 0)));
        assert!(edges.windows(2).all(|p| p[0].0 < p[1].0));
        let rising = edges.iter().filter(|e| e.1).count() as u64;
        let falling = edges.len() as u64 - rising;
        assert!(rising - falling <= 1);
        let expected = travel[i] / w.fit.pitch[i];
        println!(
            "wheel {i}: {rising} pulses for {:.4} m, {expected:.3} pitches",
            travel[i]
        );
        assert!(
            (rising as f64 - expected).abs() < 1.0,
            "{rising} vs {expected}"
        );
        assert_eq!(rising, w.pulses[i]);
    }
}
