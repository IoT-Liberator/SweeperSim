// SPDX-License-Identifier: Apache-2.0
//! From the integrated motion to what the sensors report: floor and wall
//! receivers, encoder edges, and the instants at which levels cross.

use super::*;

// ── geometry ────────────────────────────────────────────────────────

/// Rz(yaw) · Ry(pitch) · Rx(roll), the convention of the robot model.
pub(super) fn rotation(roll: f64, pitch: f64, yaw: f64) -> [[f64; 3]; 3] {
    let (sr, cr) = roll.sin_cos();
    let (sp, cp) = pitch.sin_cos();
    let (sy, cy) = yaw.sin_cos();
    [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]
}

pub(super) fn apply(m: &[[f64; 3]; 3], v: [f64; 3]) -> [f64; 3] {
    std::array::from_fn(|i| m[i][0] * v[0] + m[i][1] * v[1] + m[i][2] * v[2])
}

/// The transpose rotates back.
pub(super) fn unapply(m: &[[f64; 3]; 3], v: [f64; 3]) -> [f64; 3] {
    std::array::from_fn(|i| m[0][i] * v[0] + m[1][i] * v[1] + m[2][i] * v[2])
}

/// Distance along a ray in the world frame to the first wall box within
/// `max`, m: 0 when the origin is inside one. The boxes are the scene's
/// mechanical walls and unknown cells; the direction need not be unit.
pub(super) fn wall_ray(
    walls: &[dynamics::Block],
    origin: [f64; 3],
    direction: [f64; 3],
    max: f64,
) -> Option<f64> {
    let norm = direction.iter().map(|d| d * d).sum::<f64>().sqrt();
    if !(norm > 0.0 && norm.is_finite()) {
        return None;
    }
    let direction = direction.map(|d| d / norm);
    walls
        .iter()
        .filter_map(|b| {
            // Cheap plan-view rejection before the slab test.
            let reach = b.half[0].hypot(b.half[1]) + max;
            if (b.center[0] - origin[0]).hypot(b.center[1] - origin[1]) > reach {
                return None;
            }
            // Into the box's own frame: rotation about Z by -yaw.
            let (sin, cos) = (-b.yaw).sin_cos();
            let turn = |v: [f64; 3]| [cos * v[0] - sin * v[1], sin * v[0] + cos * v[1], v[2]];
            let o = turn(std::array::from_fn(|k| origin[k] - b.center[k]));
            let d = turn(direction);
            let (mut near, mut far) = (0.0f64, max);
            for k in 0..3 {
                if d[k].abs() < 1e-12 {
                    if o[k].abs() > b.half[k] {
                        return None;
                    }
                    continue;
                }
                let (t0, t1) = ((-b.half[k] - o[k]) / d[k], (b.half[k] - o[k]) / d[k]);
                near = near.max(t0.min(t1));
                far = far.min(t0.max(t1));
                if near > far {
                    return None;
                }
            }
            Some(near)
        })
        .min_by(f64::total_cmp)
}

/// The ADC counts the receiver puts out for a ray of `distance` metres, as
/// the model's curve has it: linear between knots, the near code for a
/// return nearer than the first knot after zero, the miss code for no
/// return or one beyond the last knot.
pub(super) fn wall_code(response: &description::WallResponse, distance: Option<f64>) -> u16 {
    let Some(mm) = distance.map(|d| d * 1000.0) else {
        return response.miss;
    };
    let last = (response.counts.len() - 1) as f64 * response.spacing;
    if mm < response.spacing {
        return response.near;
    }
    if mm > last {
        return response.miss;
    }
    let knot = ((mm / response.spacing) as usize).min(response.counts.len() - 2);
    let (a, b) = (response.counts[knot], response.counts[knot + 1]);
    let along = mm / response.spacing - knot as f64;
    (a + (b - a) * along).round().clamp(0.0, 4095.0) as u16
}

/// The receiver's output as a share of full scale, in the 4096 steps the
/// description's curve is given in.
pub(super) fn wall_level(response: &description::WallResponse, distance: Option<f64>) -> f64 {
    f64::from(wall_code(response, distance)) / 4096.
}

/// One floor sensor's beam.
pub(super) struct FloorRay {
    /// Position and viewing direction in the model frame about the axle.
    pub(super) at: [f64; 3],
    pub(super) look: [f64; 3],
    pub(super) range: f64,
    /// The range beyond which there is no floor.
    pub(super) threshold: f64,
}

/// Where the robot's sensors sit, from its model. Positions are relative
/// to the axle midpoint on the floor, in the body frame.
pub(super) struct Fit {
    /// Model and unloaded spring heights for the physics viewer.
    pub(super) model: u32,
    pub(super) spring_reference: [f64; 2],
    /// The axle midpoint on the floor in the model frame.
    pub(super) axle: [f64; 3],
    /// Rolling radius of each drive wheel and rim travel per pulse, m.
    pub(super) wheel: [f64; 2],
    pub(super) pitch: [f64; 2],
    pub(super) imu: [f64; 3],
    pub(super) scanner: [f64; 3],
    /// The floor sensors in the description's order.
    pub(super) floor: Vec<FloorRay>,
    pub(super) bumper_trigger: f64,
    /// Where the closed switches open again, m; at most the trigger.
    pub(super) bumper_release: f64,
    pub(super) wheel_drop: [f64; 2],
    pub(super) lds_cap: Option<f64>,
    /// Static tyre friction of the first named floor surface: every floor's,
    /// except the floor regions a scene's surface file gives a surface of
    /// their own (see `scene::geometry_files`), whose coefficient is read from
    /// the same table when the scene loads.
    pub(super) floor_friction: f64,
    /// The wall-follow receiver, when the model says how it reaches the MCU.
    pub(super) wall: Option<WallFit>,
}

/// The wall-follow sensor: one ray, and its conversion to ADC counts.
pub(super) struct WallFit {
    /// Ray origin relative to the axle midpoint, body frame, and direction.
    pub(super) position: [f64; 3],
    pub(super) look: [f64; 3],
    /// Longest distance the ray measures, m (the response's reach plus
    /// `edge`).
    pub(super) range: f64,
    /// Length of the beam's path inside the navigation software's robot
    /// circle (radius from interoperability analysis), m: subtracted from the ray length to give the reported
    /// distance.
    pub(super) edge: f64,
    pub(super) response: description::WallResponse,
}

/// Length of the part of the ray from `origin` along `look` (plan view, body
/// frame about the robot centre) that lies inside the circle of `radius`:
/// the distance to the point where the beam leaves it. Zero when the origin
/// is outside the circle or the beam never meets it.
pub(super) fn edge_offset(origin: [f64; 3], look: [f64; 3], radius: f64) -> f64 {
    let norm = look[0].hypot(look[1]);
    let (ux, uy) = (look[0] / norm, look[1] / norm);
    let along = origin[0] * ux + origin[1] * uy;
    let inside = origin[0] * origin[0] + origin[1] * origin[1];
    let disc = along * along - inside + radius * radius;
    if !(norm > 0.0) || inside >= radius * radius || disc <= 0.0 {
        return 0.0;
    }
    disc.sqrt() - along
}

impl Fit {
    pub(super) fn new(model: &description::Model) -> Self {
        let joint = |name: &str| model.joints.iter().find(|j| j.name == name);
        let drive =
            ["drive_left", "drive_right"].map(|n| joint(n).expect("checked by Model::parse"));
        let axle = [
            (drive[0].origin[0] + drive[1].origin[0]) / 2.0,
            (drive[0].origin[1] + drive[1].origin[1]) / 2.0,
            0.0,
        ];
        let wheel = drive.map(|d| {
            model.links[d.child]
                .collisions
                .iter()
                .find_map(|c| match (c.name.as_str(), c.shape) {
                    ("tyre", description::Shape::Cylinder { radius, .. }) => Some(radius),
                    _ => None,
                })
                .expect("checked by Model::parse")
        });
        let pitch =
            std::array::from_fn(|i| std::f64::consts::TAU * wheel[i] / model.encoder_ticks[i]);
        // A sensor's pose in the model frame, from its link's pose.
        let place = |sensor: &description::Sensor| {
            let link = model.links[sensor.link].pose;
            let frame = rotation(link[3], link[4], link[5]);
            let [x, y, z, roll, pitch, yaw] = sensor.pose;
            let at = apply(&frame, [x, y, z]);
            let position = std::array::from_fn(|i| link[i] + at[i] - axle[i]);
            let look = apply(&frame, apply(&rotation(roll, pitch, yaw), [1.0, 0.0, 0.0]));
            (position, look)
        };
        let named = |name: &str| model.sensors.iter().find(|s| s.name == name);
        let floor = model
            .sensors
            .iter()
            .filter(|s| s.name.starts_with("cliff_"))
            .map(|s| {
                let (position, look) = place(s);
                let range = s.lidar.map_or(0.1, |l| l.range[1]);
                FloorRay {
                    at: position,
                    look,
                    range,
                    threshold: s.threshold.unwrap_or(range),
                }
            })
            .collect();
        Self {
            model: model.profile,
            spring_reference: std::array::from_fn(|i| {
                let name = ["suspension_left", "suspension_right"][i];
                let joint = joint(name).expect("checked by Model::parse");
                model.travel()[i].height(joint.spring_reference)
            }),
            axle,
            wheel,
            pitch,
            imu: named("imu").map_or([0.0; 3], |s| place(s).0),
            scanner: named("lds").map_or([0.0; 3], |s| place(s).0),
            floor,
            bumper_trigger: model.bumper_trigger,
            bumper_release: model.bumper_release,
            wheel_drop: model.wheel_drop_trigger,
            lds_cap: model.lds_cap_trigger,
            floor_friction: model.floor_friction.first().map_or(0.7, |f| f.1[0]),
            wall: named("wall_follow").and_then(|s| {
                let (position, look) = place(s);
                let response = s.wall.clone()?;
                // The model origin lies on the axle line, so the sensor's
                // plan position about the axle midpoint is also about the
                // robot centre that radius is measured from.
                let edge = response
                    .edge_radius
                    .map_or(0.0, |r| edge_offset(position, look, r));
                Some(WallFit {
                    position,
                    look,
                    range: s.lidar.map_or(0.1, |l| l.range[1]) + edge,
                    edge,
                    response,
                })
            }),
        }
    }
}

/// How the robot moves over one span: linear between its ends, as the
/// integrator moves it.
#[derive(Clone, Copy, Debug)]
pub(super) struct Path {
    pub(super) start: u64,
    pub(super) from: Body,
    pub(super) to: Body,
}

impl Path {
    pub(super) fn still(body: Body) -> Self {
        Self {
            start: 0,
            from: body,
            to: body,
        }
    }

    pub(super) fn at(&self, tick: u64) -> Body {
        let f = (tick.saturating_sub(self.start) as f64 / SPAN as f64).min(1.0);
        self.from.lerp(&self.to, f)
    }
}

/// Floor sensors a robot may have; the bits of their levels.
pub(super) const FLOOR_MAX: usize = crate::pins::CLIFF_MAX;

/// What the sensors measure at one instant, before thresholds.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(super) struct Reading {
    /// Wheel angles relative to their hubs, rad.
    pub(super) angle: [f64; 2],
    /// Suspension heights and scanner cap joint coordinate in metres (down
    /// negative).
    pub(super) suspension: [f64; 2],
    pub(super) cap: Option<f64>,
    /// Bumper shell displacement, m, positive pushed in, and the lateral
    /// position of the contact that pushes it.
    pub(super) bumper: f64,
    /// The shell has passed the trigger and not yet come back past the
    /// release: its switches are operated.
    pub(super) clicked: bool,
    pub(super) side: Option<f64>,
    /// Floor sensor ranges, m; the full range when nothing is in view.
    pub(super) floor: [f64; FLOOR_MAX],
    /// Wall-follow ray length, m; none when it meets no wall within range.
    pub(super) wall: Option<f64>,
}

/// Contacts at a boundary. The switch events update them within the span.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(super) struct Touch {
    /// Some part of the robot touches a wall or unknown space.
    pub(super) contact: bool,
    pub(super) wheel_drop: [bool; 2],
    pub(super) lds_cap: Option<bool>,
}

/// The switch and floor sensor levels for one reading.
pub(super) fn levels(fit: &Fit, r: &Reading) -> (u8, u8) {
    let mut switches = 0;
    if let Some(y) = r.side {
        switches |= u8::from(r.clicked && y >= -CENTRE_BAND);
        switches |= u8::from(r.clicked && y <= CENTRE_BAND) << 1;
    }
    let mut missing = 0;
    for (i, sensor) in fit.floor.iter().enumerate() {
        missing |= u8::from(r.floor[i] > sensor.threshold) << i;
    }
    (switches, missing)
}

/// A single-channel disc with an unmeasured initial phase at the
/// centre of a dark half-pitch. Integrate the signed wheel coordinate.
/// A reversal retraces the same slots. Repeated motion inside a gap
/// cannot accumulate a fictitious edge. The speed within one span is
/// approximated by the actual angular displacement divided by its time.
pub(super) fn encoder_slots(
    wheel: usize,
    now: u64,
    start: f64,
    end: f64,
    events: &mut Vec<Event>,
) -> u64 {
    // A solver that blew up must not count edges for ever.
    if !(end - start).is_finite() || (end - start).abs() > 1e3 {
        return 0;
    }
    // Coordinates in pitches, with half-open intervals at slot boundaries.
    let a = 2. * start + 0.5;
    let b = 2. * end + 0.5;
    let mut slot = a.floor() as i64;
    let last = b.floor() as i64;
    let mut rises = 0;
    while slot != last {
        let next = if last > slot { slot + 1 } else { slot - 1 };
        let boundary = slot.max(next) as f64;
        let fraction = (boundary - a) / (b - a);
        let high = next & 1 != 0;
        events.push(Event {
            tick: now + ((fraction * SPAN as f64) as u64).min(SPAN - 1),
            signal: Signal::Encoder { wheel, high },
        });
        rises += u64::from(high);
        slot = next;
    }
    rises
}

/// Tick in `[start, start + SPAN)` at which a quantity going linearly
/// from `a` to `b` over the span reaches `level`; the middle of the span
/// when it does not pass it.
pub(super) fn crossing(start: u64, a: f64, b: f64, level: f64) -> u64 {
    let f = if (a < level) != (b < level) {
        ((level - a) / (b - a)).clamp(0.0, 1.0)
    } else {
        0.5
    };
    start + ((f * SPAN as f64) as u64).min(SPAN - 1)
}

/// A wheel's height and a cap's coordinate decrease on extension or compression. Compare
/// positive travel to each trigger so equality has the same meaning as in
/// `crossing`. On reset re-assert held switches and recover any later edge
/// from the retained physical span, without looking ahead on the new board.
pub(super) fn travel_events(
    fit: &Fit,
    start: u64,
    before: &Reading,
    after: &Reading,
    reset_at: Option<u64>,
    events: &mut Vec<Event>,
) {
    let mut relay = |a: f64, b: f64, threshold: f64, signal: &dyn Fn(bool) -> Signal| {
        let (was, is) = (a >= threshold, b >= threshold);
        let edge = (was != is).then(|| crossing(start, a, b, threshold));
        if let Some(now) = reset_at {
            let held = if edge.is_some_and(|t| t <= now) {
                is
            } else {
                was
            };
            // The bench restores its last driven levels. A release due at
            // this very tick may still have been pending on the old board.
            if held || edge == Some(now) {
                events.push(Event {
                    tick: now,
                    signal: signal(held),
                });
            }
        }
        if let Some(tick) = edge.filter(|&t| reset_at.is_none_or(|now| t > now)) {
            events.push(Event {
                tick,
                signal: signal(is),
            });
        }
    };
    for side in 0..2 {
        relay(
            -before.suspension[side],
            -after.suspension[side],
            -fit.wheel_drop[side],
            &|lifted| Signal::Drop { side, lifted },
        );
    }
    if let (Some(a), Some(b), Some(trigger)) = (before.cap, after.cap, fit.lds_cap) {
        relay(-a, -b, trigger, &|pressed| Signal::Cap { pressed });
    }
}
