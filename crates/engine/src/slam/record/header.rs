// SPDX-License-Identifier: Apache-2.0
//! The header's lines, from the robot's description.

// ── The robot model's numbers, for the header ───────────────────────

/// The `H` lines for a robot model and the scene file's base name.
/// Everything comes from the model's public data (`description::Robot`,
/// `lidar::Sensor`). The sector rule is
/// `Sensor::sector_step`; only its time constant is written.
pub fn header_for(
    robot: &crate::description::Robot,
    model: &str,
    scene: &str,
) -> Vec<Vec<(String, String)>> {
    let kv = |pairs: Vec<(&str, String)>| -> Vec<(String, String)> {
        pairs.into_iter().map(|(k, v)| (k.to_string(), v)).collect()
    };
    let mut lines = vec![kv(vec![
        ("model", model.to_string()),
        ("scene", scene.to_string()),
        ("ap_hz", "24000000".into()),
        ("mcu_hz", "72000000".into()),
    ])];
    let s = robot.scanner();
    if let Some(lds) = robot.model.sensors.iter().find(|x| x.name == "lds") {
        let link = robot.model.links[lds.link].pose;
        // Along the chassis axes, from the axle midpoint (the pose origin).
        let axle_x = (robot
            .model
            .joints
            .iter()
            .find(|j| j.name == "drive_left")
            .map_or(0.0, |j| j.origin[0])
            + robot
                .model
                .joints
                .iter()
                .find(|j| j.name == "drive_right")
                .map_or(0.0, |j| j.origin[0]))
            / 2.0;
        lines.push(kv(vec![
            ("lds_x_m", format!("{}", s.forward)),
            ("lds_y_m", format!("{}", link[1] + lds.pose[1])),
            ("lds_z_m", format!("{}", link[2] + lds.pose[2])),
            (
                "lds_model_x_m",
                format!("{}", link[0] + lds.pose[0] - axle_x),
            ),
        ]));
    }
    lines.push(kv(vec![
        ("lds_enabled", format!("{}", u8::from(s.enabled))),
        ("lds_rotation", "clockwise".into()),
        ("lds_phase_rad", format!("{}", s.phase)),
        ("lds_bins", format!("{}", s.bins)),
        ("lds_rev_per_s", format!("{}", s.hz)),
        ("lds_range_min_m", format!("{}", s.range_min)),
        ("lds_range_max_m", format!("{}", s.range)),
        ("lds_lens_radius_m", format!("{}", s.lens[0])),
        ("lds_lens_tilt_rad", format!("{}", s.lens[1])),
        ("lds_sector_time_s", format!("{}", s.sector_time)),
    ]));
    let joint = |name: &str| robot.model.joints.iter().find(|j| j.name == name);
    if let (Some(l), Some(r)) = (joint("drive_left"), joint("drive_right")) {
        let per_count = |j: &crate::description::Joint, ticks: f64| {
            robot.model.links[j.child].collisions.iter().find_map(|c| {
                match (c.name.as_str(), c.shape) {
                    ("tyre", crate::description::Shape::Cylinder { radius, .. }) => {
                        Some(std::f64::consts::TAU * radius / ticks)
                    }
                    _ => None,
                }
            })
        };
        let [tl, tr] = robot.model.encoder_ticks;
        let mut pairs = vec![(
            "wheel_track_m",
            format!("{}", (l.origin[1] - r.origin[1]).abs()),
        )];
        if let (Some(a), Some(b)) = (per_count(l, tl), per_count(r, tr)) {
            pairs.push(("wheel_left_m_per_count", format!("{a}")));
            pairs.push(("wheel_right_m_per_count", format!("{b}")));
        }
        pairs.push(("encoder_counts_per_rev", format!("{tl} {tr}")));
        lines.push(kv(pairs));
    }
    lines
}
