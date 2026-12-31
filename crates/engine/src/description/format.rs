// SPDX-License-Identifier: Apache-2.0
//! The version of a robot's or a station's description, and the `sim:`
//! elements the format has. An element the list does not hold is read by
//! nothing, which is said rather than refused.

use crate::messages::Message;
use roxmltree::Node;
use sweepersim_error::Error;

/// The version of the descriptions this program reads.
pub(crate) const VERSION: u64 = 1;

const SIM: &str = "urn:iot-liberator:sim";

/// Which description is read, for the sentence that refuses it.
#[derive(Clone, Copy)]
pub(crate) enum Described {
    Robot,
    Station,
}

/// Refuses a `model` whose `sim:version` is newer than this program. One
/// without it is the first version.
pub(crate) fn check_version(model: Node<'_, '_>, kind: Described) -> Result<(), Error> {
    let mut found = model
        .children()
        .filter(|n| n.has_tag_name((SIM, "version")));
    let Some(first) = found.next() else {
        return Ok(());
    };
    if found.next().is_some() {
        return Err(Error::damaged("sim:version: given twice"));
    }
    match first.text().and_then(|t| t.trim().parse::<u64>().ok()) {
        Some(VERSION) => Ok(()),
        Some(version) if version > VERSION => Err(Error::newer(
            match kind {
                Described::Robot => Message::FormatRobotNewer { version },
                Described::Station => Message::FormatStationNewer { version },
            }
            .text(),
        )),
        _ => Err(Error::damaged(
            "sim:version: expected a whole number from 1",
        )),
    }
}

/// The `sim:` elements under each parent, the parent named as in the file.
/// Those no code reads are figures a description records for its readers.
const ELEMENTS: &[(&str, &str)] = &[
    ("collision", "bearing_offset"),
    ("model", "version actuators_and_dynamics beacon board circuits cleaning_mechanisms contacts floor_friction \
               motor_feedback pilot power_and_battery processors profile sensors station supply track_width \
               wheel_motor wires"),
    ("imu", "noise_enabled"),
    ("angular_velocity", "latency"),
    ("linear_acceleration", "latency"),
    ("x", "scale_error"),
    ("y", "scale_error"),
    ("z", "scale_error"),
    ("joint", "angular_coverage_rad encoder left_switch_angle_range release_displacement right_switch_angle_range rotor_inertia \
               trigger_directions trigger_displacement wheel_drop_switch_trigger"),
    ("sensor", "adc_response beam beam_elevation_deg blind_bins blind_sector_deg cap_radius clock_error finish fov_rad lens_offset noise_seed phase_deg \
                qmc range_noise receiver_xy sector_time threshold_trigger vibration zero_error_deg"),
    ("sim:actuators_and_dynamics", "max_angular_velocity max_climbable_step max_linear_velocity_firmware \
                                    nominal_voltage"),
    ("sim:adc_response", "counts edge_radius knot_spacing_mm miss_counts near_counts"),
    ("sim:battery_feedback", "adc_v ambient_c charge_a_per_v charged_v charger_efficiency current_phase \
        discharge_a_per_v id_phase initial_soc input_scale_a input_scale_v knee_soc knee_v nominal_soc ntc_beta_k \
        pack_id_v pack_scale_v pilot_divider resistance_ohm rtc_epoch rtc_hz rtc_marker thermal_k_per_w thermal_tau_s \
        voltage_phase"),
    ("sim:beacon", "centre_overlap inner_left inner_right outer_left outer_right timing_us"),
    ("sim:beam", "divergence_deg merge_step wavelength_nm"),
    ("sim:characteristics", "counts_per_ut min_mv noise_rms_ut offset_limit_ut self_test_us self_test_ut trim_step"),
    ("sim:charger", "current_a voltage_v"),
    ("sim:charging_contacts", "count left right size"),
    ("sim:circuits", "circuit"),
    ("sim:cleaning_mechanisms", "main_brush mop_module side_brush side_brushes"),
    ("sim:contacts", "left min_compression min_overlap_m2 right size travel"),
    ("sim:docking_ir_system", "electrical_channels max_detection_range receivers top_omnidirectional_beacon"),
    ("sim:electrical_channels", "front_left front_right right_side top"),
    ("sim:encoder", "sample_rate_hz ticks_per_wheel_revolution type"),
    ("sim:finish", "incidence_deg lost_pct range_offset_mm"),
    ("sim:front_center", "fov_rad position yaw_rad"),
    ("sim:front_left", "fov_rad position range vertical_fov_rad yaw_rad"),
    ("sim:front_right", "fov_rad position range vertical_fov_rad yaw_rad"),
    ("sim:right_side", "fov_rad position range vertical_fov_rad yaw_rad"),
    ("sim:top", "fov_rad position range vertical_fov_rad yaw_rad"),
    ("sim:inner_left", "code fov_rad position range vertical_fov_rad yaw_rad"),
    ("sim:inner_right", "code fov_rad position range vertical_fov_rad yaw_rad"),
    ("sim:outer_left", "code fov_rad position range vertical_fov_rad yaw_rad"),
    ("sim:outer_right", "code fov_rad position range vertical_fov_rad yaw_rad"),
    ("sim:magnetic_strip_sensors", "count"),
    ("sim:main_brush", "diameter floating_deck_travel position rpm width"),
    ("sim:mop_module", "attached contact_length contact_width disables_main_brush mass_empty mass_plate_and_wipe \
        normal_downforce position pump_flow_levels_ml_per_min tray_and_cloth_mass water_capacity_max"),
    ("sim:motor_feedback", "current_ma fan_counts fan_tach_hz main_brush_counts rotor_dynamics side_brush_counts \
                            wheel_counts"),
    ("sim:power_and_battery", "battery_feedback capacity_mah capacity_wh charger chemistry power_consumption_watts \
        return_to_dock_soc_threshold voltage_cutoff voltage_full voltage_nominal"),
    ("sim:processors", "processor"),
    ("sim:qmc", "characteristics trim"),
    ("sim:range_noise", "ray_mm turn_mm"),
    ("sim:receivers", "front_center front_left front_right right_side"),
    ("sim:rotor_dynamics", "airflow_restriction extra_drag_nm fan_pulses_per_turn inertia_kg_m2 reference_v stall_a"),
    ("sim:sensors", "charging_contacts docking_ir_system magnetic_strip_sensors switches"),
    ("sim:side_brush", "blade_yaw blades position rpm_normal rpm_wall_follow sweep_radius"),
    ("sim:side_brushes", "blade_yaw blades left_position right_position rpm_normal rpm_wall_follow sweep_radius"),
    ("sim:switches", "revision"),
    ("sim:top_omnidirectional_beacon", "fov_rad position"),
    ("sim:vibration", "active_rms enabled fan_rms gyro_rms gyro_turning_rms rest_rms turning_rms"),
    ("sim:wheel_motor", "back_emf_v_per_rad_s reference_v resistance_ohm torque_nm_per_a"),
    ("sim:wires", "wire"),
];

/// Where the file chooses the names: a floor surface of its own, and a mode of
/// the power consumption.
const NAMED_BY_THE_FILE: [&str; 2] = ["sim:floor_friction", "sim:power_consumption_watts"];

fn has(parent: &str, child: &str) -> bool {
    ELEMENTS
        .iter()
        .any(|(name, list)| *name == parent && list.split_ascii_whitespace().any(|e| e == child))
}

/// No description nests this deep; what lies below is not looked at.
const DEEPEST: usize = 32;
/// The most elements one call names.
const MOST: usize = 100;

/// An element and its ancestors up to `model`, as `tag name/sim:tag`.
fn path(element: Node<'_, '_>, model: Node<'_, '_>) -> String {
    let steps = element
        .ancestors()
        .take_while(|node| *node != model)
        .map(|node| {
            let tag = node.tag_name().name();
            match (
                node.tag_name().namespace() == Some(SIM),
                node.attribute("name"),
            ) {
                (true, _) => format!("sim:{tag}"),
                (false, Some(own)) => format!("{tag} {own}"),
                (false, None) => tag.to_string(),
            }
        });
    let mut steps: Vec<String> = steps.collect();
    steps.reverse();
    steps.join("/")
}

/// The elements of `model` that nothing reads, each by its path, in the file's
/// order.
pub(crate) fn unread(model: Node<'_, '_>) -> Vec<String> {
    let mut found = Vec::new();
    // Without recursion: a file of a user may nest without end.
    let mut open = vec![(model, 0, false)];
    while let Some((node, depth, surface)) = open.pop() {
        let own = node.tag_name().name();
        let name = if depth == 0 {
            "model".to_string()
        } else if node.tag_name().namespace() == Some(SIM) {
            format!("sim:{own}")
        } else {
            own.to_string()
        };
        let chosen = NAMED_BY_THE_FILE.contains(&name.as_str());
        for child in node.children().filter(Node::is_element) {
            let tag = child.tag_name().name();
            let known = if surface {
                matches!(tag, "mu_static" | "mu_kinetic")
            } else if name.starts_with("sim:") {
                chosen || has(&name, tag)
            } else {
                child.tag_name().namespace() != Some(SIM) || has(&name, tag)
            };
            if !known {
                found.push(child);
            } else if depth < DEEPEST {
                open.push((child, depth + 1, name == "sim:floor_friction"));
            }
        }
    }
    found.sort_by_key(|node| node.range().start);
    found
        .into_iter()
        .take(MOST)
        .map(|node| path(node, model))
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_description_that_nests_without_end_takes_no_more_than_it_holds() {
        let text = format!(
            "<m>{}{}<sim:x xmlns:sim=\"{SIM}\"/></m>",
            "<a>".repeat(20_000),
            "</a>".repeat(20_000)
        );
        let document = roxmltree::Document::parse(&text).unwrap();
        let (named, peak) = sweepersim_mutated_input::peak(|| unread(document.root_element()));
        assert_eq!(named, ["sim:x"]);
        assert!(peak < 1 << 20, "{peak}");
    }
}
