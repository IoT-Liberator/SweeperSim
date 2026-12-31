// SPDX-License-Identifier: Apache-2.0
//! The scanner, the other sensors and what each reads.
use super::*;
use crate::host::SCAN_RAYS;
use sweepersim_error::Error;

/// The scanner `lds`, `forward` of the drive axle. Its blind bins and posts and
/// its cap go into `cap`, what it makes of finishes and glass into `finishes`.
pub(super) fn scanner(
    sensor: &Element,
    forward: f64,
    cap: &mut lidar::Cover,
    finishes: &mut Vec<lidar::Answer>,
) -> Result<lidar::Sensor, Error> {
    let bins = sensor.num("lidar/scan/horizontal/samples")?;
    let hz = sensor.num("update_rate")?;
    if !(hz > 0.0) || bins < 1.0 || bins.fract() != 0.0 || bins > SCAN_RAYS as f64 {
        return Err(Error::damaged(format!(
            "LiDAR needs a positive scan rate and a whole sample count of at most {SCAN_RAYS}"
        )));
    }
    for e in sensor
        .elements()
        .filter(|e| e.node.tag_name().namespace() == Some(SIM))
    {
        match e.node.tag_name().name() {
            "blind_bins" => {
                let [first, last] = e.numbers()?;
                if [first, last]
                    .iter()
                    .any(|b| b.fract() != 0. || !(0.0..bins).contains(b))
                {
                    return Err(Error::damaged(format!(
                        "{}: expected two sample indices in 0..{bins}",
                        e.path
                    )));
                }
                cap.fixed.push((first as u64, last as u64));
            }
            "blind_sector_deg" => {
                let [centre, width] = e.numbers()?;
                cap.posts
                    .push((centre.to_radians(), 0.5 * width.to_radians()));
            }
            "cap_radius" => cap.radius = e.number()?,
            "finish" => {
                let answer = finish(&e)?;
                if finishes.iter().any(|a| a.name == answer.name) {
                    return Err(Error::damaged(format!(
                        "{}: {} is given twice",
                        e.path, answer.name
                    )));
                }
                finishes.push(answer);
            }
            "receiver_xy" => cap.receiver = Some(e.numbers()?),
            _ => {}
        }
    }
    // Both are absent on a scanner whose head is not known to
    // have them: the lens then sits on the axis, with no timing.
    let lens = match sensor.sim("lens_offset") {
        Ok(e) => {
            let [radius, degrees] = e.numbers()?;
            if !(0.0..0.05).contains(&radius) {
                return Err(Error::damaged("LiDAR lens offset must be under 50 mm"));
            }
            [radius, degrees.to_radians()]
        }
        Err(_) => [0.0; 2],
    };
    let sector_time = match sensor.sim("sector_time") {
        Ok(e) => e.number()?,
        Err(_) => 0.0,
    };
    let elevation = match sensor.sim("beam_elevation_deg") {
        Ok(e) => {
            let degrees = e.number()?;
            if !(-10.0..=10.0).contains(&degrees) {
                return Err(Error::damaged(format!(
                    "{}: expected an angle from -10 to 10 degrees",
                    e.path
                )));
            }
            degrees.to_radians()
        }
        Err(_) => 0.0,
    };
    let zero_error = match sensor.sim("zero_error_deg") {
        Ok(e) => {
            let degrees = e.number()?;
            if !(-10.0..=10.0).contains(&degrees) {
                return Err(Error::damaged(format!(
                    "{}: expected an angle from -10 to 10 degrees",
                    e.path
                )));
            }
            degrees.to_radians()
        }
        Err(_) => 0.0,
    };
    let phase = match sensor.sim("phase_deg") {
        Ok(e) => {
            let degrees = e.number()?;
            if !(-360.0..=360.0).contains(&degrees) {
                return Err(Error::damaged(format!(
                    "{}: expected an angle from -360 to 360 degrees",
                    e.path
                )));
            }
            degrees.to_radians()
        }
        Err(_) => lidar::DEFAULT_PHASE,
    };
    if cap.fixed.is_empty()
        && !cap.posts.is_empty()
        && (cap.radius <= lens[0] || cap.receiver.is_some_and(|[x, y]| x.hypot(y) >= cap.radius))
    {
        return Err(Error::damaged(
            "LiDAR transmitter and receiver must lie inside the support circle",
        ));
    }
    let beam = sensor.sim("beam").ok().map(|e| {
        let beam = lidar::Beam {
            wavelength: e.sim_num("wavelength_nm")?,
            divergence: e.sim_num("divergence_deg")?.to_radians(),
            merge: e.sim_num("merge_step")?,
        };
        let valid = (400.0..=1600.0).contains(&beam.wavelength)
            && (0.0..0.1).contains(&beam.divergence)
            && (0.0..1.0).contains(&beam.merge);
        valid.then_some(beam).ok_or_else(|| {
            Error::damaged(format!("{}: expected a wavelength of 400..1600 nm, a divergence under 5.7 degrees and a merge step under 1", e.path))
        })
    });
    // A beam of no divergence is the line.
    let beam = beam.transpose()?.filter(|b| b.divergence > 0.0);
    if !(0.0..0.01).contains(&sector_time) {
        return Err(Error::damaged("LiDAR sector time must be under 10 ms"));
    }
    let noise = match sensor.sim("range_noise") {
        Ok(e) => {
            // In millimetres, and millimetres for each metre.
            let part = |tag: &str| -> Result<[f64; 2], Error> {
                let part = e.sim(tag)?;
                let values: [f64; 2] = part.numbers()?;
                if values.iter().any(|v| !(0.0..100.0).contains(v)) {
                    return Err(Error::damaged(format!(
                        "{}: expected two figures from 0 to 100",
                        part.path
                    )));
                }
                Ok(values.map(|v| v / 1000.0))
            };
            lidar::RangeNoise {
                ray: part("ray_mm")?,
                turn: part("turn_mm")?,
            }
        }
        Err(_) => lidar::RangeNoise::default(),
    };
    Ok(lidar::Sensor {
        enabled: true,
        forward,
        phase,
        zero_error,
        range: sensor.num("lidar/range/max")?,
        range_min: sensor.num("lidar/range/min")?,
        hz,
        bins: bins as u64,
        lens,
        sector_time,
        elevation,
        beam,
        noise,
    })
}

/// One `sim:finish`: the table of the share of rays lost, and the offset.
fn finish(element: &Element) -> Result<lidar::Answer, Error> {
    let name = match element.name() {
        lidar::GLASS => lidar::GLASS,
        other => crate::scene::floor_relief::finish_name(other)
            .map_err(|e| Error::damaged(format!("{}: {e}", element.path)).caused_by(e))?,
    };
    let damaged = |e: &Element, what: &str| Error::damaged(format!("{}: expected {what}", e.path));
    let mut incidences = Vec::new();
    let mut lost: Vec<(f64, Vec<f64>)> = Vec::new();
    let mut offset = 0.0;
    for e in element
        .elements()
        .filter(|e| e.node.tag_name().namespace() == Some(SIM))
    {
        match e.node.tag_name().name() {
            "incidence_deg" => {
                incidences = e.list()?;
                if !incidences.windows(2).all(|w| w[0] < w[1])
                    || incidences.iter().any(|a| !(0.0..=90.0).contains(a))
                {
                    return Err(damaged(&e, "rising angles from 0 to 90 degrees"));
                }
            }
            "lost_pct" => {
                let row = e.list()?;
                let fits = row.len() == incidences.len() + 1
                    && row[0] > lost.last().map_or(0.0, |r| r.0)
                    && row[1..].iter().all(|p| (0.0..=100.0).contains(p));
                if incidences.is_empty() || !fits {
                    let what =
                        "after sim:incidence_deg a distance in metres beyond the row before, \
                                then a share from 0 to 100 for each angle";
                    return Err(damaged(&e, what));
                }
                lost.push((row[0], row[1..].iter().map(|p| p / 100.0).collect()));
            }
            "range_offset_mm" => {
                let millimetres = e.number()?;
                if !(-100.0..=100.0).contains(&millimetres) {
                    return Err(damaged(&e, "an offset from -100 to 100 mm"));
                }
                offset = millimetres / 1000.0;
            }
            _ => {}
        }
    }
    let incidences = incidences.into_iter().map(f64::to_radians).collect();
    Ok(lidar::Answer {
        name,
        incidences,
        lost,
        offset,
    })
}

/// The `sim:position` of every `sim:docking_ir_system` receiver; none without
/// one.
pub(super) fn dock_receivers(model: &Element) -> Result<Vec<[f64; 3]>, Error> {
    let Ok(list) = model
        .sim("sensors")
        .and_then(|s| s.sim("docking_ir_system"))
        .and_then(|s| s.sim("receivers"))
    else {
        return Ok(Vec::new());
    };
    list.elements()
        .map(|receiver| receiver.sim("position")?.numbers())
        .collect()
}

impl Qmc {
    pub(super) fn parse(sensor: &Element, chip: &Element) -> Result<Self, Error> {
        let values = chip.sim("trim")?.numbers::<3>()?;
        if values[0] != 0.0
            || values
                .iter()
                .any(|v| v.fract() != 0.0 || !(-32.0..=31.0).contains(v))
        {
            return Err(Error::damaged(format!(
                "{}: expected zero and two signed six-bit coefficients",
                chip.path
            )));
        }
        let c = chip.sim("characteristics")?;
        let whole = |tag: &str| -> Result<u32, Error> {
            let e = c.sim(tag)?;
            e.node
                .text()
                .and_then(|s| s.trim().parse().ok())
                .filter(|&v| v > 0)
                .ok_or_else(|| {
                    Error::damaged(format!("{}: expected a positive whole number", e.path))
                })
        };
        let noise_rms_ut = c.sim("noise_rms_ut")?.numbers()?;
        let counts_per_ut = c.sim("counts_per_ut")?.numbers()?;
        let offset_limit_ut = c.sim_num("offset_limit_ut")?;
        if noise_rms_ut.iter().any(|&v| v <= 0.0)
            || counts_per_ut.iter().any(|&v| v <= 0.0)
            || offset_limit_ut < 0.0
        {
            return Err(Error::damaged(format!(
                "{}: expected positive noise and gains and a nonnegative offset limit",
                c.path
            )));
        }
        Ok(Self {
            trim: values.map(|v| v as i8),
            seed: sensor.sim("noise_seed")?.noise_seed()?,
            noise_rms_ut,
            offset_limit_ut,
            counts_per_ut,
            self_test_ut: c.sim("self_test_ut")?.numbers()?,
            trim_step: c.sim_num("trim_step")?,
            self_test_us: whole("self_test_us")?,
            min_mv: whole("min_mv")?,
        })
    }
}

impl Sensor {
    pub(super) fn parse(sensor: &Element, link: usize) -> Result<Self, Error> {
        let lidar = match sensor.child("lidar") {
            Ok(lidar) => {
                let samples = lidar.num("scan/horizontal/samples")?;
                if samples < 1.0 || samples.fract() != 0.0 || samples > SCAN_RAYS as f64 {
                    return Err(Error::damaged(format!("{}/scan/horizontal/samples: expected a whole number of at most {SCAN_RAYS}", lidar.path)));
                }
                Some(LidarScan {
                    samples: samples as u32,
                    angles: [
                        lidar.num("scan/horizontal/min_angle")?,
                        lidar.num("scan/horizontal/max_angle")?,
                    ],
                    range: [lidar.num("range/min")?, lidar.num("range/max")?],
                })
            }
            Err(_) => None,
        };
        let imu = match sensor.child("imu") {
            Ok(imu) => {
                let axes = |group: &str, tag: &str| -> Result<[f64; 3], Error> {
                    let mut values = [0.0; 3];
                    for (value, axis) in values.iter_mut().zip(["x", "y", "z"]) {
                        *value = imu
                            .optional(&format!("{group}/{axis}/noise/{tag}"))?
                            .unwrap_or(0.0);
                    }
                    Ok(values)
                };
                let bias_mean = |group: &str| axes(group, "bias_mean");
                let mut scale_error = [0.0; 3];
                for (value, axis) in scale_error.iter_mut().zip(["x", "y", "z"]) {
                    let axis = imu.child(&format!("angular_velocity/{axis}"));
                    if let Ok(e) = axis.and_then(|a| a.sim("scale_error")) {
                        *value = e.number()?;
                    }
                }
                let noise_enabled = match imu.sim("noise_enabled") {
                    Ok(flag) => flag.boolean()?,
                    Err(_) => false,
                };
                let vibration = match sensor.sim("vibration") {
                    Ok(block) => {
                        let rms = |tag: &str| -> Result<[f64; 3], Error> {
                            let value = block.sim(tag)?;
                            let axes = match value.list()?[..] {
                                [all] => [all; 3],
                                [x, y, z] => [x, y, z],
                                _ => [-1.0; 3],
                            };
                            if axes.iter().any(|&v| v < 0.0) {
                                return Err(Error::damaged(format!(
                                    "{}: expected one figure, or one for each axis, not negative",
                                    value.path
                                )));
                            }
                            Ok(axes)
                        };
                        let or = |tag: &str, absent: [f64; 3]| match block.sim(tag) {
                            Ok(_) => rms(tag),
                            Err(_) => Ok(absent),
                        };
                        let active_rms = rms("active_rms")?;
                        let gyro_rms = or("gyro_rms", [0.0; 3])?;
                        Vibration {
                            enabled: block.sim("enabled")?.boolean()?,
                            active_rms,
                            rest_rms: rms("rest_rms")?,
                            turning_rms: or("turning_rms", active_rms)?,
                            fan_rms: or("fan_rms", active_rms)?,
                            gyro_rms,
                            gyro_turning_rms: or("gyro_turning_rms", gyro_rms)?,
                        }
                    }
                    Err(_) => Vibration::default(),
                };
                let seed = match sensor.sim("noise_seed") {
                    Ok(element) => element.noise_seed()?,
                    Err(_) => IMU_SEED,
                };
                Some(ImuNoise {
                    gyro_stddev: axes("angular_velocity", "stddev")?,
                    gyro_bias_stddev: axes("angular_velocity", "bias_stddev")?,
                    accel_stddev: axes("linear_acceleration", "stddev")?,
                    accel_bias_stddev: axes("linear_acceleration", "bias_stddev")?,
                    gyro_bias_mean: bias_mean("angular_velocity")?,
                    accel_bias_mean: bias_mean("linear_acceleration")?,
                    gyro_scale_error: scale_error,
                    gyro_drift: axes("angular_velocity", "dynamic_bias_stddev")?,
                    gyro_drift_time: axes("angular_velocity", "dynamic_bias_correlation_time")?,
                    accel_drift: axes("linear_acceleration", "dynamic_bias_stddev")?,
                    accel_drift_time: axes("linear_acceleration", "dynamic_bias_correlation_time")?,
                    noise_enabled,
                    vibration,
                    seed,
                })
            }
            Err(_) => None,
        };
        let sim = |tag: &str| sensor.sim(tag).ok().map(|e| e.number()).transpose();
        let wall = sensor
            .sim("adc_response")
            .ok()
            .map(|e| WallResponse::parse(&e))
            .transpose()?;
        let clock_error = match sensor.sim("clock_error") {
            Ok(e) => {
                let share = e.number()?;
                if !(-0.1..=0.1).contains(&share) {
                    return Err(Error::damaged(format!(
                        "{}: expected a share from -0.1 to 0.1",
                        e.path
                    )));
                }
                share
            }
            Err(_) => 0.0,
        };
        let mut latency = [0.0; 2];
        for (value, group) in latency
            .iter_mut()
            .zip(["imu/angular_velocity", "imu/linear_acceleration"])
        {
            let Ok(e) = sensor.child(group).and_then(|g| g.sim("latency")) else {
                continue;
            };
            *value = e.number()?;
            if !(0.0..=1.0).contains(value) {
                return Err(Error::damaged(format!(
                    "{}: expected seconds from 0 to 1",
                    e.path
                )));
            }
        }
        Ok(Self {
            name: sensor.name().to_string(),
            kind: sensor
                .node
                .attribute("type")
                .unwrap_or_default()
                .to_string(),
            link,
            pose: sensor.pose()?,
            update_rate: sensor.optional("update_rate")?,
            lidar,
            imu,
            clock_error,
            latency,
            qmc: sensor
                .sim("qmc")
                .ok()
                .map(|chip| Qmc::parse(sensor, &chip))
                .transpose()?,
            threshold: sim("threshold_trigger")?,
            fov: sim("fov_rad")?,
            wall,
        })
    }
}

impl WallResponse {
    pub(super) fn parse(response: &Element) -> Result<Self, Error> {
        let whole = |tag: &str, max: f64| -> Result<u32, Error> {
            let e = response.sim(tag)?;
            let n = e.number()?;
            if n < 0.0 || n > max || n.fract() != 0.0 {
                return Err(Error::damaged(format!(
                    "{}: expected a whole number up to {max}",
                    e.path
                )));
            }
            Ok(n as u32)
        };
        let counts_element = response.sim("counts")?;
        let counts = counts_element.numbers::<12>()?;
        if counts.windows(2).any(|p| p[0] <= p[1])
            || counts.iter().any(|c| !(0.0..=4096.0).contains(c))
        {
            return Err(Error::damaged(format!(
                "{}: expected falling counts within 0 to 4096",
                counts_element.path
            )));
        }
        let spacing = response.sim_num("knot_spacing_mm")?;
        if spacing <= 0.0 {
            return Err(Error::damaged(format!(
                "{}: must be positive",
                response.sim("knot_spacing_mm")?.path
            )));
        }
        Ok(Self {
            counts,
            spacing,
            miss: whole("miss_counts", 4095.0)? as u16,
            near: whole("near_counts", 4095.0)? as u16,
            edge_radius: match response.sim("edge_radius") {
                Ok(e) => {
                    let r = e.number()?;
                    if !(r > 0.0 && r.is_finite()) {
                        return Err(Error::damaged(format!("{}: must be positive", e.path)));
                    }
                    Some(r)
                }
                Err(_) => None,
            },
        })
    }
}
