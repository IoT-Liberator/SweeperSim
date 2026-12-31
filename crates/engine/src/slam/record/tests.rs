// SPDX-License-Identifier: Apache-2.0
use super::{text::encode_packet, *};
use std::fmt::Write as _;

fn packet(slot: u8) -> LdsPacket {
    let samples = [(1234, 120, 0), (0, 0, 2), (16383, 7, 1), (500, 120, 0)].map(
        |(distance_mm, strength, flags)| LdsSample {
            distance_mm,
            strength,
            flags,
        },
    );
    let mut p = LdsPacket {
        tick: 1000,
        slot,
        speed_q6: 19200,
        samples,
        checksum: 0x1234,
        sim_sample_ticks: [990, 1003, 1017, 1030],
        raw: [0; PACKET],
    };
    p.raw = encode_packet(&p);
    p
}

fn tlv_frame(kind: u8, value: &[u8]) -> Vec<u8> {
    let mut tlvs = vec![kind, value.len() as u8];
    tlvs.extend_from_slice(value);
    sweepersim_s50_serial_link::encode(&tlvs)
}

fn tlv7(seed: f32, wheels: [i32; 2], ms: u64) -> Vec<u8> {
    let mut v = Vec::new();
    for x in [
        seed,
        2.0 * seed,
        9.81,
        0.01,
        -0.02,
        0.5,
        0.0,
        0.0,
        0.25,
        0.75,
    ] {
        v.extend_from_slice(&x.to_le_bytes());
    }
    for w in wheels {
        v.extend_from_slice(&w.to_le_bytes());
    }
    v.extend_from_slice(&1.5f32.to_le_bytes());
    v.extend_from_slice(&[1, 2, 3, 4]);
    v.extend_from_slice(&ms.to_le_bytes());
    assert_eq!(v.len(), 64);
    v
}

fn header() -> Vec<Vec<(String, String)>> {
    vec![vec![
        ("model".into(), "toy_bot".into()),
        ("scene".into(), "my house.json".into()),
    ]]
}

/// A record with every type of line, as the recorder writes it.
pub(crate) fn written() -> String {
    let clock = Epochs { ap: 100, mcu: 600 };
    let mut rec = Recorder::new(Vec::new(), &header()).unwrap();
    rec.pose(600, [1.0, 2.0, 0.1]);
    rec.pose(900, [2.0, 3.0, 0.3]);
    rec.sample_ticks([630, 640, 650, 660]);
    for b in packet(7).raw {
        rec.lds_byte(150, b, clock);
    }
    let mut wire = tlv_frame(7, &tlv7(0.1, [10, -20], 40));
    wire.extend(tlv_frame(3, &[1, 0xaa, 0xa9]));
    for b in wire {
        rec.mcu_byte(160, b);
    }
    rec.finish().unwrap();
    String::from_utf8(rec.out).unwrap()
}

#[test]
fn every_record_type_round_trips() {
    let clock = Epochs { ap: 100, mcu: 600 };
    let mut rec = Recorder::new(Vec::new(), &header()).unwrap();
    rec.pose(600, [1.0, 2.0, 0.1]);
    rec.pose(900, [2.0, 3.0, 0.3]);
    rec.sample_ticks([630, 640, 650, 660]);
    for b in packet(7).raw {
        rec.lds_byte(150, b, clock);
    }
    let mut wire = tlv_frame(7, &tlv7(0.1, [10, -20], 40));
    wire.extend(tlv_frame(3, &[1, 0xaa, 0xa9]));
    for b in wire {
        rec.mcu_byte(160, b);
    }
    rec.finish().unwrap();
    let text = String::from_utf8(rec.out.clone()).unwrap();
    let set = read(&text).unwrap();
    assert_eq!(set.header["scene"], "my house.json");
    let l = set.lds().next().unwrap();
    assert_eq!((l.tick, l.slot, l.samples[2].flags), (150, 7, 1));
    // MCU ticks 630..660 are AP ticks 110..120 against epochs (100, 600).
    assert_eq!(l.sim_sample_ticks, [110, 113, 117, 120]);
    let m = set.motion().next().unwrap();
    assert_eq!(
        (m.tick, m.wheels, m.mcu_ms, m.unknown_52),
        (160, [10, -20], 40, [1, 2, 3, 4])
    );
    assert_eq!(m.accel, [0.1, 0.2, 9.81]);
    assert_eq!(m.quat_xyzw, [0.0, 0.0, 0.25, 0.75]);
    let e = set.other().next().unwrap();
    assert_eq!(
        (e.tick, e.kind, e.payload.clone()),
        (160, 3, vec![1, 0xaa, 0xa9])
    );
    // AP tick 150 is MCU tick 750: halfway between the two poses.
    let t = set.truth().next().unwrap();
    assert_eq!((t.tick, t.x_m, t.y_m), (150, 1.5, 2.5));
    assert!((t.yaw_rad - 0.2).abs() < 1e-12);
    // Writing what was read gives the same text, record by record.
    let mut again = vec![MAGIC.to_string()];
    for r in &set.records {
        again.push(match r {
            Record::Lds(p) => format_lds(p),
            Record::Motion(p) => format_motion(p),
            Record::Tlv(p) => format_tlv(p),
            Record::Truth(p) => format_truth(p),
        });
    }
    let body: Vec<&str> = text
        .lines()
        .filter(|l| !l.starts_with('H') && !l.starts_with("# end"))
        .collect();
    assert_eq!(again, body);
    assert!(text.ends_with("# end L=1 M=1 E=1 T=1 pose_late=0 pose_missing=0\n"));
}

#[test]
fn hand_written_sample_reads() {
    let p = packet(0);
    let text = format!(
        "{MAGIC}\nH model=x ap_hz=24000000\nH scene=a%20b\n# note\n\n{}\nT 1000 0.5 -0.25 3.5\n",
        format_lds(&p)
    );
    let set = read(&text).unwrap();
    assert_eq!(set.header["scene"], "a b");
    assert_eq!(set.records.len(), 2);
    assert!(set.lds().next().unwrap().samples[0].valid());
    assert!(!set.lds().next().unwrap().samples[1].valid());
}

#[test]
fn errors_name_the_line() {
    let good = format_lds(&packet(1));
    let cases = [
        (format!("{MAGIC}\nX 1 2\n"), "line 2: unknown record type"),
        (format!("{MAGIC}\nT 1 2\n"), "line 2: missing pose"),
        (
            format!("{MAGIC}\nH a=1\nH a=2\n"),
            "line 3: duplicate header key",
        ),
        (
            format!("{MAGIC}\n{}\n", good.replace("raw fa", "raw fb")),
            "line 2: ",
        ),
        (
            format!("{MAGIC}\n\n{}\n", good.replace("slot 1", "slot 2")),
            "line 3: fields disagree",
        ),
        ("# slam-record v0\n".to_string(), "line 1: expected"),
        (format!("{MAGIC}\nE 1 2 zz\n"), "line 2: bad hex"),
        (
            format!("{MAGIC}\nT 1 2 3 4 5\n"),
            "line 2: unexpected extra field",
        ),
    ];
    for (text, want) in cases {
        let e = read(&text).unwrap_err();
        assert!(e.to_string().starts_with(want), "{e} / {want}");
    }
}

#[test]
fn f32_and_f64_print_exactly() {
    let m = MotionReport {
        tick: 1,
        accel: [0.1, f32::MIN_POSITIVE, -3.4e38],
        gyro: [1e-7, 0.3, -0.0],
        quat_xyzw: [0.1, 0.2, 0.3, 0.9],
        wheels: [i32::MIN, i32::MAX],
        filtered_mean_counts: 1.0 / 3.0,
        mcu_ms: u64::MAX,
        unknown_52: [0; 4],
    };
    let set = read(&format!(
        "{MAGIC}\n{}\n{}\n",
        format_motion(&m),
        format_truth(&Truth {
            tick: 2,
            x_m: 0.1 + 0.2,
            y_m: 1e-300,
            yaw_rad: -7.0
        })
    ))
    .unwrap();
    assert_eq!(set.motion().next().unwrap(), &m);
    assert_eq!(set.truth().next().unwrap().x_m, 0.1 + 0.2);
}

#[test]
fn recorder_resyncs_and_skips_special_frames() {
    let clock = Epochs { ap: 0, mcu: 0 };
    let mut rec = Recorder::new(Vec::new(), &header()).unwrap();
    for b in [1u8, 2, 3]
        .into_iter()
        .chain(packet(2).raw)
        .chain(packet(3).raw)
    {
        rec.lds_byte(5, b, clock);
    }
    assert_eq!((rec.counts.lds, rec.counts.pose_missing), (2, 2));
    for b in [0xaa, 3, 0, 0xf7, 0x01, 0x5e, 0x00] {
        rec.mcu_byte(5, b);
    }
    assert_eq!(rec.counts.other + rec.counts.motion, 0);
}

/// The header of the built-in model carries the numbers the scene-frame
/// geometry needs, and the packet geometry matches `Lidar`: bin `n` of a
/// scanner heading `yaw` leaves at `yaw - phase - n degrees` (clockwise).
#[test]
fn header_of_the_selected_model() {
    let robot = crate::description::s50();
    let lines = header_for(robot, "m", "scene.json");
    let keys: BTreeMap<_, _> = lines.iter().flatten().cloned().collect();
    let num = |k: &str| keys[k].parse::<f64>().unwrap();
    assert_eq!(num("lds_bins"), 360.0);
    assert_eq!(keys["lds_rotation"], "clockwise");
    assert!(num("wheel_track_m") > 0.1 && num("wheel_left_m_per_count") > 0.0);
    assert_eq!(num("lds_x_m"), robot.scanner().forward);
    // Bins turn clockwise: successive bins of a still robot in an open
    // room end at decreasing world angles.
    let grid = ".".repeat(40 * 40);
    let lidar =
        crate::sensors::lidar::Lidar::new(40, 40, 0.5, &grid, [0.0; 3], 0, [10.0, 10.0, 0.0])
            .unwrap()
            .with_sensor(robot.scanner());
    let rays = lidar.preview_rays();
    let angle =
        |n: usize| (rays[n].end[1] - rays[n].origin[1]).atan2(rays[n].end[0] - rays[n].origin[0]);
    let step = (angle(1) - angle(0) + std::f64::consts::TAU).rem_euclid(std::f64::consts::TAU);
    assert!(
        step > std::f64::consts::PI,
        "bins must turn clockwise, step {step}"
    );
}

/// Reproject recorded scans into the scene frame, for the geometry
/// check of the format document. Runs only when `SLAM_REPROJECT_IN` names
/// a recording; writes `SLAM_REPROJECT_OUT` (CSV scan,variant,x,y,range).
/// The sensor is rebuilt from the header alone; the packets' own speed
/// field gives the head's rate. Variants: `all` (per-sample pose from the
/// simulator-side sample ticks, sector skew, lens), `packet_pose` (one
/// pose per packet), `scan_pose` (one pose per turn), `no_sector`,
/// `no_lens`, `none` (neither) - all but the pose ones use the per-sample pose.
#[test]
fn reproject_recorded_scans() {
    let Ok(input) = std::env::var("SLAM_REPROJECT_IN") else {
        return;
    };
    let out = std::env::var("SLAM_REPROJECT_OUT").unwrap();
    let scans: usize = std::env::var("SLAM_REPROJECT_SCANS")
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(12);
    let set = read(&std::fs::read_to_string(input).unwrap()).unwrap();
    let h = |k: &str| set.header[k].parse::<f64>().unwrap();
    let sensor = crate::sensors::lidar::Sensor {
        enabled: true,
        beam: None,
        forward: h("lds_x_m"),
        range: h("lds_range_max_m"),
        range_min: h("lds_range_min_m"),
        hz: h("lds_rev_per_s"),
        bins: h("lds_bins") as u64,
        lens: [h("lds_lens_radius_m"), h("lds_lens_tilt_rad")],
        sector_time: h("lds_sector_time_s"),
        noise: Default::default(),
        phase: h("lds_phase_rad"),
        zero_error: 0.0,
        elevation: 0.0,
    };
    let truth: Vec<&Truth> = set.truth().collect();
    let packets: Vec<&LdsPacket> = set.lds().collect();
    // Pose at an AP tick, from the T records (heading unwrapped by the shortest turn).
    let pose = |tick: i64| -> [f64; 3] {
        let at = truth
            .partition_point(|t| (t.tick as i64) <= tick)
            .clamp(1, truth.len() - 1);
        let (a, b) = (truth[at - 1], truth[at]);
        let f = ((tick - a.tick as i64) as f64 / (b.tick as i64 - a.tick as i64).max(1) as f64)
            .clamp(0.0, 1.0);
        let turn = (b.yaw_rad - a.yaw_rad + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU)
            - std::f64::consts::PI;
        [
            a.x_m + f * (b.x_m - a.x_m),
            a.y_m + f * (b.y_m - a.y_m),
            a.yaw_rad + f * turn,
        ]
    };
    let starts: Vec<usize> = (0..packets.len().saturating_sub(90))
        .filter(|&i| packets[i].slot == 0 && (0..90).all(|k| packets[i + k].slot as usize == k))
        .collect();
    assert!(!starts.is_empty(), "no complete turn in the recording");
    let mut csv = String::from("scan,variant,x,y,range\n");
    for n in 0..scans {
        let first = starts[n * (starts.len() - 1) / (scans.max(2) - 1)];
        let scan_pose = pose(packets[first].tick as i64);
        for (k, p) in packets[first..first + 90].iter().enumerate() {
            let spin = f64::from(p.speed_q6) / 64.0 * std::f64::consts::TAU / 60.0;
            let packet_pose = pose(p.tick as i64);
            for (i, sample) in p.samples.iter().enumerate() {
                if !sample.valid() {
                    continue;
                }
                let bin = (4 * k + i) as u64;
                let range = f64::from(sample.distance_mm) / 1000.0;
                let sample_pose = pose(p.sim_sample_ticks[i]);
                for variant in [
                    "all",
                    "packet_pose",
                    "scan_pose",
                    "no_sector",
                    "no_lens",
                    "none",
                ] {
                    let at = match variant {
                        "packet_pose" => packet_pose,
                        "scan_pose" => scan_pose,
                        _ => sample_pose,
                    };
                    let (s, c) = at[2].sin_cos();
                    let axis = [at[0] + sensor.forward * c, at[1] + sensor.forward * s];
                    let skew = !matches!(variant, "no_sector" | "none");
                    let mut fit = sensor;
                    if !skew {
                        fit.sector_time = 0.0;
                    }
                    let angle = fit.beam_angle_at(at[2], bin, spin);
                    let lens = if matches!(variant, "no_lens" | "none") {
                        [0.0; 2]
                    } else {
                        sensor.lens_offset(angle)
                    };
                    let (dy, dx) = angle.sin_cos();
                    let o = [axis[0] + lens[0], axis[1] + lens[1]];
                    let _ = writeln!(
                        csv,
                        "{n},{variant},{},{},{range}",
                        o[0] + range * dx,
                        o[1] + range * dy
                    );
                }
            }
        }
    }
    std::fs::write(out, csv).unwrap();
}

/// A record that cannot be written is the system's failure, not a damaged
/// file.
#[test]
fn a_failed_write_is_not_called_damage() {
    struct Full;
    impl std::io::Write for Full {
        fn write(&mut self, _: &[u8]) -> std::io::Result<usize> {
            Err(std::io::ErrorKind::StorageFull.into())
        }
        fn flush(&mut self) -> std::io::Result<()> {
            Ok(())
        }
    }
    let error = Recorder::new(Full, &[]).err().unwrap();
    assert_eq!(error.kind(), sweepersim_error::Kind::Fault, "{error}");
}

#[test]
fn a_packet_line_with_a_slot_past_the_last_is_refused() {
    let line = format_lds(&packet(0)).replace("slot 0 ", "slot 200 ");
    let said = read(&format!("{MAGIC}\n{line}\n")).unwrap_err().to_string();
    assert!(said.contains("line 2"), "{said}");
}
