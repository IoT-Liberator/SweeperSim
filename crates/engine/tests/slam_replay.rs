// SPDX-License-Identifier: Apache-2.0
#![cfg(any(target_os = "macos", target_os = "linux", windows))]

use sweepersim_engine::slam_record;
use std::{
    fs,
    path::{Path, PathBuf},
    process::{Command, Output},
    sync::atomic::{AtomicUsize, Ordering},
};

const FIXTURE: &str = include_str!("fixtures/slam-invented.rec");

struct Scratch(PathBuf);

impl Scratch {
    fn new() -> Self {
        static ID: AtomicUsize = AtomicUsize::new(0);
        let dir = std::env::temp_dir().join(format!(
            "sweepersim-slam-replay-test-{}-{}",
            std::process::id(),
            ID.fetch_add(1, Ordering::Relaxed),
        ));
        fs::create_dir(&dir).unwrap();
        Self(dir)
    }
}

impl Drop for Scratch {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

fn replay(input: &Path, trace: &Path) -> Output {
    Command::new(env!("CARGO_BIN_EXE_sweepersim-slam-replay"))
        .arg(input)
        .arg("--trace")
        .arg(trace)
        .output()
        .unwrap()
}

#[test]
fn fixed_input_checks_status_grid_and_no_truth_dependency() {
    let events = slam_record::read(FIXTURE).unwrap();
    assert_eq!(
        (
            events.lds().count(),
            events.motion().count(),
            events.other().count(),
            events.truth().count()
        ),
        (60, 48, 1, 1)
    );
    assert_eq!(events.lds().next().unwrap().samples[0].distance_mm, 1000);
    let work = Scratch::new();
    let first = work.0.join("original.rec");
    let other = work.0.join("different-truth.rec");
    let trace1 = work.0.join("turns-a.csv");
    let trace2 = work.0.join("turns-b.csv");
    let edited = FIXTURE
        .lines()
        .map(|line| {
            if line.starts_with("T ") {
                let at = line.split_whitespace().nth(1).unwrap();
                format!("T {at} -24 713 -3.2")
            } else {
                // Change the quaternion as well as both simulator-only channels.
                line.replace(
                    "sim_sample_ticks 0 0 0 0",
                    "sim_sample_ticks -3 199 300 488",
                )
                .replace("quat 0 0 0 1", "quat 0 0 1 0")
            }
        })
        .collect::<Vec<_>>()
        .join("\n");
    fs::write(&first, FIXTURE).unwrap();
    fs::write(&other, edited).unwrap();
    let a = replay(&first, &trace1);
    let b = replay(&other, &trace2);
    for o in [&a, &b] {
        assert!(o.status.success(), "{}", String::from_utf8_lossy(&o.stderr));
        assert!(String::from_utf8_lossy(&o.stderr).contains("turns=1"));
    }
    assert_eq!(a.stdout, b.stdout);
    let one = fs::read_to_string(trace1).unwrap();
    assert_eq!(one, fs::read_to_string(trace2).unwrap());
    assert_eq!(
        one.lines().nth(1).unwrap(),
        "7687317,8160000,0,0,0,seeding,predicted,seed,0,0,,0,60,0,0,0,0,0,0,0,0"
    );
    let stdout = std::str::from_utf8(&a.stdout).unwrap();
    let status: Vec<_> = stdout
        .lines()
        .filter(|l| l.starts_with("SLAM_MATCHER_STATUS"))
        .collect();
    assert_eq!(
        status,
        [
            "SLAM_MATCHER_STATUS t=0.000000000 state=waiting reason=initial",
            "SLAM_MATCHER_STATUS t=0.340000000 state=seeding reason=seed",
            "SLAM_MATCHER_STATUS t=0.820304875 state=no_lds reason=packet_silence",
        ]
    );
    assert!(stdout.contains("rev=1 x=493 y=492 w=40 h=40 cell_mm=50 size=1024 walls=99 free=0"));
}

#[test]
fn nonfinite_gyro_is_counted_without_aborting_replay() {
    let work = Scratch::new();
    let input = work.0.join("bad-motion.rec");
    fs::write(&input, FIXTURE.replacen("gyro 0 0 0", "gyro 0 0 NaN", 1)).unwrap();
    let out = replay(&input, &work.0.join("turns.csv"));
    assert!(out.status.success());
    assert!(String::from_utf8_lossy(&out.stderr).contains("motion=1"));
}

#[test]
fn final_publication_flushes_grid_on_a_pose_only_tick() {
    let work = Scratch::new();
    let input = work.0.join("short.rec");
    let clipped = FIXTURE
        .lines()
        .filter(|l| {
            let mut words = l.split_ascii_whitespace();
            matches!(words.next(), Some("#" | "H"))
                || words
                    .next()
                    .and_then(|v| v.parse::<u64>().ok())
                    .is_some_and(|t| t <= 9600000)
        })
        .collect::<Vec<_>>()
        .join("\n");
    let motion = clipped.lines().filter(|l| l.starts_with("M ")).count();
    let clipped = clipped.replace("# end L=60 M=48", &format!("# end L=60 M={motion}"));
    fs::write(&input, clipped).unwrap();
    let out = replay(&input, &work.0.join("turns.csv"));
    assert!(out.status.success());
    assert!(String::from_utf8_lossy(&out.stdout).contains("SLAM_MATCHER_GRID t=0.400000000 rev=1"));
}

#[test]
fn malformed_slot_reports_its_line() {
    let work = Scratch::new();
    let input = work.0.join("bad-slot.rec");
    fs::write(
        &input,
        FIXTURE.replacen("slot 0 speed", "slot 255 speed", 1),
    )
    .unwrap();
    let out = replay(&input, &work.0.join("turns.csv"));
    assert!(!out.status.success());
    let stderr = String::from_utf8_lossy(&out.stderr);
    assert!(stderr.contains("line ") && stderr.contains("LDS slot 255 outside packet profile"));
}

#[test]
fn first_argument_help_prints_usage() {
    let output = Command::new(env!("CARGO_BIN_EXE_sweepersim-slam-replay"))
        .arg("--help")
        .output()
        .unwrap();
    assert!(output.status.success());
    assert!(String::from_utf8_lossy(&output.stdout).contains("usage: sweepersim-slam-replay FILE"));
}

#[test]
fn footer_counts_detect_truncation_and_allow_excess_records() {
    let work = Scratch::new();
    let input = work.0.join("footer.rec");
    for (record, success) in [
        (FIXTURE.replace("# end L=60", "# end L=61"), false),
        (FIXTURE.replace(" T=1 ", " "), false),
        (
            FIXTURE
                .lines()
                .filter(|l| !l.starts_with("# end"))
                .collect::<Vec<_>>()
                .join("\n"),
            false,
        ),
        (FIXTURE.replace("# end L=60", "# end L=59"), true),
    ] {
        fs::write(&input, record).unwrap();
        let out = replay(&input, &work.0.join("turns.csv"));
        assert_eq!(
            out.status.success(),
            success,
            "{}",
            String::from_utf8_lossy(&out.stderr)
        );
        assert!(String::from_utf8_lossy(&out.stderr).contains("warning:"));
    }
}

#[test]
fn snapshot_does_not_replace_an_existing_checkpoint() {
    let work = Scratch::new();
    let input = work.0.join("later.rec");
    let later = FIXTURE
        .lines()
        .map(|line| {
            if line.starts_with("M 22560000 ") {
                line.replacen("22560000", "1440000000", 1)
            } else {
                line.to_owned()
            }
        })
        .collect::<Vec<_>>()
        .join("\n");
    fs::write(&input, later).unwrap();
    let snapshot = work.0.join("60.bin");
    fs::write(&snapshot, b"previous replay").unwrap();
    let output = Command::new(env!("CARGO_BIN_EXE_sweepersim-slam-replay"))
        .arg(input)
        .arg("--grids")
        .arg(&work.0)
        .output()
        .unwrap();
    assert!(!output.status.success());
    assert_eq!(fs::read(snapshot).unwrap(), b"previous replay");
}

#[test]
fn invalid_wire_checksum_is_counted_without_aborting_replay() {
    let work = Scratch::new();
    let input = work.0.join("checksum.rec");
    fs::write(
        &input,
        FIXTURE
            .replacen("check 14087", "check 14086", 1)
            .replacen("78000737", "78000637", 1),
    )
    .unwrap();
    let out = replay(&input, &work.0.join("turns.csv"));
    assert!(
        out.status.success(),
        "{}",
        String::from_utf8_lossy(&out.stderr)
    );
    assert!(String::from_utf8_lossy(&out.stderr).contains("wire=1"));
}

#[test]
fn invented_room_replay_tracks_several_turns_deterministically() {
    use sweepersim_engine::slam::{recorded_geometry, AP_HZ};
    let template = slam_record::read(FIXTURE).unwrap();
    let sensor = recorded_geometry(&template.header).unwrap().sensor;
    let mut rows = Vec::new();
    let turns = 8;
    let motion_step = AP_HZ / 50;
    let period = AP_HZ / 5;
    let start = 6 * motion_step;
    for turn in 0..turns {
        for slot in 0..90u8 {
            let tick = start + turn * period + (u64::from(slot) + 1) * period / 90;
            let mut raw = [0; 22];
            raw[0] = 0xfa;
            raw[1] = 0xa0 + slot;
            raw[2..4].copy_from_slice(&19200u16.to_le_bytes());
            for i in 0..4 {
                let bin = 4 * u64::from(slot) + i as u64;
                let angle = sensor.beam_angle(bin, 5.0 * std::f64::consts::TAU);
                let [lx, ly] = sensor.lens_offset(angle);
                let origin = [sensor.forward + lx, ly];
                let (sin, cos) = angle.sin_cos();
                // An off-centre rectangular room, at an oblique heading.
                let (s, c) = 0.31_f64.sin_cos();
                let [x, y] = [c * origin[0] - s * origin[1], s * origin[0] + c * origin[1]];
                let [dx, dy] = [c * cos - s * sin, s * cos + c * sin];
                let tx = (if dx > 0.0 { 2.8 - x } else { -1.6 - x }) / dx;
                let ty = (if dy > 0.0 { 2.2 - y } else { -1.3 - y }) / dy;
                let mm = (tx.min(ty) * 1000.0).round() as u16;
                raw[4 + 4 * i..6 + 4 * i].copy_from_slice(&mm.to_le_bytes());
                raw[6 + 4 * i..8 + 4 * i].copy_from_slice(&120u16.to_le_bytes());
            }
            let sum = raw[..20].chunks_exact(2).fold(0u32, |sum, word| {
                2 * sum + u32::from(u16::from_le_bytes([word[0], word[1]]))
            });
            let checksum = (((sum & 32767) + (sum >> 15)) & 32767) as u16;
            raw[20..22].copy_from_slice(&checksum.to_le_bytes());
            let packet = slam_record::decode_packet(&raw, tick, [0; 4]).unwrap();
            rows.push((tick, slam_record::format_lds(&packet)));
        }
    }
    let mut motion = template.motion().next().unwrap().clone();
    let intervals = (start + turns * period) / motion_step + 1;
    for i in 0..=intervals {
        motion.tick = i * motion_step;
        motion.mcu_ms = i * 20;
        rows.push((motion.tick, slam_record::format_motion(&motion)));
    }
    rows.sort_by_key(|r| r.0);
    let mut record = FIXTURE
        .lines()
        .take_while(|line| line.starts_with('#') || line.starts_with('H'))
        .collect::<Vec<_>>()
        .join("\n");
    for (_, row) in rows {
        record.push('\n');
        record.push_str(&row);
    }
    record.push_str(&format!(
        "\n# end L={} M={} E=0 T=0 pose_late=0 pose_missing={}\n",
        turns * 90,
        intervals + 1,
        turns * 90
    ));
    let work = Scratch::new();
    let input = work.0.join("invented-room.rec");
    fs::write(&input, record).unwrap();
    let first = work.0.join("turns-a.csv");
    let second = work.0.join("turns-b.csv");
    let a = replay(&input, &first);
    let b = replay(&input, &second);
    assert!(a.status.success(), "{}", String::from_utf8_lossy(&a.stderr));
    assert!(b.status.success(), "{}", String::from_utf8_lossy(&b.stderr));
    assert_eq!(a.stdout, b.stdout);
    let trace = fs::read_to_string(first).unwrap();
    assert_eq!(trace, fs::read_to_string(second).unwrap());
    assert_eq!(trace.lines().count(), turns as usize + 1);
    assert_eq!(
        trace
            .lines()
            .filter(|line| line.contains(",tracking,matched,"))
            .count(),
        turns as usize - 1,
        "{trace}"
    );
}
