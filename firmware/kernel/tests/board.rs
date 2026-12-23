// SPDX-License-Identifier: Apache-2.0
use sweepersim_fw_kernel::{
    abi::{Actuation, Ray, Sensors, DIRECT, DUTY, MCU, NAVIGATION, TICKS_PER_MS, VELOCITY},
    stream, Board, Controller, Source, System,
};
fn sample(i: u64) -> Sensors {
    Sensors {
        abi: 1,
        size: 400,
        dt: 0.001,
        tick: i * TICKS_PER_MS,
        ..Default::default()
    }
}
#[test]
fn drivers_are_exclusive_and_keep_state_per_instance() {
    assert_eq!(Board::S50.profile().drive, Source::RemoteMcu);
    assert_eq!(Board::K10.profile().drive, Source::LocalAp);
    assert!(Controller::new(Board::K10, MCU).is_none());
    assert!(Controller::new(Board::K10, NAVIGATION).is_none());
    assert!(Controller::new(Board::S50, DIRECT).is_none());
    for board in [Board::K10, Board::S50] {
        let (mut a, mut b) = (System::new(board), System::new(board));
        for n in 0..3 {
            let mut s = sample(n);
            s.keys = u32::from(n < 2);
            let first = a.step(&s, &Actuation::default()).unwrap();
            assert!(first.duty[0] > 0.);
            let idle = b.step(&sample(n), &Actuation::default()).unwrap();
            assert_eq!(idle.duty, [0.; 2]);
            assert_eq!(idle.flags & DUTY, DUTY);
        }
        let mut key = sample(3);
        key.keys = 1;
        assert_eq!(a.step(&key, &Actuation::default()).unwrap().duty, [0.; 2]);
    }
}
#[test]
fn cliff_overrides_a_held_forward_request_for_both_boards() {
    let forward = Actuation {
        flags: VELOCITY,
        linear: 0.23,
        ..Default::default()
    };
    for board in [Board::K10, Board::S50] {
        let mut robot = System::new(board);
        for n in 0..250 {
            assert!(robot.step(&sample(n), &forward).unwrap().duty[0] > 0.)
        }
        let mut edge = sample(250);
        edge.cliff = 1;
        assert_eq!(robot.step(&edge, &forward).unwrap().duty, [0.; 2]);
    }
}
#[test]
fn a_direct_ap_uses_the_last_scanner_bin_and_rejects_bad_batches() {
    let mut robot = System::new(Board::K10);
    let mut start = sample(0);
    start.keys = 1;
    start.rays[0] = Ray {
        bin: 399,
        metres: 0.1,
        angle: 0.1,
        ..Default::default()
    };
    start.ray_count = 1;
    let cmd = robot.step(&start, &Actuation::default()).unwrap();
    assert_eq!(cmd.flags, DUTY | VELOCITY);
    assert!(cmd.duty[0] * cmd.duty[1] < 0.);
    start.ray_count = 9;
    assert!(robot.step(&start, &Actuation::default()).is_err());
    start.ray_count = 1;
    start.rays[0].angle = f64::NAN;
    assert!(robot.step(&start, &Actuation::default()).is_err());
}
#[test]
fn explicit_little_endian_stream_covers_all_lanes() {
    let mut s = sample(1);
    s.pulses = [u64::MAX - 3, 0x0102_0304];
    s.wheels = [1.0, -0.5];
    s.accel = [1., 2., 3.];
    s.gyro = [4., 5., 6.];
    s.raw_gyro = [-2, -1, i16::MIN];
    s.raw_accel = [100, 200, i16::MAX];
    s.bumper = 1;
    s.cliff = 2;
    s.keys = 3;
    s.lds_bumper = 1;
    s.ray_count = 8;
    s.rays[7] = Ray {
        tick: 43,
        bin: 399,
        metres: 7.25,
        angle: -1.25,
        ..Default::default()
    };
    let cmd = Actuation {
        flags: VELOCITY,
        linear: 0.2,
        angular: -1.3,
        ..Default::default()
    };
    let mut bytes = stream::encode_frame(&s, &cmd);
    assert_eq!(bytes.len(), 448);
    assert_eq!(&bytes[..8], &[1, 0, 0, 0, 144, 1, 0, 0]);
    assert_eq!(&bytes[32..36], &[4, 3, 2, 1]);
    assert_eq!(&bytes[104..110], &[254, 255, 255, 255, 0, 128]);
    assert_eq!(
        &bytes[116..136],
        &[1, 0, 0, 0, 2, 0, 0, 0, 3, 0, 0, 0, 1, 0, 0, 0, 8, 0, 0, 0]
    );
    assert_eq!(&bytes[376..380], &[143, 1, 0, 0]);
    assert_eq!(&bytes[392..400], &(-1.25f64).to_le_bytes());
    assert_eq!(&bytes[440..448], &(-1.3f64).to_le_bytes());
    let (a, b) = stream::decode(&bytes).unwrap();
    assert_eq!(stream::encode_frame(&a, &b), bytes);
    bytes[140] = 1;
    assert!(stream::decode(&bytes).is_none());
    let mut reply = stream::encode(&cmd);
    reply[8] = 4;
    assert!(stream::decode_command(&reply).is_none());
}
