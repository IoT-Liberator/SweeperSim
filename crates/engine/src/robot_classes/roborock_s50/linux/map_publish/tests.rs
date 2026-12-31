// SPDX-License-Identifier: Apache-2.0
//! The robot's own map as it is told.
use super::*;

/// A grid with 70 free cells on row 600 from column 500, a wall at (510,
/// 601) and a cell of another value at (569, 601).
fn small_grid() -> Vec<u8> {
    let mut grid = vec![0u8; GRID * GRID];
    grid[600 * GRID + 500..600 * GRID + 570].fill(255);
    grid[601 * GRID + 510] = 1;
    grid[601 * GRID + 569] = 7;
    grid
}

#[test]
fn grid_is_cropped_to_its_known_cells_and_run_length_coded() {
    assert_eq!(encode_grid(&vec![0; GRID * GRID]), None);
    // Free 64 + 6; then, on the next row, unknown 10, wall 1, unknown 58,
    // other 1: BF 85 09 40 39 C0.
    assert_eq!(
        encode_grid(&small_grid()).unwrap(),
        "x=500 y=600 w=70 h=2 cell_mm=50 size=1024 walls=1 free=70 rle=v4UJQDnA"
    );
}

fn info(valid: u8, x: i16, y: i16, yaw: f32, path: &[(i16, i16)]) -> Vec<u8> {
    let mut info = vec![0u8; INFO_PATH + 4 * 8];
    info[0] = valid;
    info[4..6].copy_from_slice(&x.to_le_bytes());
    info[6..8].copy_from_slice(&y.to_le_bytes());
    info[8..12].copy_from_slice(&yaw.to_le_bytes());
    info[0x18..0x1c].copy_from_slice(&(path.len() as u32).to_le_bytes());
    for (i, (px, py)) in path.iter().enumerate() {
        info[INFO_PATH + 4 * i..INFO_PATH + 4 * i + 2].copy_from_slice(&px.to_le_bytes());
        info[INFO_PATH + 4 * i + 2..INFO_PATH + 4 * i + 4].copy_from_slice(&py.to_le_bytes());
    }
    info
}

/// A grid with two 3 x 2 floors and a `SharedMapInfo` that divides them.
fn two_rooms() -> (Vec<u8>, Vec<u8>) {
    let mut grid = vec![0u8; GRID * GRID];
    let mut info = vec![0u8; ROOMS_PLANE + GRID * GRID];
    for y in 600..602 {
        for x in 500..506 {
            grid[y * GRID + x] = 255;
            // The upper bits of the plane are not room numbers.
            info[ROOMS_PLANE + y * GRID + x] = 0x60 | if x < 503 { 1 } else { 2 };
        }
        grid[y * GRID + 506] = 1;
        info[ROOMS_PLANE + y * GRID + 506] = 2;
    }
    info[ROOMS_PLANE + 700 * GRID + 700] = 3;
    (grid, info)
}

#[test]
fn robot_map_rooms_are_sent_only_while_valid_and_only_on_the_floor() {
    let (grid, mut info) = two_rooms();
    let mut map = RobotMap::new(2.0, 0);
    let plain = map.lines(2.0, Ok((grid.clone(), info.clone())));
    assert!(
        !plain.iter().any(|line| line.starts_with("ROBOT_MAP_ROOMS")),
        "{plain:?}"
    );
    info[ROOMS_VALID] = 1;
    // Two runs of three per row: (1, 3) (2, 3) twice.
    let words = format!(
        "x=500 y=600 w=6 h=2 cell_mm=50 size=1024 rooms=2 cells=12 rle={}",
        base64(&[1, 2, 2, 2, 1, 2, 2, 2])
    );
    assert_eq!(
        map.lines(4.0, Ok((grid.clone(), info.clone())))[0],
        format!("ROBOT_MAP_ROOMS t=4.000 {words}")
    );
    let again = map.lines(6.0, Ok((grid.clone(), info.clone())));
    assert!(
        again.iter().all(|line| line.starts_with("ROBOT_MAP_POSE")),
        "{again:?}"
    );
    info[ROOMS_VALID] = 0;
    assert_eq!(
        map.lines(8.0, Ok((grid.clone(), info.clone())))[0],
        "ROBOT_MAP_ROOMS t=8.000 rooms=0"
    );
    assert_eq!(map.lines(10.0, Ok((grid.clone(), info.clone()))).len(), 1);
    // A short file has no plane at all.
    info.truncate(INFO_PATH + 8);
    assert_eq!(map.lines(12.0, Ok((grid, info))).len(), 1);
}

#[test]
fn robot_map_lines_say_changes_once_and_send_only_new_path_points() {
    let mut map = RobotMap::new(2.0, 0);
    assert_eq!((map.every, map.next), (48_000_000, 48_000_000));
    assert_eq!(RobotMap::new(2.0, 50_000_000).next, 96_000_000);
    assert_eq!(
        map.lines(2.0, Err(("GridMap", "absent"))),
        ["ROBOT_MAP_STATUS t=2.000 state=none file=GridMap"]
    );
    assert!(map.lines(4.0, Err(("GridMap", "absent"))).is_empty());
    let empty = vec![0u8; GRID * GRID];
    assert_eq!(
        map.lines(6.0, Ok((empty.clone(), info(0, 0, 0, 0.0, &[])))),
        [
            "ROBOT_MAP_STATUS t=6.000 state=empty",
            "ROBOT_MAP_POSE t=6.000 valid=0 x_mm=0 y_mm=0 yaw=0.0000 path=0",
        ]
    );
    let two = info(1, -982, -2200, 0.5, &[(10, 20), (30, -40)]);
    assert_eq!(
        map.lines(8.0, Ok((small_grid(), two.clone()))),
        [
            "ROBOT_MAP_STATUS t=8.000 state=ok",
            "ROBOT_MAP_GRID t=8.000 x=500 y=600 w=70 h=2 cell_mm=50 size=1024 walls=1 free=70 rle=v4UJQDnA",
            "ROBOT_MAP_POSE t=8.000 valid=1 x_mm=-982 y_mm=-2200 yaw=0.5000 path=2",
            "ROBOT_MAP_PATH t=8.000 from=0 to=2 pts=10,20;30,-40",
        ]
    );
    // Nothing changed but the time: the pose alone.
    assert_eq!(
        map.lines(10.0, Ok((small_grid(), two))),
        ["ROBOT_MAP_POSE t=10.000 valid=1 x_mm=-982 y_mm=-2200 yaw=0.5000 path=2"]
    );
    let three = info(1, -982, -2200, 0.5, &[(10, 20), (30, -40), (50, 60)]);
    assert_eq!(
        map.lines(12.0, Ok((small_grid(), three)))[1..],
        ["ROBOT_MAP_PATH t=12.000 from=2 to=3 pts=50,60"]
    );
    // A shorter or rewritten path replaces the old one.
    let other = info(1, 5, 6, -1.25, &[(7, 8)]);
    assert_eq!(
        map.lines(14.0, Ok((small_grid(), other)))[1..],
        ["ROBOT_MAP_PATH t=14.000 from=0 to=1 pts=7,8"]
    );
    // A failed read is said once and leaves the memory alone.
    assert_eq!(
        map.lines(16.0, Err(("SharedMapInfo", "busy"))),
        ["ROBOT_MAP_STATUS t=16.000 state=unreadable file=SharedMapInfo reason=busy"]
    );
    assert_eq!(
        map.lines(18.0, Ok((small_grid(), info(1, 5, 6, -1.25, &[(7, 8)])))),
        [
            "ROBOT_MAP_STATUS t=18.000 state=ok",
            "ROBOT_MAP_POSE t=18.000 valid=1 x_mm=5 y_mm=6 yaw=-1.2500 path=1",
        ]
    );
    assert_eq!(
        map.lines(20.0, Ok((vec![0; 10], Vec::new()))),
        ["ROBOT_MAP_STATUS t=20.000 state=unreadable file=GridMap reason=size"]
    );
    // After the file is gone, everything is sent again.
    map.lines(22.0, Err(("GridMap", "absent")));
    assert_eq!(
        map.lines(24.0, Ok((small_grid(), info(1, 5, 6, -1.25, &[(7, 8)]))))
            .len(),
        4
    );
    // A path count beyond the file is cut to what the file holds.
    let mut long = info(1, 0, 0, 0.0, &[]);
    long[0x18..0x1c].copy_from_slice(&1000u32.to_le_bytes());
    assert!(map.lines(26.0, Ok((empty, long)))[1].ends_with(" path=8"));
}

#[test]
fn the_robot_map_reads_as_values_too() {
    let believed = info(1, -982, -2200, 0.5, &[(10, 20), (30, -40)]);
    let read = MapRead::of(8_000_000_000, &Ok((small_grid(), believed)));
    let cells = read.grid.unwrap();
    assert_eq!((cells.width, cells.height, cells.cells.len()), (70, 2, 280));
    assert!((cells.left - (500.0 - 512.0) * 0.05).abs() < 1e-9);
    assert_eq!(
        cells
            .cells
            .chunks_exact(2)
            .filter(|cell| cell[0] == 2)
            .count(),
        70
    );
    let (valid, [x, y, yaw]) = read.pose.unwrap();
    assert!(
        valid && (x + 0.982).abs() < 1e-9 && (y + 2.2).abs() < 1e-9 && (yaw - 0.5).abs() < 1e-6
    );
    assert_eq!(read.path.unwrap().len(), 2);
    assert_eq!(
        MapRead::of(0, &Err(("GridMap", "absent"))).status,
        crate::host::MAP_NONE
    );
    assert!(MapRead::of(0, &Err(("GridMap", "busy"))).grid.is_none());
}
