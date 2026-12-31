// SPDX-License-Identifier: Apache-2.0
//! The floor marks lie under what is drawn.
use super::*;
use rapier3d_f64::glamx::{Mat4, Vec3};
use std::path::Path;

/// Every built-in robot with its side brushes run for a while: each blade's
/// trace starts under a tip of the drawn mesh, turned as the apps turn it, and
/// no drawn tip is without a trace.
#[test]
fn the_marks_lie_under_the_drawn_blades() {
    const SECONDS: f64 = 0.37;
    for entry in sweepersim_robot_catalog::ROBOTS {
        let file = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../robots")
            .join(entry.dir)
            .join("robot.sdf");
        let model = robot_model(&file, None).unwrap();
        let manifest = &model.robot.manifest;
        let mut view = View::default();
        view.mark(&built_in(entry.id).unwrap(), 1, [0.; 6], SECONDS, 0);
        let row = PhysicsRow::from(PhysicsV1 {
            model: entry.id,
            ..Default::default()
        });
        let pivots =
            std::array::from_fn(|i| manifest.pivots.get(BONES[i]).copied().unwrap_or_default());
        let matrices = rig_pose(entry.id, &row, true, &pivots, model.rpm, [0., SECONDS])
            .unwrap()
            .0;
        let vertex = |i: usize| {
            let at = |byte: usize| <[u8; 4]>::try_from(&model.robot.data[byte..byte + 4]).unwrap();
            let index = u32::from_le_bytes(at(manifest.vertex_count * 32 + i * 4)) as usize;
            Vec3::from_array(std::array::from_fn(|k| {
                f32::from_le_bytes(at(index * 32 + k * 4))
            }))
        };
        for (side, bone) in ["SideA", "SideB"]
            .into_iter()
            .enumerate()
            .take(entry.side_brushes.into())
        {
            let turn =
                Mat4::from_cols_array(&matrices[BONES.iter().position(|&b| b == bone).unwrap()]);
            let hub = Vec3::from_array(manifest.pivots[bone]);
            let drawn: Vec<Vec3> = manifest
                .parts
                .iter()
                .filter(|part| part.bone == bone)
                .flat_map(|part| part.first_index..part.first_index + part.index_count)
                .map(|i| vertex(i))
                .collect();
            let reach = drawn
                .iter()
                .map(|&v| (v - hub).truncate().length())
                .fold(0., f32::max);
            let mark = view.sweeps(1, side as u32, 0).1[0];
            let tips: Vec<Vec3> = mark.tips[..mark.blades as usize]
                .iter()
                .map(|&t| Vec3::from_array(t) * 1000.)
                .collect();
            let off = |a: Vec3, b: Vec3| (a - b).truncate().length();
            for &tip in &tips {
                let near = drawn
                    .iter()
                    .map(|&v| off(turn.transform_point3(v), tip))
                    .fold(f32::MAX, f32::min);
                assert!(
                    near < 3.,
                    "{} {bone}: a trace {near} mm from the drawn brush",
                    entry.dir
                );
            }
            for &v in drawn
                .iter()
                .filter(|&&v| (v - hub).truncate().length() > 0.97 * reach)
            {
                let v = turn.transform_point3(v);
                let near = tips.iter().map(|&tip| off(v, tip)).fold(f32::MAX, f32::min);
                assert!(
                    near < 10.,
                    "{} {bone}: a drawn tip {near} mm from any trace",
                    entry.dir
                );
            }
        }
    }
}

#[test]
fn telemetry_fed_in_pieces_gives_the_electrical_channels() {
    let mut bytes = b"RSimTLM2".to_vec();
    bytes.extend(
        72_000_000u32
            .to_le_bytes()
            .into_iter()
            .chain(60u32.to_le_bytes()),
    );
    bytes.extend(5u16.to_le_bytes().into_iter().chain(76u16.to_le_bytes()));
    bytes.extend(1u32.to_le_bytes());
    bytes.extend(144u64.to_le_bytes());
    bytes.extend(8u32.to_le_bytes());
    bytes.extend((0..18).flat_map(|i| (i as f32).to_le_bytes()));
    let view = super::sweepersim_native_view_create_v1();
    let mut out = super::Electrical::default();
    out.size = std::mem::size_of::<super::Electrical>() as u32;
    assert_eq!(out.size, 168);
    let (first, rest) = bytes.split_at(30);
    // SAFETY: `view` is from create and freed last; each piece and `out` live
    // through their calls, and `out.size` is set.
    unsafe {
        for piece in [first, rest] {
            let len = piece.len() as u32;
            assert_eq!(
                super::sweepersim_native_view_telemetry_v1(view, piece.as_ptr(), len),
                0
            );
        }
        assert_eq!(
            super::sweepersim_native_view_electrical_v1(view, &mut out),
            0
        );
        super::sweepersim_native_view_free_v1(view);
    }
    assert_eq!(
        (out.epoch, out.flags, out.tick, out.available),
        (1, 8, 144, 1)
    );
    assert_eq!(out.values[17], 17.0);
}
