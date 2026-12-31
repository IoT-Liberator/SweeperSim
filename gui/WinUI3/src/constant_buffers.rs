// SPDX-License-Identifier: Apache-2.0
//! The constant buffers of `stage.hlsl`: each struct has the name of its
//! `cbuffer` and its members, in their order and at their offsets. A buffer's
//! size is a multiple of 16 bytes, and no member crosses a 16-byte line.

/// What all of a picture shares.
#[repr(C)]
pub(crate) struct SceneConstants {
    pub(crate) projection: [f32; 16],
    pub(crate) joints: [[f32; 16]; 32],
    pub(crate) eye: [f32; 4],
    pub(crate) background: [f32; 4],
}

/// One part of a model.
#[repr(C)]
#[derive(Default)]
pub(crate) struct PartConstants {
    pub(crate) paint: [f32; 4],
    pub(crate) glow: [f32; 3],
    pub(crate) metalness: f32,
    pub(crate) roughness: f32,
    /// 1 for a robot, whose dark parts a dark window lifts; 0 for a house,
    /// whose colours come out as they are.
    pub(crate) lift: f32,
    /// The joint that moves it.
    pub(crate) link: u32,
    /// Its texture among the mesh's; -1 for none.
    pub(crate) image: i32,
}

/// The dots of the point cloud.
#[repr(C)]
pub(crate) struct DotConstants {
    pub(crate) echo_colour: [f32; 4],
    pub(crate) mirrored_colour: [f32; 3],
    /// How much nearer than its point a dot is drawn, in clip depth.
    pub(crate) dot_nearer: f32,
    /// In clip space.
    pub(crate) dot_size: [f32; 2],
    pub(crate) dot_unused: [f32; 2],
}

/// A layer of the floor the brushes have swept.
#[repr(C)]
pub(crate) struct SweptConstants {
    pub(crate) floor_colour: [f32; 4],
    /// How far a corner's offset moves it, in metres.
    pub(crate) floor_grow: f32,
    /// How much of the opacity is lost towards the edge.
    pub(crate) floor_fade: f32,
    pub(crate) floor_unused: [f32; 2],
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::mem::{offset_of, size_of};

    /// Each member of the `cbuffer` `name` of the shader with its offset, and
    /// the buffer's size, by HLSL's packing rules.
    fn declared(name: &str) -> (Vec<(String, usize)>, usize) {
        let source = include_str!("stage.hlsl");
        let (_, body) = source
            .split_once(&format!("cbuffer {name} "))
            .unwrap_or_else(|| panic!("no cbuffer {name}"));
        let body = body.split_once('{').unwrap().1;
        let body = body.split_once("};").unwrap().0;
        let code: String = body
            .lines()
            .map(|line| line.split("//").next().unwrap())
            .collect();
        let mut members = Vec::new();
        let mut at = 0_usize;
        for statement in code.split(';').map(str::trim).filter(|s| !s.is_empty()) {
            let statement = statement.strip_prefix("row_major ").unwrap_or(statement);
            let (kind, names) = statement.split_once(' ').unwrap();
            let size = match kind {
                "float4x4" => 64,
                "float4" => 16,
                "float3" => 12,
                "float2" => 8,
                "float" | "uint" | "int" => 4,
                other => panic!("unknown type {other}"),
            };
            for name in names.split(',').map(str::trim) {
                let (name, count) = match name.split_once('[') {
                    Some((name, count)) => (name, count.trim_end_matches(']').parse().unwrap()),
                    None => (name, 1),
                };
                // Arrays and matrices start a line; a vector does not cross one.
                if count > 1 || size > 16 || at % 16 + size > 16 {
                    at = at.next_multiple_of(16);
                }
                members.push((name.to_owned(), at));
                at += size * count;
            }
        }
        (members, at.next_multiple_of(16))
    }

    macro_rules! same_layout {
        ($buffer:ident: $($member:ident),+) => {{
            let ours = vec![$((stringify!($member).to_owned(), offset_of!($buffer, $member))),+];
            assert_eq!(declared(stringify!($buffer)), (ours, size_of::<$buffer>()));
        }};
    }

    #[test]
    fn the_structs_lie_as_the_shader_declares_them() {
        same_layout!(SceneConstants: projection, joints, eye, background);
        same_layout!(PartConstants: paint, glow, metalness, roughness, lift, link, image);
        same_layout!(DotConstants: echo_colour, mirrored_colour, dot_nearer, dot_size, dot_unused);
        same_layout!(SweptConstants: floor_colour, floor_grow, floor_fade, floor_unused);
    }
}
