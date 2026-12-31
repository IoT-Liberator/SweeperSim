// SPDX-License-Identifier: Apache-2.0
//! The `lidar ...` command a scene reaches the engine as, parsed.
//! [`geometry_files`](super::geometry_files) describes the words.

use sweepersim_error::Error;
fn number<T: std::str::FromStr>(s: Option<&str>) -> Result<T, Error> {
    s.and_then(|s| s.parse().ok())
        .ok_or_else(|| Error::damaged("missing or invalid command argument"))
}

fn finite(s: Option<&str>) -> Result<f64, Error> {
    let n: f64 = number(s)?;
    if n.is_finite() {
        Ok(n)
    } else {
        Err(Error::damaged("non-finite number"))
    }
}

/// The `lidar W H CELL X Y YAW GRID [AX AY BX BY] [mesh=PATH]
/// [surface=PATH]` scene command.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct SceneSpec {
    pub width: usize,
    pub height: usize,
    pub cell: f64,
    /// Start pose of the axle in scene metres and radians.
    pub start: [f64; 3],
    pub grid: String,
    /// Step edge: floor to the right of A->B, within the tread, is missing.
    pub edge: Option<[f64; 4]>,
    /// Geometry beside the grid (see `scene::geometry_files`).
    pub ground: crate::scene::geometry_files::GroundSpec,
}

impl SceneSpec {
    pub(crate) fn room(&self) -> crate::world::Room<'_> {
        crate::world::Room {
            width: self.width,
            height: self.height,
            cell: self.cell,
            at: self.start,
            grid: &self.grid,
            edge: self.edge,
            ground: &self.ground,
        }
    }

    pub(crate) fn parse(scene: &str) -> Result<Self, Error> {
        let (scene, ground) = crate::scene::geometry_files::GroundSpec::split(scene)?;
        let mut words = scene.split_ascii_whitespace();
        if words.next() != Some("lidar") {
            return Err(Error::damaged("a scene command starts with lidar"));
        }
        let width: usize = number(words.next())?;
        let height: usize = number(words.next())?;
        let cell = finite(words.next())?;
        let start = [
            finite(words.next())?,
            finite(words.next())?,
            finite(words.next())?,
        ];
        let grid = words
            .next()
            .ok_or_else(|| Error::damaged("missing lidar grid"))?
            .to_owned();
        let edge = if let Some(ax) = words.next() {
            Some([
                finite(Some(ax))?,
                finite(words.next())?,
                finite(words.next())?,
                finite(words.next())?,
            ])
        } else {
            None
        };
        if words.next().is_some() {
            return Err(Error::damaged("extra lidar arguments"));
        }
        Ok(Self {
            width,
            height,
            cell,
            start,
            grid,
            edge,
            ground,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn scene_command_round_trip() {
        let scene = SceneSpec::parse("lidar 2 1 0.5 0.25 0.25 1.5 .. 0 1 2 1").unwrap();
        assert_eq!((scene.width, scene.height, scene.cell), (2, 1, 0.5));
        assert_eq!(scene.start, [0.25, 0.25, 1.5]);
        assert_eq!(scene.edge, Some([0.0, 1.0, 2.0, 1.0]));
        assert_eq!(SceneSpec::parse("lidar 1 1 1 0 0 0 .").unwrap().edge, None);
        for bad in [
            "",
            "step 123",
            "scene 1 1 1 0 0 0 .",
            "lidar 1 1 1 0 0 0",
            "lidar 1 1 1 0 0 0 . 1",
            "lidar 1 1 1 0 0 0 . 1 2 3 NaN",
            "lidar 1 1 1 0 0 0 . 1 2 3 4 5",
        ] {
            assert!(SceneSpec::parse(bad).is_err(), "{bad}");
        }
    }
}
