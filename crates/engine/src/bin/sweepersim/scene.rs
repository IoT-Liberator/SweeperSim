// SPDX-License-Identifier: Apache-2.0
//! A scene as a run is scored in it: its floor plan, start and station mark.
//! `mcp` builds its own scenes and the ones a client registers on top.

use serde_json::Value;
use sweepersim_engine::derived::FloorPlan;
use sweepersim_error::Error;

/// The station of a scene that brings none.
pub const DOCK: &str = include_str!("../../../../../robots/s50/dock.sdf");

/// A scene: the floor plan the server evaluates against, and the files the
/// engine loads.
#[derive(Clone)]
pub struct Scene {
    pub id: String,
    pub description: String,
    pub class: &'static str,
    pub width: usize,
    pub height: usize,
    pub cell: f64,
    /// Rows bottom-up, as in the scene file.
    pub grid: Vec<u8>,
    pub start: [f64; 3],
    pub dock: Option<[f64; 3]>,
    /// Scene JSON and the sibling files it names.
    pub(crate) files: Vec<(&'static str, String)>,
    /// The scene as `scene_register` takes it.
    pub form: Value,
    /// Cells with no floor or no room, beyond the walls; empty without any.
    pub no_go: Vec<bool>,
    /// What the text drawing shows beside walls.
    pub(crate) marks: Vec<(char, Area)>,
}

/// What a mark of the text drawing covers.
#[derive(Clone, Copy)]
pub enum Area {
    Rect([f64; 4]),
    /// Centre, half size and yaw.
    Turned([f64; 2], [f64; 2], f64),
    Disc([f64; 2], f64),
    /// From, to and half width.
    Strip([f64; 2], [f64; 2], f64),
}

impl Area {
    /// Whether `p` is inside, grown by `margin`.
    pub fn holds(&self, p: [f64; 2], margin: f64) -> bool {
        match *self {
            Area::Rect([x0, y0, x1, y1]) => {
                p[0] >= x0 - margin
                    && p[0] <= x1 + margin
                    && p[1] >= y0 - margin
                    && p[1] <= y1 + margin
            }
            Area::Turned(c, h, yaw) => {
                let (s, k) = yaw.sin_cos();
                let (dx, dy) = (p[0] - c[0], p[1] - c[1]);
                (k * dx + s * dy).abs() <= h[0] + margin && (k * dy - s * dx).abs() <= h[1] + margin
            }
            Area::Disc(c, r) => (p[0] - c[0]).hypot(p[1] - c[1]) <= r + margin,
            Area::Strip(a, b, half) => {
                let (ex, ey) = (b[0] - a[0], b[1] - a[1]);
                let t = (((p[0] - a[0]) * ex + (p[1] - a[1]) * ey) / (ex * ex + ey * ey))
                    .clamp(0.0, 1.0);
                (a[0] + t * ex - p[0]).hypot(a[1] + t * ey - p[1]) <= half + margin
            }
        }
    }
}

pub(crate) fn pose(value: &Value) -> Option<[f64; 3]> {
    let a = value.as_array()?;
    let n = |i: usize| a.get(i).and_then(Value::as_f64).filter(|v| v.is_finite());
    (a.len() == 3).then_some(())?;
    Some([n(0)?, n(1)?, n(2)?])
}

impl Scene {
    /// The floor plan and start of a scene file, to evaluate a run in it.
    pub fn from_file(path: &std::path::Path) -> Result<Scene, Error> {
        let text = std::fs::read_to_string(path)
            .map_err(|e| Error::refused(e.to_string()).caused_by(e))?;
        let doc: Value =
            serde_json::from_str(&text).map_err(|e| Error::refused(e.to_string()).caused_by(e))?;
        Self::from_json("file", "", "client", &doc)
    }

    pub(crate) fn from_json(
        id: &str,
        description: &str,
        class: &'static str,
        doc: &Value,
    ) -> Result<Scene, Error> {
        let size = |k: &str| {
            doc[k]
                .as_u64()
                .filter(|v| (1..=2000).contains(v))
                .ok_or_else(|| Error::refused(format!("scene {k} must be 1..2000")))
        };
        let (width, height) = (size("width")? as usize, size("height")? as usize);
        let cell = doc["cell"]
            .as_f64()
            .filter(|c| (0.01..=0.5).contains(c))
            .ok_or_else(|| Error::refused("scene cell must be 0.01..0.5 metres"))?;
        let grid = doc["grid"].as_str().unwrap_or("").as_bytes().to_vec();
        if grid.len() != width * height
            || !grid
                .iter()
                .all(|c| matches!(c, b'#' | b'?' | b'.' | b'A'..=b'J'))
        {
            return Err(Error::refused(
                "scene grid must hold width*height characters out of # ? . A-J, rows bottom-up",
            ));
        }
        let start = pose(&doc["dockApproach"])
            .ok_or_else(|| Error::refused("scene needs a start pose [x,y,yaw]"))?;
        // A scene may mark the station's place without standing a dock there.
        let dock = pose(&doc["dock"]);
        Ok(Scene {
            id: id.into(),
            description: description.into(),
            class,
            width,
            height,
            cell,
            grid,
            start,
            dock,
            files: Vec::new(),
            form: Value::Null,
            no_go: Vec::new(),
            marks: Vec::new(),
        })
    }

    /// The floor plan the run is evaluated against.
    pub fn floor(&self) -> FloorPlan<'_> {
        FloorPlan {
            width: self.width,
            height: self.height,
            cell: self.cell,
            grid: &self.grid,
            no_go: &self.no_go,
        }
    }

    pub fn at(&self, x: f64, y: f64) -> u8 {
        self.floor().at(x, y)
    }

    pub fn open(c: u8) -> bool {
        FloorPlan::open(c)
    }

    /// The scene's station mark, where a station stands there.
    pub fn station_at(&self) -> Option<[f64; 3]> {
        self.dock
            .filter(|_| self.files.iter().any(|file| file.0 == "dock.sdf"))
    }

    /// The description of the station that stands, or would stand, at the
    /// scene's mark.
    pub fn station(&self) -> &str {
        self.files
            .iter()
            .find(|file| file.0 == "dock.sdf")
            .map_or(DOCK, |file| file.1.as_str())
    }
}
