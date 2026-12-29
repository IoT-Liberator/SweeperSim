// SPDX-License-Identifier: Apache-2.0
//! The layers of the scene that all three apps offer, in the order and groups
//! of `data/layers.json`.
use crate::{choices, parts::Parts, scene_view::SceneView, strings as s, Session};
use serde::Deserialize;

#[derive(Clone, Copy, PartialEq, Eq, Debug, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Layer {
    Trail,
    MainBrush,
    SideBrush,
    Lidar,
    Cloud,
    RobotMap,
    Contacts,
    Zones,
}

/// How a control for a layer stands in a run.
pub struct Offer {
    /// A run that tells no map has no switch for it.
    pub shown: bool,
    pub enabled: bool,
    pub help: Option<String>,
}

impl Layer {
    /// The layers in the groups they are shown in.
    pub fn groups() -> &'static [Vec<Layer>] {
        choices::layer_groups()
    }

    pub fn all() -> impl Iterator<Item = Layer> {
        Self::groups().iter().flatten().copied()
    }

    /// The name of its control in the window's markup.
    pub fn key(self) -> &'static str {
        match self {
            Self::Trail => "trail",
            Self::MainBrush => "main_brush",
            Self::SideBrush => "side_brush",
            Self::Lidar => "lidar",
            Self::Cloud => "cloud",
            Self::RobotMap => "robot_map",
            Self::Contacts => "contacts",
            Self::Zones => "zones",
        }
    }

    pub fn label(self) -> String {
        match self {
            Self::Trail => s::layer_trail(),
            Self::MainBrush => s::layer_main_brush(),
            Self::SideBrush => s::layer_side_brush(),
            Self::Lidar => s::layer_lidar(),
            Self::Cloud => s::layer_cloud(),
            Self::RobotMap => s::map_title(),
            Self::Contacts => s::layer_contacts(),
            Self::Zones => s::layer_zones(),
        }
    }

    pub fn on(self, view: &SceneView) -> bool {
        match self {
            Self::Trail => view.trail,
            Self::MainBrush => view.main_brush,
            Self::SideBrush => view.side_brush,
            Self::Lidar => view.rays,
            Self::Cloud => view.cloud,
            Self::RobotMap => view.robot,
            Self::Contacts => view.contacts,
            Self::Zones => view.segments,
        }
    }

    pub fn set(self, view: &mut SceneView, on: bool) {
        let layer = match self {
            Self::Trail => &mut view.trail,
            Self::MainBrush => &mut view.main_brush,
            Self::SideBrush => &mut view.side_brush,
            Self::Lidar => &mut view.rays,
            Self::Cloud => &mut view.cloud,
            Self::RobotMap => &mut view.robot,
            Self::Contacts => &mut view.contacts,
            Self::Zones => &mut view.segments,
        };
        *layer = on;
    }

    /// The control of the layer while `session` is shown.
    pub fn offer(self, session: &Session) -> Offer {
        let brush = |has: bool, help: String, none: String| {
            let help = if has {
                format!("{help}\n{}", s::brush_estimated())
            } else {
                none
            };
            (true, has, Some(help))
        };
        let scans = session.geometry.lidar.is_some();
        let (shown, enabled, help) = match self {
            Self::MainBrush => brush(
                session.geometry.main_brush.is_some(),
                s::brush_band(),
                s::brush_no_main(),
            ),
            Self::SideBrush => brush(
                !session.geometry.side_brushes.is_empty(),
                s::brush_arc_help(),
                s::brush_no_side(),
            ),
            // A robot without a scanner has nothing to show there.
            Self::Cloud => (scans, true, Some(s::layer_cloud_help())),
            Self::Lidar => (scans, true, None),
            Self::RobotMap => robot_map(&session.parts, session.config.bench()),
            Self::Zones => {
                let any = session
                    .scene
                    .segments
                    .as_ref()
                    .is_some_and(|z| !z.is_empty());
                (true, any, None)
            }
            Self::Trail | Self::Contacts => (true, true, None),
        };
        Offer {
            shown,
            enabled,
            help,
        }
    }
}

fn robot_map(parts: &Parts, bench: bool) -> (bool, bool, Option<String>) {
    let help = if bench {
        s::status_not_simulated()
    } else {
        s::map_overlay_help()
    };
    (parts.robot_map, !bench, Some(help))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_layers_stand_in_one_list_in_order() {
        let keys: Vec<_> = Layer::all().map(Layer::key).collect();
        assert_eq!(
            keys,
            [
                "trail",
                "main_brush",
                "side_brush",
                "lidar",
                "cloud",
                "robot_map",
                "contacts",
                "zones"
            ]
        );
    }

    #[test]
    fn a_switch_sets_its_own_layer_only() {
        for layer in Layer::all() {
            let mut view = SceneView::default();
            let was = layer.on(&view);
            layer.set(&mut view, !was);
            assert_eq!(layer.on(&view), !was);
            let changed = Layer::all().filter(|l| l.on(&view) != l.on(&SceneView::default()));
            assert_eq!(changed.collect::<Vec<_>>(), [layer]);
        }
    }
}
