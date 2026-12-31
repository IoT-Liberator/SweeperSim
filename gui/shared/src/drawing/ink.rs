// SPDX-License-Identifier: Apache-2.0
//! The colours of the drawings, in a light and a dark appearance.
use crate::choices;

pub type Rgb = [u8; 3];
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Ink {
    Text,
    Muted,
    Card,
    /// Translucent panel over the scene.
    Overlay,
    /// Translucent plate behind a label.
    Veil,
    Tile,
    Edge,
    Blue,
    Green,
    Gold,
    Red,
    Ground,
    Wall,
    Backdrop,
    Grid,
    Dark,
    White,
    Sea,
    /// The floor the main brush has covered, and the side brush's arcs.
    BrushBand,
    BrushArc,
    Ray,
    /// The part of a ray that a pane of glass turned: magenta and lemon, apart
    /// from the ray, the trail and the robot's map also without red and green.
    Mirror,
    /// The places the scanner has seen. The deep one stands on every floor.
    Cloud,
    Body,
    /// The tint of the robot's room of this number (from 1).
    Room(u8),
    /// The same as a wash over the scene, and that of the robot's free floor.
    RoomWash(u8),
    Wash,
}
use Ink::*;
impl Ink {
    /// Opacity of a fill: panels and label plates let the scene show through.
    pub fn alpha(self) -> f64 {
        match self {
            Overlay => 0.88,
            Veil => 0.72,
            RoomWash(_) => 0.45,
            Wash => 0.22,
            _ => 1.,
        }
    }
    /// The colour as the painters show it: `contrast` is what the system asks
    /// for more of, which takes lines and words further from their window.
    pub fn shown(self, dark: bool, contrast: bool) -> Rgb {
        let rgb = self.rgb(dark);
        if contrast && self.drawn_on_a_ground() {
            strengthened(rgb, dark)
        } else {
            rgb
        }
    }
    /// A line, a mark or words; not what these lie on.
    fn drawn_on_a_ground(self) -> bool {
        matches!(
            self,
            Text | Muted
                | Edge
                | Blue
                | Green
                | Gold
                | Red
                | Wall
                | Ray
                | Mirror
                | Cloud
                | BrushBand
                | BrushArc
        )
    }
    pub fn rgb(self, dark: bool) -> Rgb {
        let (l, d) = match self {
            Text => ([28, 33, 40], [244, 246, 250]),
            Muted => ([77, 86, 98], [189, 198, 210]),
            Card => ([255, 255, 255], [43, 43, 45]),
            Overlay => ([255, 255, 255], [43, 43, 45]),
            Veil => ([255, 255, 255], [0, 0, 0]),
            Tile => ([246, 247, 249], [54, 55, 58]),
            Edge => ([118, 130, 144], [151, 163, 177]),
            Blue => ([0, 94, 156], [122, 209, 255]),
            Green => ([8, 110, 91], [98, 221, 194]),
            Gold => ([146, 78, 9], [255, 197, 110]),
            Red => ([180, 22, 57], [255, 181, 193]),
            Ground => ([227, 235, 244], [62, 84, 108]),
            Wall => ([113, 134, 158], [192, 208, 225]),
            Backdrop => ([234, 234, 232], [25, 26, 28]),
            Grid => ([218, 218, 216], [39, 40, 43]),
            Dark => ([34, 47, 63], [22, 27, 35]),
            White => ([253, 254, 255], [235, 240, 246]),
            Sea => ([157, 225, 209], [39, 109, 106]),
            BrushBand => {
                let tints = choices::palette();
                (tints.brush_band_light, tints.brush_band_dark)
            }
            BrushArc => {
                let tints = choices::palette();
                (tints.brush_arc_light, tints.brush_arc_dark)
            }
            Ray => ([10, 122, 112], [68, 196, 182]),
            Mirror => ([128, 0, 112], [255, 240, 0]),
            Cloud => ([0, 66, 61], [143, 245, 228]),
            Body => ([230, 235, 242], [61, 70, 83]),
            Wash => return Blue.rgb(dark),
            Room(id) | RoomWash(id) => {
                let tints = choices::palette();
                let i = usize::from(id.max(1) - 1) % tints.room_tints_light.len();
                (tints.room_tints_light[i], tints.room_tints_dark[i])
            }
        };
        if dark {
            d
        } else {
            l
        }
    }
}

/// `rgb` as increased contrast has it, by the rule of the Mac app: further from
/// the window, towards black on a light one and white on a dark one.
fn strengthened(rgb: Rgb, dark: bool) -> Rgb {
    let end = if dark { 255. } else { 0. };
    rgb.map(|c| (f64::from(c) + (end - f64::from(c)) * 0.35).round() as u8)
}

/// A window of this background colour is a dark one.
pub fn dark_window([r, g, b]: Rgb) -> bool {
    2126 * u32::from(r) + 7152 * u32::from(g) + 722 * u32::from(b) < 128 * 10_000
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn more_contrast_takes_lines_and_words_further_from_their_window() {
        assert_eq!(Blue.shown(false, true), [0, 61, 101]);
        assert_eq!(Blue.shown(true, true), [169, 225, 255]);
        assert_eq!(Blue.shown(false, false), Blue.rgb(false));
        for ground in [Card, Tile, Body, Ground, Backdrop, Sea, Room(3), Wash] {
            assert_eq!(ground.shown(true, true), ground.rgb(true), "{ground:?}");
        }
        assert!(dark_window([0, 0, 0]) && !dark_window([255, 250, 239]));
    }

    #[test]
    fn data_colors_have_contrast_in_both_themes() {
        fn luminance(c: Rgb) -> f64 {
            let [r, g, b] = c.map(|x| {
                let v = x as f64 / 255.;
                if v <= 0.04045 {
                    v / 12.92
                } else {
                    ((v + 0.055) / 1.055).powf(2.4)
                }
            });
            0.2126 * r + 0.7152 * g + 0.0722 * b + 0.05
        }
        for dark in [false, true] {
            let mut text: f64 = 100.;
            let mut graphics: f64 = 100.;
            for bg in [Card, Tile, Body, Ground] {
                let contrast = |c: Ink| {
                    let r = luminance(c.rgb(dark)) / luminance(bg.rgb(dark));
                    r.max(1. / r)
                };
                for fg in [Text, Muted, Blue, Green, Gold, Red] {
                    text = text.min(contrast(fg));
                }
                for fg in [Edge, Wall, Ray, Mirror] {
                    graphics = graphics.min(contrast(fg));
                }
            }
            // What is drawn over the robot's rooms: walls and numbers (Text),
            // the path (Blue) and the pose (Gold).
            let mut rooms: f64 = 100.;
            for id in 1..=8 {
                for fg in [Text, Blue, Gold] {
                    let r = luminance(fg.rgb(dark)) / luminance(Room(id).rgb(dark));
                    rooms = rooms.min(r.max(1. / r));
                }
            }
            assert!(rooms >= 4.5, "dark={dark} rooms {rooms:.2}");
            println!("dark={dark} text={text:.2} graphic={graphics:.2} rooms={rooms:.2}");
            assert!(text >= 4.5 && graphics >= 3.);
        }
    }
}
