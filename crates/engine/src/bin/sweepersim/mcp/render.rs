// SPDX-License-Identifier: Apache-2.0
//! Pictures of a run without a GUI: a small raster with a PNG encoder, and
//! the same views as SVG.

use crate::run_evaluation::{Record, Sample};
use std::fmt::Write as _;
use sweepersim_engine::derived::to_scene;

const PALETTE: [[u8; 3]; 9] = [
    [255, 255, 255], // 0 floor
    [40, 40, 40],    // 1 wall
    [200, 200, 200], // 2 outside
    [30, 110, 220],  // 3 path
    [220, 30, 30],   // 4 bump
    [20, 160, 60],   // 5 start
    [240, 140, 0],   // 6 robot
    [130, 50, 170],  // 7 dock, firmware map walls
    [190, 225, 250], // 8 swept, firmware map floor
];

struct Stroke {
    colour: u8,
    points: Vec<[f64; 2]>,
}

struct Dot {
    colour: u8,
    at: [f64; 2],
    radius: f64,
}

/// A view in metres, y up: a background of cells, then lines, then discs.
struct Picture {
    min: [f64; 2],
    size: [f64; 2],
    cell: f64,
    columns: usize,
    rows: usize,
    cells: Vec<u8>,
    strokes: Vec<Stroke>,
    dots: Vec<Dot>,
}

fn robot(record: &Record, dots: &mut Vec<Dot>, strokes: &mut Vec<Stroke>) {
    let [x, y, yaw] = record.samples.last().map_or(record.start, Sample::pose);
    let r = record.radius;
    dots.push(Dot {
        colour: 6,
        at: [x, y],
        radius: r,
    });
    strokes.push(Stroke {
        colour: 1,
        points: vec![[x, y], [x + r * yaw.cos(), y + r * yaw.sin()]],
    });
}

fn picture(record: &Record, view: &str) -> Picture {
    let scene = &record.scene;
    let mut p = Picture {
        min: [0.0; 2],
        size: [
            scene.width as f64 * scene.cell,
            scene.height as f64 * scene.cell,
        ],
        cell: scene.cell,
        columns: scene.width,
        rows: scene.height,
        cells: scene
            .grid
            .iter()
            .map(|c| match c {
                b'#' => 1,
                b'?' => 2,
                _ => 0,
            })
            .collect(),
        strokes: Vec::new(),
        dots: Vec::new(),
    };
    if view == "scan" {
        // Around the robot: the latest range of each bearing.
        let [x, y, yaw] = record.samples.last().map_or(record.start, Sample::pose);
        let reach = 6.5;
        p.min = [x - reach, y - reach];
        p.size = [2.0 * reach; 2];
        p.columns = 1;
        p.rows = 1;
        p.cell = 2.0 * reach;
        p.cells = vec![0];
        for [angle, range] in record.scan.iter().flatten().filter(|r| r[1] > 0.0) {
            let a = yaw + angle;
            p.dots.push(Dot {
                colour: 3,
                at: [x + range * a.cos(), y + range * a.sin()],
                radius: 0.04,
            });
        }
        robot(record, &mut p.dots, &mut p.strokes);
        return p;
    }
    if view == "coverage" {
        for (cell, swept) in p.cells.iter_mut().zip(record.swept(record.radius)) {
            if *cell == 0 && swept.is_some() {
                *cell = 8;
            }
        }
    }
    if view == "map" {
        if let Some(map) = &record.map {
            for j in 0..map.height {
                for i in 0..map.width {
                    let colour = match map.cells[j * map.width + i] {
                        b'#' => 7,
                        b'.' => 8,
                        _ => continue,
                    };
                    let at = to_scene(
                        record.start,
                        map.origin[0] + (i as f64 + 0.5) * map.cell,
                        map.origin[1] + (j as f64 + 0.5) * map.cell,
                    );
                    let (x, y) = ((at[0] / scene.cell).floor(), (at[1] / scene.cell).floor());
                    if x >= 0.0
                        && y >= 0.0
                        && (x as usize) < scene.width
                        && (y as usize) < scene.height
                    {
                        let cell = &mut p.cells[y as usize * scene.width + x as usize];
                        // Truth walls stay visible under firmware floor.
                        if colour == 7 || *cell != 1 {
                            *cell = colour;
                        }
                    }
                }
            }
        }
    }
    let mut points: Vec<[f64; 2]> = Vec::new();
    for (_, x, y) in record.path() {
        if points
            .last()
            .is_none_or(|l| (l[0] - x).hypot(l[1] - y) >= scene.cell / 2.0)
        {
            points.push([x, y]);
        }
    }
    p.strokes.push(Stroke { colour: 3, points });
    if let Some(d) = scene.dock {
        p.dots.push(Dot {
            colour: 7,
            at: [d[0], d[1]],
            radius: 0.08,
        });
    }
    p.dots.push(Dot {
        colour: 5,
        at: [record.start[0], record.start[1]],
        radius: 0.07,
    });
    for e in record
        .events
        .iter()
        .filter(|e| e["kind"] == "bumper" && e["active"] == true)
    {
        let t = e["t_ns"].as_f64().unwrap_or(0.0) / 1e6;
        let i = record.samples.partition_point(|s| s.t_ms() <= t);
        if let Some(s) = record.samples.get(i.saturating_sub(1)) {
            let [x, y, _] = s.pose();
            p.dots.push(Dot {
                colour: 4,
                at: [x, y],
                radius: 0.05,
            });
        }
    }
    robot(record, &mut p.dots, &mut p.strokes);
    p
}

/// The palette-index raster, top row first, at `scale` pixels per metre.
fn raster(p: &Picture, max_px: usize) -> (usize, usize, Vec<u8>) {
    let longest = p.size[0].max(p.size[1]);
    let scale = (max_px as f64 / longest).min(200.0);
    let width = (p.size[0] * scale).round().max(1.0) as usize;
    let height = (p.size[1] * scale).round().max(1.0) as usize;
    let mut pixels = vec![0u8; width * height];
    for py in 0..height {
        let y = p.size[1] - (py as f64 + 0.5) / scale;
        let j = ((y / p.cell) as usize).min(p.rows - 1);
        for px in 0..width {
            let i = (((px as f64 + 0.5) / scale / p.cell) as usize).min(p.columns - 1);
            pixels[py * width + px] = p.cells[j * p.columns + i];
        }
    }
    let to_pixel = |at: [f64; 2]| {
        [
            (at[0] - p.min[0]) * scale,
            (p.size[1] - (at[1] - p.min[1])) * scale,
        ]
    };
    let mut put = |x: f64, y: f64, colour: u8| {
        if x >= 0.0 && y >= 0.0 && (x as usize) < width && (y as usize) < height {
            pixels[y as usize * width + x as usize] = colour;
        }
    };
    // Discs go down first so that the path and heading stay readable.
    for dot in &p.dots {
        let c = to_pixel(dot.at);
        let r = (dot.radius * scale).max(1.5);
        let reach = r.ceil() as i64;
        for dy in -reach..=reach {
            for dx in -reach..=reach {
                if ((dx * dx + dy * dy) as f64).sqrt() <= r {
                    put(c[0] + dx as f64, c[1] + dy as f64, dot.colour);
                }
            }
        }
    }
    for stroke in &p.strokes {
        for pair in stroke.points.windows(2) {
            let (a, b) = (to_pixel(pair[0]), to_pixel(pair[1]));
            let steps = (b[0] - a[0]).abs().max((b[1] - a[1]).abs()).ceil().max(1.0);
            for k in 0..=steps as usize {
                let f = k as f64 / steps;
                put(
                    a[0] + (b[0] - a[0]) * f,
                    a[1] + (b[1] - a[1]) * f,
                    stroke.colour,
                );
            }
        }
    }
    (width, height, pixels)
}

pub fn png(record: &Record, view: &str, max_px: usize) -> (usize, usize, Vec<u8>) {
    let (width, height, pixels) = raster(&picture(record, view), max_px);
    (width, height, encode_png(width, height, &pixels))
}

pub fn svg(record: &Record, view: &str) -> String {
    let p = picture(record, view);
    let hex = |c: u8| {
        let [r, g, b] = PALETTE[usize::from(c)];
        format!("#{r:02x}{g:02x}{b:02x}")
    };
    // Centimetres, y flipped.
    let x = |v: f64| ((v - p.min[0]) * 100.0).round();
    let y = |v: f64| ((p.size[1] - (v - p.min[1])) * 100.0).round();
    let mut out = format!(
        "<svg xmlns=\"http://www.w3.org/2000/svg\" viewBox=\"0 0 {} {}\"><rect width=\"100%\" height=\"100%\" fill=\"#ffffff\"/>",
        (p.size[0] * 100.0).round(),
        (p.size[1] * 100.0).round()
    );
    let cm = p.cell * 100.0;
    for j in 0..p.rows {
        let mut i = 0;
        while i < p.columns {
            let c = p.cells[j * p.columns + i];
            let mut n = 1;
            while i + n < p.columns && p.cells[j * p.columns + i + n] == c {
                n += 1;
            }
            if c != 0 {
                let _ = write!(
                    out,
                    "<rect x=\"{:.0}\" y=\"{:.0}\" width=\"{:.0}\" height=\"{:.0}\" fill=\"{}\"/>",
                    i as f64 * cm,
                    (p.rows - 1 - j) as f64 * cm,
                    n as f64 * cm,
                    cm,
                    hex(c)
                );
            }
            i += n;
        }
    }
    for dot in &p.dots {
        let _ = write!(
            out,
            "<circle cx=\"{}\" cy=\"{}\" r=\"{:.0}\" fill=\"{}\"/>",
            x(dot.at[0]),
            y(dot.at[1]),
            dot.radius * 100.0,
            hex(dot.colour)
        );
    }
    for stroke in &p.strokes {
        out.push_str("<polyline fill=\"none\" stroke-width=\"2\" points=\"");
        for point in &stroke.points {
            let _ = write!(out, "{},{} ", x(point[0]), y(point[1]));
        }
        let _ = write!(out, "\" stroke=\"{}\"/>", hex(stroke.colour));
    }
    out.push_str("</svg>");
    out
}

/// Deflate with fixed Huffman codes and runs only: flat plans shrink well
/// and the encoder stays small.
fn deflate(data: &[u8]) -> Vec<u8> {
    let mut out = vec![0x78, 0x01];
    let (mut bits, mut used) = (0u32, 0u32);
    let mut put = |value: u32, count: u32, out: &mut Vec<u8>| {
        bits |= value << used;
        used += count;
        while used >= 8 {
            out.push(bits as u8);
            bits >>= 8;
            used -= 8;
        }
    };
    // Huffman codes are written from their most significant bit.
    let reversed = |code: u32, count: u32| code.reverse_bits() >> (32 - count);
    let symbol = |s: u32| match s {
        0..=143 => (reversed(0x30 + s, 8), 8),
        144..=255 => (reversed(0x190 + s - 144, 9), 9),
        256..=279 => (reversed(s - 256, 7), 7),
        _ => (reversed(0xc0 + s - 280, 8), 8),
    };
    put(1, 1, &mut out); // final block
    put(1, 2, &mut out); // fixed codes
                         // (first length, symbol, extra bits)
    const LENGTHS: [(usize, u32, u32); 29] = [
        (3, 257, 0),
        (4, 258, 0),
        (5, 259, 0),
        (6, 260, 0),
        (7, 261, 0),
        (8, 262, 0),
        (9, 263, 0),
        (10, 264, 0),
        (11, 265, 1),
        (13, 266, 1),
        (15, 267, 1),
        (17, 268, 1),
        (19, 269, 2),
        (23, 270, 2),
        (27, 271, 2),
        (31, 272, 2),
        (35, 273, 3),
        (43, 274, 3),
        (51, 275, 3),
        (59, 276, 3),
        (67, 277, 4),
        (83, 278, 4),
        (99, 279, 4),
        (115, 280, 4),
        (131, 281, 5),
        (163, 282, 5),
        (195, 283, 5),
        (227, 284, 5),
        (258, 285, 0),
    ];
    let mut i = 0;
    while i < data.len() {
        let mut run = 0;
        if i > 0 {
            while run < 258 && i + run < data.len() && data[i + run] == data[i - 1] {
                run += 1;
            }
        }
        if run >= 3 {
            let (base, code, extra) = *LENGTHS
                .iter()
                .rev()
                .find(|l| l.0 <= run)
                .expect("runs are at least 3");
            let (v, n) = symbol(code);
            put(v, n, &mut out);
            put((run - base) as u32, extra, &mut out);
            put(0, 5, &mut out); // distance 1
            i += run;
        } else {
            let (v, n) = symbol(u32::from(data[i]));
            put(v, n, &mut out);
            i += 1;
        }
    }
    let (v, n) = symbol(256);
    put(v, n, &mut out);
    put(0, 7, &mut out);
    let (mut a, mut b) = (1u32, 0u32);
    for byte in data {
        a = (a + u32::from(*byte)) % 65521;
        b = (b + a) % 65521;
    }
    out.extend_from_slice(&((b << 16) | a).to_be_bytes());
    out
}

fn crc(data: &[u8]) -> u32 {
    let mut c = !0u32;
    for byte in data {
        c ^= u32::from(*byte);
        for _ in 0..8 {
            c = (c >> 1) ^ (0xedb8_8320 & 0u32.wrapping_sub(c & 1));
        }
    }
    !c
}

fn encode_png(width: usize, height: usize, pixels: &[u8]) -> Vec<u8> {
    let mut out = b"\x89PNG\r\n\x1a\n".to_vec();
    let mut chunk = |kind: &[u8; 4], body: &[u8]| {
        out.extend_from_slice(&(body.len() as u32).to_be_bytes());
        let mut data = kind.to_vec();
        data.extend_from_slice(body);
        out.extend_from_slice(&data);
        out.extend_from_slice(&crc(&data).to_be_bytes());
    };
    let mut header = Vec::new();
    header.extend_from_slice(&(width as u32).to_be_bytes());
    header.extend_from_slice(&(height as u32).to_be_bytes());
    header.extend_from_slice(&[8, 3, 0, 0, 0]); // 8-bit palette
    chunk(b"IHDR", &header);
    chunk(b"PLTE", &PALETTE.concat());
    let mut raw = Vec::with_capacity((width + 1) * height);
    for row in pixels.chunks(width) {
        raw.push(0);
        raw.extend_from_slice(row);
    }
    chunk(b"IDAT", &deflate(&raw));
    chunk(b"IEND", &[]);
    out
}
