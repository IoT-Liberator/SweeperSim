// SPDX-License-Identifier: Apache-2.0
//! On-demand reference scan. Session ownership prevents results crossing restarts.
use crate::{cpath, err, ffi, model::FILES, root, Result, Session};
use std::{
    ffi::CString,
    fs,
    sync::mpsc::{self, Receiver, TryRecvError},
};

pub struct Slice {
    pub width: usize,
    pub cells: Vec<u8>,
    pub cell: f64,
    pub scanner: f64,
}
#[derive(Default)]
pub enum Reference {
    #[default]
    Idle,
    Computing(Receiver<Result<Slice>>),
    Ready(Slice),
    Unavailable(String),
}

fn scanner(model: u32) -> Result<f64> {
    let name = FILES
        .get(model.saturating_sub(1) as usize)
        .ok_or("Unknown robot")?;
    let xml =
        fs::read_to_string(root().join("robots").join(name).join("robot.sdf")).map_err(err)?;
    let doc = roxmltree::Document::parse(&xml).map_err(err)?;
    fn pose(n: roxmltree::Node<'_, '_>) -> Result<[f64; 6]> {
        let Some(p) = n.children().find(|c| c.has_tag_name("pose")) else {
            return Ok([0.; 6]);
        };
        let mut words = p.text().unwrap_or("").split_ascii_whitespace();
        let mut v = [0.; 6];
        for q in &mut v {
            *q = words
                .next()
                .and_then(|w| w.parse::<f64>().ok())
                .filter(|v| v.is_finite())
                .ok_or("Invalid scanner pose")?;
        }
        Ok(v)
    }
    let sensor = doc
        .descendants()
        .find(|s| {
            s.has_tag_name("sensor")
                && s.attribute("name") == Some("lds")
                && s.parent().is_some_and(|p| p.has_tag_name("link"))
        })
        .ok_or("No LiDAR on this model")?;
    let p = pose(sensor.parent().unwrap())?;
    let s = pose(sensor)?;
    Ok(p[2] - p[4].sin() * s[0] + p[4].cos() * (p[3].sin() * s[1] + p[3].cos() * s[2]))
}
impl Session {
    pub fn request_reference(&mut self) {
        use Reference::*;
        let result = match &self.reference {
            Computing(rx) => match rx.try_recv() {
                Ok(v) => v,
                Err(TryRecvError::Empty) => return,
                Err(_) => Err("Reference scan interrupted".into()),
            },
            Idle => {
                let Some(mesh) = self.plan.mesh.as_deref() else {
                    self.reference = Unavailable("This scene only has a 2D grid".into());
                    return;
                };
                let path = self.config.scene.with_file_name(mesh);
                let (w, h, cell, grid) = (
                    self.plan.width as u32,
                    self.plan.height as u32,
                    self.plan.cell,
                    self.plan.grid.clone(),
                );
                let model = self.view.motion.model;
                if model == 0 {
                    return;
                }
                let (tx, rx) = mpsc::channel();
                let build = move || -> Result<Slice> {
                    let path = cpath(&path)?;
                    let grid = CString::new(grid).map_err(err)?;
                    let z = scanner(model)?;
                    let mut spec = ffi::Scan {
                        size: std::mem::size_of::<ffi::Scan>() as u32,
                        ..Default::default()
                    };
                    let run = |spec: &mut ffi::Scan, buf: &mut [u8]| unsafe {
                        ffi::scan(
                            path.as_ptr(),
                            w,
                            h,
                            cell,
                            grid.as_ptr(),
                            z,
                            spec,
                            if buf.is_empty() {
                                std::ptr::null_mut()
                            } else {
                                buf.as_mut_ptr()
                            },
                            buf.len() as u32,
                        )
                    };
                    let n = run(&mut spec, &mut []);
                    if n <= 0 || spec.abi != 1 || spec.width as u64 * spec.height as u64 != n as u64
                    {
                        return Err("Invalid reference dimensions".into());
                    }
                    let mut cells = Vec::new();
                    cells.try_reserve_exact(n as usize).map_err(err)?;
                    cells.resize(n as usize, 0u8);
                    if run(&mut spec, &mut cells) != n {
                        return Err("Cannot slice this mesh".into());
                    }
                    Ok(Slice {
                        width: spec.width as usize,
                        cell: spec.cell,
                        scanner: z,
                        cells,
                    })
                };
                self.reference = match std::thread::Builder::new()
                    .name("reference-scan".into())
                    .spawn(move || {
                        let _ = tx.send(build());
                    }) {
                    Ok(_) => Computing(rx),
                    Err(e) => Unavailable(err(e)),
                };
                return;
            }
            _ => return,
        };
        self.reference = match result {
            Ok(v) => Ready(v),
            Err(e) => Unavailable(e),
        };
    }
}
