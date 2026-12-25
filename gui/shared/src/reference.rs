// SPDX-License-Identifier: Apache-2.0
//! On-demand reference scan. Session ownership prevents results crossing restarts.
use crate::strings as s;
use crate::{err, Result, Session};
use std::sync::mpsc::{self, Receiver, TryRecvError};
use sweepersim_engine::view::reference_slice;

pub struct Slice {
    pub width: usize,
    pub cells: Vec<u8>,
    pub cell: f64,
}
#[derive(Default)]
pub enum Reference {
    #[default]
    Idle,
    Computing(Receiver<Result<Slice>>),
    Ready(Slice),
    Unavailable(String),
}

impl Session {
    pub fn request_reference(&mut self) {
        use Reference::*;
        let result = match &self.reference {
            Computing(rx) => match rx.try_recv() {
                Ok(v) => v,
                Err(TryRecvError::Empty) => return,
                Err(_) => Err(s::fault_reference_scan_interrupted()),
            },
            Idle => {
                let Some(mesh) = self.scene.mesh.as_deref() else {
                    self.reference = Unavailable(s::error_grid_only());
                    return;
                };
                let path = self.config.scene.with_file_name(mesh);
                let (w, h, cell, grid) = (
                    self.scene.width as u32,
                    self.scene.height as u32,
                    self.scene.cell,
                    self.scene.grid.clone(),
                );
                // The slice needs the robot's model, which the run's first sample names.
                if self.motion.latest.model == 0 {
                    return;
                }
                let height = self.geometry.lidar.as_ref().map(|l| l.position[2]);
                let (tx, rx) = mpsc::channel();
                let build = move || -> Result<Slice> {
                    let z = height.ok_or(s::error_no_lidar())?;
                    let (width, _, cell, cells) = reference_slice(&path, w, h, cell, &grid, z)
                        .ok_or_else(|| s::fault_cannot_slice_this_mesh())?;
                    Ok(Slice {
                        width: width as usize,
                        cell,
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
