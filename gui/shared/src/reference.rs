// SPDX-License-Identifier: Apache-2.0
//! On-demand reference scan. Session ownership prevents results crossing restarts.
use crate::strings as s;
use crate::{cpath, err, ffi, Result, Session};
use std::{
    ffi::CString,
    sync::mpsc::{self, Receiver, TryRecvError},
};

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
                if self.view.motion.model == 0 {
                    return;
                }
                let height = self.geometry.lidar.as_ref().map(|l| l.position[2]);
                let (tx, rx) = mpsc::channel();
                let build = move || -> Result<Slice> {
                    let path = cpath(&path)?;
                    let grid = CString::new(grid).map_err(err)?;
                    let z = height.ok_or(s::error_no_lidar())?;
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
                        return Err(s::fault_invalid_reference_dimensions());
                    }
                    let mut cells = Vec::new();
                    cells.try_reserve_exact(n as usize).map_err(err)?;
                    cells.resize(n as usize, 0u8);
                    if run(&mut spec, &mut cells) != n {
                        return Err(s::fault_cannot_slice_this_mesh());
                    }
                    Ok(Slice {
                        width: spec.width as usize,
                        cell: spec.cell,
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
