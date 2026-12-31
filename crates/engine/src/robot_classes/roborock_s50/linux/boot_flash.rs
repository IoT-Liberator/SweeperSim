// SPDX-License-Identifier: Apache-2.0
//! What is put into guest memory when the board boots from its flash image:
//! the kernel and board description the image's own boot command names. The
//! kernel then mounts its root from the emulated card.

use super::*;
use sweepersim_chip_allwinner_r16::image::{self, Description};
use sweepersim_error::Error;

/// The emulator has one core, whatever the chip has.
const CORES: &str = " maxcpus=1";

pub(super) fn prepare(image: &Path) -> Result<BootImage, Error> {
    let mut disk = sweepersim_chip_allwinner_r16::disk::Disk::open(image, false)?;
    let boot = image::load(&mut disk)?;
    let offset = |address: u32, length: usize| {
        let at = address.checked_sub(RAM).map(|at| at as usize);
        at.filter(|&at| at.checked_add(length).is_some_and(|end| end <= RAM_SIZE))
            .ok_or_else(|| {
                Error::fault(format!(
                    "flash image: {length} bytes at {address:#x} are outside RAM"
                ))
            })
    };
    let kernel_offset = offset(boot.kernel_address, boot.kernel.len())?;
    let (loads, r2) = match boot.description {
        Description::Fex(script) => {
            let list = image::atags(
                &format!("{}{CORES}", boot.command_line),
                RAM,
                RAM_SIZE as u32,
            );
            if list.len() >= 0x7f00 {
                return Err(Error::fault("flash image: the command line is too long"));
            }
            let fex = offset(image::FEX_ADDRESS, script.len())?;
            (vec![(0x100, list), (fex, script)], RAM + 0x100)
        }
        Description::Dtb { blob, address } => (vec![(offset(address, blob.len())?, blob)], address),
    };
    Ok(BootImage {
        kernel_offset,
        kernel: boot.kernel,
        loads,
        r2,
    })
}
