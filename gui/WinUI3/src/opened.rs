// SPDX-License-Identifier: Apache-2.0
//! Files dropped on the window: a scene opens, a robot's description is offered
//! on the session settings.
use crate::access;
use naui_winui3::Microsoft::UI::Xaml::{Controls::Grid, DragEventHandler};
use std::path::PathBuf;
use sweepersim_gui_shared::OpenedFile;
use windows::ApplicationModel::DataTransfer::{DataPackageOperation, StandardDataFormats};
use windows_core::Result;

/// Take files dropped anywhere on the window.
pub(crate) fn connect_drop(root: &Grid) -> Result<()> {
    root.DragOver(&DragEventHandler::new(|_, args| {
        let Some(args) = args.as_ref() else {
            return Ok(());
        };
        if args
            .DataView()?
            .Contains(&StandardDataFormats::StorageItems()?)?
        {
            args.SetAcceptedOperation(DataPackageOperation::Copy)?;
        }
        Ok(())
    }))?;
    root.Drop(&DragEventHandler::new(|_, args| {
        let Some(args) = args.as_ref() else {
            return Ok(());
        };
        let view = args.DataView()?;
        if !view.Contains(&StandardDataFormats::StorageItems()?)? {
            return Ok(());
        }
        // The names come later: the drop waits for them.
        let reading = view.GetStorageItemsAsync()?;
        let deferral = args.GetDeferral()?;
        access(move |screen| {
            screen.jobs.push(Box::new(move |screen| {
                // 0 is `Started`, of a crate that `windows` does not re-export.
                if reading.Status()?.0 == 0 {
                    return Ok(false);
                }
                let items = reading.GetResults();
                deferral.Complete()?;
                let items = items?;
                let paths = (0..items.Size()?)
                    .filter_map(|i| items.GetAt(i).ok()?.Path().ok())
                    .map(|path| PathBuf::from(path.to_string()));
                match OpenedFile::dropped(paths) {
                    Some(Ok(file)) => screen.open_dropped(file)?,
                    Some(Err(why)) => screen.host.problem = why,
                    None => {}
                }
                Ok(true)
            }));
            Ok(())
        })
    }))?;
    Ok(())
}
