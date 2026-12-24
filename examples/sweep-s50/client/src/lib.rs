// SPDX-License-Identifier: Apache-2.0
//! Drive the sweep firmware through the simulator's MCP server.
pub mod demos;
pub mod mcp;
pub mod sim;

use mcp::{Result, Server};
use std::env::consts::{DLL_PREFIX, DLL_SUFFIX, EXE_SUFFIX};
use std::path::{Path, PathBuf};

/// Where everything is: by default, all beside this program, as one `cargo
/// build --target-dir target` of the simulator and of this example leaves it.
pub struct Paths {
    pub sweepersim: PathBuf,
    pub library: PathBuf,
    pub workspace: PathBuf,
}

impl Paths {
    pub fn beside(dir: &Path) -> Self {
        Paths {
            sweepersim: dir.join(format!("sweepersim{EXE_SUFFIX}")),
            library: dir.join(format!("{DLL_PREFIX}sweep_firmware{DLL_SUFFIX}")),
            workspace: dir.join("sweep-demo"),
        }
    }

    /// Start the server and register the library, copied into the workspace
    /// because the server reads nothing outside it.
    pub fn server(&self) -> Result<Server> {
        let name = format!("{DLL_PREFIX}sweep_firmware{DLL_SUFFIX}");
        std::fs::create_dir_all(self.workspace.join("out")).map_err(|e| e.to_string())?;
        std::fs::copy(&self.library, self.workspace.join(&name))
            .map_err(|e| format!("cannot copy {}: {e} (is sweep-firmware built?)", self.library.display()))?;
        let mut server = Server::start(&self.sweepersim, &self.workspace)?;
        server
            .tool("firmware_register", serde_json::json!({"id": "sweep", "kind": "firmware_library", "path": name}))?;
        Ok(server)
    }
}
