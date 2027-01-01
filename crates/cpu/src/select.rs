// SPDX-License-Identifier: MIT OR Apache-2.0
//! Emulate or virtualise: what a guest can have on a host, and why not.

use std::str::FromStr;
use sweepersim_error::Error;

/// What the user asked for.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Choice {
    /// Virtualise where the host can run the guest, else emulate.
    #[default]
    Auto,
    Emulate,
    Virtualize,
}

impl FromStr for Choice {
    type Err = Error;
    fn from_str(text: &str) -> Result<Self, Error> {
        match text {
            "auto" => Ok(Self::Auto),
            "emulate" => Ok(Self::Emulate),
            "virtualize" => Ok(Self::Virtualize),
            _ => Err(Error::refused(format!(
                "unknown CPU backend {text:?}: use auto, emulate or virtualize"
            ))),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Guest {
    CortexM,
    /// 32-bit ARM application cores, such as the Cortex-A7 of the R16.
    Aarch32,
    Aarch64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum HostKind {
    MacAarch64,
    LinuxAarch64,
    WindowsAarch64,
    /// Any host whose processor is not ARM64.
    Other,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Host {
    pub kind: HostKind,
    /// The hypervisor is present and this process may use it.
    pub hypervisor: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Selected {
    /// CortexSim for Cortex-M, Unicorn for the application cores (AArch64 in
    /// `sweepersim-unicorn-a64-worker`).
    Emulation,
    Hvf,
    Kvm,
}

fn virtualised(guest: Guest, host: Host) -> Result<Selected, Error> {
    if guest == Guest::CortexM {
        return Err(Error::unsupported(
            "a Cortex-M guest cannot be virtualised: the profile differs from any host's",
        ));
    }
    let kind = match host.kind {
        HostKind::Other => {
            return Err(Error::unsupported(
                "this host's processor is not ARM64: no ARM guest can be virtualised",
            ))
        }
        HostKind::WindowsAarch64 => {
            return Err(Error::unsupported(
                "virtualisation on Windows (WHP) is not written",
            ))
        }
        HostKind::MacAarch64 if guest == Guest::Aarch32 => {
            return Err(Error::unsupported(
                "Apple Silicon executes no AArch32 code at any level: a 32-bit ARM guest \
                        can only be emulated",
            ))
        }
        HostKind::MacAarch64 => Selected::Hvf,
        HostKind::LinuxAarch64 if guest == Guest::Aarch32 => {
            return Err(Error::unsupported(
                "no 32-bit vCPU is made on KVM: a 32-bit ARM guest can only be emulated",
            ))
        }
        HostKind::LinuxAarch64 => Selected::Kvm,
    };
    if !host.hypervisor {
        return Err(Error::unsupported(match kind {
            Selected::Hvf => {
                "Hypervisor.framework refused: the machine lacks support or the program is not \
                              signed with com.apple.security.hypervisor"
            }
            _ => "/dev/kvm cannot be opened",
        }));
    }
    Ok(kind)
}

/// The backend for `guest` on `host`, or why the request is impossible.
pub fn select(choice: Choice, guest: Guest, host: Host) -> Result<Selected, Error> {
    match choice {
        // Every guest here has an emulator.
        Choice::Emulate => Ok(Selected::Emulation),
        Choice::Virtualize => virtualised(guest, host),
        Choice::Auto => Ok(virtualised(guest, host).unwrap_or(Selected::Emulation)),
    }
}

/// This host, as built. `hypervisor` comes from the backend's own probe, which
/// needs its system library.
pub fn probe_host(hypervisor: bool) -> Host {
    let kind = if cfg!(all(target_os = "macos", target_arch = "aarch64")) {
        HostKind::MacAarch64
    } else if cfg!(all(target_os = "linux", target_arch = "aarch64")) {
        HostKind::LinuxAarch64
    } else if cfg!(all(windows, target_arch = "aarch64")) {
        HostKind::WindowsAarch64
    } else {
        HostKind::Other
    };
    Host { kind, hypervisor }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn host(kind: HostKind, hypervisor: bool) -> Host {
        Host { kind, hypervisor }
    }

    #[test]
    fn the_support_table() {
        use Choice::*;
        use Guest::*;
        use HostKind::*;
        let mac = host(MacAarch64, true);
        let linux = host(LinuxAarch64, true);
        let x86 = host(Other, false);
        for h in [mac, linux, x86] {
            assert_eq!(select(Auto, CortexM, h).unwrap(), Selected::Emulation);
            assert!(select(Virtualize, CortexM, h).is_err());
        }
        assert_eq!(select(Auto, Aarch32, mac).unwrap(), Selected::Emulation);
        assert!(select(Virtualize, Aarch32, mac)
            .unwrap_err()
            .to_string()
            .contains("no AArch32"));
        assert_eq!(select(Auto, Aarch64, mac).unwrap(), Selected::Hvf);
        assert_eq!(select(Auto, Aarch64, linux).unwrap(), Selected::Kvm);
        // Emulation is had for the asking, and where nothing else is.
        for h in [mac, linux, x86] {
            assert_eq!(select(Emulate, Aarch64, h).unwrap(), Selected::Emulation);
        }
        for h in [x86, host(MacAarch64, false), host(LinuxAarch64, false)] {
            assert_eq!(select(Auto, Aarch64, h).unwrap(), Selected::Emulation);
        }
        assert_eq!(
            select(Auto, Aarch64, host(WindowsAarch64, false)).unwrap(),
            Selected::Emulation
        );
        // The KVM worker makes 64-bit vCPUs only, whatever the cores can do.
        assert_eq!(select(Auto, Aarch32, linux).unwrap(), Selected::Emulation);
        assert_eq!(
            select(Emulate, Aarch32, linux).unwrap(),
            Selected::Emulation
        );
        assert!(select(Virtualize, Aarch32, linux)
            .unwrap_err()
            .to_string()
            .contains("no 32-bit vCPU"));
        assert_eq!(select(Auto, Aarch32, x86).unwrap(), Selected::Emulation);
        assert!(select(Virtualize, Aarch64, x86)
            .unwrap_err()
            .to_string()
            .contains("not ARM64"));
    }

    #[test]
    fn an_unsigned_program_is_told_why() {
        let why = select(
            Choice::Virtualize,
            Guest::Aarch64,
            host(HostKind::MacAarch64, false),
        )
        .unwrap_err();
        assert!(why.to_string().contains("com.apple.security.hypervisor"));
        assert!(
            "emulate".parse::<Choice>().unwrap() == Choice::Emulate
                && "fast".parse::<Choice>().is_err()
        );
    }
}
