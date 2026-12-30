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
    /// Its guests may run AArch32 at EL1.
    pub el1_32: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Selected {
    /// CortexSim for Cortex-M, Unicorn for the application cores.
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
    if guest == Guest::Aarch32 && !host.el1_32 {
        return Err(Error::unsupported(
            "this host's cores have no AArch32 at EL1",
        ));
    }
    Ok(kind)
}

fn emulated(guest: Guest) -> Result<Selected, Error> {
    match guest {
        Guest::CortexM | Guest::Aarch32 => Ok(Selected::Emulation),
        Guest::Aarch64 => Err(Error::unsupported(
            "no AArch64 emulator is built: the Unicorn shipped here is built for arm only",
        )),
    }
}

/// The backend for `guest` on `host`, or why the request is impossible.
pub fn select(choice: Choice, guest: Guest, host: Host) -> Result<Selected, Error> {
    match choice {
        Choice::Emulate => emulated(guest),
        Choice::Virtualize => virtualised(guest, host),
        Choice::Auto => virtualised(guest, host).or_else(|why| {
            emulated(guest)
                .map_err(|other| Error::unsupported(format!("{why}; {other}")).caused_by(other))
        }),
    }
}

/// This host, as built. `hypervisor` and `el1_32` come from the backend's own
/// probe, which needs its system library.
pub fn probe_host(hypervisor: bool, el1_32: bool) -> Host {
    let kind = if cfg!(all(target_os = "macos", target_arch = "aarch64")) {
        HostKind::MacAarch64
    } else if cfg!(all(target_os = "linux", target_arch = "aarch64")) {
        HostKind::LinuxAarch64
    } else if cfg!(all(windows, target_arch = "aarch64")) {
        HostKind::WindowsAarch64
    } else {
        HostKind::Other
    };
    Host {
        kind,
        hypervisor,
        el1_32,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn host(kind: HostKind, hypervisor: bool, el1_32: bool) -> Host {
        Host {
            kind,
            hypervisor,
            el1_32,
        }
    }

    #[test]
    fn the_support_table() {
        use Choice::*;
        use Guest::*;
        use HostKind::*;
        let mac = host(MacAarch64, true, false);
        let a72 = host(LinuxAarch64, true, true);
        let no32 = host(LinuxAarch64, true, false);
        let x86 = host(Other, false, false);
        for h in [mac, a72, no32, x86] {
            assert_eq!(select(Auto, CortexM, h).unwrap(), Selected::Emulation);
            assert!(select(Virtualize, CortexM, h).is_err());
        }
        assert_eq!(select(Auto, Aarch32, mac).unwrap(), Selected::Emulation);
        assert!(select(Virtualize, Aarch32, mac)
            .unwrap_err()
            .to_string()
            .contains("no AArch32"));
        assert_eq!(select(Auto, Aarch64, mac).unwrap(), Selected::Hvf);
        assert!(select(Emulate, Aarch64, mac)
            .unwrap_err()
            .to_string()
            .contains("built for arm only"));
        assert_eq!(select(Auto, Aarch32, a72).unwrap(), Selected::Kvm);
        assert_eq!(select(Emulate, Aarch32, a72).unwrap(), Selected::Emulation);
        assert_eq!(select(Auto, Aarch32, no32).unwrap(), Selected::Emulation);
        assert!(select(Virtualize, Aarch32, no32)
            .unwrap_err()
            .to_string()
            .contains("AArch32 at EL1"));
        assert_eq!(select(Auto, Aarch32, x86).unwrap(), Selected::Emulation);
        assert!(select(Auto, Aarch64, x86)
            .unwrap_err()
            .to_string()
            .contains("not ARM64"));
    }

    #[test]
    fn an_unsigned_program_is_told_why() {
        let why = select(
            Choice::Virtualize,
            Guest::Aarch64,
            host(HostKind::MacAarch64, false, false),
        )
        .unwrap_err();
        assert!(why.to_string().contains("com.apple.security.hypervisor"));
        assert!(
            "emulate".parse::<Choice>().unwrap() == Choice::Emulate
                && "fast".parse::<Choice>().is_err()
        );
    }
}
