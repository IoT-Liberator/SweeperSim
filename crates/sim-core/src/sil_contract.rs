// SPDX-License-Identifier: Apache-2.0
//! Rust source shared with the stand-alone firmware kernel. C ABI v1 stays
//! unchanged. Role 3 is selected only for an explicitly direct AP graph.
use core::mem::size_of;

/// The optional board I/O extension.
#[path = "sil_contract/io.rs"]
pub mod io;
#[path = "sil_contract/stream.rs"]
pub mod stream;
/// Version 2: robot configuration at create, the processor link, storage. Its
/// file belongs to the crate client projects depend on.
#[path = "../../sweepersim-sil/src/v2.rs"]
pub mod v2;

pub const ABI: u32 = 1;
pub const MCU: u32 = 1;
pub const NAVIGATION: u32 = 2;
pub const DIRECT: u32 = 3;
pub const DUTY: u32 = 1;
pub const VELOCITY: u32 = 2;
pub const TICKS_PER_MS: u64 = 72_000;
pub const S50_ID: u32 = 1;
pub const K10_ID: u32 = 3;

pub fn model_id(name: &str) -> u32 {
    match name {
        "roborock_s50" => S50_ID,
        "roborock_s6_pure" => 2,
        "switchbot_k10_plus" => K10_ID,
        "xiaomi_mijia_g1_mjstg1" => 4,
        _ => 0,
    }
}
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct Ray {
    pub tick: u64,
    pub bin: u32,
    pub reserved: u32,
    pub metres: f64,
    pub angle: f64,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct Sensors {
    pub abi: u32,
    pub size: u32,
    pub tick: u64,
    pub dt: f64,
    pub pulses: [u64; 2],
    pub wheels: [f64; 2],
    pub accel: [f64; 3],
    pub gyro: [f64; 3],
    pub raw_gyro: [i16; 3],
    pub raw_accel: [i16; 3],
    pub bumper: u32,
    pub cliff: u32,
    pub keys: u32,
    pub lds_bumper: u32,
    pub ray_count: u32,
    pub reserved: u32,
    pub rays: [Ray; 8],
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct Actuation {
    pub abi: u32,
    pub size: u32,
    pub flags: u32,
    pub reserved: u32,
    pub duty: [f64; 2],
    pub linear: f64,
    pub angular: f64,
}

impl Default for Actuation {
    fn default() -> Self {
        Self {
            abi: ABI,
            size: size_of::<Self>() as u32,
            flags: 0,
            reserved: 0,
            duty: [0.0; 2],
            linear: 0.0,
            angular: 0.0,
        }
    }
}

/// Only the simulator transport timebase. Board clocks on physical hardware
/// are outside this interface.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Topology {
    Distributed,
    Direct,
}

impl Topology {
    pub fn for_model(name: &str) -> Self {
        if model_id(name) == K10_ID {
            Self::Direct
        } else {
            Self::Distributed
        }
    }
    pub const fn slots(self) -> &'static [&'static str] {
        match self {
            Self::Direct => &["ap"],
            Self::Distributed => &["ap", "mcu"],
        }
    }
    pub const fn ap_role(self) -> u32 {
        match self {
            Self::Direct => DIRECT,
            Self::Distributed => NAVIGATION,
        }
    }
}

impl Actuation {
    pub fn valid(&self) -> bool {
        self.abi == ABI
            && self.size as usize == size_of::<Self>()
            && self.flags & !(DUTY | VELOCITY) == 0
            && self.reserved == 0
            && self.duty.iter().all(|d| d.abs() <= 1.0)
            && self.linear.is_finite()
            && self.angular.is_finite()
    }
}
