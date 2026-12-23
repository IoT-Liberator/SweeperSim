//! Software-in-the-loop contract, version 2. Beside version 1, not instead of
//! it: a library that exports [`CREATE_SYMBOL`] is driven through these three
//! (four) functions, any other through the v1 and board I/O symbols.
//!
//! ```c
//! void   *sweepersim_sil_v2_create(const SweeperSimSilConfig *config);
//! int32_t sweepersim_sil_v2_step(void *ctx, const SweeperSimSilInput *in, SweeperSimSilOutput *out);
//! void    sweepersim_sil_v2_destroy(void *ctx);
//! int32_t sweepersim_sil_v2_storage(void *ctx, uint8_t *bytes, uint32_t len); /* optional */
//! ```
use super::io::{Board, Outputs};
use super::{Actuation, Sensors};
use core::mem::size_of;

pub const ABI: u32 = 2;
pub const CREATE_SYMBOL: &[u8] = b"sweepersim_sil_v2_create\0";
pub const STEP_SYMBOL: &[u8] = b"sweepersim_sil_v2_step\0";
pub const DESTROY_SYMBOL: &[u8] = b"sweepersim_sil_v2_destroy\0";
pub const STORAGE_SYMBOL: &[u8] = b"sweepersim_sil_v2_storage\0";

/// `Config::flags` and `Input::flags`: the session is strict.
pub const STRICT: u32 = 1;
/// The processors talk over the framed link.
pub const LINK: u32 = 2;
/// `Input::flags` only: `board` holds this processor's pins.
pub const BOARD: u32 = 4;

/// Longest payload of one link frame.
pub const PAYLOAD_MAX: usize = 240;
/// Most frames received, and sent, by one processor in one step.
pub const FRAMES_PER_STEP: usize = 4;
/// Most frames on the wire in one direction; further ones are refused.
pub const IN_FLIGHT_MAX: usize = 64;
/// Size of the persistent storage of each slot.
pub const STORAGE_BYTES: usize = 65536;
pub const CLIFF_MAX: usize = 8;

/// The robot and session, passed to create. Lengths in metres, angles in
/// radians, poses in the body frame with its origin at the middle of the
/// wheel axle, +X forward, +Y left.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct Config {
    pub abi: u32,
    pub size: u32,
    /// 1 MCU, 2 navigation (AP), 3 direct AP.
    pub role: u32,
    pub flags: u32,
    /// The model's name, ending in a zero byte.
    pub model: [u8; 64],
    pub track_m: f64,
    pub wheel_radius_m: f64,
    /// Radius of the shell with the bumper released, and how far ahead of the
    /// axle its centre is.
    pub body_radius_m: f64,
    pub shell_x_m: f64,
    /// Encoder pulses per wheel turn, the unit of `Sensors::pulses` without a
    /// motor-disc board model.
    pub pulses_per_turn: f64,
    /// x, y, yaw of the scanner; zero without one.
    pub lidar_pose: [f64; 3],
    /// Offset of the optical centre from the turret axis.
    pub lidar_lens_offset_m: f64,
    pub lidar_lens_angle_rad: f64,
    pub lidar_range_m: f64,
    pub lidar_turns_per_s: f64,
    /// x, y, z (z zero) of each floor sensor, in the order of `Sensors::cliff`.
    pub cliff_pose: [[f64; 3]; CLIFF_MAX],
    pub cliff_count: u32,
    /// Bins per turn; 0 without a scanner.
    pub lidar_bins: u32,
    pub max_rays: u32,
    pub payload_max: u32,
    pub frames_per_step: u32,
    /// 0 without a link.
    pub link_baud: u32,
    /// The session's seed.
    pub seed: u64,
}

/// A frame of the link.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct Frame {
    /// Set by the sender; the host never changes it.
    pub seq: u32,
    pub len: u16,
    /// Zero.
    pub flags: u16,
    /// Board ticks of the sender's step. Set by the host; a real UART has no
    /// such thing.
    pub sent_tick: u64,
    pub data: [u8; PAYLOAD_MAX],
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct Input {
    pub abi: u32,
    pub size: u32,
    pub flags: u32,
    pub rx_count: u32,
    /// Frames this side may still send before one is refused.
    pub tx_free: u32,
    /// Arrived frames that did not fit `rx` and wait for a later step.
    pub rx_waiting: u32,
    pub sensors: Sensors,
    pub board: Board,
    pub request: Actuation,
    pub requested: Outputs,
    pub rx: [Frame; FRAMES_PER_STEP],
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct Output {
    /// Leave `abi`, `size` and those of `result` and `outputs` as given.
    pub abi: u32,
    pub size: u32,
    pub tx_count: u32,
    pub reserved: u32,
    pub result: Actuation,
    pub outputs: Outputs,
    pub tx: [Frame; FRAMES_PER_STEP],
}

impl Default for Config {
    fn default() -> Self {
        // SAFETY: integers and floats only; all zeros is a value.
        let mut config: Self = unsafe { core::mem::zeroed() };
        config.abi = ABI;
        config.size = size_of::<Self>() as u32;
        config
    }
}

impl Config {
    #[allow(dead_code)] // for client libraries; the simulator does not read it back
    pub fn model(&self) -> &str {
        let end = self
            .model
            .iter()
            .position(|b| *b == 0)
            .unwrap_or(self.model.len());
        core::str::from_utf8(&self.model[..end]).unwrap_or("")
    }
}

impl Default for Frame {
    fn default() -> Self {
        Self {
            seq: 0,
            len: 0,
            flags: 0,
            sent_tick: 0,
            data: [0; PAYLOAD_MAX],
        }
    }
}

impl Default for Input {
    fn default() -> Self {
        Self {
            abi: ABI,
            size: size_of::<Self>() as u32,
            flags: 0,
            rx_count: 0,
            tx_free: 0,
            rx_waiting: 0,
            sensors: Sensors::default(),
            board: Board::default(),
            request: Actuation::default(),
            requested: Outputs::default(),
            rx: [Frame::default(); FRAMES_PER_STEP],
        }
    }
}

impl Default for Output {
    fn default() -> Self {
        Self {
            abi: ABI,
            size: size_of::<Self>() as u32,
            tx_count: 0,
            reserved: 0,
            result: Actuation::default(),
            outputs: Outputs::default(),
            tx: [Frame::default(); FRAMES_PER_STEP],
        }
    }
}

impl Output {
    pub fn valid(&self) -> bool {
        self.abi == ABI
            && self.size as usize == size_of::<Self>()
            && self.reserved == 0
            && self.result.valid()
            && self.outputs.valid()
            && self.tx_count as usize <= FRAMES_PER_STEP
            && self.tx[..self.tx_count as usize]
                .iter()
                .all(|f| f.flags == 0 && f.len as usize <= PAYLOAD_MAX)
    }
}

// 32-bit x86 outside Windows aligns f64 and u64 to 4 bytes, as its C compiler
// does for sil.h, so Input has no tail padding there.
const INPUT_BYTES: usize = if cfg!(all(target_arch = "x86", not(windows))) {
    1820
} else {
    1824
};

const _: () = assert!(
    size_of::<Config>() == 400
        && size_of::<Frame>() == 256
        && size_of::<Input>() == INPUT_BYTES
        && size_of::<Output>() == 1176
);
