// SPDX-License-Identifier: Apache-2.0
//! One loaded library and one call of it. The engine and the replay use the
//! same code, so that what is recorded is what is replayed.

use super::*;

type Step = unsafe extern "C" fn(*mut c_void, *const Sensors, *const Actuation, *mut Actuation) -> i32;
type Destroy = unsafe extern "C" fn(*mut c_void);
type IoStep = unsafe extern "C" fn(
    *mut c_void, *const Sensors, *const io_abi::Board, *const Actuation,
    *const io_abi::Outputs, *mut Actuation, *mut io_abi::Outputs,
) -> i32;
type CreateV2 = unsafe extern "C" fn(*const v2::Config) -> *mut c_void;
type StepV2 = unsafe extern "C" fn(*mut c_void, *const v2::Input, *mut v2::Output) -> i32;
type StorageV2 = unsafe extern "C" fn(*mut c_void, *mut u8, u32) -> i32;

#[derive(Clone, Copy)]
pub(super) enum Entry {
    /// v1, with the board I/O extension when the library exports it.
    V1 { step: Step, io: Option<IoStep> },
    V2 { step: StepV2, storage: Option<StorageV2> },
}

pub(super) struct Plugin {
    pub(super) _library: Library,
    pub(super) ctx: *mut c_void,
    pub(super) entry: Entry,
    pub(super) destroy: Destroy,
    /// The slot's persistent storage, at a fixed address while the context
    /// lives, and the file it is kept in.
    pub(super) storage: Option<Box<[u8]>>,
    pub(super) keep: Option<PathBuf>,
}

// The plugin is created, stepped and destroyed by whichever single thread
// owns its engine; the ABI promises serial calls, not a fixed thread.
unsafe impl Send for Plugin {}

impl Plugin {
    pub(super) fn load(path: &Path, config: &v2::Config, model: u32) -> Result<Self, String> {
        let library = Library::open(path)?;
        // SAFETY: the symbols have the types the contract gives them.
        unsafe {
            if let Ok(symbol) = library.symbol(b"sweepersim_fw_profile_v1\0") {
                let profile: unsafe extern "C" fn() -> u32 = std::mem::transmute(symbol);
                let id = profile();
                if id != model {
                    return Err(format!("{}: firmware profile {id} differs from model {model}", path.display()));
                }
            }
            let (ctx, entry, destroy) = if let Ok(create) = library.symbol(v2::CREATE_SYMBOL) {
                let create: CreateV2 = std::mem::transmute(create);
                let step: StepV2 = std::mem::transmute(library.symbol(v2::STEP_SYMBOL)?);
                let destroy: Destroy = std::mem::transmute(library.symbol(v2::DESTROY_SYMBOL)?);
                let storage = library.symbol(v2::STORAGE_SYMBOL).ok().map(|s| std::mem::transmute::<*mut c_void, StorageV2>(s));
                (create(config), Entry::V2 { step, storage }, destroy)
            } else {
                let create: unsafe extern "C" fn(u32, u32) -> *mut c_void =
                    std::mem::transmute(library.symbol(b"s50_sil_v1_create\0")?);
                let step: Step = std::mem::transmute(library.symbol(b"s50_sil_v1_step\0")?);
                let destroy: Destroy = std::mem::transmute(library.symbol(b"s50_sil_v1_destroy\0")?);
                let io = library.symbol(io_abi::SYMBOL).ok().map(|s| std::mem::transmute::<*mut c_void, IoStep>(s));
                (create(abi::ABI, config.role), Entry::V1 { step, io }, destroy)
            };
            if ctx.is_null() {
                return Err(format!("{}: create failed", path.display()));
            }
            Ok(Self { _library: library, ctx, entry, destroy, storage: None, keep: None })
        }
    }

    /// Takes the frames of the link and persistent storage.
    pub(super) fn is_v2(&self) -> bool {
        matches!(self.entry, Entry::V2 { .. })
    }

    /// Is given the board and may drive its outputs.
    pub(super) fn has_board(&self) -> bool {
        !matches!(self.entry, Entry::V1 { io: None, .. })
    }

    /// Hand a v2 library its storage, filled with `initial` (zeros beyond).
    /// Returns the bytes given, none when the library takes no storage.
    pub(super) fn open_storage(&mut self, initial: &[u8], keep: Option<PathBuf>) -> Result<Option<&[u8]>, String> {
        let Entry::V2 { storage: Some(storage), .. } = self.entry else { return Ok(None) };
        let mut bytes = vec![0u8; v2::STORAGE_BYTES].into_boxed_slice();
        let used = initial.len().min(bytes.len());
        bytes[..used].copy_from_slice(&initial[..used]);
        // The bytes are read out before the library sees them.
        let buffer = self.storage.insert(bytes);
        self.keep = keep;
        let status = unsafe { storage(self.ctx, buffer.as_mut_ptr(), buffer.len() as u32) };
        if status != 0 {
            return Err(format!("plugin storage returned {status}"));
        }
        Ok(self.storage.as_deref())
    }

    /// One step. `input.flags` carries `v2::BOARD` when this library is given
    /// the board.
    pub(super) fn invoke(&self, input: &v2::Input) -> Result<v2::Output, String> {
        let mut out = v2::Output::default();
        let status = match self.entry {
            Entry::V2 { step, .. } => unsafe { step(self.ctx, input, &mut out) },
            Entry::V1 { step, io } => match io.filter(|_| input.flags & v2::BOARD != 0) {
                Some(io) => unsafe {
                    io(self.ctx, &input.sensors, &input.board, &input.request, &input.requested, &mut out.result, &mut out.outputs)
                },
                None => unsafe { step(self.ctx, &input.sensors, &input.request, &mut out.result) },
            },
        };
        if status != 0 {
            return Err(format!("plugin step returned {status}"));
        }
        if !out.valid() {
            return Err("invalid plugin actuation".into());
        }
        Ok(out)
    }
}

impl Drop for Plugin {
    fn drop(&mut self) {
        unsafe { (self.destroy)(self.ctx) };
        if let (Some(bytes), Some(keep)) = (&self.storage, &self.keep) {
            if let Err(error) = std::fs::write(keep, bytes) {
                eprintln!("sweepersim: cannot keep persistent storage: {error}");
            }
        }
    }
}

/// What surrounds the calls of one step.
pub(super) struct Wires<'a> {
    pub(super) robot: &'a crate::robot::Robot,
    /// What firmware is given beside the sensors: the rays of the last step and
    /// the receivers' edges.
    pub(super) rays: &'a [sweepersim_firmware::c::Ray],
    pub(super) edges: &'a [io_abi::IrEdge],
    pub(super) link: Option<&'a mut Link>,
    pub(super) tape: Option<&'a mut Tape>,
    pub(super) tick: u64,
    pub(super) strict: bool,
    /// Processors held still by `processor_halt`: AP, MCU.
    pub(super) halted: [bool; 2],
}

/// Leave a processor only what it has on the real board: the AP the laser
/// (and its scanner motor), the MCU the rest. The simulator's own truths are
/// withheld from both.
pub(super) fn withhold(input: &mut v2::Input, role: u32) {
    let sensors = input.sensors;
    let board = input.board;
    if role == abi::NAVIGATION {
        input.sensors = Sensors {
            abi: sensors.abi, size: sensors.size, tick: sensors.tick, dt: sensors.dt,
            ray_count: sensors.ray_count, rays: sensors.rays, ..Sensors::default()
        };
        if input.flags & v2::BOARD != 0 {
            input.board = io_abi::Board { abi: board.abi, size: board.size, tick: board.tick, ir_levels: 7, ..Default::default() };
        }
        input.request = Actuation::default();
        input.requested = io_abi::Outputs::default();
        return;
    }
    if role == abi::MCU {
        input.sensors.ray_count = 0;
        input.sensors.rays = Default::default();
    }
    input.sensors.wheels = [0.0; 2];
    input.board.battery_soc = 0.0;
    input.board.battery_v = 0.0;
    input.board.battery_a = 0.0;
    input.board.battery_c = 0.0;
}

impl Plugin {
    /// One library's part of a step, `slot` 0 for the AP and 1 for the MCU:
    /// what it is given is assembled, recorded and passed, and what it returns
    /// is recorded and put on the link. The outputs are `None` for a library
    /// that is not given the board.
    #[allow(clippy::too_many_arguments)]
    pub(super) fn call(
        &self, slot: u8, role: u32, wires: &mut Wires, sensors: &Sensors, board: Option<&io_abi::Board>,
        request: &Actuation, requested: &io_abi::Outputs,
    ) -> Result<(Actuation, Option<io_abi::Outputs>), String> {
        let index = usize::from(slot);
        // The AP (slot 0) receives direction 1, MCU to AP.
        let toward = 1 - index;
        let board = board.filter(|_| self.has_board());
        if wires.halted[index] {
            // Not called: it commands nothing, and what arrives is lost.
            if let Some(link) = wires.link.as_deref_mut() {
                link.miss(toward, wires.tick);
            }
            return Ok((Actuation::default(), board.map(|_| io_abi::Outputs::default())));
        }
        let mut input = v2::Input { sensors: *sensors, request: *request, requested: *requested, ..v2::Input::default() };
        if wires.strict {
            input.flags |= v2::STRICT;
        }
        if let Some(board) = board {
            input.board = *board;
            input.flags |= v2::BOARD;
        }
        if let Some(link) = wires.link.as_deref_mut() {
            input.flags |= v2::LINK;
            link.receive(toward, wires.tick, &mut input);
        }
        if wires.strict {
            withhold(&mut input, role);
        }
        if let Some(t) = wires.tape.as_deref_mut() {
            t.put(slot, tape::INPUT, |f| f.input(&input))?;
        }
        let out = self.invoke(&input)?;
        if let Some(t) = wires.tape.as_deref_mut() {
            t.put(slot, tape::OUTPUT, |f| f.output(&out))?;
        }
        if let Some(link) = wires.link.as_deref_mut() {
            link.send(index, wires.tick, &out.tx[..out.tx_count as usize]);
        }
        Ok((out.result, board.map(|_| out.outputs)))
    }
}

/// What a library is told about the robot and the session.
pub(super) fn config(robot: &crate::robot::Robot, role: u32, flags: u32, link: Option<&LinkConfig>, seed: u64) -> v2::Config {
    let mut config = v2::Config { role, flags, seed, ..v2::Config::default() };
    let used = robot.name.len().min(config.model.len() - 1);
    config.model[..used].copy_from_slice(&robot.name.as_bytes()[..used]);
    let ticks = robot.model.encoder_ticks[0];
    config.pulses_per_turn = ticks;
    config.wheel_radius_m = robot.pitch * ticks / std::f64::consts::TAU;
    config.track_m = robot.track;
    config.body_radius_m = robot.radius;
    config.shell_x_m = robot.shell_x;
    if let Some(lidar) = robot.lidar {
        config.lidar_pose = [lidar.forward, 0.0, 0.0];
        [config.lidar_lens_offset_m, config.lidar_lens_angle_rad] = lidar.lens;
        config.lidar_range_m = lidar.range;
        config.lidar_turns_per_s = lidar.hz;
        config.lidar_bins = lidar.bins as u32;
    }
    config.cliff_count = robot.cliff.len().min(v2::CLIFF_MAX) as u32;
    for (slot, [x, y]) in config.cliff_pose.iter_mut().zip(&robot.cliff) {
        *slot = [*x, *y, 0.0];
    }
    config.max_rays = 8;
    config.payload_max = v2::PAYLOAD_MAX as u32;
    config.frames_per_step = v2::FRAMES_PER_STEP as u32;
    config.link_baud = link.map_or(0, |l| l.baud);
    config
}
