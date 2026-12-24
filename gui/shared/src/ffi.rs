// SPDX-License-Identifier: Apache-2.0
//! Bindings to the native runtime and shared view. No UI toolkit dependency.
#[repr(C)]
#[derive(Copy, Clone, Default)]
pub struct Live {
    pub abi: u32,
    pub size: u32,
    pub run: u32,
    pub epoch: u32,
    pub sequence: u64,
    pub ticks: u64,
    pub velocity: f64,
    pub angular: f64,
    pub rim_l: f64,
    pub rim_r: f64,
    pub duty_l: f64,
    pub duty_r: f64,
    pub left: u64,
    pub right: u64,
    pub travel: f64,
    pub x: f64,
    pub y: f64,
    pub yaw: f64,
    pub rpm: f64,
    pub flags: u32,
    pub bumper: u32,
    pub cliff: u32,
    pub wall: u32,
    pub fl: u16,
    pub fr: u16,
    pub sl: u16,
    pub sr: u16,
    pub gx: i16,
    pub gy: i16,
    pub gz: i16,
    pub ax: i16,
    pub ay: i16,
    pub az: i16,
    pub imu_hz: u32,
    pub rays: u64,
}

#[repr(C)]
#[derive(Copy, Clone, Default)]
pub struct Physics {
    pub abi: u32,
    pub size: u32,
    pub run: u32,
    pub epoch: u32,
    pub sequence: u64,
    pub ticks: u64,
    pub roll: f64,
    pub pitch: f64,
    pub ax: f64,
    pub ay: f64,
    pub az: f64,
    pub yaw_rate: f64,
    pub spring_l: f64,
    pub spring_r: f64,
    pub compression_l: f64,
    pub compression_r: f64,
    pub angle_l: f64,
    pub angle_r: f64,
    pub speed_l: f64,
    pub speed_r: f64,
    pub rim_l: f64,
    pub rim_r: f64,
    pub load_l: f64,
    pub load_r: f64,
    pub swivel: f64,
    pub roller: f64,
    pub bumper: f64,
    pub cap: f64,
    pub head: f64,
    pub rpm: f64,
    pub flags: u32,
    pub model: u32,
}

#[repr(C)]
#[derive(Copy, Clone, Default)]
pub struct Truth {
    pub abi: u32,
    pub size: u32,
    pub run: u32,
    pub epoch: u32,
    pub sequence: u64,
    pub ticks: u64,
    pub x: f64,
    pub y: f64,
    pub yaw: f64,
    pub z: f64,
    pub roll: f64,
    pub pitch: f64,
    pub scanner_x: f64,
    pub scanner_y: f64,
    pub head: f64,
    pub rpm: f64,
    pub bin: f64,
    pub scanner_z: f64,
    pub floor_z: f64,
    pub flags: u32,
    pub bins: u32,
}

#[repr(C)]
#[derive(Copy, Clone, Default)]
pub struct Stats {
    pub abi: u32,
    pub size: u32,
    pub count: u32,
    pub model: u32,
    pub first: u64,
    pub last: u64,
    pub dropped: u64,
    pub sequence: u64,
    pub brush_seconds: f64,
}

#[repr(C)]
#[derive(Copy, Clone, Default)]
pub struct Compass {
    pub tick: u64,
    pub ap: u64,
    pub gain: f64,
    pub x: i16,
    pub y: i16,
    pub z: i16,
    pub addr: u8,
    pub meta: u8,
}

#[repr(C)]
#[derive(Copy, Clone, Default)]
pub struct Electrical {
    pub abi: u32,
    pub size: u32,
    pub epoch: u32,
    pub flags: u32,
    pub count: u32,
    pub available: u32,
    pub tick: u64,
    pub values: [f32; 18],
    pub compass: [Compass; 2],
}

#[repr(C)]
#[derive(Copy, Clone, Default)]
pub struct Map {
    pub abi: u32,
    pub size: u32,
    pub state: u32,
    pub flags: u32,
    pub x: u32,
    pub y: u32,
    pub width: u32,
    pub height: u32,
    pub points: u32,
    pub pairs: u32,
    pub revision: u64,
    pub x_mm: f64,
    pub y_mm: f64,
    pub yaw: f64,
    pub angle: f64,
    pub tx: f64,
    pub ty: f64,
    pub rms: f64,
    pub peak: f64,
}

/// `SweeperSimViewRoomsV1` (view.h).
#[repr(C)]
#[derive(Copy, Clone, Default)]
pub struct Rooms {
    pub abi: u32,
    pub size: u32,
    pub x: u32,
    pub y: u32,
    pub width: u32,
    pub height: u32,
    pub count: u32,
    pub reserved: u32,
    pub revision: u64,
}

/// `SweeperSimViewRoomLabelV1` (view.h).
#[repr(C)]
#[derive(Copy, Clone, Default, Debug, PartialEq)]
pub struct RoomLabel {
    pub id: u32,
    pub column: u32,
    pub row: u32,
    pub cells: u32,
}

#[repr(C)]
#[derive(Copy, Clone, Default)]
pub struct Span {
    pub abi: u32,
    pub size: u32,
    pub revision: u64,
    pub first: u64,
    pub end: u64,
}

#[repr(C)]
#[derive(Copy, Clone, Default)]
pub struct Mark {
    pub abi: u32,
    pub size: u32,
    pub tick: u64,
    pub a: [f32; 3],
    pub b: [f32; 3],
    pub tip: [f32; 3],
    pub join: u32,
}

const _: () = {
    assert!(size_of::<Physics>() == 232 && size_of::<Live>() == 184 && size_of::<Truth>() == 144);
    assert!(size_of::<Span>() == 32 && size_of::<Mark>() == 56 && size_of::<Stats>() == 56);
    assert!(size_of::<Electrical>() == 168 && size_of::<Map>() == 112);
};
#[repr(C)]
#[derive(Default)]
pub struct Scan {
    pub abi: u32,
    pub size: u32,
    pub width: u32,
    pub height: u32,
    pub cell: f64,
    pub scanner: f64,
}
type Output = unsafe extern "C" fn(usize, *const u8, usize);
#[cfg_attr(unix, link(name = "sweepersim_engine"))]
#[cfg_attr(windows, link(name = "sweepersim_engine.dll"))]
unsafe extern "C" {
    #[link_name = "sweepersim_catalog_v1"]
    pub fn catalog(
        extra_json: *const std::ffi::c_char,
        examples_json: *const std::ffi::c_char,
        out: Output,
        user: usize,
    ) -> i32;
    #[link_name = "sweepersim_native_create_v1"]
    pub(crate) fn create() -> usize;
    #[link_name = "sweepersim_native_free_v1"]
    pub(crate) fn free(arg0: usize) -> ();
    #[link_name = "sweepersim_native_run_options_v1"]
    pub(crate) fn run_options(ctx: usize, power: u32, worker: *const std::ffi::c_char) -> i32;
    #[cfg(unix)]
    #[link_name = "sweepersim_native_record_v1"]
    pub(crate) fn record(arg0: usize, arg1: i32) -> i32;
    #[cfg(windows)]
    #[link_name = "sweepersim_native_record_handle_v1"]
    pub(crate) fn record_handle(arg0: usize, arg1: usize) -> i32;
    #[link_name = "sweepersim_native_send_v1"]
    pub(crate) fn send(arg0: usize, arg1: *const u8, arg2: usize) -> i32;
    #[link_name = "sweepersim_native_scene_command_v1"]
    pub(crate) fn scene_command(arg0: *const i8, arg1: Output, arg2: usize) -> i32;
    #[link_name = "sweepersim_native_board_map_saving_v1"]
    pub(crate) fn board_map_saving(ctx: usize, on: u32) -> i32;
    #[link_name = "sweepersim_native_view_map_rooms_v1"]
    pub(crate) fn view_map_rooms(
        view: usize,
        info: *mut Rooms,
        cells: *mut u8,
        capacity: u32,
        labels: *mut RoomLabel,
        label_capacity: u32,
    ) -> i32;
    #[link_name = "sweepersim_native_run_oem_v1"]
    pub(crate) fn run_oem(
        arg0: usize,
        arg1: *const i8,
        arg2: *const i8,
        arg3: *const i8,
        arg4: *const i8,
        arg5: *const i8,
        arg6: *const i8,
        arg7: f64,
        arg8: i32,
        arg9: Output,
        arg10: usize,
    ) -> i32;
    #[link_name = "sweepersim_native_processor_v1"]
    pub(crate) fn processor(ctx: usize, role: u32, kind: u32, path: *const i8) -> i32;
    #[link_name = "sweepersim_native_board_flash_v1"]
    pub(crate) fn board_flash(ctx: usize, image: *const i8) -> i32;
    #[link_name = "sweepersim_native_board_robot_v1"]
    pub(crate) fn board_robot(ctx: usize, robot: *const i8) -> i32;
    #[link_name = "sweepersim_native_firmware_robot_v1"]
    pub(crate) fn firmware_robot(ctx: usize, robot: *const i8) -> i32;
    #[link_name = "sweepersim_native_run_firmware_v1"]
    pub(crate) fn run_firmware(
        arg0: usize,
        arg1: *const *const i8,
        arg2: *const *const i8,
        arg3: u32,
        arg4: *const i8,
        arg5: f64,
        arg6: Output,
        arg7: usize,
    ) -> i32;
    #[link_name = "sweepersim_native_run_bench_v1"]
    pub(crate) fn run_bench(
        arg0: usize,
        arg1: *const u8,
        arg2: usize,
        arg3: u32,
        arg4: Output,
        arg5: usize,
    ) -> i32;
    #[link_name = "sweepersim_native_robot_live_v1"]
    pub(crate) fn robot_live(arg0: *mut Live) -> i32;
    #[link_name = "sweepersim_native_truth_v1"]
    pub(crate) fn truth(arg0: *mut Truth) -> i32;
    #[link_name = "sweepersim_native_physics_v1"]
    pub(crate) fn physics(
        arg0: u32,
        arg1: u32,
        arg2: u64,
        arg3: *mut Physics,
        arg4: u32,
        arg5: *mut u64,
    ) -> i32;
    #[link_name = "sweepersim_native_soft_v1"]
    pub(crate) fn soft(arg0: u32, arg1: u32, arg2: *mut f32, arg3: u32) -> i32;
    #[link_name = "sweepersim_native_view_create_v1"]
    pub(crate) fn view_create() -> usize;
    #[link_name = "sweepersim_native_view_free_v1"]
    pub(crate) fn view_free(arg0: usize) -> ();
    #[link_name = "sweepersim_native_view_push_v1"]
    pub(crate) fn view_push(arg0: usize, arg1: *const Physics, arg2: u32, arg3: u64) -> i32;
    #[link_name = "sweepersim_native_view_stats_v1"]
    pub(crate) fn view_stats(arg0: usize, arg1: *mut Stats) -> i32;
    #[link_name = "sweepersim_native_view_clean_command_v1"]
    pub(crate) fn view_clean_command(view: usize, code: u32) -> i32;
    #[link_name = "sweepersim_native_view_signals_v1"]
    pub(crate) fn view_signals(input: *const Live, out: *mut Signals) -> i32;
    #[link_name = "sweepersim_native_view_history_v1"]
    pub(crate) fn view_history(
        arg0: usize,
        arg1: u64,
        arg2: u64,
        arg3: *mut Physics,
        arg4: u32,
    ) -> i32;
    #[link_name = "sweepersim_native_view_cursor_v1"]
    pub(crate) fn view_cursor(arg0: usize, arg1: u64, arg2: *mut Physics) -> i32;
    #[link_name = "sweepersim_native_view_observe_3d_v1"]
    pub(crate) fn view_observe_3d(
        arg0: usize,
        arg1: f64,
        arg2: f64,
        arg3: f64,
        arg4: f64,
        arg5: f64,
        arg6: f64,
        arg7: f64,
    ) -> i32;
    #[link_name = "sweepersim_native_view_sweeps_v1"]
    pub(crate) fn view_sweeps(
        arg0: usize,
        arg1: u64,
        arg2: u32,
        arg3: u64,
        arg4: *mut Mark,
        arg5: u32,
        arg6: *mut Span,
    ) -> i32;
    #[link_name = "sweepersim_native_view_clear_coverage_v1"]
    pub(crate) fn view_clear_coverage(arg0: usize) -> i32;
    #[link_name = "sweepersim_native_view_clock_line_v1"]
    pub(crate) fn view_clock_line(arg0: usize, arg1: *const u8, arg2: u32) -> i32;
    #[link_name = "sweepersim_native_view_map_line_v1"]
    pub(crate) fn view_map_line(arg0: usize, arg1: *const u8, arg2: u32) -> i32;
    #[link_name = "sweepersim_native_view_map_v1"]
    pub(crate) fn view_map(arg0: usize, arg1: *mut Map) -> i32;
    #[link_name = "sweepersim_native_view_cells_v1"]
    pub(crate) fn view_cells(arg0: usize, arg1: *mut u8, arg2: u32) -> i32;
    #[link_name = "sweepersim_native_view_scan_v1"]
    pub fn scan(
        path: *const i8,
        w: u32,
        h: u32,
        cell: f64,
        grid: *const i8,
        z: f64,
        info: *mut Scan,
        data: *mut u8,
        len: u32,
    ) -> i32;
    #[link_name = "sweepersim_native_view_route_v1"]
    pub(crate) fn view_route(arg0: usize, arg1: *mut f32, arg2: u32) -> i32;
    #[link_name = "sweepersim_native_view_telemetry_v1"]
    pub(crate) fn view_telemetry(arg0: usize, arg1: *const u8, arg2: u32) -> i32;
    #[link_name = "sweepersim_native_view_electrical_v1"]
    pub(crate) fn view_electrical(arg0: usize, arg1: *mut Electrical) -> i32;
    #[link_name = "sweepersim_native_view_rig_v1"]
    pub(crate) fn view_rig(
        arg0: u32,
        arg1: *const Physics,
        arg2: u32,
        arg3: *const f32,
        arg4: f64,
        arg5: f64,
        arg6: f64,
        arg7: f64,
        arg8: *mut f32,
        arg9: u32,
    ) -> i32;
}

/// view-signals.h. Zero contact state is unknown, 1 absent, 2 present.
#[repr(C)]
#[derive(Default, Clone, Copy)]
pub struct Signals {
    pub abi: u32,
    pub size: u32,
    pub sil: u32,
    pub lidar: u32,
    pub rays: u64,
    pub imu: u32,
    pub imu_hz: u32,
    pub gyro: [f64; 3],
    pub accel: [f64; 3],
    pub wall: u32,
    pub wall_selected: u32,
    pub cliff_adc: u32,
    pub cliff: [u32; 4],
    pub bumper: [u32; 2],
    pub wheel: [u32; 2],
    pub ir: u32,
    pub masks: [u32; 3],
    pub sectors: [[u32; 4]; 3],
    pub dock: [u32; 4],
}
impl Live {
    pub fn signals(&self) -> Option<Signals> {
        let size = size_of::<Signals>() as u32;
        let mut out = Signals {
            size,
            ..Signals::default()
        };
        (self.sequence != 0
            && unsafe { view_signals(self, &mut out) } == 0
            && out.abi == 1
            && out.size == size)
            .then_some(out)
    }
}
