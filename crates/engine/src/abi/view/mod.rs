// SPDX-License-Identifier: Apache-2.0
//! Presentation state shared by the desktop front ends. It never writes to the simulator.
//! A UI owns an opaque View per session. All access (including release) is serialized
//! on that UI's thread. Addresses and nonoverlapping buffers must remain valid during
//! the call. Outputs carry abi=1 and the caller initializes size before each request.
mod electrical;
mod lidar_scope;
mod model;
mod reference;
mod rig;
mod signals;
#[cfg(test)]
mod tests;
mod trace;
use crate::description::Robot;
use crate::host::PhysicsRow;
use crate::observe::physics_history::SIZE;
pub use crate::observe::physics_history::{PhysicsV1, MAIN_BRUSH, SIDE_BRUSH};
use crate::session::{MainBrush, SideBrush};
use crate::tick;
use electrical::Stream;
pub use electrical::{Compass, Electrical};
pub use lidar_scope::scan_csv;
pub use model::{
    robot_model, scene_drawing, Image, Manifest, Material, Mesh, Part, Plate, RobotModel, BONES,
};
pub use reference::reference_slice;
pub use rig::rig_pose;
pub use signals::Signals;
use std::collections::VecDeque;
use std::mem::size_of;
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::sync::Arc;
pub use trace::events_csv;

const LIMIT: usize = 48_000;
const SWEEPS: usize = 36_000;
/// Bits of a mark's `join`: the main brush's band, the side brushes' arcs
/// reach from the mark before to this one.
pub const JOIN_MAIN: u32 = 1;
pub const JOIN_SIDE: u32 = 2;
/// The most blades a mark can hold the tips of.
pub const BLADES: usize = 6;

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct Stats {
    abi: u32,
    size: u32,
    pub count: u32,
    pub model: u32,
    pub first: u64,
    pub last: u64,
    pub dropped: u64,
    pub sequence: u64,
    /// How long the main and the side brush motor have been driven.
    pub brush_seconds: [f64; 2],
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct Sweep {
    abi: u32,
    size: u32,
    pub tick: u64,
    pub a: [f32; 3],
    pub b: [f32; 3],
    /// Where each blade of the side brush ends; the first `blades` are set.
    pub tips: [[f32; 3]; BLADES],
    pub blades: u32,
    pub join: u32,
}
#[repr(C)]
pub struct Range {
    abi: u32,
    size: u32,
    pub revision: u64,
    pub first: u64,
    pub end: u64,
}

#[derive(Default)]
pub struct View {
    rows: VecDeque<PhysicsV1>,
    dropped: u64,
    seconds: [f64; 2],
    /// Pose, brush seconds and driven brushes where the last mark was made.
    previous: Option<([f64; 6], [f64; 2], [bool; 2])>,
    times: VecDeque<[f64; 2]>,
    sweeps: VecDeque<(u64, Sweep, Option<Sweep>)>,
    first: u64,
    revision: u64,
    last_time: Option<f64>,
    stream: Stream,
    /// The brushes of the run's own description, where the owner knows it.
    brushes: Option<Arc<Brush>>,
}

/// Whether a step has the main and the side brush motor driven.
fn driven(p: &PhysicsV1) -> [bool; 2] {
    [MAIN_BRUSH, SIDE_BRUSH].map(|bit| p.flags & bit != 0)
}

impl View {
    /// Paint with these brushes, those of the description the run was made
    /// from. A view that is told none takes the built-in robot's that the
    /// steps' profile names.
    pub fn fit(&mut self, main: Option<MainBrush>, side: &[SideBrush]) {
        self.brushes = Some(Arc::new(Brush {
            main,
            side: side.to_vec(),
        }));
    }

    fn brushes(&self, model: u32) -> Option<Arc<Brush>> {
        self.brushes.clone().or_else(|| built_in(model))
    }

    fn push(&mut self, p: PhysicsV1) {
        if let Some(q) = self.rows.back() {
            if (p.run, p.epoch, p.model) != (q.run, q.epoch, q.model) {
                if p.run != q.run {
                    self.dropped = 0;
                }
                self.rows.clear();
                self.times.clear();
                self.seconds = [0.; 2];
                self.clear_coverage();
            } else if p.sequence <= q.sequence || p.ticks < q.ticks {
                return;
            } else {
                let span = (p.ticks - q.ticks) as f64 / tick::PER_SECOND as f64;
                for (seconds, on) in self.seconds.iter_mut().zip(driven(&p)) {
                    if on {
                        *seconds += span;
                    }
                }
            }
        }
        if self.rows.len() == LIMIT {
            self.rows.pop_front();
            self.times.pop_front();
        }
        self.rows.push_back(p);
        self.times.push_back(self.seconds);
    }
    pub fn clear_coverage(&mut self) {
        self.sweeps.clear();
        self.revision = self.revision.wrapping_add(1);
        self.first = 0;
        self.last_time = None;
    }
    /// The robot was at `(x, y, yaw)` at `t` seconds, `pose` high, rolled and
    /// pitched: the brushes whose motors are driven paint where they swept.
    pub fn observe(&mut self, t: f64, x: f64, y: f64, yaw: f64, pose: [f64; 3]) {
        let tick = (t * tick::PER_SECOND as f64).round() as u64;
        let Some(i) = self
            .rows
            .partition_point(|p| p.ticks <= tick)
            .checked_sub(1)
        else {
            return;
        };
        let Some(geometry) = self.brushes(self.rows[i].model) else {
            self.last_time = None;
            return;
        };
        if self.last_time.is_some_and(|last| last >= t) {
            return;
        }
        let [main, side] = driven(&self.rows[i]);
        let on = [
            main && geometry.main.is_some(),
            side && !geometry.side.is_empty(),
        ];
        if on == [false; 2] {
            self.last_time = None;
            return;
        }
        let current = [x, y, yaw, pose[0], pose[1], pose[2]];
        let seconds = self.times[i];
        let previous = self.previous.replace((current, seconds, on));
        let last = self.last_time.replace(t);
        if let (Some((a, phase, was)), Some(start)) = (previous, last) {
            let dt = t - start;
            let join =
                u32::from(was[0] && on[0]) * JOIN_MAIN | u32::from(was[1] && on[1]) * JOIN_SIDE;
            if join != 0 && dt <= 0.25 && (x - a[0]).hypot(y - a[1]) < 0.30 {
                let turning = geometry.side.first().filter(|_| join & JOIN_SIDE != 0);
                let arc = (yaw - a[2]).abs()
                    + dt * turning.map_or(0., |side| side.rpm_normal) * std::f64::consts::PI / 30.;
                let steps = (arc / std::f64::consts::PI * 18.).ceil().clamp(1., 128.) as usize;
                for j in 1..=steps {
                    let f = j as f64 / steps as f64;
                    let values = std::array::from_fn(|k| a[k] + (current[k] - a[k]) * f);
                    self.mark(
                        &geometry,
                        ((start + dt * f) * tick::PER_SECOND as f64).round() as u64,
                        values,
                        phase[1] + (seconds[1] - phase[1]) * f,
                        join,
                    );
                }
                return;
            }
        }
        self.mark(&geometry, tick, current, seconds[1], 0);
    }

    fn mark(
        &mut self,
        geometry: &Brush,
        tick: u64,
        position: [f64; 6],
        side_seconds: f64,
        join: u32,
    ) {
        let [x, y, yaw, z, roll, pitch] = position;
        let (sn, cs) = yaw.sin_cos();
        let (sr, cr) = roll.sin_cos();
        let (sp, cp) = pitch.sin_cos();
        let world = |u: f64, v: f64| {
            let f = cp * u + sp * sr * v;
            let l = cr * v;
            [
                (x + cs * f - sn * l) as f32,
                (y + sn * f + cs * l) as f32,
                (z - sp * u + cp * sr * v) as f32,
            ]
        };
        let (a, b) = geometry
            .main
            .as_ref()
            .map_or_else(Default::default, |main| {
                let [x, y, _] = main.position;
                (world(x, y + main.width / 2.), world(x, y - main.width / 2.))
            });
        // The second brush of a pair is the mirror image of the first.
        let draw = |nth: usize, mirror: f64| {
            let mut mark = Sweep {
                abi: 1,
                size: size_of::<Sweep>() as u32,
                tick,
                a,
                b,
                join,
                ..Default::default()
            };
            if let Some(brush) = geometry.side.get(nth) {
                let [hx, hy, _] = brush.position;
                // As the rig turns the drawn brush.
                let rate = if hy > 0. {
                    -brush.rpm_normal
                } else {
                    brush.rpm_normal
                };
                let turned = side_seconds * rate * std::f64::consts::PI / 30.;
                mark.blades = u32::from(brush.blades);
                for (i, tip) in mark.tips[..usize::from(brush.blades)]
                    .iter_mut()
                    .enumerate()
                {
                    let apart = i as f64 * std::f64::consts::TAU / f64::from(brush.blades);
                    let (s, c) = (mirror * brush.blade_yaw + apart + turned).sin_cos();
                    *tip = world(hx + c * brush.sweep_radius, hy + s * brush.sweep_radius);
                }
            }
            mark
        };
        if self.sweeps.len() == SWEEPS {
            self.sweeps.pop_front();
            self.first += 1;
        }
        let other = (geometry.side.len() > 1).then(|| draw(1, -1.));
        self.sweeps.push_back((tick, draw(0, 1.), other));
    }
}

impl View {
    /// Take in physics steps.
    pub fn push_rows(&mut self, rows: &[PhysicsRow]) {
        for row in rows {
            self.push(PhysicsV1::from(row));
        }
    }

    /// The steps between two engine ticks, every one.
    pub fn steps(&self, start: u64, end: u64) -> impl Iterator<Item = &PhysicsV1> {
        let lo = self.rows.partition_point(|p| p.ticks < start);
        let hi = self.rows.partition_point(|p| p.ticks <= end).max(lo);
        self.rows.range(lo..hi)
    }

    /// The newest step at or before the engine tick, else the oldest held.
    pub fn cursor(&self, tick: u64) -> Option<PhysicsRow> {
        self.at(tick).map(PhysicsRow::from)
    }

    fn sampled(&self, start: u64, end: u64, n: usize) -> impl Iterator<Item = PhysicsV1> + '_ {
        let lo = self.rows.partition_point(|p| p.ticks < start);
        let hi = self.rows.partition_point(|p| p.ticks <= end).max(lo);
        let n = (hi - lo).min(n);
        (0..n).map(move |i| {
            self.rows[if n == 1 {
                hi - 1
            } else {
                lo + i * (hi - lo - 1) / (n - 1)
            }]
        })
    }

    fn at(&self, tick: u64) -> Option<PhysicsV1> {
        let n = self.rows.partition_point(|p| p.ticks <= tick);
        self.rows.get(n.saturating_sub(1)).copied()
    }

    pub fn stats(&self) -> Stats {
        let last = self.rows.back().copied().unwrap_or_default();
        Stats {
            abi: 1,
            size: size_of::<Stats>() as u32,
            count: self.rows.len() as u32,
            model: last.model,
            first: self.rows.front().map_or(0, |p| p.ticks),
            last: last.ticks,
            dropped: self.dropped,
            sequence: last.sequence,
            brush_seconds: self.seconds,
        }
    }

    /// The brush marks of one side up to the engine tick: what is held and where
    /// the marks from `offset` on begin in it.
    fn span(&self, tick: u64, side: u32, offset: u64) -> (Range, usize) {
        let end = if side == 1 && self.sweeps.back().is_some_and(|p| p.2.is_none()) {
            0
        } else {
            self.sweeps.partition_point(|p| p.0 <= tick)
        };
        let start = offset.saturating_sub(self.first).min(end as u64) as usize;
        let size = size_of::<Range>() as u32;
        (
            Range {
                abi: 1,
                size,
                revision: self.revision,
                first: self.first,
                end: self.first + end as u64,
            },
            start,
        )
    }

    /// The marks of `side` (0 left, 1 right) from the number `offset` on, up
    /// to the engine tick.
    pub fn sweeps(&self, tick: u64, side: u32, offset: u64) -> (Range, Vec<Sweep>) {
        let (range, start) = self.span(tick, side, offset);
        let end = (range.end - range.first) as usize;
        let marks = self
            .sweeps
            .range(start..end)
            .filter_map(|(_, a, b)| if side == 0 { Some(*a) } else { *b });
        (range, marks.collect())
    }

    /// Take in the next bytes of a telemetry recording; false if they are none.
    pub fn feed_telemetry(&mut self, bytes: &[u8]) -> bool {
        self.stream.feed(bytes).is_some()
    }

    pub fn electrical(&self) -> Electrical {
        self.stream.latest()
    }
}

/// The brushes a model has.
struct Brush {
    main: Option<MainBrush>,
    side: Vec<SideBrush>,
}
/// Those of the built-in robot whose profile is `model`.
fn built_in(model: u32) -> Option<Arc<Brush>> {
    use sweepersim_robot_catalog::ROBOTS;
    static DATA: [std::sync::OnceLock<Arc<Brush>>; ROBOTS.len()] =
        [const { std::sync::OnceLock::new() }; ROBOTS.len()];
    let i = ROBOTS.iter().position(|r| r.id == model)?;
    let read = || {
        let robot = Robot::parse(ROBOTS[i].sdf)
            .expect("a built-in description")
            .model;
        Arc::new(Brush {
            main: robot.main_brush,
            side: robot.side_brushes,
        })
    };
    Some(DATA[i].get_or_init(read).clone())
}

#[no_mangle]
pub extern "C" fn sweepersim_native_view_create_v1() -> *mut View {
    Box::into_raw(Box::default())
}

/// # Safety
/// Pass null or one live, exclusively owned handle returned by create, exactly once.
#[no_mangle]
pub unsafe extern "C" fn sweepersim_native_view_free_v1(v: *mut View) {
    if !v.is_null() {
        // SAFETY: not null, so a live handle of create, freed this once.
        unsafe { drop(Box::from_raw(v)) }
    }
}

// No locks or callbacks across the ABI. Validate counts and output sizes before writes.
macro_rules! api {
    ($name:ident($v:ident $(,$arg:ident:$ty:ty)*) $body:block) => {
        /// # Safety
        /// The handle must be live and exclusive. Buffers must be valid, aligned,
        /// disjoint and accessible for the indicated capacities for this call.
        #[no_mangle]
        pub unsafe extern "C" fn $name($v:*mut View,$($arg:$ty),*)->i32 {
            if $v.is_null(){return -1}
            catch_unwind(AssertUnwindSafe(|| {
                // SAFETY: not null, so a live handle that the caller lends to this call alone.
                let $v=unsafe{&mut *$v};
                $body
            })).unwrap_or(-2)
        }
    }
}
api!(sweepersim_native_view_reset_v1(v){let revision=v.revision.wrapping_add(1);*v=View{revision,brushes:v.brushes.take(),..Default::default()};0});
api!(sweepersim_native_view_push_v1(v,rows:*const PhysicsV1,count:u32,dropped:u64){
    if count==0{return 0}
    if rows.is_null() || count as usize>LIMIT{return -1}
    // SAFETY: `rows` is not null and holds `count` rows, at most LIMIT.
    let rows=unsafe{std::slice::from_raw_parts(rows,count as usize)};
    if rows.iter().any(|p|p.abi!=1||p.size!=SIZE||p.sequence==0){return -1}
    for &p in rows{v.push(p)}
    v.dropped=v.dropped.saturating_add(dropped);
    0
});
api!(sweepersim_native_view_history_v1(v,start:u64,end:u64,out:*mut PhysicsV1,capacity:u32){
    // SAFETY: `out` is not null, and the caller set its first element's size.
    if out.is_null() || capacity==0 || unsafe{(*out).size}!=SIZE || start>end{return -1}
    let mut n=0;
    for row in v.sampled(start,end,capacity as usize) {
        // SAFETY: `sampled` gives at most `capacity` rows, which `out` holds.
        unsafe{out.add(n).write(row)}
        n+=1;
    }
    n as i32
});
api!(sweepersim_native_view_cursor_v1(v,tick:u64,out:*mut PhysicsV1){
    // SAFETY: `out` is not null, and the caller set its size.
    if out.is_null() || unsafe{(*out).size}!=SIZE{return -1}
    let Some(row)=v.at(tick) else{return 0};
    // SAFETY: `out` is not null and writable for one row.
    unsafe{out.write(row)}
    1
});
api!(sweepersim_native_view_stats_v1(v,out:*mut Stats){
    let size=size_of::<Stats>() as u32;
    // SAFETY: `out` is not null, and the caller set its size.
    if out.is_null() || unsafe{(*out).size}!=size{return -1}
    // SAFETY: `out` is not null and writable for one `Stats`.
    unsafe{out.write(v.stats())}
    0
});
api!(sweepersim_native_view_telemetry_v1(v,bytes:*const u8,len:u32){
    if bytes.is_null() || len==0{return 0}
    // SAFETY: `bytes` is not null and the caller lends `len` of them.
    if !v.feed_telemetry(unsafe{std::slice::from_raw_parts(bytes,len as usize)}){return -1}
    0
});
api!(sweepersim_native_view_electrical_v1(v,out:*mut Electrical){
    let size=size_of::<Electrical>() as u32;
    // SAFETY: `out` is not null, and the caller set its size.
    if out.is_null() || unsafe{(*out).size}!=size{return -1}
    // SAFETY: `out` is not null and writable for one `Electrical`.
    unsafe{out.write(v.electrical())}
    0
});
api!(sweepersim_native_view_brush_time_v1(v,tick:u64,out:*mut [f64;2]){
    if out.is_null(){return -1}
    if v.rows.is_empty(){return 0}
    let n=v.rows.partition_point(|p|p.ticks<=tick);
    // SAFETY: `out` is not null and writable for two numbers.
    unsafe{out.write(v.times[n.saturating_sub(1)])}
    1
});
api!(sweepersim_native_view_observe_3d_v1(v,t:f64,x:f64,y:f64,yaw:f64,z:f64,roll:f64,pitch:f64){
    if ![t,x,y,yaw,z,roll,pitch].iter().all(|n|n.is_finite()){return -1}
    v.observe(t,x,y,yaw,[z,roll,pitch]);
    0
});
api!(sweepersim_native_view_sweeps_v1(v,tick:u64,side:u32,offset:u64,out:*mut Sweep,cap:u32,info:*mut Range){
    // SAFETY: `info` is not null, and the caller set its size.
    if side>1||info.is_null()||unsafe{(*info).size}!=size_of::<Range>() as u32||
        // SAFETY: `cap` is not 0 and `out` not null, so it has a first element
        // whose size the caller set.
        (cap!=0&&(out.is_null()||unsafe{(*out).size}!=size_of::<Sweep>() as u32)){return -1}
    let (range,start)=v.span(tick,side,offset);
    let end=(range.end-range.first) as usize;
    // SAFETY: `info` is not null and writable for one `Range`.
    unsafe{info.write(range)}
    let n=(end-start).min(cap as usize);
    for (i,(_,a,b)) in v.sweeps.range(start..start+n).enumerate(){
        let row=if side==0{*a}else if let Some(q)=b{*q}else{return -1};
        // SAFETY: `i` is below `n`, at most `cap`, which `out` holds; `cap` 0 gives
        // no turn of this loop.
        unsafe{out.add(i).write(row)}
    }
    n as i32
});
