// SPDX-License-Identifier: Apache-2.0
//! Presentation state shared by the desktop front ends. It never writes to the simulator.
//! A UI owns an opaque View per session. All access (including release) is serialized
//! on that UI's thread. Addresses and nonoverlapping buffers must remain valid during
//! the call. Outputs carry abi=1 and the caller initializes size before each request.
mod bench;
mod clock;
mod electrical;
mod map;
pub mod rig;
mod rows;
mod scan;
mod signals;
mod trace;
mod stream;
use crate::tick;
use crate::observe::physics_history::{PhysicsV1, SIZE};
use electrical::{Electrical, Stream};
use crate::derived::RoomLabel;
use map::{Map, MapInfo, RoomsInfo};
use std::collections::VecDeque;
use std::mem::size_of;
use std::panic::{catch_unwind, AssertUnwindSafe};

const LIMIT: usize = 48_000;
const SWEEPS: usize = 36_000;

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct Stats {
    abi: u32,
    size: u32,
    count: u32,
    model: u32,
    first: u64,
    last: u64,
    dropped: u64,
    sequence: u64,
    brush_seconds: f64,
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct Sweep {
    abi: u32,
    size: u32,
    a: [f32; 2],
    b: [f32; 2],
    tip: [f32; 2],
    join: u32,
    reserved: u32,
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct Sweep3 {
    abi: u32,
    size: u32,
    tick: u64,
    a: [f32; 3],
    b: [f32; 3],
    tip: [f32; 3],
    join: u32,
}
impl Sweep3 {
    fn flat(self) -> Sweep {
        let xy = |p: [f32; 3]| [p[0], p[1]];
        Sweep {
            abi: 1,
            size: size_of::<Sweep>() as u32,
            a: xy(self.a),
            b: xy(self.b),
            tip: xy(self.tip),
            join: self.join,
            reserved: 0,
        }
    }
}
#[repr(C)]
pub struct Range {
    abi: u32,
    size: u32,
    revision: u64,
    first: u64,
    end: u64,
}

#[derive(Default)]
pub struct View {
    rows: VecDeque<PhysicsV1>,
    dropped: u64,
    clean: bool,
    seconds: f64,
    map: Map,
    clock: clock::Clock,
    active: VecDeque<bool>,
    previous: Option<([f64; 6], f64)>,
    times: VecDeque<f64>,
    sweeps: VecDeque<(u64, Sweep3, Option<Sweep3>)>,
    first: u64,
    revision: u64,
    last_time: Option<f64>,
    stream: Stream,
}

impl View {
    fn request_cleaning(&mut self, active: bool) {
        self.clean = active;
        if !active {
            self.last_time = None;
        }
    }

    fn push(&mut self, p: PhysicsV1) {
        if let Some(q) = self.rows.back() {
            if (p.run, p.epoch, p.model) != (q.run, q.epoch, q.model) {
                if p.run != q.run {
                    self.dropped = 0;
                }
                self.rows.clear();
                self.times.clear();
                self.active.clear();
                self.clock = clock::Clock::default();
                self.clean = false;
                self.seconds = 0.;
                self.clear_coverage();
                self.map = Map::default();
            } else if p.sequence <= q.sequence || p.ticks < q.ticks {
                return;
            } else if self.clean && p.rim.iter().any(|v| v.abs() > 0.001) {
                self.seconds += (p.ticks - q.ticks) as f64 / tick::PER_SECOND as f64;
            }
        }
        if self.rows.len() == LIMIT {
            self.rows.pop_front();
            self.times.pop_front();
            self.active.pop_front();
        }
        self.active
            .push_back(self.clean && p.rim.iter().any(|v| v.abs() > 0.001));
        self.rows.push_back(p);
        self.times.push_back(self.seconds);
    }
    fn clear_coverage(&mut self) {
        self.sweeps.clear();
        self.revision = self.revision.wrapping_add(1);
        self.first = 0;
        self.last_time = None;
    }
    fn observe(&mut self, t: f64, x: f64, y: f64, yaw: f64, pose: [f64; 3]) {
        let tick = (t * tick::PER_SECOND as f64).round() as u64;
        let Some(i) = self
            .rows
            .partition_point(|p| p.ticks <= tick)
            .checked_sub(1)
        else {
            return;
        };
        let model = self.rows[i].model;
        if self.last_time.is_some_and(|last| last >= t) {
            return;
        }
        if sweepersim_robots::by_id(model).is_none() || !self.active[i] {
            self.last_time = None;
            return;
        }
        let current = [x, y, yaw, pose[0], pose[1], pose[2]];
        let seconds = self.times[i];
        let previous = self.previous.replace((current, seconds));
        let last = self.last_time.replace(t);
        if let (Some((a, phase)), Some(start)) = (previous, last) {
            let dt = t - start;
            if dt <= 0.25 && (x - a[0]).hypot(y - a[1]) < 0.30 {
                let arc = (yaw - a[2]).abs() + dt * brush(model).rpm * std::f64::consts::PI / 30.;
                let steps = (arc / std::f64::consts::PI * 18.).ceil().clamp(1., 128.) as usize;
                for j in 1..=steps {
                    let f = j as f64 / steps as f64;
                    let values = std::array::from_fn(|k| a[k] + (current[k] - a[k]) * f);
                    self.mark(
                        model,
                        ((start + dt * f) * tick::PER_SECOND as f64).round() as u64,
                        values,
                        phase + (seconds - phase) * f,
                        true,
                    );
                }
                return;
            }
        }
        self.mark(model, tick, current, seconds, false);
    }

    fn mark(&mut self, model: u32, tick: u64, position: [f64; 6], seconds: f64, join: bool) {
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
        let b = brush(model);
        let a = world(b.x, b.y + b.half);
        let draw = |[sx, sy]: [f64; 2]| {
            let rate = if sy > 0. { -b.rpm } else { b.rpm };
            let (s, c) = (seconds * rate * std::f64::consts::PI / 30.).sin_cos();
            Sweep3 {
                abi: 1,
                tick,
                size: size_of::<Sweep3>() as u32,
                a,
                b: world(b.x, b.y - b.half),
                tip: world(sx + c * b.radius, sy + s * b.radius),
                join: join.into(),
            }
        };
        if self.sweeps.len() == SWEEPS {
            self.sweeps.pop_front();
            self.first += 1;
        }
        self.sweeps
            .push_back((tick, draw(b.hub), b.other.map(draw)));
    }
}

struct Brush {
    x: f64,
    y: f64,
    half: f64,
    hub: [f64; 2],
    other: Option<[f64; 2]>,
    radius: f64,
    rpm: f64,
}
fn brush(model: u32) -> &'static Brush {
    use sweepersim_robots::ROBOTS;
    static DATA: [std::sync::OnceLock<Brush>; ROBOTS.len()] = [const { std::sync::OnceLock::new() }; ROBOTS.len()];
    let i = ROBOTS.iter().position(|r| r.id == model).expect("a built-in robot");
    let twin = ROBOTS[i].side_brushes == 2;
    DATA[i].get_or_init(|| {
        let d = roxmltree::Document::parse(ROBOTS[i].sdf).unwrap();
        let get = |group: &str, name: &str, i: usize| -> f64 {
            d.descendants()
                .find(|n| n.tag_name().name() == group)
                .unwrap()
                .children()
                .find(|n| n.tag_name().name() == name)
                .unwrap()
                .text()
                .unwrap()
                .split_whitespace()
                .nth(i)
                .unwrap()
                .parse()
                .unwrap()
        };
        let main = "main_brush";
        let side = if twin {
            "side_brushes"
        } else {
            "side_brush"
        };
        let hub = |key| [get(side, key, 0), get(side, key, 1)];
        Brush {
            x: get(main, "position", 0),
            y: get(main, "position", 1),
            half: get(main, "width", 0) / 2.,
            hub: hub(if twin {
                "left_position"
            } else {
                "position"
            }),
            other: twin.then(|| hub("right_position")),
            radius: get(side, "sweep_radius", 0),
            rpm: get(side, "rpm_normal", 0),
        }
    })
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
                let $v=unsafe{&mut *$v};
                $body
            })).unwrap_or(-2)
        }
    }
}
api!(sweepersim_native_view_reset_v1(v){let revision=v.revision.wrapping_add(1);*v=View{revision,..Default::default()};0});
api!(sweepersim_native_view_cleaning_v1(v,active:u32){
    if active>1{return -1}
    v.request_cleaning(active!=0);
    0
});
api!(sweepersim_native_view_clean_command_v1(v,command:u32){
    match command {
        0 => (),
        1 => v.request_cleaning(!v.clean),
        2 => v.request_cleaning(false),
        3 | 4 => v.request_cleaning(true),
        _ => return -1,
    }
    i32::from(v.clean)
});
api!(sweepersim_native_view_clear_coverage_v1(v){v.clear_coverage();0});
api!(sweepersim_native_view_push_v1(v,rows:*const PhysicsV1,count:u32,dropped:u64){
    if count==0{return 0}
    if rows.is_null() || count as usize>LIMIT{return -1}
    let rows=unsafe{std::slice::from_raw_parts(rows,count as usize)};
    if rows.iter().any(|p|p.abi!=1||p.size!=SIZE||p.sequence==0){return -1}
    for &p in rows{v.push(p)}
    v.dropped=v.dropped.saturating_add(dropped);
    0
});
api!(sweepersim_native_view_history_v1(v,start:u64,end:u64,out:*mut PhysicsV1,capacity:u32){
    if out.is_null() || capacity==0 || unsafe{(*out).size}!=SIZE || start>end{return -1}
    let lo=v.rows.partition_point(|p|p.ticks<start);
    let hi=v.rows.partition_point(|p|p.ticks<=end);
    let n=(hi-lo).min(capacity as usize);
    for i in 0..n {
        let j=if n==1{hi-1}else{lo+i*(hi-lo-1)/(n-1)};
        unsafe{out.add(i).write(v.rows[j])}
    }
    n as i32
});
api!(sweepersim_native_view_cursor_v1(v,tick:u64,out:*mut PhysicsV1){
    if out.is_null() || unsafe{(*out).size}!=SIZE{return -1}
    if v.rows.is_empty(){return 0}
    let n=v.rows.partition_point(|p|p.ticks<=tick);
    unsafe{out.write(v.rows[n.saturating_sub(1)])}
    1
});
api!(sweepersim_native_view_stats_v1(v,out:*mut Stats){
    let size=size_of::<Stats>() as u32;
    if out.is_null() || unsafe{(*out).size}!=size{return -1}
    let last=v.rows.back().copied().unwrap_or_default();
    let data=Stats{abi:1,size,count:v.rows.len() as u32,model:last.model,
        first:v.rows.front().map_or(0,|p|p.ticks),last:last.ticks,dropped:v.dropped,
        sequence:last.sequence,brush_seconds:v.seconds};
    unsafe{out.write(data)}
    0
});
api!(sweepersim_native_view_observe_v1(v,t:f64,x:f64,y:f64,yaw:f64){
    if ![t,x,y,yaw].iter().all(|n|n.is_finite()){return -1}
    v.map.remember(t,x,y);
    v.observe(t,x,y,yaw,[0.;3]);
    0
});
api!(sweepersim_native_view_map_line_v1(v,data:*const u8,len:u32){
    if data.is_null() || len>4*1024*1024{return -1}
    let Ok(line)=std::str::from_utf8(unsafe{std::slice::from_raw_parts(data,len as usize)}) else{return -1};
    if v.map.parse(line).is_some(){0}else{-1}
});
api!(sweepersim_native_view_map_v1(v,out:*mut MapInfo){
    if out.is_null() || unsafe{(*out).size}!=size_of::<MapInfo>() as u32{return -1}
    unsafe{out.write(v.map.info())}
    0
});
api!(sweepersim_native_view_cells_v1(v,out:*mut u8,cap:u32){
    let cells=&v.map.cells;
    if out.is_null()||cells.len()>cap as usize{return -1}
    unsafe{std::ptr::copy_nonoverlapping(cells.as_ptr(),out,cells.len())}
    cells.len() as i32
});
// The room plane: `out` says its box; the cells and the labels are copied
// only if their capacity holds them all (`w * h` cells, `count` labels).
api!(sweepersim_native_view_map_rooms_v1(v,out:*mut RoomsInfo,cells:*mut u8,cap:u32,labels:*mut RoomLabel,label_cap:u32){
    if out.is_null() || unsafe{(*out).size}!=size_of::<RoomsInfo>() as u32{return -1}
    unsafe{out.write(v.map.rooms())}
    let (rooms,found)=(&v.map.room_cells,&v.map.labels);
    if !cells.is_null() && rooms.len()<=cap as usize {unsafe{std::ptr::copy_nonoverlapping(rooms.as_ptr(),cells,rooms.len())}}
    if !labels.is_null() && found.len()<=label_cap as usize {unsafe{std::ptr::copy_nonoverlapping(found.as_ptr(),labels,found.len())}}
    0
});
api!(sweepersim_native_view_route_v1(v,out:*mut f32,cap:u32){
    let route=&v.map.route;
    if out.is_null()||route.len()>cap as usize{return -1}
    unsafe{std::ptr::copy_nonoverlapping(route.as_ptr().cast::<f32>(),out,route.len()*2)}
    route.len() as i32
});
fn marks(v: &View, tick: u64, side: u32, out: *mut Sweep, cap: u32) -> i32 {
    if side > 1 || out.is_null() || cap == 0 || unsafe { (*out).size } != size_of::<Sweep>() as u32
    {
        return -1;
    }
    let end = v.sweeps.partition_point(|s| s.0 <= tick);
    let start = end.saturating_sub(cap as usize);
    for (i, (_, a, b)) in v.sweeps.iter().skip(start).take(end - start).enumerate() {
        let item = if side == 0 {
            *a
        } else if let Some(q) = b {
            *q
        } else {
            return 0;
        };
        unsafe { out.add(i).write(item.flat()) }
    }
    (end - start) as i32
}
api!(sweepersim_native_view_coverage_v1(v,out:*mut Sweep,cap:u32){marks(v,u64::MAX,0,out,cap)});
api!(sweepersim_native_view_coverage_at_v1(v,tick:u64,side:u32,out:*mut Sweep,cap:u32){marks(v,tick,side,out,cap)});
api!(sweepersim_native_view_brush_time_v1(v,tick:u64,out:*mut f64){
    if out.is_null(){return -1}
    if v.rows.is_empty(){return 0}
    let n=v.rows.partition_point(|p|p.ticks<=tick);
    unsafe{out.write(v.times[n.saturating_sub(1)])}
    1
});
api!(sweepersim_native_view_telemetry_v1(v,data:*const u8,len:u32){
    if data.is_null()||len>4*1024*1024{return -1}
    if v.stream.feed(unsafe{std::slice::from_raw_parts(data,len as usize)}).is_some(){0}else{-1}
});
api!(sweepersim_native_view_electrical_v1(v,out:*mut Electrical){
    if out.is_null()||unsafe{(*out).size}!=size_of::<Electrical>() as u32{return -1}
    unsafe{out.write(v.stream.latest())}
    0
});
api!(sweepersim_native_view_observe_3d_v1(v,t:f64,x:f64,y:f64,yaw:f64,z:f64,roll:f64,pitch:f64){
    if ![t,x,y,yaw,z,roll,pitch].iter().all(|n|n.is_finite()){return -1}
    v.observe(t,x,y,yaw,[z,roll,pitch]);
    0
});
api!(sweepersim_native_view_sweeps_v1(v,tick:u64,side:u32,offset:u64,out:*mut Sweep3,cap:u32,info:*mut Range){
    if side>1||info.is_null()||unsafe{(*info).size}!=size_of::<Range>() as u32||
        (cap!=0&&(out.is_null()||unsafe{(*out).size}!=size_of::<Sweep3>() as u32)){return -1}
    let end=if side==1&&v.sweeps.back().is_some_and(|p|p.2.is_none()){0}
        else {v.sweeps.partition_point(|p|p.0<=tick)};
    let start=offset.saturating_sub(v.first).min(end as u64) as usize;
    unsafe{info.write(Range{abi:1,size:size_of::<Range>() as u32,revision:v.revision,first:v.first,end:v.first+end as u64})}
    let n=(end-start).min(cap as usize);
    for (i,(_,a,b)) in v.sweeps.range(start..start+n).enumerate(){
        let row=if side==0{*a}else if let Some(q)=b{*q}else{return -1};
        unsafe{out.add(i).write(row)}
    }
    n as i32
});
api!(sweepersim_native_view_observe_map_v1(v,ap_seconds:f64,x:f64,y:f64,yaw:f64){
    if ![ap_seconds,x,y,yaw].iter().all(|n|n.is_finite()){return -1}
    v.map.remember(ap_seconds,x,y);
    0
});
api!(sweepersim_native_view_clock_line_v1(v,data:*const u8,len:u32){
    if data.is_null() || len>4*1024*1024{return -1}
    let Ok(line)=std::str::from_utf8(unsafe{std::slice::from_raw_parts(data,len as usize)}) else{return -1};
    if v.clock.consume(line,&mut v.map).is_some(){0}else{-1}
});
