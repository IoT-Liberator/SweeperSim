// SPDX-License-Identifier: Apache-2.0
//! Replay a recorded sensor stream through the simulator's SLAM algorithm.
use sweepersim_engine::{
    slam::{self, Config, Estimate, GridView, Input, Matcher, Motion, AP_HZ, SIZE},
    slam_record::{self, Record},
};
use std::{
    fs::{self, File},
    io::{self, BufWriter, Write},
    path::{Path, PathBuf},
    time::Instant,
};

const POSE_PERIOD: u64 = AP_HZ / 5;
const CHECKPOINT: u64 = 60 * AP_HZ;
type Csv = BufWriter<File>;
const USAGE: &str = "usage: sweepersim-slam-replay FILE [--trace CSV] [--poses CSV] [--grids DIR] \
    [--rays CSV] [--motion CSV] [--reject-degenerate] [--latency-ms MS]";

#[derive(Default)]
struct Options {
    config: Config,
    trace: Option<PathBuf>,
    rays: Option<PathBuf>,
    motion: Option<PathBuf>,
    poses: Option<PathBuf>,
    grids: Option<PathBuf>,
}

fn options() -> Result<Option<(PathBuf, Options)>, Box<dyn std::error::Error>> {
    let mut args = std::env::args_os().skip(1);
    let path = PathBuf::from(args.next().ok_or(USAGE)?);
    if path.as_os_str() == "--help" || path.as_os_str() == "-h" {
        println!("{USAGE}");
        return Ok(None);
    }
    let mut opts = Options::default();
    while let Some(arg) = args.next() {
        let target = match arg.to_str() {
            Some("--trace") => &mut opts.trace,
            Some("--rays") => &mut opts.rays,
            Some("--motion") => &mut opts.motion,
            Some("--poses") => &mut opts.poses,
            Some("--grids") => &mut opts.grids,
            Some("--reject-degenerate") => {
                opts.config.reject_degenerate = true;
                continue;
            }
            Some("--latency-ms") => {
                let ms: f64 = args
                    .next()
                    .and_then(|v| v.into_string().ok())
                    .ok_or("missing latency")?
                    .parse()?;
                if !ms.is_finite() || !(0.0..=500.0).contains(&ms) {
                    return Err("invalid latency".into());
                }
                opts.config.latency_ticks = (ms * slam::MS as f64).round_ties_even() as u64;
                continue;
            }
            _ => return Err(format!("unknown option {}", arg.to_string_lossy()).into()),
        };
        *target = Some(PathBuf::from(args.next().ok_or("option requires a path")?));
    }
    Ok(Some((path, opts)))
}

fn open_csv(path: Option<PathBuf>, header: &str) -> io::Result<Option<Csv>> {
    path.map(|p| {
        let mut writer = BufWriter::new(File::create(p)?);
        writeln!(writer, "{header}")?;
        Ok(writer)
    })
    .transpose()
}

struct Output<W> {
    out: W,
    trace: Option<Csv>,
    rays: Option<Csv>,
    motion: Option<Csv>,
    poses: Option<Csv>,
    grids: Option<PathBuf>,
    revision: u64,
    path_cursor: usize,
    status: Option<(slam::State, &'static str)>,
    pose_signature: Option<(Option<u64>, Option<u64>, bool, slam::State)>,
    turn_cost: Vec<f64>,
    lap: Instant,
}

impl<W: Write> Output<W> {
    fn new(out: W, opts: Options, input: &Path) -> io::Result<Self> {
        let source = input.canonicalize()?;
        let mut seen = std::collections::BTreeSet::from([source]);
        for p in [&opts.trace, &opts.rays, &opts.motion, &opts.poses]
            .into_iter()
            .flatten()
        {
            let path = match p.canonicalize() {
                Ok(path) => path,
                Err(e) if e.kind() == io::ErrorKind::NotFound => {
                    let parent = p
                        .parent()
                        .filter(|p| !p.as_os_str().is_empty())
                        .unwrap_or(Path::new("."));
                    parent
                        .canonicalize()?
                        .join(p.file_name().ok_or(io::ErrorKind::InvalidInput)?)
                }
                Err(e) => return Err(e),
            };
            if !seen.insert(path) {
                return Err(io::Error::new(
                    io::ErrorKind::InvalidInput,
                    "input and diagnostics must use distinct files",
                ));
            }
        }
        if let Some(dir) = &opts.grids {
            fs::create_dir_all(dir)?;
        }
        let trace = open_csv(opts.trace, "tick,available_tick,x,y,yaw,state,outcome,reason,score,support,rival_lead,edge,slots,slip,xy_axes,yaw_observable,window_m,window_deg,dx,dy,dyaw")?;
        let rays = open_csv(opts.rays, "tick,bin,x,y,delivery_tick,body_x,body_y")?;
        let motion = open_csv(opts.motion, "tick,x,y,yaw,bias,still")?;
        let poses = open_csv(opts.poses, "delivery_tick,pose_tick,x,y,yaw,state,valid")?;
        Ok(Self {
            out,
            trace,
            rays,
            motion,
            poses,
            grids: opts.grids,
            revision: 0,
            path_cursor: 0,
            status: None,
            pose_signature: None,
            turn_cost: Vec::new(),
            lap: Instant::now(),
        })
    }

    fn complete(
        &mut self,
        matcher: &mut Matcher,
        tick: u64,
        motion: bool,
        publish: bool,
    ) -> io::Result<()> {
        matcher.advance_to(tick);
        let estimate = matcher.estimate();
        let elapsed = if let Some(report) = matcher.next_report() {
            let mut reports = 1;
            self.report(report)?;
            while let Some(report) = matcher.next_report() {
                reports += 1;
                self.report(report)?;
            }
            Some(reports)
        } else {
            None
        };
        while let Some(turn) = matcher.next_turn() {
            if let Some(w) = &mut self.rays {
                for r in turn.rays {
                    writeln!(
                        w,
                        "{},{},{},{},{},{},{}",
                        turn.tick,
                        r.bin,
                        r.hit[0],
                        r.hit[1],
                        r.delivery_tick,
                        r.local_hit[0],
                        r.local_hit[1]
                    )?;
                }
            }
        }
        if motion {
            if let (Some(w), Some((t, p, bias, still))) = (&mut self.motion, matcher.odometry()) {
                writeln!(
                    w,
                    "{t},{},{},{},{bias},{}",
                    p.x,
                    p.y,
                    p.yaw,
                    u8::from(still)
                )?;
            }
        }
        let signature = (
            estimate.tick,
            estimate.last_match,
            estimate.valid,
            estimate.state,
        );
        if self.pose_signature != Some(signature) {
            self.pose_signature = Some(signature);
            if let Some(w) = &mut self.poses {
                writeln!(
                    w,
                    "{tick},{},{},{},{},{},{}",
                    estimate.tick.unwrap_or(0),
                    estimate.pose.x,
                    estimate.pose.y,
                    estimate.pose.yaw,
                    estimate.state.name(),
                    u8::from(estimate.valid)
                )?;
            }
        }
        let status = (estimate.state, estimate.reason);
        let t = tick as f64 / AP_HZ as f64;
        if self.status != Some(status) {
            self.status = Some(status);
            writeln!(
                self.out,
                "SLAM_MATCHER_STATUS t={t:.9} state={} reason={}",
                status.0.name(),
                status.1
            )?;
        }
        if publish {
            self.pose(t, estimate, matcher.path().len())?;
            if self.path_cursor != matcher.path().len() {
                write!(
                    self.out,
                    "SLAM_MATCHER_PATH t={t:.9} from={} to={} pts=",
                    self.path_cursor,
                    matcher.path().len()
                )?;
                for (i, p) in matcher.path()[self.path_cursor..].iter().enumerate() {
                    if i != 0 {
                        write!(self.out, ";")?;
                    }
                    write!(self.out, "{},{}", mm(p.pose.x), mm(p.pose.y))?;
                }
                writeln!(self.out)?;
                self.path_cursor = matcher.path().len();
            }
            if tick % AP_HZ == 0 || tick % POSE_PERIOD != 0 {
                self.grid(t, matcher.grid())?;
            }
        }
        if tick > 0 && tick % CHECKPOINT == 0 {
            self.snapshot(tick / AP_HZ, matcher)?;
        }
        if let Some(reports) = elapsed {
            // Include output and maintain interval accounting when several
            // pending turns close at one motion knot.
            let combined = self.lap.elapsed().as_secs_f64();
            self.turn_cost
                .extend(std::iter::repeat_n(combined / reports as f64, reports));
            self.lap = Instant::now();
        }
        Ok(())
    }

    fn report(&mut self, r: slam::TurnReport) -> io::Result<()> {
        if let Some(w) = &mut self.trace {
            write!(w, "{},{},", r.reference, r.available)?;
            if let Some(p) = r.pose {
                write!(w, "{},{},{},", p.x, p.y, p.yaw)?;
            } else {
                write!(w, ",,,")?;
            }
            let q = r.estimate.quality;
            write!(
                w,
                "{},{},{},{},{},",
                r.estimate.state.name(),
                r.outcome,
                r.estimate.reason,
                q.score,
                q.support
            )?;
            if let Some(lead) = q.rival_lead {
                write!(w, "{lead}")?;
            }
            let [dx, dy, da] = r.correction;
            writeln!(
                w,
                ",{},{},{},{},{},{},{},{dx},{dy},{da}",
                u8::from(q.edge),
                r.slots,
                u8::from(r.slip),
                q.xy_axes,
                u8::from(q.yaw_observable),
                q.window_xy_m,
                q.window_yaw_deg
            )?;
        }
        Ok(())
    }

    fn pose(&mut self, t: f64, e: Estimate, path: usize) -> io::Result<()> {
        let match_tick = e
            .last_match
            .map_or_else(|| "none".into(), |v| v.to_string());
        writeln!(self.out,"SLAM_MATCHER_POSE t={t:.9} tick={} match_tick={match_tick} valid={} x_mm={} y_mm={} yaw={} path={path}",
            e.tick.unwrap_or(0),u8::from(e.valid),mm(e.pose.x),mm(e.pose.y),e.pose.yaw)
    }

    fn grid(&mut self, time: f64, grid: GridView<'_>) -> io::Result<()> {
        if self.revision != grid.revision {
            self.revision = grid.revision;
            if let Some(words) = encode_grid(grid) {
                writeln!(
                    self.out,
                    "SLAM_MATCHER_GRID t={time:.9} rev={} {words}",
                    self.revision
                )?;
            }
        }
        Ok(())
    }

    fn snapshot(&self, seconds: u64, matcher: &Matcher) -> io::Result<()> {
        if let Some(dir) = &self.grids {
            let path = dir.join(format!("{seconds}.bin"));
            let mut file = File::create_new(&path).map_err(|e| {
                io::Error::new(e.kind(), format!("snapshot {}: {e}", path.display()))
            })?;
            file.write_all(matcher.grid().classes)?;
        }
        Ok(())
    }

    fn flush(&mut self) -> io::Result<()> {
        for w in [
            &mut self.trace,
            &mut self.motion,
            &mut self.rays,
            &mut self.poses,
        ]
        .into_iter()
        .flatten()
        {
            w.flush()?;
        }
        self.out.flush()
    }

    fn cost(&mut self, parse_s: f64, wall_s: f64, boundary_hits: u64) {
        let n = self.turn_cost.len();
        if n != 0 {
            self.turn_cost.sort_unstable_by(f64::total_cmp);
            let parse_ms = parse_s * 1000.0 / n as f64;
            let mean = self.turn_cost.iter().sum::<f64>() * 1000.0 / n as f64;
            let p95 = self.turn_cost[(n * 95).div_ceil(100) - 1] * 1000.0;
            let max = self.turn_cost[n - 1] * 1000.0;
            eprintln!("turns={n} mean_ms={:.6} p95_ms={:.6} max_ms={:.6} parse_amortized_ms={parse_ms:.6}",
                mean+parse_ms,p95+parse_ms,max+parse_ms);
        }
        eprintln!("replay_wall_seconds={wall_s:.6} boundary_rays={boundary_hits}");
    }
}

fn mm(m: f64) -> i64 {
    (m * 1000.0).round_ties_even() as i64
}

fn read(text: &str) -> Result<slam_record::Dataset, String> {
    // The v1 reader reconstructs the slot byte before checking its range.
    // Validate the wire index first so malformed indexes cannot overflow
    // that reconstruction in builds with overflow checks enabled.
    for (i, line) in text.lines().enumerate() {
        let mut fields = line.split_whitespace();
        if fields.next() == Some("L") && fields.nth(1) == Some("slot") {
            if let Some(slot) = fields.next().and_then(|s| s.parse::<u8>().ok()) {
                if slot >= slam::LDS_SLOTS {
                    return Err(format!(
                        "line {}: LDS slot {slot} outside packet profile",
                        i + 1
                    ));
                }
            }
        }
    }
    slam_record::read(text)
}

/// Compare recorder counts before replay filters any input. The two
/// pose-quality counters in the footer are metadata, not record counts.
fn footer_is_truncated(text: &str, set: &slam_record::Dataset) -> bool {
    let footer = text
        .lines()
        .rev()
        .find_map(|line| line.strip_prefix("# end "));
    let Some(footer) = footer else {
        eprintln!("warning: truncated recording: missing # end footer");
        return true;
    };
    let mut counts = [0; 4];
    for record in &set.records {
        counts[match record {
            Record::Lds(_) => 0,
            Record::Motion(_) => 1,
            Record::Tlv(_) => 2,
            Record::Truth(_) => 3,
        }] += 1;
    }
    let mut truncated = false;
    for (tag, count) in ["L", "M", "E", "T"].into_iter().zip(counts) {
        let expected = footer.split_whitespace().find_map(|word| {
            let (key, value) = word.split_once('=')?;
            (key == tag).then(|| value.parse::<usize>().ok()).flatten()
        });
        match expected {
            Some(expected) if count < expected => {
                eprintln!("warning: truncated recording: {tag} has {count} records, footer says {expected}");
                truncated = true;
            }
            Some(expected) if count > expected => {
                eprintln!("warning: {tag} has {count} records, footer says {expected}");
            }
            None => {
                eprintln!("warning: truncated recording: missing or invalid {tag} footer count");
                truncated = true;
            }
            _ => {}
        }
    }
    truncated
}

pub(super) fn run() -> Result<(), Box<dyn std::error::Error>> {
    let Some((path, opts)) = options()? else {
        return Ok(());
    };
    let start = Instant::now();
    let text = fs::read_to_string(&path)?;
    let set = read(&text)?;
    let truncated = footer_is_truncated(&text, &set);
    drop(text);
    let parse_s = start.elapsed().as_secs_f64();
    let mut matcher = Matcher::new(slam::recorded_geometry(&set.header)?, opts.config)?;
    matcher.enable_diagnostics();
    let mut out = Output::new(BufWriter::new(io::stdout().lock()), opts, &path)?;
    let mut current = None;
    let mut has_motion = false;
    let mut schedule = 0u64;
    for record in set.records {
        let at = match &record {
            Record::Lds(packet) => packet.tick,
            Record::Motion(report) => report.tick,
            Record::Tlv(tlv) => tlv.tick,
            Record::Truth(_) => continue,
        };
        if let Some(previous) = current.filter(|&t| t != at) {
            let publish = schedule == previous;
            out.complete(&mut matcher, previous, has_motion, publish)?;
            if publish {
                schedule = schedule.saturating_add(POSE_PERIOD);
            }
            has_motion = false;
        }
        if current != Some(at) {
            // Bound idle publication by the recording, and skip empty spans
            // before the first event. This also handles a file starting at tick 0.
            if current.is_none() && at != 0 {
                out.complete(&mut matcher, 0, false, true)?;
                schedule = at - at % POSE_PERIOD;
                if schedule == 0 {
                    schedule = POSE_PERIOD;
                }
            }
            loop {
                let next = matcher
                    .next_deadline()
                    .map_or(schedule, |t| t.min(schedule));
                if next >= at {
                    break;
                }
                let publication = next == schedule;
                out.complete(&mut matcher, next, false, publication)?;
                if publication {
                    schedule = schedule.saturating_add(POSE_PERIOD);
                }
            }
        }
        match &record {
            Record::Lds(packet) => matcher.push_lds_bytes(at, &packet.raw)?,
            Record::Motion(report) => {
                let gyro_z = f64::from(report.gyro[2]);
                matcher.push(
                    at,
                    Input::Motion(Motion {
                        wheels: report.wheels,
                        gyro_z,
                        mcu_ms: report.mcu_ms,
                    }),
                )?;
                has_motion |= gyro_z.is_finite();
            }
            Record::Tlv(tlv) => matcher.push(
                at,
                Input::Event {
                    kind: tlv.kind,
                    payload: &tlv.payload,
                },
            )?,
            Record::Truth(_) => unreachable!(),
        }
        current = Some(at);
    }
    if let Some(last) = current {
        out.complete(&mut matcher, last, has_motion, true)?;
        out.grid(last as f64 / AP_HZ as f64, matcher.grid())?;
        // A recorder ends at its last delivered event. Export that final
        // grid under the next checkpoint label if it is less than one
        // publication interval away; do not advance virtual time to it.
        let checkpoint = last.div_ceil(CHECKPOINT).saturating_mul(CHECKPOINT);
        if checkpoint > last && checkpoint - last < POSE_PERIOD {
            out.snapshot(checkpoint / AP_HZ, &matcher)?;
        }
    } else {
        out.complete(&mut matcher, 0, false, true)?;
    }
    out.flush()?;
    out.cost(
        parse_s,
        start.elapsed().as_secs_f64(),
        matcher.grid().boundary_hits,
    );
    let dropped = matcher.dropped_inputs();
    eprintln!(
        "dropped_inputs wire={} fields={} speed={} phase={} motion={}",
        dropped.wire, dropped.fields, dropped.speed, dropped.phase, dropped.motion
    );
    if truncated {
        return Err("recording counts did not meet the footer".into());
    }
    Ok(())
}

fn encode_grid(grid: GridView<'_>) -> Option<String> {
    let (mut x0, mut x1, mut y0, mut y1) = (SIZE, 0, SIZE, 0);
    for (y, row) in grid.classes.chunks_exact(SIZE).enumerate() {
        if let (Some(first), Some(last)) = (
            row.iter().position(|&c| c != 0),
            row.iter().rposition(|&c| c != 0),
        ) {
            (x0, x1, y0, y1) = (x0.min(first), x1.max(last), y0.min(y), y);
        }
    }
    if x0 == SIZE {
        return None;
    }
    let mut runs = Vec::new();
    let (mut walls, mut free, mut class, mut n) = (0, 0, 0, 0);
    for y in y0..=y1 {
        for &cell in &grid.classes[y * SIZE + x0..=y * SIZE + x1] {
            let next = match cell {
                1 => 1,
                255 => 2,
                _ => 0,
            };
            walls += usize::from(next == 1);
            free += usize::from(next == 2);
            if n > 0 && (next != class || n == 64) {
                runs.push(class << 6 | (n - 1));
                n = 0;
            }
            class = next;
            n += 1;
        }
    }
    if n > 0 {
        runs.push(class << 6 | (n - 1));
    }
    Some(format!(
        "x={x0} y={y0} w={} h={} cell_mm=50 size={SIZE} walls={walls} free={free} rle={}",
        x1 - x0 + 1,
        y1 - y0 + 1,
        base64(&runs)
    ))
}

fn base64(bytes: &[u8]) -> String {
    const DIGITS: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut text = String::with_capacity(bytes.len().div_ceil(3) * 4);
    for chunk in bytes.chunks(3) {
        let byte = |i| u32::from(chunk.get(i).copied().unwrap_or(0));
        let n = byte(0) << 16 | byte(1) << 8 | byte(2);
        for i in 0..4 {
            text.push(if i <= chunk.len() {
                DIGITS[(n >> (18 - 6 * i)) as usize & 63] as char
            } else {
                '='
            });
        }
    }
    text
}
