// SPDX-License-Identifier: Apache-2.0
//! The one thread that reads a run: it waits for news, takes every row a view
//! draws and hands the finished batch on. The thread that draws only takes
//! batches. A reader that lags holds no run: the engine drops the oldest rows
//! and counts them.
use std::{
    sync::{
        mpsc::{sync_channel, Receiver, SyncSender},
        Arc,
    },
    thread,
};
use sweepersim_engine::host::{
    AppSession, ConsoleRow, LiveRow, MarkRow, McuRow, NameRow, PhysicsRow, PinRow, ProgressRow,
    RayRow, SignalRow, Taken, TruthRow, ValueRow, MAP_BYTES, PATH_POINTS, SCAN_RAYS,
    SOFT_TRIANGLES, TRAIL_POINTS, VALUES,
};

/// What a run has told since the batch before: rows for the histories, and for
/// the latest states only those that changed.
#[derive(Default)]
pub(crate) struct News {
    pub names: Vec<NameRow>,
    pub marks: Vec<MarkRow>,
    pub signals: Vec<SignalRow>,
    pub pins: Vec<PinRow>,
    pub console: Vec<ConsoleRow>,
    pub physics: Vec<PhysicsRow>,
    /// Physics samples, and rows of the other histories, that were gone before
    /// they were read.
    pub samples_lost: u64,
    pub events_lost: u64,
    pub trail: Option<Vec<[f64; 2]>>,
    pub truth: Option<TruthRow>,
    pub live: Option<LiveRow>,
    pub soft: Option<Vec<[f32; 10]>>,
    pub scan: Option<Vec<RayRow>>,
    pub map: Option<Vec<u8>>,
    pub path: Option<Vec<[f64; 2]>>,
    pub mcu: Option<McuRow>,
    pub registers: Option<Vec<ValueRow>>,
    pub counters: Option<Vec<ValueRow>>,
    pub progress: Option<ProgressRow>,
}

impl News {
    fn is_empty(&self) -> bool {
        let histories = [
            self.names.len(),
            self.marks.len(),
            self.signals.len(),
            self.pins.len(),
            self.console.len(),
            self.physics.len(),
        ];
        let latest = [
            self.trail.is_some(),
            self.truth.is_some(),
            self.live.is_some(),
            self.soft.is_some(),
            self.scan.is_some(),
            self.map.is_some(),
            self.path.is_some(),
            self.mcu.is_some(),
            self.registers.is_some(),
            self.counters.is_some(),
            self.progress.is_some(),
        ];
        self.samples_lost == 0
            && self.events_lost == 0
            && histories == [0; 6]
            && !latest.contains(&true)
    }
}

/// Start the reading of `run`, its soft bodies included if the scene has any.
/// The batches end when the run does.
pub(crate) fn start(run: Arc<AppSession>, soft: bool) -> std::io::Result<Receiver<News>> {
    // One batch waits for the drawing thread; the next is read once it is taken.
    let (told, news) = sync_channel(1);
    thread::Builder::new()
        .name("sweepersim-read".into())
        .spawn(move || Reader::new(soft).follow(&run, &told))?;
    Ok(news)
}

/// The reader's cursors and revisions, and the buffers the rows are read into.
struct Reader {
    names: History<NameRow>,
    marks: History<MarkRow>,
    signals: History<SignalRow>,
    pins: History<PinRow>,
    console: History<ConsoleRow>,
    physics: History<PhysicsRow>,
    trail: State<[f64; 2]>,
    truth: State<TruthRow>,
    live: State<LiveRow>,
    /// None without soft bodies to draw.
    soft: Option<State<[f32; 10]>>,
    scan: State<RayRow>,
    map: State<u8>,
    path: State<[f64; 2]>,
    mcu: State<McuRow>,
    registers: State<ValueRow>,
    counters: State<ValueRow>,
    progress: State<ProgressRow>,
}

struct History<T> {
    after: u64,
    rows: Vec<T>,
}

impl<T: Clone + Default> History<T> {
    fn new(capacity: usize) -> Self {
        Self {
            after: 0,
            rows: vec![T::default(); capacity],
        }
    }

    /// Everything since the last time, counting what was gone in `lost`.
    fn take(&mut self, lost: &mut u64, read: impl Fn(u64, &mut [T]) -> Option<Taken>) -> Vec<T> {
        let mut all = Vec::new();
        while let Some(taken) = read(self.after, &mut self.rows) {
            *lost += (taken.next - self.after).saturating_sub(taken.count as u64);
            self.after = taken.next;
            all.extend_from_slice(&self.rows[..taken.count]);
            if taken.count < self.rows.len() {
                break;
            }
        }
        all
    }
}

struct State<T> {
    revision: u64,
    rows: Vec<T>,
}

impl<T: Clone + Default> State<T> {
    fn new(capacity: usize) -> Self {
        Self {
            revision: 0,
            rows: vec![T::default(); capacity],
        }
    }

    /// The whole state, if it is another one than the last read.
    fn take(&mut self, read: impl FnOnce(u64, &mut [T]) -> Option<Taken>) -> Option<Vec<T>> {
        let taken = read(self.revision, &mut self.rows)?;
        (taken.next != self.revision).then(|| {
            self.revision = taken.next;
            self.rows[..taken.count].to_vec()
        })
    }

    fn one(&mut self, read: impl FnOnce(u64, &mut [T]) -> Option<Taken>) -> Option<T> {
        self.take(read)?.pop()
    }
}

impl Reader {
    fn new(soft: bool) -> Self {
        Self {
            names: History::new(256),
            marks: History::new(1024),
            signals: History::new(4096),
            pins: History::new(1 << 16),
            console: History::new(4096),
            physics: History::new(8192),
            trail: State::new(TRAIL_POINTS),
            truth: State::new(1),
            live: State::new(1),
            soft: soft.then(|| State::new(SOFT_TRIANGLES)),
            scan: State::new(SCAN_RAYS),
            map: State::new(MAP_BYTES),
            path: State::new(PATH_POINTS),
            mcu: State::new(1),
            registers: State::new(VALUES),
            counters: State::new(VALUES),
            progress: State::new(1),
        }
    }

    fn follow(mut self, run: &AppSession, told: &SyncSender<News>) {
        let mut seen = 0;
        loop {
            let now = run.wait(seen);
            let news = self.read(run);
            // An app that let the run go takes nothing more.
            if !news.is_empty() && told.send(news).is_err() {
                return;
            }
            let Some(now) = now else { return };
            seen = now;
        }
    }

    fn read(&mut self, run: &AppSession) -> News {
        let (mut lost, mut samples_lost) = (0, 0);
        let marks = self
            .marks
            .take(&mut lost, |after, out| run.marks(after, out));
        let signals = self
            .signals
            .take(&mut lost, |after, out| run.signals(after, out));
        let pins = self.pins.take(&mut lost, |after, out| run.pins(after, out));
        let console = self
            .console
            .take(&mut lost, |after, out| run.console(after, out));
        let physics = self
            .physics
            .take(&mut samples_lost, |after, out| run.physics(after, out));
        // After the rows, so that it holds every id they give.
        let names = self.names.take(&mut 0, |after, out| run.names(after, out));
        News {
            names,
            marks,
            signals,
            pins,
            console,
            physics,
            samples_lost,
            events_lost: lost,
            trail: self.trail.take(|after, out| run.trail(after, out)),
            truth: self.truth.one(|after, out| run.truth(after, out)),
            live: self.live.one(|after, out| run.live(after, out)),
            soft: self
                .soft
                .as_mut()
                .and_then(|soft| soft.take(|after, out| run.soft_skin(after, out))),
            scan: self.scan.take(|after, out| run.scan(after, out)),
            map: self.map.take(|after, out| run.robot_map(after, out)),
            path: self.path.take(|after, out| run.robot_path(after, out)),
            mcu: self.mcu.one(|after, out| run.mcu(after, out)),
            registers: self.registers.take(|after, out| run.registers(after, out)),
            counters: self.counters.take(|after, out| run.counters(after, out)),
            progress: self.progress.one(|after, out| run.progress(after, out)),
        }
    }
}
