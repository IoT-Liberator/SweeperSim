// SPDX-License-Identifier: Apache-2.0
//! The one thread that reads a run: it waits for news, takes every row a view
//! draws and adds it to one place, which the thread that draws empties. What is
//! taken is so never older than the last read, however long nothing was taken.
//! Neither a drawing thread nor a reader that lags holds a run.
use std::{
    sync::{Arc, Mutex, MutexGuard, Weak},
    thread,
    time::{Duration, Instant},
};
use sweepersim_engine::host::{
    AppSession, ConsoleRow, LiveRow, MarkRow, McuRow, NameRow, PhysicsRow, PinRow, ProgressRow,
    RayRow, SignalRow, Taken, TruthRow, ValueRow, MAP_BYTES, PATH_POINTS, SCAN_RAYS,
    SOFT_TRIANGLES, TRAIL_POINTS, VALUES,
};

/// The reader starts its next read no sooner than this after the last, so that
/// a run which always has something new does not keep it busy.
const READ_EVERY: Duration = Duration::from_millis(8);
/// The rows of each history that wait to be taken, but for the names, which all
/// stay: beyond these the oldest go and are counted.
const PINS_HELD: usize = 1 << 18;
const SIGNALS_HELD: usize = 1 << 17;
const ROWS_HELD: usize = 1 << 16;

/// What a run has told since the last take: rows for the histories, and for the
/// latest states only those that changed.
#[derive(Default)]
pub(crate) struct News {
    pub names: Vec<NameRow>,
    pub marks: Vec<MarkRow>,
    /// How many marks the run had told once the last of these was read, which
    /// places each among them all.
    pub marks_end: u64,
    pub signals: Vec<SignalRow>,
    pub pins: Vec<PinRow>,
    /// Spans of the run, from a nanosecond to a later one, whose pin rows are
    /// lost.
    pub unrecorded: Vec<(u64, u64)>,
    pub console: Vec<ConsoleRow>,
    pub physics: Vec<PhysicsRow>,
    /// Physics samples, and rows of the other histories, that were gone before
    /// they were read.
    pub samples_lost: u64,
    pub events_lost: u64,
    pub trail: Option<Vec<[f64; 2]>>,
    /// The robot's true places, one for each read, oldest first: the brushes
    /// sweep from one to the next, however rarely an app takes them.
    pub truth: Vec<TruthRow>,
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
    /// Add what the run has told after this: its rows follow the others, and
    /// its latest states replace theirs.
    pub(crate) fn join(&mut self, newer: News) {
        let News {
            names,
            marks,
            marks_end,
            signals,
            pins,
            unrecorded,
            console,
            physics,
            samples_lost,
            events_lost,
            trail,
            truth,
            live,
            soft,
            scan,
            map,
            path,
            mcu,
            registers,
            counters,
            progress,
        } = newer;
        self.marks_end = self.marks_end.max(marks_end);
        self.names.extend(names);
        self.unrecorded.extend(unrecorded);
        // The oldest pin rows go when too many wait; nothing is drawn of them.
        let waiting = self.pins.len() + pins.len();
        if waiting > PINS_HELD {
            let at = |i| self.pins.iter().chain(&pins).nth(i).map(|row| row.ns);
            if let (Some(from), Some(to)) = (at(0), at(waiting - PINS_HELD)) {
                self.unrecorded.push((from, to));
            }
        }
        self.samples_lost += samples_lost + append(&mut self.physics, physics, ROWS_HELD);
        self.events_lost += events_lost
            + append(&mut self.marks, marks, ROWS_HELD)
            + append(&mut self.signals, signals, SIGNALS_HELD)
            + append(&mut self.pins, pins, PINS_HELD)
            + append(&mut self.console, console, ROWS_HELD);
        replace(&mut self.trail, trail);
        append(&mut self.truth, truth, ROWS_HELD);
        replace(&mut self.live, live);
        replace(&mut self.soft, soft);
        replace(&mut self.scan, scan);
        replace(&mut self.map, map);
        replace(&mut self.path, path);
        replace(&mut self.mcu, mcu);
        replace(&mut self.registers, registers);
        replace(&mut self.counters, counters);
        replace(&mut self.progress, progress);
    }
}

fn replace<T>(held: &mut Option<T>, newer: Option<T>) {
    if newer.is_some() {
        *held = newer;
    }
}

/// Append `rows`, drop the oldest beyond `most` and say how many went.
fn append<T>(held: &mut Vec<T>, mut rows: Vec<T>, most: usize) -> u64 {
    if held.is_empty() {
        *held = std::mem::take(&mut rows);
    } else {
        held.append(&mut rows);
    }
    let gone = held.len().saturating_sub(most);
    held.drain(..gone);
    gone as u64
}

/// The newest true place the run has told, for a thread that draws by itself
/// and does not take the rows. It is held only while one row is copied.
#[derive(Clone, Default)]
pub struct Watch(Arc<Mutex<Option<TruthRow>>>);

impl Watch {
    /// None until the run has told one.
    pub fn truth(&self) -> Option<TruthRow> {
        *self.0.lock().unwrap_or_else(|e| e.into_inner())
    }

    fn set(&self, truth: TruthRow) {
        *self.0.lock().unwrap_or_else(|e| e.into_inner()) = Some(truth);
    }
}

/// What has been read and not yet taken.
#[derive(Default)]
struct Held {
    news: News,
    /// The run has ended and everything of it has been added.
    ended: bool,
}

/// Says that nothing follows when the reader goes, also when it fails: a run
/// that seemed to go on would keep its window from closing.
struct End<'a>(&'a Weak<Mutex<Held>>);

impl Drop for End<'_> {
    fn drop(&mut self) {
        if let Some(held) = self.0.upgrade() {
            lock(&held).ended = true;
        }
    }
}

/// The place the reading thread adds to and the drawing thread empties. The
/// reader goes when this does.
#[derive(Default)]
pub(crate) struct Inbox(Arc<Mutex<Held>>, Watch);

impl Inbox {
    pub(crate) fn watch(&self) -> Watch {
        self.1.clone()
    }

    /// All that has come since the last call, and whether nothing follows.
    /// Never waits for the run.
    pub(crate) fn take(&self) -> (News, bool) {
        let mut held = lock(&self.0);
        (std::mem::take(&mut held.news), held.ended)
    }

    /// The reader has added the last of the run.
    #[cfg(test)]
    pub(crate) fn ended(&self) -> bool {
        lock(&self.0).ended
    }
}

fn lock(held: &Mutex<Held>) -> MutexGuard<'_, Held> {
    held.lock().unwrap_or_else(|e| e.into_inner())
}

/// Start the reading of `run`, its soft bodies included if the scene has any.
pub(crate) fn start(run: Arc<AppSession>, soft: bool) -> std::io::Result<Inbox> {
    let inbox = Inbox::default();
    let held = Arc::downgrade(&inbox.0);
    let watch = inbox.watch();
    thread::Builder::new()
        .name("sweepersim-read".into())
        .spawn(move || Reader::new(soft).follow(&run, &held, &watch))?;
    Ok(inbox)
}

/// The reader's cursors and revisions, and the buffers the rows are read into.
struct Reader {
    names: History<NameRow>,
    marks: History<MarkRow>,
    signals: History<SignalRow>,
    pins: History<PinRow>,
    console: History<ConsoleRow>,
    physics: History<PhysicsRow>,
    /// The time of the last pin row read.
    last_pin: u64,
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
    /// Where in what the last take gave rows were missing before.
    holes: Vec<usize>,
}

impl<T: Clone + Default> History<T> {
    fn new(capacity: usize) -> Self {
        Self {
            after: 0,
            rows: vec![T::default(); capacity],
            holes: Vec::new(),
        }
    }

    /// Everything since the last time, counting what was gone in `lost`.
    fn take(&mut self, lost: &mut u64, read: impl Fn(u64, &mut [T]) -> Option<Taken>) -> Vec<T> {
        let mut all = Vec::new();
        self.holes.clear();
        while let Some(taken) = read(self.after, &mut self.rows) {
            let gone = (taken.next - self.after).saturating_sub(taken.count as u64);
            *lost += gone;
            if gone > 0 {
                self.holes.push(all.len());
            }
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
            last_pin: 0,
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

    fn follow(mut self, run: &AppSession, held: &Weak<Mutex<Held>>, watch: &Watch) {
        let _end = End(held);
        let mut seen = 0;
        loop {
            let now = run.wait(seen);
            let began = Instant::now();
            let news = self.read(run);
            if let Some(&truth) = news.truth.last() {
                watch.set(truth);
            }
            // An app that let the run go takes nothing more.
            let Some(held) = held.upgrade() else { return };
            {
                let mut held = lock(&held);
                held.news.join(news);
                held.ended = now.is_none();
            }
            let Some(now) = now else { return };
            seen = now;
            thread::sleep(READ_EVERY.saturating_sub(began.elapsed()));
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
        let unrecorded = spans(&self.pins.holes, self.last_pin, &pins);
        if let Some(last) = pins.last() {
            self.last_pin = last.ns;
        }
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
            marks_end: self.marks.after,
            signals,
            pins,
            unrecorded,
            console,
            physics,
            samples_lost,
            events_lost: lost,
            trail: self.trail.take(|after, out| run.trail(after, out)),
            truth: Vec::from_iter(self.truth.one(|after, out| run.truth(after, out))),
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

/// The spans that the rows lost before `rows[at]`, for each `at` of `holes`,
/// leave unrecorded; `before` is the time of the last row ahead of them all.
fn spans(holes: &[usize], before: u64, rows: &[PinRow]) -> Vec<(u64, u64)> {
    let span = |&at: &usize| {
        let to = rows.get(at)?.ns;
        Some((at.checked_sub(1).map_or(before, |i| rows[i].ns), to))
    };
    holes.iter().filter_map(span).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_reader_that_fails_ends_what_it_reads() {
        let inbox = Inbox::default();
        let held = Arc::downgrade(&inbox.0);
        let failed = thread::spawn(move || {
            let _end = End(&held);
            panic!("as a reader may");
        });
        assert!(failed.join().is_err());
        assert!(inbox.take().1);
    }

    #[test]
    fn rows_that_were_gone_before_the_read_leave_a_span() {
        let pin = |ns| PinRow {
            ns,
            ..PinRow::default()
        };
        // A history of two rows that holds those of 30 and 40 ns, after one of
        // 10 ns was read.
        let mut pins = History::new(8);
        pins.after = 1;
        let mut lost = 0;
        let rows = pins.take(&mut lost, |after, out| {
            (after == 1).then(|| {
                out[..2].copy_from_slice(&[pin(30), pin(40)]);
                Taken { count: 2, next: 5 }
            })
        });
        assert_eq!(lost, 2);
        assert_eq!(spans(&pins.holes, 10, &rows), [(10, 30)]);
    }

    #[test]
    fn what_waits_is_joined_bounded_and_counted() {
        let mark = |ns| MarkRow {
            ns,
            ..MarkRow::default()
        };
        let mut held = News {
            marks: (0..ROWS_HELD as u64 - 1).map(mark).collect(),
            truth: vec![TruthRow::default()],
            live: Some(LiveRow::default()),
            events_lost: 1,
            ..News::default()
        };
        held.join(News {
            marks: vec![mark(1), mark(2), mark(3)],
            samples_lost: 4,
            truth: vec![TruthRow::default()],
            ..News::default()
        });
        assert_eq!(held.marks.len(), ROWS_HELD);
        assert_eq!(held.marks.first().map(|row| row.ns), Some(2));
        assert_eq!(held.marks.last().map(|row| row.ns), Some(3));
        assert_eq!((held.events_lost, held.samples_lost), (3, 4));
        // A state that did not change stays.
        assert!(held.live.is_some());
        assert_eq!(held.truth.len(), 2);
    }
}
