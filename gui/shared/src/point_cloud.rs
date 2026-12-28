// SPDX-License-Identifier: Apache-2.0
//! The run's point cloud as far as the window has it. A thread of its own
//! reads it while the choice is on, so that nothing is copied otherwise, and
//! holds the run, so that the cloud can be asked for after the run has ended.
use crate::drawing::Ink;
use std::{
    cell::Cell,
    io,
    sync::{
        atomic::{AtomicU64, Ordering},
        mpsc::{channel, sync_channel, Receiver, RecvTimeoutError, Sender, SyncSender},
        Arc,
    },
    thread,
    time::Duration,
};
use sweepersim_engine::host::{AppSession, CloudRow, CLOUD_BATCH};

/// The points of a chunk.
pub const CHUNK: usize = CLOUD_BATCH;
/// How far a dot is drawn towards the viewer, in the clip space of
/// [`Projection::deep`](crate::scene_view::Projection::deep): about 1.5 cm,
/// so that what it lies on does not hide half of it.
pub const NEARER: f32 = 6e-5;

/// How long a dot is on the screen, in units of the layout.
pub const DOT: f64 = 2.5;

/// The colour of a point and of one seen by way of a pane: the deep ones of the
/// rays' echoes in both appearances, since the floor under them is pale in
/// both.
pub fn colours() -> [[f32; 3]; 2] {
    [Ink::Gold, Ink::Mirror].map(|ink| ink.rgb(false).map(|v| f32::from(v) / 255.))
}

/// A read: whether the cloud began anew with it, and its points.
type Batch = (bool, Vec<CloudRow>);

/// The points in the order they were seen. They only grow while `began` stays,
/// so that a renderer adds to its buffers what it does not have yet.
pub struct PointCloud {
    /// Each of [`CHUNK`] points but the last.
    pub chunks: Vec<Vec<CloudRow>>,
    /// Which cloud this is, of all the runs: 0 before the first point.
    pub began: u64,
    wanted: Sender<bool>,
    news: Receiver<Batch>,
    on: Cell<bool>,
}

impl PointCloud {
    pub(crate) fn of(run: Arc<AppSession>) -> io::Result<Self> {
        let (wanted, asked) = channel();
        // Two reads wait at most: a window that lags holds the reader back.
        let (tell, news) = sync_channel(2);
        thread::Builder::new()
            .name("sweepersim-cloud".into())
            .spawn(move || follow(&run, &asked, &tell))?;
        Ok(Self {
            chunks: Vec::new(),
            began: 0,
            wanted,
            news,
            on: Cell::new(false),
        })
    }

    pub fn len(&self) -> usize {
        self.chunks
            .last()
            .map_or(0, |last| (self.chunks.len() - 1) * CHUNK + last.len())
    }

    pub fn is_empty(&self) -> bool {
        self.chunks.is_empty()
    }

    /// Whether the window shows the cloud.
    pub(crate) fn show(&self, on: bool) {
        if self.on.replace(on) != on {
            let _ = self.wanted.send(on);
        }
    }

    /// Take the next read, if one has come. Never waits.
    pub(crate) fn take(&mut self) {
        if let Ok((anew, rows)) = self.news.try_recv() {
            self.add(anew, &rows);
        }
    }

    fn add(&mut self, anew: bool, mut rows: &[CloudRow]) {
        if anew {
            self.chunks.clear();
            static BEGUN: AtomicU64 = AtomicU64::new(1);
            self.began = BEGUN.fetch_add(1, Ordering::Relaxed);
        }
        while !rows.is_empty() {
            if self.chunks.last().is_none_or(|c| c.len() == CHUNK) {
                self.chunks.push(Vec::with_capacity(CHUNK));
            }
            let last = self.chunks.last_mut().expect("just made");
            let (now, rest) = rows.split_at(rows.len().min(CHUNK - last.len()));
            last.extend_from_slice(now);
            rows = rest;
        }
    }
}

/// Read on while the window wants it, until the window lets go.
fn follow(run: &AppSession, asked: &Receiver<bool>, tell: &SyncSender<Batch>) {
    let mut rows = vec![CloudRow::default(); CLOUD_BATCH];
    let (mut after, mut on, mut pause) = (0, false, Duration::ZERO);
    loop {
        let wish = if on {
            asked.recv_timeout(pause)
        } else {
            asked.recv().map_err(|_| RecvTimeoutError::Disconnected)
        };
        match wish {
            Ok(wish) => on = wish,
            Err(RecvTimeoutError::Timeout) => {}
            Err(RecvTimeoutError::Disconnected) => return,
        }
        pause = Duration::from_millis(100);
        if !on {
            continue;
        }
        let Some(taken) = run.cloud(after, &mut rows) else {
            return;
        };
        if taken.next != after {
            let anew = taken.next - taken.count as u64 != after;
            after = taken.next;
            if tell.send((anew, rows[..taken.count].to_vec())).is_err() {
                return;
            }
            // There may be more.
            pause = Duration::ZERO;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reads_fill_the_chunks_and_a_cloud_begun_anew_drops_them() {
        let (wanted, _asked) = channel();
        let (_tell, news) = sync_channel(1);
        let mut cloud = PointCloud {
            chunks: Vec::new(),
            began: 0,
            wanted,
            news,
            on: Cell::new(false),
        };
        let rows = |n| vec![CloudRow::default(); n];
        cloud.add(true, &rows(CHUNK - 1));
        let began = cloud.began;
        cloud.add(false, &rows(3));
        assert_eq!((cloud.chunks.len(), cloud.len()), (2, CHUNK + 2));
        cloud.add(true, &rows(5));
        assert_eq!((cloud.chunks.len(), cloud.len()), (1, 5));
        assert_ne!(cloud.began, began);
    }
}
