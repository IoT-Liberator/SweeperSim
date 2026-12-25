// SPDX-License-Identifier: Apache-2.0
//! Work done off the thread that draws, which takes the finished value.
use std::sync::mpsc::{channel, Receiver, TryRecvError};

/// A value on its way.
pub struct Pending<T>(Receiver<T>);

impl<T: Send + 'static> Pending<T> {
    pub fn run(work: impl FnOnce() -> T + Send + 'static) -> Self {
        let (sender, receiver) = channel();
        std::thread::spawn(move || sender.send(work()));
        Self(receiver)
    }
    /// A value there is already, without a thread.
    pub fn ready(value: T) -> Self {
        let (sender, receiver) = channel();
        // The receiver is here.
        let _ = sender.send(value);
        Self(receiver)
    }
    /// The value, once; `None` while the work goes on.
    ///
    /// # Panics
    /// If the work panicked: there is nothing left to wait for.
    pub fn take(&self) -> Option<T> {
        match self.0.try_recv() {
            Ok(value) => Some(value),
            Err(TryRecvError::Empty) => None,
            Err(TryRecvError::Disconnected) => panic!("background work failed"),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_caller_does_not_wait_for_the_work() {
        let (go, wait) = channel::<()>();
        let pending = Pending::run(move || wait.recv().is_ok());
        assert_eq!(pending.take(), None);
        go.send(()).unwrap();
        let value = std::iter::repeat_with(|| {
            std::thread::sleep(std::time::Duration::from_millis(1));
            pending.take()
        })
        .take(5000)
        .flatten()
        .next();
        assert_eq!(value, Some(true));
    }
}
