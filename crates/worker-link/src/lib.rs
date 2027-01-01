// SPDX-License-Identifier: MIT OR Apache-2.0
//! Shared memory between the simulator host and an emulator worker process.
//!
//! The host creates one shared-memory object per worker. It holds a header
//! that declares the ABI version, the hardware profile and the layout, a
//! mailbox for one command and its reply, two single-producer rings of
//! timestamped events and the guest RAM.
//!
//! Everything here is `MIT OR Apache-2.0`, so both the Apache-2.0 host and the
//! GPL-2.0-only worker may link it.

pub mod circuit;
pub mod endpoint;
pub mod layout;
pub mod lifetime;
pub mod priority;
pub mod proto;
pub mod ring;
pub mod serve;
#[cfg_attr(windows, path = "windows_shm.rs")]
pub mod shm;
pub mod speed;
pub mod wake;

pub use endpoint::{Host, IpcError, RamWords, SpawnOptions, Worker};
pub use layout::{Header, Layout, Profile, Region};
pub use proto::{Envelope, Payload};
pub use ring::{Consumer, Drainer, Event, Producer, PushError, Pusher};
pub use wake::Bell;
