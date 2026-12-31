// SPDX-License-Identifier: MIT OR Apache-2.0
//! Single-producer, single-consumer ring of timestamped events.
//!
//! The ring header and its slots live in shared memory. `head` is written only
//! by the producer and `tail` only by the consumer; both count events since
//! the ring was created and never wrap in practice (u64). A slot is written
//! before the Release store of `head` that publishes it and read before the
//! Release store of `tail` that frees it; the other side's Acquire load of the
//! counter orders the slot access. Slots are `UnsafeCell` storage reached only
//! through raw pointers by the side that owns them at that moment.
//!
//! A full ring never drops or overwrites anything: `push` hands the event back
//! and the caller decides.

use crate::proto::Value;
use std::cell::UnsafeCell;
use std::fmt;
use std::marker::PhantomData;
use std::sync::atomic::{AtomicU32, AtomicU64, Ordering::*};

/// A byte the guest wrote to a UART transmit register. `value` is the byte,
/// `tick` the AP counter at the write.
pub const UART_TX: u8 = 1;
/// A byte to append to a UART receive FIFO before the next quantum.
pub const UART_RX: u8 = 2;
/// Trace only. A two-wire controller's interrupt acknowledged, port = status, value = data.
pub const TWI_ACK: u8 = 3;
/// A pin or a supply changed: `value` is its point number, `port` the kind of
/// what stands there now, as in [`PointValue`](crate::proto::PointValue), and
/// `data` the `f64` bits of the number.
pub const PIN: u8 = 4;
/// Always sent. First failed service, port = ARISC opcode, value = status.
pub const ARISC_SERVICE: u8 = 5;
/// Always sent. First overflow per queue, port = queue, value = dropped offset.
pub const ARISC_OVERFLOW: u8 = 6;
/// Always sent. Stop the run. Port 0x31/0x32 = AXP restart/off register,
/// value = written byte. Port 0x19/0x58 = ARISC fake off/reboot service,
/// value = 0 for fake off or the reboot mode (0 off, 1 IR wait, 2 reset).
pub const GUEST_POWER: u8 = 7;
/// A read the guest completed from a circuit. `port` is the circuit's place in
/// the wiring and `data` its `len` bytes: the part says what they are.
pub const BUS_READ: u8 = 9;

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Event {
    pub tick: u64,
    pub kind: u8,
    pub port: u8,
    /// Bytes of `data` in use.
    pub len: u8,
    pub _pad: u8,
    pub value: u32,
    pub data: [u8; 8],
}

impl Event {
    /// An event that carries one number.
    pub fn new(tick: u64, kind: u8, port: u8, value: u32) -> Self {
        Self {
            tick,
            kind,
            port,
            value,
            ..Self::default()
        }
    }

    /// Up to eight bytes of a [`BUS_READ`].
    pub fn bus_read(tick: u64, point: u8, bytes: &[u8]) -> Self {
        let mut event = Self::new(tick, BUS_READ, point, 0);
        event.len = bytes.len().min(event.data.len()) as u8;
        event.data[..usize::from(event.len)].copy_from_slice(&bytes[..usize::from(event.len)]);
        event
    }

    /// The bytes of a [`BUS_READ`].
    pub fn bytes(&self) -> &[u8] {
        &self.data[..usize::from(self.len).min(self.data.len())]
    }

    /// A [`PIN`] event. A value of several numbers carries its first.
    pub fn pin(tick: u64, point: u32, value: &Value) -> Self {
        let (kind, number) =
            value.encode(|kind, numbers| (kind, numbers.first().copied().unwrap_or(0.0)));
        let mut event = Self::new(tick, PIN, kind as u8, point);
        event.len = 8;
        event.data = number.to_bits().to_le_bytes();
        event
    }

    /// What a [`PIN`] event says stands at its point.
    pub fn pin_value(&self) -> Option<Value> {
        let number = f64::from_bits(u64::from_le_bytes(self.data));
        Value::decode(self.port.into(), std::iter::once(number))
    }

    pub fn uart_tx(tick: u64, port: u8, byte: u8) -> Self {
        Self::new(tick, UART_TX, port, byte.into())
    }

    pub fn uart_rx(port: u8, byte: u8) -> Self {
        Self::new(0, UART_RX, port, byte.into())
    }
}

/// Shared ring header, followed in memory by `capacity` slots.
#[repr(C, align(64))]
pub struct RingHeader {
    head: AtomicU64,
    _line0: [u64; 7],
    tail: AtomicU64,
    _line1: [u64; 7],
    capacity: AtomicU64,
    producer: AtomicU32,
    consumer: AtomicU32,
    _line2: [u64; 6],
}

pub const HEADER_BYTES: usize = std::mem::size_of::<RingHeader>();
pub const SLOT_BYTES: usize = std::mem::size_of::<Event>();

/// Bytes a ring of `capacity` events occupies.
pub const fn ring_bytes(capacity: u32) -> usize {
    HEADER_BYTES + capacity as usize * SLOT_BYTES
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum RingError {
    /// The capacity is not a power of two, or the memory is too small.
    Shape,
    /// This end of the ring already has an owner.
    Claimed,
    /// The other side published counters that cannot be true.
    Corrupt { head: u64, tail: u64 },
}

impl fmt::Display for RingError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Shape => write!(f, "ring capacity is not a power of two or does not fit"),
            Self::Claimed => write!(f, "ring end already claimed"),
            Self::Corrupt { head, tail } => write!(
                f,
                "ring counters are inconsistent (head {head}, tail {tail})"
            ),
        }
    }
}

impl std::error::Error for RingError {}

/// Where a ring is: its header and its slots. Copying it claims nothing.
#[derive(Clone, Copy)]
pub struct RingPtr {
    header: *const RingHeader,
    slots: *const UnsafeCell<Event>,
    capacity: u64,
}

impl RingPtr {
    /// Format a ring in `bytes` bytes at `base` (zeroed memory, nobody else
    /// using it yet) for `capacity` events.
    ///
    /// # Safety
    /// `base` must be 64-byte aligned, valid for `bytes` bytes and not in use.
    pub unsafe fn format(base: *mut u8, bytes: usize, capacity: u32) -> Result<Self, RingError> {
        if !capacity.is_power_of_two() || ring_bytes(capacity) > bytes || base as usize % 64 != 0 {
            return Err(RingError::Shape);
        }
        let header = base.cast::<RingHeader>();
        // SAFETY: `base` is aligned, holds `ring_bytes(capacity)` bytes and is unused (checked, and
        // the caller's promise).
        unsafe {
            header.write(RingHeader {
                head: AtomicU64::new(0),
                _line0: [0; 7],
                tail: AtomicU64::new(0),
                _line1: [0; 7],
                capacity: AtomicU64::new(capacity.into()),
                producer: AtomicU32::new(0),
                consumer: AtomicU32::new(0),
                _line2: [0; 6],
            });
            Self::attach(base, bytes, capacity)
        }
    }

    /// A ring another process formatted. The declared capacity must match
    /// the one this side expects from the layout.
    ///
    /// # Safety
    /// `base` must be 64-byte aligned and valid for `bytes` bytes for as long
    /// as any endpoint made from the result is used.
    pub unsafe fn attach(base: *mut u8, bytes: usize, capacity: u32) -> Result<Self, RingError> {
        if !capacity.is_power_of_two() || ring_bytes(capacity) > bytes || base as usize % 64 != 0 {
            return Err(RingError::Shape);
        }
        let header = base.cast::<RingHeader>().cast_const();
        // SAFETY: `bytes` covers a header at the aligned `base`; `capacity` is atomic.
        if unsafe { (*header).capacity.load(Acquire) } != u64::from(capacity) {
            return Err(RingError::Shape);
        }
        Ok(Self {
            header,
            // SAFETY: the slots follow the header, inside `bytes` (checked above).
            slots: unsafe { base.add(HEADER_BYTES) }
                .cast::<UnsafeCell<Event>>()
                .cast_const(),
            capacity: capacity.into(),
        })
    }

    fn header(&self) -> &RingHeader {
        // SAFETY: whoever made this `RingPtr` promised the memory stays mapped while it is used.
        unsafe { &*self.header }
    }

    fn slot(&self, index: u64) -> *mut Event {
        // SAFETY: the masked index is below `capacity`, the number of slots.
        unsafe { UnsafeCell::raw_get(self.slots.add((index & (self.capacity - 1)) as usize)) }
    }

    /// Claim the producing end.
    ///
    /// # Safety
    /// The memory must stay mapped for the lifetime `'a` the caller picks.
    pub unsafe fn producer<'a>(self) -> Result<Producer<'a>, RingError> {
        let header = self.header();
        header
            .producer
            .compare_exchange(0, 1, AcqRel, Acquire)
            .map_err(|_| RingError::Claimed)?;
        let head = header.head.load(Acquire);
        let tail = header.tail.load(Acquire);
        Ok(Producer {
            ring: self,
            head,
            tail,
            _life: PhantomData,
        })
    }

    /// Claim the consuming end.
    ///
    /// # Safety
    /// As for [`RingPtr::producer`].
    pub unsafe fn consumer<'a>(self) -> Result<Consumer<'a>, RingError> {
        let header = self.header();
        header
            .consumer
            .compare_exchange(0, 1, AcqRel, Acquire)
            .map_err(|_| RingError::Claimed)?;
        let tail = header.tail.load(Acquire);
        Ok(Consumer {
            ring: self,
            tail,
            head: tail,
            _life: PhantomData,
        })
    }
}

/// Why `push` did not append.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum PushError {
    /// No room: the event is handed back, to be kept and pushed later.
    Full(Event),
    /// The consumer's published position cannot be true.
    Corrupt(RingError),
}

impl fmt::Display for PushError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Full(_) => write!(f, "ring full"),
            Self::Corrupt(e) => e.fmt(f),
        }
    }
}

/// Byte offsets of the counters in a ring header, for tests that play a
/// broken peer.
#[doc(hidden)]
pub const HEAD_OFFSET: usize = std::mem::offset_of!(RingHeader, head);
#[doc(hidden)]
pub const TAIL_OFFSET: usize = std::mem::offset_of!(RingHeader, tail);

/// The producing end. At most one exists per ring.
pub struct Producer<'a> {
    ring: RingPtr,
    /// Our own counter, mirrored in shared memory.
    head: u64,
    /// The consumer's counter as last seen.
    tail: u64,
    _life: PhantomData<&'a RingHeader>,
}

// SAFETY: the endpoint is the only writer of its counter; moving it to another
// thread moves that role with it.
unsafe impl Send for Producer<'_> {}

impl Producer<'_> {
    /// Append an event. A full ring hands the event back; a consumer that
    /// published an impossible position (ahead of what was produced) is
    /// reported, never taken for a full ring, so nobody waits on it for ever.
    pub fn push(&mut self, event: Event) -> Result<(), PushError> {
        if self.head.wrapping_sub(self.tail) >= self.ring.capacity {
            let tail = self.ring.header().tail.load(Acquire);
            let used = self.head.wrapping_sub(tail);
            if used > self.ring.capacity {
                return Err(PushError::Corrupt(RingError::Corrupt {
                    head: self.head,
                    tail,
                }));
            }
            self.tail = tail;
            if used == self.ring.capacity {
                return Err(PushError::Full(event));
            }
        }
        // SAFETY: the slot at `head` is free: the consumer does not read it before the store below.
        unsafe { self.ring.slot(self.head).write(event) };
        self.head = self.head.wrapping_add(1);
        self.ring.header().head.store(self.head, Release);
        Ok(())
    }

    /// Room left, as of the consumer's last published position.
    pub fn free(&mut self) -> usize {
        self.tail = self.ring.header().tail.load(Acquire);
        self.ring
            .capacity
            .saturating_sub(self.head.wrapping_sub(self.tail)) as usize
    }

    /// Events pushed since the ring was created.
    pub fn pushed(&self) -> u64 {
        self.head
    }
}

impl Drop for Producer<'_> {
    fn drop(&mut self) {
        self.ring.header().producer.store(0, Release);
    }
}

/// The consuming end. At most one exists per ring.
pub struct Consumer<'a> {
    ring: RingPtr,
    tail: u64,
    head: u64,
    _life: PhantomData<&'a RingHeader>,
}

// SAFETY: the claim in the header makes this the only consumer, and moving it moves that role.
unsafe impl Send for Consumer<'_> {}

impl Consumer<'_> {
    /// Take the oldest event, if any.
    pub fn pop(&mut self) -> Result<Option<Event>, RingError> {
        if self.tail == self.head {
            let head = self.ring.header().head.load(Acquire);
            let used = head.wrapping_sub(self.tail);
            if used > self.ring.capacity {
                // Keep our last good view, so a later call checks again.
                return Err(RingError::Corrupt {
                    head,
                    tail: self.tail,
                });
            }
            self.head = head;
            if used == 0 {
                return Ok(None);
            }
        }
        // SAFETY: `head` (Acquire) published the slot, and the producer leaves it until `tail`
        // passes; any bits are an `Event`.
        let event = unsafe { self.ring.slot(self.tail).read() };
        self.tail = self.tail.wrapping_add(1);
        self.ring.header().tail.store(self.tail, Release);
        Ok(Some(event))
    }

    /// Take everything published so far, in order.
    pub fn drain(&mut self, mut each: impl FnMut(Event)) -> Result<usize, RingError> {
        let mut count = 0;
        while let Some(event) = self.pop()? {
            each(event);
            count += 1;
        }
        Ok(count)
    }

    /// Events consumed since the ring was created.
    pub fn popped(&self) -> u64 {
        self.tail
    }
}

impl Drop for Consumer<'_> {
    fn drop(&mut self) {
        self.ring.header().consumer.store(0, Release);
    }
}

/// The producing end as its owner lends it: it can push, but the end itself
/// never leaves the owner, so it cannot outlive the owner's mapping.
pub struct Pusher<'a>(pub(crate) &'a mut Producer<'static>);

impl Pusher<'_> {
    pub fn push(&mut self, event: Event) -> Result<(), PushError> {
        self.0.push(event)
    }
}

/// The consuming end as its owner lends it.
pub struct Drainer<'a>(pub(crate) &'a mut Consumer<'static>);

impl Drainer<'_> {
    pub fn drain(&mut self, each: impl FnMut(Event)) -> Result<usize, RingError> {
        self.0.drain(each)
    }
}

/// A ring in this process's own shared memory, for tests and benchmarks.
pub struct OwnedRing {
    /// Keeps the memory `ring` points into mapped.
    _map: crate::shm::Mapping,
    ring: RingPtr,
}

impl OwnedRing {
    pub fn new(capacity: u32) -> Result<Self, RingError> {
        let bytes = ring_bytes(capacity);
        let map = crate::shm::Mapping::anonymous(bytes).map_err(|_| RingError::Shape)?;
        // SAFETY: a new mapping, page aligned, of the size asked, and nobody else has it.
        let ring = unsafe { RingPtr::format(map.as_ptr(), map.len(), capacity)? };
        Ok(Self { _map: map, ring })
    }

    pub fn split(&self) -> Result<(Producer<'_>, Consumer<'_>), RingError> {
        // SAFETY: `_map` keeps the memory mapped, and the ends borrow `self`.
        unsafe { Ok((self.ring.producer()?, self.ring.consumer()?)) }
    }

    #[cfg(test)]
    pub(crate) fn ptr(&self) -> RingPtr {
        self.ring
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn layout_is_fixed() {
        assert_eq!(SLOT_BYTES, 24);
        assert_eq!(HEADER_BYTES, 192);
        assert_eq!(ring_bytes(4), 192 + 96);
    }

    #[test]
    fn a_read_keeps_its_bytes_across_pressure() {
        assert_eq!(std::mem::offset_of!(Event, data), 16);
        let ring = OwnedRing::new(2).unwrap();
        let (mut tx, mut rx) = ring.split().unwrap();
        let first = Event::bus_read(8, 0, &[1, 2, 3, 4, 5, 6, 7]);
        let second = Event::bus_read(9, 1, &[7, 8, 9, 10, 0, 128, 3]);
        tx.push(first).unwrap();
        tx.push(Event::pin(9, 205, &Value::Level(true))).unwrap();
        assert_eq!(tx.push(second), Err(PushError::Full(second)));
        let a = rx.pop().unwrap().unwrap();
        assert_eq!(
            (a.tick, a.kind, a.port, a.bytes()),
            (8, BUS_READ, 0, &[1, 2, 3, 4, 5, 6, 7][..])
        );
        tx.push(second).unwrap();
        assert_eq!(
            rx.pop().unwrap(),
            Some(Event::pin(9, 205, &Value::Level(true)))
        );
        assert_eq!(rx.pop().unwrap(), Some(second));
        assert_eq!(rx.pop().unwrap(), None);
    }

    #[test]
    fn events_keep_their_order_across_wrap_around() {
        let ring = OwnedRing::new(4).unwrap();
        let (mut tx, mut rx) = ring.split().unwrap();
        let mut next = 0u32;
        let mut expect = 0u32;
        for round in 0..50 {
            for _ in 0..(round % 4 + 1) {
                tx.push(Event::uart_tx(next.into(), 2, next as u8)).unwrap();
                next += 1;
            }
            while let Some(event) = rx.pop().unwrap() {
                assert_eq!(event, Event::uart_tx(expect.into(), 2, expect as u8));
                expect += 1;
            }
        }
        assert_eq!(next, expect);
        assert_eq!(tx.pushed(), rx.popped());
    }

    #[test]
    fn a_full_ring_hands_the_event_back_and_loses_nothing() {
        let ring = OwnedRing::new(8).unwrap();
        let (mut tx, mut rx) = ring.split().unwrap();
        for i in 0..8 {
            tx.push(Event::uart_rx(0, i)).unwrap();
        }
        assert_eq!(tx.free(), 0);
        let spare = Event::uart_rx(1, 99);
        assert_eq!(tx.push(spare), Err(PushError::Full(spare)));
        assert_eq!(rx.pop().unwrap(), Some(Event::uart_rx(0, 0)));
        tx.push(spare).unwrap();
        let mut seen = Vec::new();
        rx.drain(|event| seen.push(event.value)).unwrap();
        assert_eq!(seen, [1, 2, 3, 4, 5, 6, 7, 99]);
        assert_eq!(rx.pop().unwrap(), None);
    }

    #[test]
    fn each_end_is_claimed_once_and_released_on_drop() {
        let ring = OwnedRing::new(4).unwrap();
        let (tx, rx) = ring.split().unwrap();
        assert!(matches!(
            // SAFETY: `ring` owns the memory and outlives the result.
            unsafe { ring.ptr().producer() },
            Err(RingError::Claimed)
        ));
        assert!(matches!(
            // SAFETY: `ring` owns the memory and outlives the result.
            unsafe { ring.ptr().consumer() },
            Err(RingError::Claimed)
        ));
        drop((tx, rx));
        let (mut tx, mut rx) = ring.split().unwrap();
        tx.push(Event::default()).unwrap();
        assert_eq!(rx.pop().unwrap(), Some(Event::default()));
    }

    #[test]
    fn a_producer_tells_a_corrupt_tail_from_a_full_ring() {
        let ring = OwnedRing::new(4).unwrap();
        let (mut tx, _rx) = ring.split().unwrap();
        for i in 0..4 {
            tx.push(Event::uart_tx(i, 0, 0)).unwrap();
        }
        assert!(matches!(tx.push(Event::default()), Err(PushError::Full(_))));
        // A consumer that claims one event more than was ever produced.
        ring.ptr().header().tail.store(5, Release);
        assert_eq!(
            tx.push(Event::default()),
            Err(PushError::Corrupt(RingError::Corrupt { head: 4, tail: 5 }))
        );
        assert_eq!((HEAD_OFFSET, TAIL_OFFSET), (0, 64));
    }

    #[test]
    fn a_consumer_detects_impossible_counters() {
        let ring = OwnedRing::new(4).unwrap();
        let (_tx, mut rx) = ring.split().unwrap();
        // Another process scribbles on the producer's counter.
        ring.ptr().header().head.store(1000, Release);
        assert_eq!(
            rx.pop(),
            Err(RingError::Corrupt {
                head: 1000,
                tail: 0
            })
        );
    }

    #[test]
    fn shape_is_checked() {
        assert!(OwnedRing::new(3).is_err());
        let ring = OwnedRing::new(4).unwrap();
        let base = ring._map.as_ptr();
        // SAFETY: `ring` keeps its mapping alive; `attach` checks the shape before it reads.
        assert!(unsafe { RingPtr::attach(base, ring_bytes(4), 8) }.is_err());
        // SAFETY: `ring` keeps its mapping alive; `attach` checks the shape before it reads.
        assert!(unsafe { RingPtr::attach(base, ring_bytes(4) - 1, 4) }.is_err());
        // SAFETY: `ring` keeps its mapping alive; `attach` checks the shape before it reads.
        assert!(unsafe { RingPtr::attach(base, ring_bytes(4), 4) }.is_ok());
    }

    /// Two threads, a small ring, a producer that keeps what does not fit in
    /// its own overflow queue (the worker's policy) and a consumer that is
    /// sometimes slow: every event arrives once, in order.
    #[test]
    fn stress_two_threads_no_loss_no_duplication() {
        const COUNT: u64 = 2_000_000;
        let ring = OwnedRing::new(64).unwrap();
        let (mut tx, mut rx) = ring.split().unwrap();
        let (overflowed, received) = std::thread::scope(|scope| {
            let producer = scope.spawn(move || {
                let mut overflow = std::collections::VecDeque::new();
                let mut overflowed = 0u64;
                for n in 0..COUNT {
                    let event = Event::new(n, UART_TX, (n % 5) as u8, (n * 7) as u32);
                    while let Some(&waiting) = overflow.front() {
                        if tx.push(waiting).is_err() {
                            break;
                        }
                        overflow.pop_front();
                    }
                    if !overflow.is_empty() || tx.push(event).is_err() {
                        overflow.push_back(event);
                        overflowed += 1;
                    }
                }
                while let Some(waiting) = overflow.pop_front() {
                    while tx.push(waiting).is_err() {
                        std::hint::spin_loop();
                    }
                }
                overflowed
            });
            let mut expect = 0u64;
            while expect < COUNT {
                match rx.pop().unwrap() {
                    Some(event) => {
                        assert_eq!(event.tick, expect, "lost or duplicated event");
                        assert_eq!(event.value, (expect * 7) as u32);
                        assert_eq!(event.port, (expect % 5) as u8);
                        expect += 1;
                        if expect % 100_000 == 0 {
                            std::thread::sleep(std::time::Duration::from_millis(1));
                        }
                    }
                    None => std::hint::spin_loop(),
                }
            }
            (producer.join().unwrap(), expect)
        });
        assert_eq!(received, COUNT);
        assert_eq!(rx.pop().unwrap(), None);
        assert!(overflowed > 0, "the test must exercise the full-ring path");
    }
}
