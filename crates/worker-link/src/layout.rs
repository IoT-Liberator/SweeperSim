// SPDX-License-Identifier: MIT OR Apache-2.0
//! The segment header, the hardware profile and where everything is.

use crate::proto::Envelope;
use crate::ring::{self, RingPtr};
use crate::wake::{Bell, Channel};
use std::cell::UnsafeCell;
use std::fmt;
use std::mem::{align_of, size_of};
use std::sync::atomic::{AtomicU32, AtomicU64, Ordering::*};

pub const SHM_MAGIC: u64 = 0x494F_544C_4942_0001;
/// A worker refuses a segment of another major version.
pub const ABI_MAJOR: u16 = 2;
/// Raised for additions an older peer can ignore.
pub const ABI_MINOR: u16 = 0;
pub const HEADER_BYTES: u64 = 4096;
/// Guest RAM starts on this boundary inside the segment.
pub const RAM_ALIGN: u64 = 64 * 1024;
const LINE: u64 = 64;

/// `Header::worker_state`.
pub mod state {
    /// The host made the segment; no worker has attached.
    pub const CREATED: u32 = 0;
    /// A worker validated the header and waits for commands.
    pub const READY: u32 = 1;
    /// A worker refused the segment; `startup_error` says why.
    pub const FAILED: u32 = 2;
    /// The worker left after `SHUTDOWN`.
    pub const EXITED: u32 = 3;
}

/// The board a worker emulates: identity, RAM and the MMIO window it serves.
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Profile {
    pub id: u32,
    pub _reserved: u32,
    pub name: [u8; 32],
    pub ram_base: u64,
    pub ram_size: u64,
    pub mmio_base: u64,
    pub mmio_size: u64,
}

/// Allwinner R16 (sun8i): one Cortex-A7 core, 512 MiB.
pub const PROFILE_ALLWINNER_R16: u32 = 1;
/// A virtualised ARM64 board (sweepersim-hypervisor-worker): one core, devices served by exits.
pub const PROFILE_A64_VIRT: u32 = 2;
/// A Rockchip RK3308 on the host's hypervisor (sweepersim-hypervisor-worker).
pub const PROFILE_RK3308: u32 = 3;

pub const R16_RAM_BASE: u32 = 0x4000_0000;
pub const R16_RAM_SIZE: u32 = 512 << 20;

impl Profile {
    pub fn allwinner_r16() -> Self {
        let mut name = [0u8; 32];
        name[..13].copy_from_slice(b"allwinner-r16");
        Self {
            id: PROFILE_ALLWINNER_R16,
            _reserved: 0,
            name,
            ram_base: R16_RAM_BASE.into(),
            ram_size: R16_RAM_SIZE.into(),
            mmio_base: 0x0100_0000,
            mmio_size: 0x0100_0000,
        }
    }

    pub fn a64_virt(ram_size: u64) -> Self {
        let mut name = [0u8; 32];
        name[..8].copy_from_slice(b"a64-virt");
        Self {
            id: PROFILE_A64_VIRT,
            _reserved: 0,
            name,
            ram_base: 0x4000_0000,
            ram_size,
            mmio_base: 0x0800_0000,
            mmio_size: 0x0200_0000,
        }
    }

    pub fn rk3308(ram_size: u64) -> Self {
        let mut name = [0u8; 32];
        name[..6].copy_from_slice(b"rk3308");
        Self {
            id: PROFILE_RK3308,
            _reserved: 0,
            name,
            ram_base: 0,
            ram_size,
            mmio_base: 0xff00_0000,
            mmio_size: 0x0100_0000,
        }
    }

    pub fn name(&self) -> &str {
        let end = self
            .name
            .iter()
            .position(|&b| b == 0)
            .unwrap_or(self.name.len());
        std::str::from_utf8(&self.name[..end]).unwrap_or("?")
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Span {
    pub offset: u64,
    pub size: u64,
}

impl Span {
    fn end(&self) -> Option<u64> {
        self.offset.checked_add(self.size)
    }
}

/// Offsets and sizes of every region, declared in the header.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Layout {
    pub mailbox: Span,
    pub command: Span,
    pub reply: Span,
    pub tx_ring: Span,
    pub rx_ring: Span,
    pub ram: Span,
    /// Events in the worker-to-host ring; a power of two.
    pub tx_capacity: u32,
    /// Events in the host-to-worker ring; a power of two.
    pub rx_capacity: u32,
    pub total_size: u64,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum LayoutError {
    Magic(u64),
    Abi { major: u16, minor: u16 },
    Size { declared: u64, mapped: u64 },
    Region(&'static str),
    Ring(String),
    Session { expected: u64, found: u64 },
    Profile(String),
}

impl fmt::Display for LayoutError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Magic(found) => write!(f, "bad magic {found:#018x}"),
            Self::Abi { major, minor } => {
                write!(f, "ABI {major}.{minor}, expected major {ABI_MAJOR}")
            }
            Self::Size { declared, mapped } => {
                write!(f, "segment declares {declared} bytes, {mapped} mapped")
            }
            Self::Region(name) => write!(f, "region {name} is misplaced"),
            Self::Ring(error) => write!(f, "ring: {error}"),
            Self::Session { expected, found } => {
                write!(f, "session {found:#018x}, expected {expected:#018x}")
            }
            Self::Profile(error) => write!(f, "profile: {error}"),
        }
    }
}

impl std::error::Error for LayoutError {}

fn align_up(value: u64, align: u64) -> Option<u64> {
    value.checked_add(align - 1).map(|v| v & !(align - 1))
}

impl Layout {
    /// Place the regions for a RAM of `ram_size` bytes and rings of the given
    /// capacities (events, powers of two).
    pub fn plan(ram_size: u64, tx_capacity: u32, rx_capacity: u32) -> Result<Self, LayoutError> {
        if !tx_capacity.is_power_of_two() || !rx_capacity.is_power_of_two() {
            return Err(LayoutError::Ring("capacity must be a power of two".into()));
        }
        if ram_size == 0 || ram_size % 4096 != 0 {
            return Err(LayoutError::Region("ram"));
        }
        let mut at = HEADER_BYTES;
        let mut take = |size: u64, align: u64| -> Result<Span, LayoutError> {
            let offset = align_up(at, align).ok_or(LayoutError::Region("overflow"))?;
            at = offset
                .checked_add(size)
                .ok_or(LayoutError::Region("overflow"))?;
            Ok(Span { offset, size })
        };
        let mailbox = take(size_of::<Mailbox>() as u64, LINE)?;
        let command = take(size_of::<Envelope>() as u64, LINE)?;
        let reply = take(size_of::<Envelope>() as u64, LINE)?;
        let tx_ring = take(ring::ring_bytes(tx_capacity) as u64, LINE)?;
        let rx_ring = take(ring::ring_bytes(rx_capacity) as u64, LINE)?;
        let ram = take(ram_size, RAM_ALIGN)?;
        let total_size = align_up(at, RAM_ALIGN).ok_or(LayoutError::Region("overflow"))?;
        let layout = Self {
            mailbox,
            command,
            reply,
            tx_ring,
            rx_ring,
            ram,
            tx_capacity,
            rx_capacity,
            total_size,
        };
        layout.check()?;
        Ok(layout)
    }

    /// Every region inside the segment, aligned, in order, not overlapping.
    pub fn check(&self) -> Result<(), LayoutError> {
        let regions = [
            ("mailbox", self.mailbox, size_of::<Mailbox>() as u64, LINE),
            ("command", self.command, size_of::<Envelope>() as u64, LINE),
            ("reply", self.reply, size_of::<Envelope>() as u64, LINE),
            (
                "tx_ring",
                self.tx_ring,
                ring::ring_bytes(self.tx_capacity) as u64,
                LINE,
            ),
            (
                "rx_ring",
                self.rx_ring,
                ring::ring_bytes(self.rx_capacity) as u64,
                LINE,
            ),
            ("ram", self.ram, 4096, RAM_ALIGN),
        ];
        let mut floor = HEADER_BYTES;
        for (name, span, least, align) in regions {
            let end = span.end().ok_or(LayoutError::Region(name))?;
            if span.offset < floor
                || span.offset % align != 0
                || span.size < least
                || end > self.total_size
            {
                return Err(LayoutError::Region(name));
            }
            floor = end;
        }
        if !self.tx_capacity.is_power_of_two() || !self.rx_capacity.is_power_of_two() {
            return Err(LayoutError::Ring("capacity must be a power of two".into()));
        }
        Ok(())
    }
}

/// The command and reply handshake. Each counter has its own cache line.
#[repr(C, align(64))]
pub struct Mailbox {
    /// The sequence of the latest command; the worker waits on it.
    pub worker_bell: Bell,
    /// Bumped by the worker after every reply and every decision; the host
    /// waits on it.
    pub host_bell: Bell,
    /// The sequence of the latest reply.
    pub reply_seq: AtomicU32,
    _pad0: [u32; 15],
    /// `seq << 32 | kind` of the latest published decision.
    pub decision: AtomicU64,
    _pad1: [u64; 7],
}

/// The first page of the segment. Fields above `worker_pid` are written by
/// the host before the worker exists and never change; the rest are written
/// by the worker once, while it attaches.
#[repr(C, align(64))]
pub struct Header {
    pub magic: u64,
    pub abi_major: u16,
    pub abi_minor: u16,
    pub header_size: u32,
    pub session_id: u64,
    pub host_pid: u32,
    pub _pad0: u32,
    /// Capabilities the host is prepared to use.
    pub host_caps: u64,
    pub profile: Profile,
    pub layout: Layout,
    pub worker_pid: AtomicU32,
    pub worker_state: AtomicU32,
    pub worker_abi_minor: AtomicU32,
    pub _pad1: u32,
    pub worker_caps: AtomicU64,
    /// Why a worker refused the segment: UTF-8, NUL-padded. Written before
    /// `worker_state` becomes `FAILED`.
    pub startup_error: UnsafeCell<[u8; 256]>,
}

const _: () = assert!(size_of::<Header>() as u64 <= HEADER_BYTES);
const _: () = assert!(size_of::<Mailbox>() == 256 && align_of::<Mailbox>() == 64);

/// What the host writes into a fresh segment.
pub struct HeaderInit {
    pub session_id: u64,
    pub host_pid: u32,
    pub host_caps: u64,
    pub profile: Profile,
    pub layout: Layout,
}

/// A validated view of a mapped segment. It does not own the memory.
#[derive(Clone, Copy)]
pub struct Region {
    base: *mut u8,
    len: u64,
    layout: Layout,
}

impl Region {
    /// Write the header and format the rings of a fresh, zeroed segment.
    ///
    /// # Safety
    /// `base` must be page aligned, valid for `len` bytes, zeroed, and not
    /// yet visible to any other process.
    pub unsafe fn initialize(
        base: *mut u8,
        len: usize,
        init: &HeaderInit,
    ) -> Result<Self, LayoutError> {
        init.layout.check()?;
        if init.layout.total_size > len as u64 {
            return Err(LayoutError::Size {
                declared: init.layout.total_size,
                mapped: len as u64,
            });
        }
        if init.profile.ram_size != init.layout.ram.size {
            return Err(LayoutError::Profile(
                "RAM size differs from the layout".into(),
            ));
        }
        // SAFETY: `check` put every region inside `total_size`, which is at most `len`; the caller
        // vouches for `base`.
        unsafe {
            base.cast::<Header>().write(Header {
                magic: SHM_MAGIC,
                abi_major: ABI_MAJOR,
                abi_minor: ABI_MINOR,
                header_size: size_of::<Header>() as u32,
                session_id: init.session_id,
                host_pid: init.host_pid,
                _pad0: 0,
                host_caps: init.host_caps,
                profile: init.profile,
                layout: init.layout,
                worker_pid: AtomicU32::new(0),
                worker_state: AtomicU32::new(state::CREATED),
                worker_abi_minor: AtomicU32::new(0),
                _pad1: 0,
                worker_caps: AtomicU64::new(0),
                startup_error: UnsafeCell::new([0; 256]),
            });
            let layout = init.layout;
            RingPtr::format(
                base.add(layout.tx_ring.offset as usize),
                layout.tx_ring.size as usize,
                layout.tx_capacity,
            )
            .map_err(|e| LayoutError::Ring(e.to_string()))?;
            RingPtr::format(
                base.add(layout.rx_ring.offset as usize),
                layout.rx_ring.size as usize,
                layout.rx_capacity,
            )
            .map_err(|e| LayoutError::Ring(e.to_string()))?;
            Self::open(base, len)
        }
    }

    /// Check the header of a mapped segment and return a view of it.
    ///
    /// # Safety
    /// `base` must be page aligned and valid for `len` bytes while the view
    /// and anything made from it are used.
    pub unsafe fn open(base: *mut u8, len: usize) -> Result<Self, LayoutError> {
        if (len as u64) < HEADER_BYTES || base as usize % 4096 != 0 {
            return Err(LayoutError::Size {
                declared: HEADER_BYTES,
                mapped: len as u64,
            });
        }
        // SAFETY: `base` is page aligned and at least a header long (checked); any bytes are a
        // valid `Header`.
        let header = unsafe { &*base.cast::<Header>() };
        if header.magic != SHM_MAGIC {
            return Err(LayoutError::Magic(header.magic));
        }
        if header.abi_major != ABI_MAJOR {
            return Err(LayoutError::Abi {
                major: header.abi_major,
                minor: header.abi_minor,
            });
        }
        // The header fits its reserved page; the mailbox may start right after.
        if (header.header_size as usize) < size_of::<Header>()
            || u64::from(header.header_size) > HEADER_BYTES
        {
            return Err(LayoutError::Region("header"));
        }
        let layout = header.layout;
        layout.check()?;
        // The system may round the object up to its page size (16 KiB on
        // Apple silicon), never down.
        if layout.total_size > len as u64 || len as u64 - layout.total_size >= RAM_ALIGN {
            return Err(LayoutError::Size {
                declared: layout.total_size,
                mapped: len as u64,
            });
        }
        if header.profile.ram_size != layout.ram.size {
            return Err(LayoutError::Profile(
                "RAM size differs from the layout".into(),
            ));
        }
        let region = Self {
            base,
            len: len as u64,
            layout,
        };
        // The rings must declare the capacities of the layout.
        region.ring_at(layout.tx_ring, layout.tx_capacity)?;
        region.ring_at(layout.rx_ring, layout.rx_capacity)?;
        Ok(region)
    }

    fn at<T>(&self, span: Span) -> *mut T {
        debug_assert!(span.offset + size_of::<T>() as u64 <= self.len);
        // SAFETY: `span` comes from the checked layout, so it starts inside the mapping.
        unsafe { self.base.add(span.offset as usize).cast() }
    }

    fn ring_at(&self, span: Span, capacity: u32) -> Result<RingPtr, LayoutError> {
        // SAFETY: a checked, 64-byte aligned span of `span.size` bytes, mapped as `open`'s caller
        // promised.
        unsafe { RingPtr::attach(self.at(span), span.size as usize, capacity) }
            .map_err(|e| LayoutError::Ring(e.to_string()))
    }

    pub fn header(&self) -> &Header {
        // SAFETY: `open` checked this header, and its caller keeps it mapped.
        unsafe { &*self.base.cast::<Header>() }
    }

    pub fn layout(&self) -> &Layout {
        &self.layout
    }

    pub fn mailbox(&self) -> &Mailbox {
        // SAFETY: the mailbox span is aligned and large enough, and all its fields are atomics or
        // padding.
        unsafe { &*self.at::<Mailbox>(self.layout.mailbox) }
    }

    /// The command envelope. Only the host writes it, and only while no
    /// command is outstanding; only the worker reads it, and only after it
    /// saw the command's sequence.
    pub fn command(&self) -> *mut Envelope {
        self.at(self.layout.command)
    }

    /// The reply envelope, with the converse rules.
    pub fn reply(&self) -> *mut Envelope {
        self.at(self.layout.reply)
    }

    pub fn tx_ring(&self) -> RingPtr {
        self.ring_at(self.layout.tx_ring, self.layout.tx_capacity)
            .expect("checked when opened")
    }

    pub fn rx_ring(&self) -> RingPtr {
        self.ring_at(self.layout.rx_ring, self.layout.rx_capacity)
            .expect("checked when opened")
    }

    /// First byte of guest RAM.
    pub fn ram(&self) -> *mut u8 {
        self.at(self.layout.ram)
    }

    pub fn ram_len(&self) -> usize {
        self.layout.ram.size as usize
    }

    /// The worker's refusal, if it wrote one.
    pub fn startup_error(&self) -> String {
        let header = self.header();
        if header.worker_state.load(Acquire) != state::FAILED {
            return String::new();
        }
        // SAFETY: the worker writes these bytes before its Release store of FAILED, which we saw.
        let bytes = unsafe { std::ptr::read_volatile(header.startup_error.get()) };
        let end = bytes.iter().position(|&b| b == 0).unwrap_or(bytes.len());
        String::from_utf8_lossy(&bytes[..end]).into_owned()
    }

    /// Worker side: say why the segment is refused.
    pub fn refuse(&self, why: &str, channel: &Channel) {
        let header = self.header();
        let mut bytes = [0u8; 256];
        let text = why.as_bytes();
        let n = text.len().min(255);
        bytes[..n].copy_from_slice(&text[..n]);
        // SAFETY: the host reads these bytes only after the store of FAILED below; `attach` refuses
        // once.
        unsafe { std::ptr::write_volatile(header.startup_error.get(), bytes) };
        header.worker_state.store(state::FAILED, Release);
        self.mailbox().host_bell.bump(channel);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::shm::Mapping;

    fn segment(ram: u64, tx: u32, rx: u32) -> (Mapping, Region) {
        let layout = Layout::plan(ram, tx, rx).unwrap();
        let map = Mapping::anonymous(layout.total_size as usize).unwrap();
        let init = HeaderInit {
            session_id: 0x1234,
            host_pid: 1,
            host_caps: 0,
            profile: Profile {
                ram_size: ram,
                ..Profile::allwinner_r16()
            },
            layout,
        };
        // SAFETY: a fresh anonymous mapping of `len` bytes, page aligned and zeroed.
        let region = unsafe { Region::initialize(map.as_ptr(), map.len(), &init) }.unwrap();
        (map, region)
    }

    #[test]
    fn plan_for_the_allwinner_r16_profile() {
        let layout = Layout::plan(512 << 20, 1 << 17, 1 << 14).unwrap();
        assert_eq!(layout.mailbox.offset, 4096);
        assert_eq!(layout.command.offset, 4096 + 256);
        assert_eq!(layout.reply.offset, layout.command.offset + 4096);
        assert_eq!(layout.ram.offset % RAM_ALIGN, 0);
        assert_eq!(layout.ram.size, 512 << 20);
        assert_eq!(layout.total_size % RAM_ALIGN, 0);
        assert!(layout.total_size - layout.ram.size < 4 << 20);
        assert_eq!(size_of::<Envelope>(), 4096);
    }

    #[test]
    fn a_fresh_segment_opens_and_a_damaged_one_does_not() {
        let (map, region) = segment(1 << 20, 64, 64);
        assert_eq!(region.header().profile.name(), "allwinner-r16");
        assert_eq!(region.ram_len(), 1 << 20);
        // SAFETY: `map` is mapped for the whole test.
        let reopened = unsafe { Region::open(map.as_ptr(), map.len()) }.unwrap();
        assert_eq!(reopened.layout(), region.layout());
        assert!(matches!(
            // SAFETY: `map` is mapped for the whole test.
            unsafe { Region::open(map.as_ptr(), map.len() - 4096) },
            Err(LayoutError::Size { .. })
        ));
        // SAFETY: `map` starts with the header just written, and no reference to it is live.
        unsafe {
            let header = map.as_ptr().cast::<Header>();
            (*header).abi_major = ABI_MAJOR + 1;
            assert!(matches!(
                Region::open(map.as_ptr(), map.len()),
                Err(LayoutError::Abi { .. })
            ));
            (*header).abi_major = ABI_MAJOR;
            (*header).header_size = HEADER_BYTES as u32 + 1;
            assert!(matches!(
                Region::open(map.as_ptr(), map.len()),
                Err(LayoutError::Region("header"))
            ));
            (*header).header_size = 8;
            assert!(matches!(
                Region::open(map.as_ptr(), map.len()),
                Err(LayoutError::Region("header"))
            ));
            (*header).header_size = size_of::<Header>() as u32;
            (*header).layout.rx_ring.offset = (*header).layout.tx_ring.offset;
            assert!(matches!(
                Region::open(map.as_ptr(), map.len()),
                Err(LayoutError::Region("rx_ring"))
            ));
            (*header).magic = 0;
            assert!(matches!(
                Region::open(map.as_ptr(), map.len()),
                Err(LayoutError::Magic(0))
            ));
        }
    }

    #[test]
    fn rings_must_declare_the_layout_capacity() {
        let (map, region) = segment(1 << 20, 64, 64);
        // SAFETY: `map` is mapped for the whole test, and nobody else uses it.
        unsafe {
            let header = map.as_ptr().cast::<Header>();
            (*header).layout.tx_capacity = 32;
        }
        // SAFETY: `map` is mapped for the whole test, and nobody else uses it.
        assert!(unsafe { Region::open(map.as_ptr(), map.len()) }.is_err());
        let _ = region;
    }

    #[test]
    fn refusal_text_reaches_the_host() {
        let (_map, region) = segment(1 << 20, 64, 64);
        assert_eq!(region.startup_error(), "");
        region.refuse("unsupported profile 9", &Channel::Address);
        assert_eq!(region.header().worker_state.load(Acquire), state::FAILED);
        assert_eq!(region.startup_error(), "unsupported profile 9");
    }
}
