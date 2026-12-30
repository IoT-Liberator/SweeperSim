// SPDX-License-Identifier: Apache-2.0
use super::*;
use std::collections::{BTreeMap, VecDeque};
use std::ffi::c_void;
use sweepersim_firmware::registers::ROLE_AP;
use sweepersim_firmware::registers::VERSION;

#[derive(Default)]
struct Fixture {
    regs: BTreeMap<u32, u32>,
    rx: VecDeque<u8>,
    tx: Vec<u8>,
    fail: bool,
}

/// # Safety
/// `ctx` is a `Fixture` used by no one else and `value` is writable.
unsafe extern "C" fn read(ctx: *mut c_void, addr: u32, width: u32, value: *mut u32) -> i32 {
    // SAFETY: `ctx` is the fixture that made the bus, used by no one else now.
    let f = unsafe { &mut *ctx.cast::<Fixture>() };
    if f.fail || width != 4 {
        return -1;
    }
    let v = match addr {
        USART2 => TXE | if f.rx.is_empty() { 0 } else { RXNE },
        a if a == USART2 + 4 => f.rx.pop_front().unwrap_or_default() as u32,
        _ => *f.regs.get(&addr).unwrap_or(&0),
    };
    // SAFETY: the caller of `read` gives a writable `value`.
    unsafe { value.write(v) };
    0
}

/// # Safety
/// `ctx` is a `Fixture` used by no one else.
unsafe extern "C" fn write(ctx: *mut c_void, addr: u32, width: u32, value: u32) -> i32 {
    // SAFETY: `ctx` is the fixture that made the bus, used by no one else now.
    let f = unsafe { &mut *ctx.cast::<Fixture>() };
    if f.fail || width != 4 {
        return -1;
    }
    if addr == USART2 + 4 {
        f.tx.push(value as u8);
    }
    f.regs.insert(addr, value);
    0
}

impl Fixture {
    fn bus(&mut self) -> RegisterBus {
        RegisterBus {
            version: VERSION,
            size: size_of::<RegisterBus>() as u32,
            profile: S50,
            role: MCU,
            hz: 72_000_000,
            budget: 128,
            ticks: 0,
            context: std::ptr::from_mut(self).cast(),
            read,
            write,
        }
    }

    fn send(&mut self, node: *mut c_void, bytes: &[u8]) {
        self.rx.extend(bytes);
        let mut bus = self.bus();
        for _ in 0..bytes.len() + 8 {
            assert_eq!(
                // SAFETY: `node` is from create and `bus` points to `self`, both live.
                unsafe { sweepersim_register_library_v1_step(node, &bus) },
                READY
            );
            bus.ticks += 128;
        }
    }

    fn pwm(&self) -> (u32, u32) {
        (self.regs[&(TIM3 + 0x40)], self.regs[&(TIM3 + 0x3c)])
    }
}

fn request(v: f32, w: f32) -> Vec<u8> {
    let mut payload = vec![0xd0, 2, 0, 1, 0xc0, 12];
    payload.extend(v.to_le_bytes());
    payload.extend(w.to_le_bytes());
    payload.extend([0; 4]);
    encode(&payload)
}

#[test]
fn rejects_other_profiles_and_bus_errors() {
    assert_eq!(sweepersim_register_library_v1_supports(S50, MCU), 1);
    assert!(sweepersim_register_library_v1_create(S50 + 1, MCU).is_null());
    assert!(sweepersim_register_library_v1_create(S50, ROLE_AP).is_null());
    let node = sweepersim_register_library_v1_create(S50, MCU);
    let mut f = Fixture::default();
    let mut bus = f.bus();
    // SAFETY: `node` is from create and destroyed last; the other pointers are
    // null, which both functions accept, or live locals.
    unsafe {
        assert_eq!(
            sweepersim_register_library_v1_step(node, std::ptr::null()),
            -1
        );
        assert_eq!(
            sweepersim_register_library_v1_step(std::ptr::null_mut(), &bus),
            -1
        );
        bus.size -= 1;
        assert_eq!(sweepersim_register_library_v1_step(node, &bus), -1);
        bus.size += 1;
        bus.version += 1;
        assert_eq!(sweepersim_register_library_v1_step(node, &bus), -1);
        assert!(f.regs.is_empty());
        f.fail = true;
        assert_eq!(sweepersim_register_library_v1_step(node, &f.bus()), -2);
        sweepersim_register_library_v1_destroy(node);
        sweepersim_register_library_v1_destroy(std::ptr::null_mut());
    }
}

#[test]
fn separate_decoders_and_synthetic_uart_reply() {
    let mut a = Fixture::default();
    let mut b = Fixture::default();
    let x = sweepersim_register_library_v1_create(S50, MCU);
    let y = sweepersim_register_library_v1_create(S50, MCU);
    let (begin, end) = sweepersim_s50_serial_link::VERSION_REQUEST.split_at(3);
    a.send(x, begin);
    b.send(y, end);
    assert!(a.tx.is_empty() && b.tx.is_empty());
    a.send(x, end);
    assert_eq!(a.tx, encode(&[0xed, 1, 1]));
    assert_eq!(a.regs[&(USART2 + 12)], 0x200c);
    assert_eq!(a.regs[&(TIM3 + 0x20)], 0x1100);
    assert_eq!(a.pwm(), (0, 0));
    // SAFETY: both are from create, each destroyed once.
    unsafe {
        sweepersim_register_library_v1_destroy(x);
        sweepersim_register_library_v1_destroy(y)
    }
}

#[test]
fn signed_outputs_bad_crc_and_idle_interlock() {
    let mut f = Fixture::default();
    let node = sweepersim_register_library_v1_create(S50, MCU);
    let start = request(1., 0.);
    let mut invalid = start.clone();
    *invalid.last_mut().unwrap() ^= 1;
    f.send(node, &invalid);
    assert_eq!(f.pwm(), (0, 0));
    f.send(node, &start);
    assert_eq!(f.pwm(), (360, 360));
    assert_eq!(f.regs[&(PA + BSRR)], 1 << 11);
    assert_eq!(f.regs[&(PE + BSRR)], (1 << 7) | (1 << 20));
    f.send(node, &request(-1., 0.));
    assert_eq!(f.regs[&(PE + BSRR)], (1 << 23) | (1 << 4));
    f.send(node, &request(0., 1.));
    assert_eq!(f.regs[&(PE + BSRR)], (1 << 23) | (1 << 20));
    f.send(node, &request(0., 0.));
    assert_eq!(f.pwm(), (0, 0));
    f.send(node, &start);
    f.regs.insert(PA + IDR, 1 << 12);
    f.send(node, &start);
    f.regs.insert(PA + IDR, 0);
    f.send(node, &[]);
    assert_eq!(f.pwm(), (0, 0));
    assert_eq!(f.regs[&(PA + BSRR)], 1 << 27);
    f.send(node, &start);
    assert_eq!(f.pwm(), (360, 360));
    f.send(node, &request(f32::NAN, 0.));
    assert_eq!(f.pwm(), (0, 0));
    // SAFETY: from create, destroyed once.
    unsafe { sweepersim_register_library_v1_destroy(node) }
}

#[test]
fn start_and_bumpers_are_reported_once_per_change() {
    let mut f = Fixture::default();
    let node = sweepersim_register_library_v1_create(S50, MCU);
    // Nothing before the key was ever seen released.
    f.send(node, &[]);
    assert!(f.tx.is_empty());
    let panel = |f: &mut Fixture, pins: u32| {
        f.regs.insert(PD + IDR, pins);
        f.tx.clear();
        for _ in 0..3 {
            f.send(node, &[0; 8]);
        }
        f.tx.clone()
    };
    assert!(panel(&mut f, 1 << 7).is_empty());
    assert_eq!(panel(&mut f, 0), encode(&[link::PANEL, 2, 1, 0]));
    assert!(panel(&mut f, 0).is_empty());
    assert_eq!(
        panel(&mut f, (1 << 7) | (1 << 10)),
        encode(&[link::PANEL, 2, 0, 2])
    );
    assert_eq!(
        panel(&mut f, (1 << 7) | (1 << 8)),
        encode(&[link::PANEL, 2, 0, 1])
    );
    // SAFETY: from create, destroyed once.
    unsafe { sweepersim_register_library_v1_destroy(node) }
}
