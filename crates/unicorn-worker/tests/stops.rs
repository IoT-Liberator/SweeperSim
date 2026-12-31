// SPDX-License-Identifier: GPL-2.0-only
//! Where the guest stands after something asks Unicorn to stop. The patched
//! Unicorn looks for that only after a memory access that took its slow path,
//! and each case here must stop where the stock library does.
//! Run like `worker.rs`.

mod common;

use common::{init_with_board, load, movt, movw, quantum, spawn, unicorn_dir, RAM};
use std::ffi::{c_int, c_void};
use std::sync::mpsc;
use std::time::{Duration, Instant};
use sweepersim_worker_link::proto::{op, power, stop, QuantumReply, Regs};
use sweepersim_worker_link::ring::GUEST_POWER;
use sweepersim_worker_link::{Event, Host};

/// The ARISC mailbox: a store here makes it read the message in SRAM.
const DOORBELL: u32 = 0x01c1_7184;
/// The message's offset in SRAM, and where the guest writes it.
const MESSAGE: u32 = 0x13000;
const FRAME: u32 = 0x40000 + MESSAGE;
/// RAM away from the code, so that stores to it take the fast path.
const DATA: u32 = RAM + 0x1_0000;

const HANG: u32 = 0xEAFF_FFFE; // b .

fn set(code: &mut Vec<u32>, register: u32, value: u32) {
    code.extend([movw(register, value), movt(register, value >> 16)]);
}

/// Release the ARISC and lay out its power-off message, then leave the
/// doorbell in r1, what to store there in r0 and r4..r7 ready: r6 points to
/// RAM whose translation is cached.
fn prologue() -> Vec<u32> {
    let mut code = Vec::new();
    for (address, value) in [
        (0x01f0_1c00, 1),
        (FRAME, 0x0081_0102),
        (FRAME + 20, 0x10001),
        (FRAME + 24, 0x2d),
        (FRAME + 28, 0x32),
        (FRAME + 32, 0xc3),
    ] {
        set(&mut code, 1, address);
        set(&mut code, 0, value);
        code.push(0xe581_0000); // str r0, [r1]
    }
    set(&mut code, 0, MESSAGE);
    set(&mut code, 1, DOORBELL);
    set(&mut code, 4, 0);
    set(&mut code, 5, 0);
    set(&mut code, 6, DATA);
    set(&mut code, 7, 0);
    code.push(0xe586_4000); // str r4, [r6]
    code
}

fn address(index: usize) -> u32 {
    RAM + 4 * index as u32
}

fn run(code: &[u32], patch: impl FnOnce(&mut Host)) -> (Host, QuantumReply, Vec<Event>, Regs) {
    let mut host = spawn(64);
    load(&mut host, code);
    patch(&mut host);
    init_with_board(&mut host, 1, 1_600_000, "pmic axp22x");
    let (reply, events, _) = quantum(&mut host);
    let regs = host.call_empty(op::READ_REGS).unwrap().get();
    (host, reply, events, regs)
}

fn powered_off(events: &[Event]) -> usize {
    events
        .iter()
        .filter(|e| e.kind == GUEST_POWER && e.port == power::OFF)
        .count()
}

fn data(host: &Host) -> u32 {
    let at = (DATA - RAM) as usize;
    u32::from_le_bytes(host.ram()[at..at + 4].try_into().unwrap())
}

#[test]
#[ignore = "needs SWEEPERSIM_UNICORN_DIR with the patched Unicorn and its shims"]
fn a_stop_from_a_device_write_leaves_the_pc_on_the_store() {
    let mut code = prologue();
    let store = code.len();
    code.extend([
        0xe581_0000, // str r0, [r1]
        0xe284_4001, // add r4, r4, #1
        0xe586_4000, // str r4, [r6]
        HANG,
    ]);
    let (host, reply, events, regs) = run(&code, |_| {});
    assert_eq!((reply.stop, powered_off(&events)), (stop::REQUESTED, 1));
    assert_eq!((regs.pc, regs.r[4], data(&host)), (address(store), 0, 0));
}

#[test]
#[ignore = "needs SWEEPERSIM_UNICORN_DIR with the patched Unicorn and its shims"]
fn a_stm_stops_on_itself_when_a_later_word_reaches_the_device() {
    let mut code = prologue();
    set(&mut code, 2, MESSAGE);
    code.push(0xe241_1004); // sub r1, r1, #4
    let store = code.len();
    code.extend([
        0xe881_0005, // stm r1, {r0, r2}
        0xe284_4001, // add r4, r4, #1
        HANG,
    ]);
    let (_host, reply, events, regs) = run(&code, |_| {});
    assert_eq!((reply.stop, powered_off(&events)), (stop::REQUESTED, 1));
    assert_eq!((regs.pc, regs.r[4]), (address(store), 0));
}

#[test]
#[ignore = "needs SWEEPERSIM_UNICORN_DIR with the patched Unicorn and its shims"]
fn a_stop_inside_an_it_block_waits_for_the_next_access_after_it() {
    let mut code = prologue();
    let thumb = RAM + 0x1000;
    set(&mut code, 12, thumb | 1);
    code.push(0xe12f_ff1c); // bx r12
    let halves: [u16; 9] = [
        0x2200, // movs r2, #0
        0xbf02, // ittt eq
        0x6008, // streq r0, [r1]
        0x3501, // addeq r5, #1
        0x3501, // addeq r5, #1
        0x3401, // adds r4, #1
        0x6034, // str r4, [r6]    a cached page: nothing but the pending stop
        0x3701, // adds r7, #1
        0xe7fe, // b .
    ];
    let (host, reply, events, regs) = run(&code, |host| {
        for (i, half) in halves.iter().enumerate() {
            host.ram_mut()[0x1000 + 2 * i..][..2].copy_from_slice(&half.to_le_bytes());
        }
    });
    assert_eq!((reply.stop, powered_off(&events)), (stop::REQUESTED, 1));
    assert_eq!(regs.pc, thumb + 2 * 6);
    assert_eq!((regs.r[4], regs.r[5], regs.r[7], data(&host)), (1, 2, 0, 1));
    // Thumb state, and no IT state left over.
    assert_eq!(regs.cpsr & 0x0600_fc20, 0x20);
}

#[test]
#[ignore = "needs SWEEPERSIM_UNICORN_DIR with the patched Unicorn and its shims"]
fn a_store_to_an_unmapped_address_stops_before_its_writeback() {
    let mut code = prologue();
    set(&mut code, 1, 0x0080_0000);
    let store = code.len();
    code.extend([
        0xe481_0004, // str r0, [r1], #4
        0xe284_4001, // add r4, r4, #1
        HANG,
    ]);
    let (_host, reply, _, regs) = run(&code, |_| {});
    let fault = format!("UNMAPPED 20 0x800000 4 {:#x}", address(store));
    assert_eq!(
        (reply.stop, reply.fault()),
        (stop::ENGINE_ERROR, Some(fault))
    );
    assert_eq!(
        (regs.pc, regs.r[1], regs.r[4]),
        (address(store), 0x0080_0000, 0)
    );
}

#[test]
#[ignore = "needs SWEEPERSIM_UNICORN_DIR with the patched Unicorn and its shims"]
fn a_ldm_that_crosses_into_unmapped_memory_keeps_what_it_had_loaded() {
    // The last word of low memory, then nothing.
    const END: u32 = 0x0005_4000;
    let mut code = prologue();
    set(&mut code, 1, END - 4);
    set(&mut code, 0, 0x1234);
    code.push(0xe581_0000); // str r0, [r1]
    set(&mut code, 5, 7);
    let load_multiple = code.len();
    code.extend([
        0xe891_0030, // ldm r1, {r4, r5}
        0xe287_7001, // add r7, r7, #1
        HANG,
    ]);
    let (_host, reply, _, regs) = run(&code, |_| {});
    let fault = format!("UNMAPPED 19 {END:#x} 4 {:#x}", address(load_multiple));
    assert_eq!(reply.fault(), Some(fault));
    assert_eq!(
        (regs.pc, regs.r[1], regs.r[4], regs.r[5], regs.r[7]),
        (address(load_multiple), END - 4, 0x1234, 7, 0)
    );
}

/// ARM guests have no precise self-modification here: the block that is
/// running keeps the code it was translated from. The next entry sees the new.
#[test]
#[ignore = "needs SWEEPERSIM_UNICORN_DIR with the patched Unicorn and its shims"]
fn a_store_over_the_code_ahead_takes_effect_at_the_next_block() {
    let mut code = Vec::new();
    let target = 7;
    set(&mut code, 1, address(target));
    set(&mut code, 0, 0xe3a0_4002); // mov r4, #2
    code.extend([
        0xe3a0_7000, // mov r7, #0
        0xe581_0000, // str r0, [r1]
        0xe320_f000, // nop
        0xe3a0_4001, // target: mov r4, #1
        0xe085_5004, // add r5, r5, r4    1 the first time, then 2
        0xe287_7001, // add r7, r7, #1
        0xe357_0002, // cmp r7, #2
        0x1aff_fffa, // bne target
        HANG,
    ]);
    assert_eq!(code[target], 0xe3a0_4001);
    let (_host, _, _, regs) = run(&code, |_| {});
    assert_eq!((regs.r[4], regs.r[5], regs.r[7]), (2, 3, 2));
}

/// The host never stops the library from another thread, and its own timeout
/// does; either must end a loop that only ever reads and writes memory.
#[test]
#[ignore = "needs SWEEPERSIM_UNICORN_DIR with the patched Unicorn and its shims"]
fn a_stop_from_another_thread_ends_a_loop_of_memory_accesses() {
    type Uc = *mut c_void;
    let path = unicorn_dir().join(if cfg!(windows) {
        "unicorn.dll"
    } else {
        "libunicorn.2.dylib"
    });
    // SAFETY: the Unicorn the worker loads.
    let library = unsafe { libloading::Library::new(path) }.unwrap();
    // SAFETY: the signatures are those of Unicorn 2.1.4, and every pointer
    // passed below outlives its call.
    unsafe {
        let open: libloading::Symbol<unsafe extern "C" fn(c_int, c_int, *mut Uc) -> c_int> =
            library.get(b"uc_open").unwrap();
        let map: libloading::Symbol<unsafe extern "C" fn(Uc, u64, usize, u32) -> c_int> =
            library.get(b"uc_mem_map").unwrap();
        let write: libloading::Symbol<unsafe extern "C" fn(Uc, u64, *const u8, usize) -> c_int> =
            library.get(b"uc_mem_write").unwrap();
        let read: libloading::Symbol<unsafe extern "C" fn(Uc, c_int, *mut u32) -> c_int> =
            library.get(b"uc_reg_read").unwrap();
        let start: libloading::Symbol<unsafe extern "C" fn(Uc, u64, u64, u64, usize) -> c_int> =
            library.get(b"uc_emu_start").unwrap();
        let halt: libloading::Symbol<unsafe extern "C" fn(Uc) -> c_int> =
            library.get(b"uc_emu_stop").unwrap();
        let close: libloading::Symbol<unsafe extern "C" fn(Uc) -> c_int> =
            library.get(b"uc_close").unwrap();

        const BASE: u32 = 0x1000;
        let mut code = Vec::new();
        set(&mut code, 1, BASE + 0x1000);
        code.extend([
            0xe581_0000, // loop: str r0, [r1]
            0xe591_2000, // ldr r2, [r1]
            0xe280_0001, // add r0, r0, #1
            0xeaff_fffb, // b loop
        ]);
        let bytes: Vec<u8> = code.iter().flat_map(|w| w.to_le_bytes()).collect();
        let mut uc = std::ptr::null_mut();
        assert_eq!(open(1, 0, &mut uc), 0);
        assert_eq!(map(uc, BASE.into(), 0x2000, 7), 0);
        assert_eq!(write(uc, BASE.into(), bytes.as_ptr(), bytes.len()), 0);
        // The worker's library counts a budget in generated code: set one that
        // the loop cannot spend.
        let mut left = i64::MAX;
        if let Ok(budget) =
            library.get::<unsafe extern "C" fn(Uc, *mut i64) -> c_int>(b"uc_set_block_budget")
        {
            assert_eq!(budget(uc, &mut left), 0);
        }

        let engine = uc as usize;
        let run = *start;
        let (done, ended) = mpsc::channel();
        let guest = std::thread::spawn(move || {
            let error = run(engine as Uc, BASE.into(), 0xffff_fffc, 0, 0);
            done.send(error).unwrap();
        });
        std::thread::sleep(Duration::from_millis(200));
        let asked = Instant::now();
        assert_eq!(halt(uc), 0);
        // A loop that never looks would run on: fail rather than hang.
        assert_eq!(ended.recv_timeout(Duration::from_secs(10)), Ok(0));
        assert!(asked.elapsed() < Duration::from_secs(1));
        guest.join().unwrap();

        let [mut count, mut seen, mut pc] = [0; 3];
        // UC_ARM_REG_R0, R2 and PC.
        for (register, value) in [(66, &mut count), (68, &mut seen), (11, &mut pc)] {
            assert_eq!(read(uc, register, value), 0);
        }
        assert!(count > 1000, "the loop ran: {count}");
        assert!(count - seen <= 1, "{count} {seen}");
        assert!((BASE + 8..BASE + 24).contains(&pc), "{pc:#x}");
        assert_eq!(close(uc), 0);
    }
}
