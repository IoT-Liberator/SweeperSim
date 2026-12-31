// SPDX-License-Identifier: GPL-2.0-only
//! The real worker with real Unicorn, on small hand-assembled ARM programs
//! instead of the OEM image. Needs the patched Unicorn and its three shims:
//! `SWEEPERSIM_UNICORN_DIR=.work/unicorn/macos cargo test -p sweepersim-unicorn-worker -- --ignored`.

use std::path::PathBuf;
use sweepersim_worker_link::endpoint::SpawnOptions;
use sweepersim_worker_link::proto::{
    op, path, status, stop, BoardStatus, BoardText, DrainReply, QuantumReply, QuantumRequest, Regs,
};
use sweepersim_worker_link::{Event, Host, IpcError, Profile};

const RAM: u32 = 0x4000_0000;

fn unicorn_dir() -> PathBuf {
    PathBuf::from(
        std::env::var_os("SWEEPERSIM_UNICORN_DIR")
            .expect("set SWEEPERSIM_UNICORN_DIR to the patched Unicorn and shims"),
    )
}

fn spawn(capacity: u32) -> Host {
    let dir = unicorn_dir();
    let mut opts = SpawnOptions::new(
        env!("CARGO_BIN_EXE_sweepersim-unicorn-worker").into(),
        Profile::allwinner_r16(),
    );
    opts.required_caps = sweepersim_worker_link::proto::caps::BOARD;
    opts.tx_capacity = capacity;
    opts.rx_capacity = capacity;
    opts.args = vec![
        "--unicorn-library".into(),
        dir.join(if cfg!(windows) {
            "unicorn.dll"
        } else {
            "libunicorn.2.dylib"
        })
        .into(),
        "--shim-dir".into(),
        dir.into(),
    ];
    Host::spawn(&opts).expect("worker starts")
}

fn load(host: &mut Host, words: &[u32]) {
    let bytes: Vec<u8> = words.iter().flat_map(|w| w.to_le_bytes()).collect();
    host.ram_mut()[..bytes.len()].copy_from_slice(&bytes);
}

fn init(host: &mut Host, generation: u32) -> BoardStatus {
    init_with_budget(host, generation, 0)
}

fn init_with_budget(host: &mut Host, generation: u32, slice_budget: u64) -> BoardStatus {
    init_with_board(host, generation, slice_budget, "")
}

fn init_with_board(
    host: &mut Host,
    generation: u32,
    slice_budget: u64,
    board: &str,
) -> BoardStatus {
    host.set_generation(generation);
    let budget = format!("budget {slice_budget}\n");
    let reply = host
        .call(op::INIT, &board_text(0, &format!("{budget}{board}")))
        .unwrap();
    assert_eq!(reply.status, status::OK, "{}", reply.text());
    reply.get()
}

/// Enter at the start of RAM in supervisor mode with `r2`, then `rest`.
fn board_text(r2: u32, rest: &str) -> BoardText {
    let mut text = BoardText::default();
    assert!(text.set(&format!("entry {RAM:#x} 0 {r2:#x} 0x1d3\n{rest}")));
    text
}

/// Hand bytes over as the host does: what the ring cannot hold goes first
/// with DELIVER.
fn queue(host: &mut Host, port: u8, bytes: &[u8]) -> usize {
    let mut delivers = 0;
    for &byte in bytes {
        while host.rx().push(Event::uart_rx(port, byte)).is_err() {
            assert_eq!(host.call_empty(op::DELIVER).unwrap().status, status::OK);
            delivers += 1;
        }
    }
    delivers
}

/// One quantum, then everything the guest sent, draining the worker's
/// overflow as the host does.
fn quantum(host: &mut Host) -> (QuantumReply, Vec<Event>, usize) {
    let request = QuantumRequest {
        step: 12_000,
        wake_limit: u64::MAX,
        ..QuantumRequest::default()
    };
    let reply = host.call(op::RUN_QUANTUM, &request).unwrap();
    assert_eq!(reply.status, status::OK, "{}", reply.text());
    let reply: QuantumReply = reply.get();
    let (mut sent, mut drains) = (Vec::new(), 0);
    let mut waiting = reply.status.tx_overflow;
    loop {
        host.tx().drain(|event| sent.push(event)).unwrap();
        if waiting == 0 {
            break;
        }
        drains += 1;
        waiting = host
            .call_empty(op::DRAIN)
            .unwrap()
            .get::<DrainReply>()
            .waiting;
    }
    (reply, sent, drains)
}

// ARM encodings used below.
const UART0_LO: u32 = 0xE308_1000; // movw r1, #0x8000
const UART0_HI: u32 = 0xE340_11C2; // movt r1, #0x01c2: r1 = UART0
const HANG: u32 = 0xEAFF_FFFE; // b .

#[test]
#[ignore = "needs SWEEPERSIM_UNICORN_DIR with the patched Unicorn and its shims"]
fn a_slice_transmits_in_order_through_a_full_ring() {
    let mut host = spawn(64);
    load(
        &mut host,
        &[
            UART0_LO,
            UART0_HI,
            0xE300_33E8, // movw r3, #1000
            0xE3A0_0000, // mov r0, #0
            0xE581_0000, // loop: str r0, [r1]
            0xE280_0001, // add r0, r0, #1
            0xE253_3001, // subs r3, r3, #1
            0x1AFF_FFFB, // bne loop
            HANG,
        ],
    );
    let status = init(&mut host, 1);
    assert_eq!((status.pc, status.ticks), (RAM.into(), 0));

    let (reply, sent, drains) = quantum(&mut host);
    assert_eq!((reply.path, reply.stop), (path::SLICE, stop::BUDGET));
    assert!(reply.consumed >= 400_000, "{}", reply.consumed);
    assert_eq!(reply.status.ticks, 12_000);
    assert_eq!(reply.status.counters.uart_tx[0], 1000);
    assert_eq!(reply.status.tx_overflow, 1000 - 64);
    assert!(
        drains >= 1000 / 64 - 1,
        "the overflow path ran ({drains} drains)"
    );
    assert_eq!(sent.len(), 1000, "nothing lost or duplicated");
    for (n, event) in sent.iter().enumerate() {
        assert_eq!((event.port, event.value), (0, (n % 256) as u32));
    }

    let regs: Regs = host.call_empty(op::READ_REGS).unwrap().get();
    assert_eq!(
        (regs.r[0], regs.r[1], regs.r[3], regs.pc),
        (1000, 0x01c2_8000, 0, RAM + 0x20)
    );
    assert_eq!(regs.timer_value, 12_000);

    // Reserved and unknown opcodes are answered, never fatal.
    assert_eq!(host.call_empty(0x0103).unwrap().status, status::UNSUPPORTED); // reserved for debugging
    assert_eq!(
        host.call_empty(0x0dead).unwrap().status,
        status::UNSUPPORTED
    );
    assert_eq!(
        host.shutdown().unwrap(),
        std::process::ExitStatus::default().to_string()
    );
}

#[test]
#[ignore = "needs SWEEPERSIM_UNICORN_DIR with the patched Unicorn and its shims"]
fn received_bytes_reach_the_guest_and_a_new_generation_starts_clean() {
    let mut host = spawn(64);
    load(&mut host, &[HANG]);
    init(&mut host, 1);
    quantum(&mut host);

    // Generation 2: an echo loop on UART0.
    load(
        &mut host,
        &[
            UART0_LO,
            UART0_HI,
            0xE591_2014, // loop: ldr r2, [r1, #0x14]   (LSR)
            0xE312_0001, // tst r2, #1
            0x0AFF_FFFC, // beq loop
            0xE591_0000, // ldr r0, [r1]            (RBR)
            0xE581_0000, // str r0, [r1]            (THR)
            0xEAFF_FFF9, // b loop
        ],
    );
    let status = init(&mut host, 2);
    assert_eq!(
        (status.ticks, status.counters.uart_tx[0]),
        (0, 0),
        "a new generation starts from scratch"
    );
    // A command of the old generation is refused.
    host.set_generation(1);
    assert_eq!(
        host.call_empty(op::READ_REGS).unwrap().status,
        status::STALE_GENERATION
    );
    host.set_generation(2);

    let text: Vec<u8> = (0..200u32).map(|n| b'a' + (n % 26) as u8).collect();
    let delivers = queue(&mut host, 0, &text);
    assert!(
        delivers >= 2,
        "the receive ring filled ({delivers} delivers)"
    );
    let (_, sent, _) = quantum(&mut host);
    let echoed: Vec<u8> = sent.iter().map(|event| event.value as u8).collect();
    assert_eq!(echoed, text);
    host.shutdown().unwrap();
}

#[test]
#[ignore = "needs SWEEPERSIM_UNICORN_DIR with the patched Unicorn and its shims"]
fn a_byte_stored_in_the_interrupt_controller_leaves_its_neighbours() {
    let mut host = spawn(64);
    load(
        &mut host,
        &[
            0xE301_1420, // movw r1, #0x1420
            0xE340_11C8, // movt r1, #0x01c8: r1 = priorities of interrupts 32..36
            0xE304_2040, // movw r2, #0x4040
            0xE344_2040, // movt r2, #0x4040
            0xE581_2000, // str r2, [r1]
            0xE581_2004, // str r2, [r1, #4]
            0xE3A0_3080, // mov r3, #0x80
            0xE5C1_3001, // strb r3, [r1, #1]
            0xE591_4000, // ldr r4, [r1]
            0xE591_5004, // ldr r5, [r1, #4]
            HANG,
        ],
    );
    init(&mut host, 1);
    quantum(&mut host);
    let regs: Regs = host.call_empty(op::READ_REGS).unwrap().get();
    assert_eq!([regs.r[4], regs.r[5]], [0x4040_8040, 0x4040_4040]);
}

#[test]
#[ignore = "needs SWEEPERSIM_UNICORN_DIR with the patched Unicorn and its shims"]
fn a_guest_fault_is_reported_with_its_address_and_registers() {
    let mut host = spawn(1 << 10);
    load(
        &mut host,
        &[
            0xE3A0_1601, // mov r1, #0x100000 (neither RAM nor MMIO)
            0xE591_0000, // ldr r0, [r1]
            HANG,
        ],
    );
    init(&mut host, 1);
    let (reply, _, _) = quantum(&mut host);
    eprintln!(
        "FAULT {:?} / {:?} pc={:#x}",
        reply.fault(),
        reply.run_error(),
        reply.status.pc
    );
    assert_eq!(reply.stop, stop::ENGINE_ERROR);
    // Access 19 is UC_MEM_READ_UNMAPPED.
    assert!(
        reply
            .fault()
            .unwrap()
            .starts_with("UNMAPPED 19 0x100000 4 0x4000000"),
        "{:?}",
        reply.fault()
    );
    assert!(
        reply.run_error().unwrap().starts_with("uc_emu_start: "),
        "{:?}",
        reply.run_error()
    );
}

#[test]
#[ignore = "needs SWEEPERSIM_UNICORN_DIR with the patched Unicorn and its shims"]
fn a_wrong_library_path_is_an_engine_error_not_a_crash() {
    let mut opts = SpawnOptions::new(
        env!("CARGO_BIN_EXE_sweepersim-unicorn-worker").into(),
        Profile::allwinner_r16(),
    );
    opts.args = vec![
        "--unicorn-library".into(),
        "/nonexistent/libunicorn.2.dylib".into(),
        "--shim-dir".into(),
        "/nonexistent".into(),
    ];
    let mut host = Host::spawn(&opts).unwrap();
    host.set_generation(1);
    let reply = host.call(op::INIT, &BoardText::default()).unwrap();
    assert_eq!(reply.status, status::ENGINE_ERROR);
    assert!(
        reply.text().contains("/nonexistent/libunicorn.2.dylib"),
        "{}",
        reply.text()
    );
    assert_eq!(
        host.call_empty(op::RUN_QUANTUM).unwrap().status,
        status::NOT_INITIALIZED
    );
}

/// Refused at attach, so no Unicorn is needed: a header with the R16 id but
/// other geometry, which INIT would have mapped over address zero.
#[test]
fn a_profile_with_the_allwinner_r16_id_but_other_geometry_is_refused_before_ready() {
    let bad_ram = Profile {
        ram_base: 0,
        ..Profile::allwinner_r16()
    };
    let bad_mmio = Profile {
        mmio_size: 0x1000,
        ..Profile::allwinner_r16()
    };
    for (profile, what) in [(bad_ram, "RAM 0x0+"), (bad_mmio, "MMIO 0x1000000+0x1000")] {
        let mut opts = SpawnOptions::new(
            env!("CARGO_BIN_EXE_sweepersim-unicorn-worker").into(),
            profile,
        );
        opts.args = vec![
            "--unicorn-library".into(),
            "/unused".into(),
            "--shim-dir".into(),
            "/unused".into(),
        ];
        match Host::spawn(&opts) {
            Err(IpcError::Refused(why)) => {
                assert!(why.contains("geometry") && why.contains(what), "{why}")
            }
            Err(other) => panic!("{other}"),
            Ok(_) => panic!("the worker became READY with {what}"),
        }
    }
}

#[test]
#[ignore = "needs SWEEPERSIM_UNICORN_DIR with the patched Unicorn and its shims"]
fn a_slice_spends_the_code_budget_the_host_set() {
    let mut host = spawn(1 << 10);
    load(&mut host, &[HANG]);
    // The default, then four times it: the same 12,000 ticks buy four times
    // the code; the clock does not move with the budget.
    for (generation, budget, expect) in [(1, 0u64, 400_000u64), (2, 1_600_000, 1_600_000)] {
        init_with_budget(&mut host, generation, budget);
        let (reply, _, _) = quantum(&mut host);
        assert_eq!(
            (reply.path, reply.stop, reply.status.ticks),
            (path::SLICE, stop::BUDGET, 12_000)
        );
        assert!(
            reply.consumed >= expect && reply.consumed < expect + 64,
            "{} for a budget of {expect}",
            reply.consumed
        );
    }
    // Above 64 times the default is refused at INIT.
    host.set_generation(3);
    let init = board_text(0, "budget 25600001");
    let reply = host.call(op::INIT, &init).unwrap();
    assert_eq!(reply.status, status::ENGINE_ERROR);
    assert!(reply.text().contains("slice budget"), "{}", reply.text());
}

#[test]
#[ignore = "needs SWEEPERSIM_UNICORN_DIR with the patched Unicorn and its shims"]
fn pg13_edges_and_uart2_keep_order_across_a_full_ring() {
    // All writes have the same emulated timer value. The final GPIO level
    // alone cannot distinguish this sequence from a single rising edge.
    let mut host = spawn(2);
    load(
        &mut host,
        &[
            0xE300_18E8,
            0xE340_11C2, // r1 = PG_DATA
            0xE308_2800,
            0xE340_21C2, // r2 = UART2
            0xE302_0000,
            0xE581_0000, // high latch while PG13 is still an input
            0xE3A0_0601,
            0xE501_000C, // PG_CFG1 selects output for PG13
            0xE3A0_3055,
            0xE582_3000, // first UART2 byte
            0xE3A0_0000,
            0xE581_0000, // PG13 low
            0xE581_0000, // unchanged, no edge
            0xE3A0_3066,
            0xE582_3000, // second UART2 byte
            0xE302_0000,
            0xE581_0000, // PG13 high
            HANG,
        ],
    );
    init(&mut host, 1);
    let (reply, events, drains) = quantum(&mut host);
    assert_eq!(reply.status.counters.uart_tx[2], 2);
    let pg13 = sweepersim_chip_allwinner_r16::point("PG13").unwrap();
    let edge = |high| {
        Event::pin(
            12_000,
            pg13,
            &sweepersim_worker_link::proto::Value::Level(high),
        )
    };
    let byte = |byte| Event::uart_tx(12_000, 2, byte);
    // Configured as an output while its latch is high: that is the first edge.
    assert_eq!(
        events,
        [edge(true), byte(0x55), edge(false), byte(0x66), edge(true)]
    );
    assert!(drains > 0);
    host.shutdown().unwrap();
}

/// The S50 kernel's millisecond timer (TMR1, GIC 51) wakes the reader of the
/// MCU port. The guest starts it as that kernel does and polls the GIC.
#[test]
#[ignore = "needs SWEEPERSIM_UNICORN_DIR with the patched Unicorn and its shims"]
fn soc_millisecond_timer_reaches_the_guest_as_interrupt_51() {
    const GIC: u32 = 0x01c8_1000;
    const TMR: u32 = 0x01c2_0c00;
    let mut guest = Vec::new();
    for (addr, word) in [
        (GIC, 1),
        (GIC + 0x1000, 1),
        (GIC + 0x104, 1 << 19),
        (TMR + 0x24, 1500),
        (TMR + 0x20, 0x46),
        (TMR + 0x20, 0x47),
        (TMR, 2),
    ] {
        for (reg, value) in [(1, addr), (0, word)] {
            for (opcode, half) in [(0xe300_0000u32, value & 0xffff), (0xe340_0000, value >> 16)] {
                guest.push(opcode | ((half & 0xf000) << 4) | (reg << 12) | (half & 0xfff));
            }
        }
        guest.push(0xe581_0000); // str r0,[r1]
    }
    guest.extend([
        0xE302_100C,
        0xE340_11C8, // r1 = GICC_IAR
        0xE591_4000, // ldr r4,[r1]
        0xE354_0033, // cmp r4,#51
        0x1AFF_FFFC, // bne back to the ldr
        HANG,
    ]);
    let mut host = spawn(64);
    load(&mut host, &guest);
    init(&mut host, 1);
    let iar = |host: &mut Host| {
        let reply = host.call_empty(op::READ_REGS).unwrap();
        reply.get::<Regs>().r[4]
    };
    quantum(&mut host);
    assert_ne!(iar(&mut host), 51, "fired before its millisecond");
    for _ in 0..4 {
        quantum(&mut host);
    }
    assert_eq!(iar(&mut host), 51);
    host.shutdown().unwrap();
}

/// Synthetic ARM guest. R0 and R1 are scratch. Leave readbacks in R2..R8
/// for READ_REGS, independent of the worker's event reporting.
#[test]
#[ignore = "needs SWEEPERSIM_UNICORN_DIR with the patched Unicorn and its shims"]
fn sram_arisc_powers_a_compass_and_the_guest_reads_its_sample() {
    use sweepersim_chip_allwinner_r16::SUPPLY_POINTS;
    use sweepersim_worker_link::proto::Value;
    use sweepersim_worker_link::proto::{
        caps, power, Payload, PointValue, ShortValue, Text, TRACE_BUS,
    };
    let field = |point, field: [f64; 3]| ShortValue::new(point, &Value::Numbers(field.to_vec()));
    use sweepersim_worker_link::ring::{ARISC_OVERFLOW, ARISC_SERVICE, GUEST_POWER, PIN, TWI_ACK};

    const BOX: u32 = 0x01c1_7000;
    const OFFSET: u32 = 0x13000;
    const FRAME: u32 = 0x40000 + OFFSET;
    const GIC: u32 = 0x01c8_1000;
    const DATA: u32 = 0x01c2_b008;
    const CTL: u32 = DATA + 4;
    const STATUS: u32 = DATA + 8;

    fn imm(code: &mut Vec<u32>, reg: u32, word: u32) {
        for (opcode, half) in [(0xe300_0000, word & 0xffff), (0xe340_0000, word >> 16)] {
            // MOVW / MOVT each encode a split 16-bit immediate.
            code.push(opcode | ((half & 0xf000) << 4) | (reg << 12) | (half & 0xfff));
        }
    }
    fn put(code: &mut Vec<u32>, addr: u32, word: u32) {
        imm(code, 1, addr);
        imm(code, 0, word);
        code.push(0xe581_0000); // str r0,[r1]
    }
    fn get(code: &mut Vec<u32>, addr: u32, reg: u32) {
        imm(code, 1, addr);
        code.push(0xe591_0000 | (reg << 12)); // ldr reg,[r1]
    }
    fn wait(code: &mut Vec<u32>, offset: u32) {
        imm(code, 1, RAM + offset);
        code.extend([0xe591_0000, 0xe350_0000, 0x0aff_fffc]); // ldr, cmp #0, beq ldr
    }
    fn service(code: &mut Vec<u32>, opcode: u32, args: &[u32]) {
        put(code, FRAME, (opcode << 16) | 0x0102);
        for (i, &v) in args.iter().enumerate() {
            put(code, FRAME + 20 + i as u32 * 4, v);
        }
        put(code, BOX + 0x184, OFFSET);
        get(code, BOX + 0x180, 4);
        get(code, FRAME, 5);
        put(code, BOX + 0x70, 1);
    }
    fn twi(code: &mut Vec<u32>, control: u32) {
        put(code, CTL, control);
        get(code, GIC + 0x100c, 12); // IAR, causing a TWI_ACK in the trace
        put(code, GIC + 0x1010, 39); // EOI
    }

    let mut guest = Vec::new();
    let g = &mut guest;
    put(g, 0x01f0_1c00, 1); // release ARISC reset
    get(g, BOX + 0x188, 2);
    get(g, FRAME + 20, 3);
    put(g, BOX + 0x70, 0x10);
    put(g, BOX + 0x18c, OFFSET);
    // RSB byte write to the PMIC's DLDO3 selector and enable bank.
    service(g, 0x81, &[0x10002, 0x2d, 0x1217, 26, 0x38]);
    put(g, GIC, 1);
    put(g, GIC + 0x1000, 1);
    put(g, GIC + 0x104, 1 << 7);
    twi(g, 0xe0); // START
    for byte in [0x58, 9, 0xdd] {
        // 0x2c W, control, continuous 200 Hz, range 1
        put(g, DATA, byte);
        twi(g, 0xc8);
    }
    put(g, CTL, 0xd8); // STOP
    wait(g, 0x1000); // host advances the counter to the first conversion
    twi(g, 0xe0);
    for byte in [0x58, 0] {
        // pointer to X LSB
        put(g, DATA, byte);
        twi(g, 0xc8);
    }
    twi(g, 0xe8); // repeated START
    put(g, DATA, 0x59); // 0x2c R
    twi(g, 0xc8);
    twi(g, 0xcc); // ACK low byte
    get(g, DATA, 7);
    twi(g, 0xc8); // NACK high byte
    get(g, STATUS, 6);
    get(g, DATA, 8);
    put(g, CTL, 0xd8);
    wait(g, 0x1004);
    service(g, 0x53, &[]);
    service(g, 0x53, &[]);
    // Leave ten loopback completions undrained in the eight-slot FIFO.
    for i in 0..10 {
        put(g, FRAME + i * 64, 0x0061_0102);
        put(g, BOX + 0x184, OFFSET + i * 64);
    }
    for _ in 0..8 {
        get(g, BOX + 0x180, 4);
    }
    put(g, BOX + 0x70, 1);
    service(g, 0x81, &[0x10001, 0x2d, 0x32, 0xc3]); // guest power-off
    g.push(HANG);

    let mut host = spawn(64);
    assert_eq!(host.worker_caps() & caps::BOARD, caps::BOARD);
    load(&mut host, &guest);
    host.set_generation(1);
    // Gains deliberately different from the S50's, to catch an ignored table.
    let lines = [("right", "0x2c", 4, "0,1,0"), ("left", "0x2d", 5, "0,-3,15")].map(|(name, address, seed, trim)| {
        format!(
            "{name} qmc TWI1 {address} supply=DLDO3 seed={seed} trim={trim} noise_ut=0.2,0.2,2 offset_ut=1 \
             counts_per_ut=100,20,16.66,10 self_test_ut=104,104,-260 trim_step=0.02 self_test_us=3000 min_mv=2400"
        )
    });
    // DLDO1 and DLDO2 on at 3.3 V, as a board's boot loader may leave them.
    // The entry masks IRQs: the guest polls the GIC inside each slice.
    let pmic = "pmic axp22x 0x12=0x18 0x15=0x1a 0x16=0x1a";
    let init = board_text(0, &format!("budget 1600000\n{}\n{pmic}", lines.join("\n")));
    let reply = host.call(op::INIT, &init).unwrap();
    assert_eq!(reply.status, status::OK, "{}", reply.text());
    let [right, left] = ["right.field", "left.field"].map(|name| {
        let mut text = Text::zeroed();
        text.set(name);
        let reply = host.call(op::POINT, &text).unwrap();
        assert_eq!(reply.status, status::OK, "{}", reply.text());
        reply.get::<PointValue>().point
    });
    let mut request = QuantumRequest {
        step: 12_000,
        flags: TRACE_BUS,
        set_count: 2,
        ..QuantumRequest::default()
    };
    request.sets[0] = field(right, [-30.0, 0., -40.]);
    request.sets[1] = field(left, [-60.0, 0., -40.]);
    let mut trace = Vec::new();
    for slice in 1..=11 {
        if slice == 11 {
            host.ram_mut()[0x1000] = 1;
            request.sets[0] = field(right, [30.0, 0., -40.]);
        }
        let reply = host.call(op::RUN_QUANTUM, &request).unwrap();
        assert_eq!(reply.status, status::OK, "{}", reply.text());
        let reply: QuantumReply = reply.get();
        assert_eq!(
            reply.stop,
            stop::BUDGET,
            "{:?} {:?}",
            reply.fault(),
            reply.run_error()
        );
        assert_eq!(
            (
                reply.status.ticks,
                reply.status.counters.irq,
                reply.status.tx_overflow
            ),
            (slice * 12_000, 0, 0)
        );
        host.tx().drain(|event| trace.push(event)).unwrap();
    }
    let regs: Regs = host.call_empty(op::READ_REGS).unwrap().get();
    assert_eq!(&regs.r[2..6], &[OFFSET, 0xa0, OFFSET, 0x0081_0105]);
    assert_eq!(regs.r[6], 0x58);
    let x = i16::from_le_bytes([regs.r[7] as u8, regs.r[8] as u8]);
    // The first conversion is 5 ms after enable (5.5 ms AP time), exactly at the +30 µT change.
    assert!((i32::from(x) - 600).abs() < 45, "X = {x} counts");
    assert_eq!(
        (trace[0].kind, trace[0].value, trace[0].tick),
        (PIN, SUPPLY_POINTS + 2, 12_000)
    );
    assert_eq!(trace[0].pin_value(), Some(Value::Numbers(vec![3.3])));
    let states = trace[1..]
        .iter()
        .map(|event| {
            assert_eq!(event.kind, TWI_ACK);
            event.port
        })
        .collect::<Vec<_>>();
    assert_eq!(
        states,
        [8, 0x18, 0x28, 0x28, 8, 0x18, 0x28, 0x10, 0x40, 0x50, 0x58]
    );
    assert!(trace[5..].iter().all(|e| e.tick == 132_000));

    // Diagnostics and terminal requests must cross the ring with tracing off.
    host.ram_mut()[0x1004] = 1;
    let (reply, events, _) = quantum(&mut host);
    assert_eq!(reply.stop, stop::REQUESTED);
    let power = events
        .iter()
        .map(|e| (e.tick, e.kind, e.port, e.value))
        .collect::<Vec<_>>();
    assert_eq!(
        power,
        [
            (144_000, ARISC_SERVICE, 0x53, 61),
            (144_000, ARISC_OVERFLOW, 0, OFFSET + 8 * 64),
            (144_000, GUEST_POWER, power::OFF, 0x32c3),
        ]
    );
    host.shutdown().unwrap();
}

/// A guest that passed a device tree at `r2` gets the architected timers.
fn init_generic(host: &mut Host) {
    host.ram_mut()[0x1000..0x1004].copy_from_slice(&[0xd0, 0x0d, 0xfe, 0xed]);
    host.set_generation(1);
    let reply = host.call(op::INIT, &board_text(RAM + 0x1000, "")).unwrap();
    assert_eq!(reply.status, status::OK, "{}", reply.text());
}

// The generic timer's encodings, with any core registers.
fn mrc(rt: u32, crm: u32, opc2: u32) -> u32 {
    0xee1e_0f10 | rt << 12 | opc2 << 5 | crm
}
fn mcr(rt: u32, crm: u32, opc2: u32) -> u32 {
    0xee0e_0f10 | rt << 12 | opc2 << 5 | crm
}
fn mrrc(opc1: u32, rt: u32, rt2: u32) -> u32 {
    0xec50_0f0e | rt2 << 16 | rt << 12 | opc1 << 4
}
fn mcrr(opc1: u32, rt: u32, rt2: u32) -> u32 {
    0xec40_0f0e | rt2 << 16 | rt << 12 | opc1 << 4
}
const fn movw(rd: u32, value: u32) -> u32 {
    0xe300_0000 | (value & 0xf000) << 4 | rd << 12 | value & 0xfff
}
const fn movt(rd: u32, value: u32) -> u32 {
    0xe340_0000 | (value & 0xf000) << 4 | rd << 12 | value & 0xfff
}

#[test]
#[ignore = "needs SWEEPERSIM_UNICORN_DIR with the patched Unicorn and its shims"]
fn every_generic_timer_encoding_works_with_any_register_and_in_generated_code() {
    // CNTP is (c14, c2), CNTV is (c14, c3). Each block leaves its readbacks
    // in r4..r12 and the next one stores them out of the way.
    fn keep(code: &mut Vec<u32>, registers: &[u32], at: &mut u32) {
        for &r in registers {
            code.extend([movw(0, *at), movt(0, 0x4000), 0xe580_0000 | r << 12]); // str rN, [r0]
            *at += 4;
        }
    }
    let mut code = Vec::new();
    let mut at = 0x2000;
    let c = &mut code;
    c.push(mrc(4, 0, 0)); // CNTFRQ
    keep(c, &[4], &mut at);
    for (crm, wide) in [(2, 0), (3, 1)] {
        // TVAL, CTL: armed for 1000 ticks, then in the past.
        c.extend([
            movw(5, 1000),
            mcr(5, crm, 0),
            movw(6, 1),
            mcr(6, crm, 1),
            mrc(7, crm, 1),
            mrc(8, crm, 0),
        ]);
        keep(c, &[7, 8], &mut at);
        c.extend([0xe3e0_9000, mcr(9, crm, 0), mrc(10, crm, 1)]); // mvn r9, #0
        keep(c, &[10], &mut at);
        // CVAL and the counter, both 64 bit.
        c.extend([
            movw(5, 0x1234),
            movw(6, 7),
            mcrr(2 + wide, 5, 6),
            mrrc(2 + wide, 11, 12),
        ]);
        keep(c, &[11, 12], &mut at);
        c.extend([mrrc(wide, 9, 10), mrrc(wide, 11, 12)]);
        keep(c, &[9, 10, 11], &mut at);
    }
    // A timer read the guest writes into memory itself and then calls:
    // nothing was there to find by scanning.
    let read = mrc(7, 0, 0);
    c.extend([movw(1, 0x3000), movt(1, 0x4000)]);
    for (offset, word) in [read, 0xe12f_ff1e_u32].into_iter().enumerate() {
        c.extend([
            movw(0, word & 0xffff),
            movt(0, word >> 16),
            0xe581_0000 | (offset as u32 * 4),
        ]);
    }
    c.push(0xe12f_ff31); // blx r1
    keep(c, &[7], &mut at);
    c.push(HANG);

    let mut host = spawn(64);
    load(&mut host, &code);
    init_generic(&mut host);
    let (reply, _, _) = quantum(&mut host);
    assert_eq!(
        (reply.stop, reply.fault()),
        (stop::BUDGET, None),
        "{:?}",
        reply.run_error()
    );
    let words: Vec<u32> = host.ram()[0x2000..at as usize]
        .chunks_exact(4)
        .map(|w| u32::from_le_bytes(w.try_into().unwrap()))
        .collect();
    assert_eq!(words[0], 24_000_000, "CNTFRQ");
    let mut counter = 12_000;
    for (n, block) in words[1..17].chunks_exact(8).enumerate() {
        let &[armed, tval, fired, cval_lo, cval_hi, first_lo, first_hi, second_lo] = block else {
            unreachable!()
        };
        assert_eq!((armed, fired), (1, 5), "CTL of timer {n}");
        // One tick read of TVAL has passed since it was written.
        assert_eq!(tval, 1000 - 48, "TVAL of timer {n}");
        assert_eq!((cval_lo, cval_hi), (0x1234, 7), "CVAL of timer {n}");
        assert!(
            u64::from(first_lo) > counter && first_hi == 0,
            "counter of timer {n}: {first_lo}"
        );
        assert_eq!(
            second_lo - first_lo,
            48,
            "the counter advances by reading it"
        );
        counter = second_lo.into();
    }
    assert_eq!(words[17], 24_000_000, "CNTFRQ read by generated code");
    host.shutdown().unwrap();
}

#[test]
#[ignore = "needs SWEEPERSIM_UNICORN_DIR with the patched Unicorn and its shims"]
fn a_masked_idle_loop_takes_the_virtual_timer_interrupt() {
    // As an idle loop does: IRQs off, WFI, on for one instruction, off again.
    let mut code = Vec::new();
    for (address, value) in [
        (0x01c8_1000u32, 1u32),
        (0x01c8_1100, 1 << 27),
        (0x01c8_2000, 1),
    ] {
        code.extend([
            movw(1, address & 0xffff),
            movt(1, address >> 16),
            movw(0, value & 0xffff),
            movt(0, value >> 16),
            0xe581_0000, // str r0, [r1]
        ]);
    }
    code.extend([movw(0, 48_000), mcr(0, 3, 0), movw(0, 1), mcr(0, 3, 1)]);
    code.extend([
        0xe320_f003, // loop: wfi
        0xf108_0080, // cpsie i
        0xf10c_0080, // cpsid i
        0xeaff_fffb, // b loop
    ]);
    let mut host = spawn(64);
    load(&mut host, &code);
    init_generic(&mut host);
    let mut taken = None;
    for _ in 0..12 {
        let (reply, _, _) = quantum(&mut host);
        if let Some(fault) = reply.fault() {
            taken = Some((
                fault.to_owned(),
                reply.status.counters.irq,
                reply.status.ticks,
            ));
            break;
        }
    }
    // There is no vector page here, so the entry itself is the fault.
    let (fault, irq, ticks) = taken.expect("the interrupt was never taken");
    assert!(fault.contains("0xffff0018"), "{fault}");
    assert_eq!(irq, 1);
    assert!((48_000..=96_000).contains(&ticks), "{ticks}");
}

/// The eMMC's DMA writes RAM from outside the CPU: code it overwrites must
/// not run from its old translation.
#[test]
#[ignore = "needs SWEEPERSIM_UNICORN_DIR with the patched Unicorn and its shims"]
fn code_written_by_the_emmc_dma_replaces_its_translation() {
    const ROUTINE: u32 = RAM + 0x1_0000;
    const TABLE: u32 = RAM + 0x2_0000;
    let movw = |rd: u32, value: u32| 0xE300_0000 | (value & 0xf000) << 4 | rd << 12 | value & 0xfff;
    let movt = |rd: u32, value: u32| movw(rd, value >> 16) | 0x0040_0000;
    let routine = |value| [movw(0, value), 0xE12F_FF1E]; // movw r0, #value; bx lr

    let image = std::env::temp_dir().join(format!(
        "sweepersim-unicorn-worker-emmc-{}",
        std::process::id()
    ));
    let mut sector: Vec<u8> = routine(2).iter().flat_map(|w| w.to_le_bytes()).collect();
    sector.resize(512, 0);
    std::fs::write(&image, &sector).unwrap();
    let mut host = spawn(64);

    // r1 = UART0, r4 = controller 2, r6 = the routine.
    let mut code = vec![UART0_LO, UART0_HI];
    code.extend([
        movw(4, 0x1000),
        movt(4, 0x01c1_0000),
        movw(6, ROUTINE),
        movt(6, ROUTINE),
    ]);
    let call = [0xE12F_FF36, 0xE581_0000]; // blx r6; str r0, [r1]
    code.extend(call);
    let mut store = |offset: u32, value: u32| {
        code.extend([movw(5, value), movt(5, value), 0xE584_5000 | offset]); // str r5, [r4, #offset]
    };
    const START: u32 = 1 << 31;
    const RESPONSE: u32 = 1 << 6;
    for (command, argument) in [
        (0, 0),
        (RESPONSE | 1, 0x4000_0000),
        (RESPONSE | 2, 0),
        (RESPONSE | 3, 1 << 16),
        (RESPONSE | 7, 1 << 16),
    ] {
        store(0x1c, argument);
        store(0x18, START | command);
    }
    for (offset, value) in [
        (0x00, 0x30),
        (0x10, 512),
        (0x14, 512),
        (0x84, TABLE),
        (0x1c, 0),
    ] {
        store(offset, value);
    }
    store(0x18, START | 1 << 9 | RESPONSE | 17); // one block, with data
    code.extend(call);
    code.push(HANG);
    load(&mut host, &code);
    let mut place = |at: u32, words: &[u32]| {
        let bytes: Vec<u8> = words.iter().flat_map(|w| w.to_le_bytes()).collect();
        let at = (at - RAM) as usize;
        host.ram_mut()[at..at + bytes.len()].copy_from_slice(&bytes);
    };
    place(ROUTINE, &routine(1));
    place(TABLE, &[1 << 31 | 1 << 3 | 1 << 2, 512, ROUTINE, 0]);
    init_with_board(&mut host, 1, 0, &format!("flash {}", image.display()));

    let (_, sent, _) = quantum(&mut host);
    let bytes: Vec<u32> = sent.iter().map(|event| event.value).collect();
    drop(host);
    std::fs::remove_file(&image).unwrap();
    assert_eq!(bytes, [1, 2]);
}

/// On one core the YIELD and WFE hints carry on, as they do on the SoC.
#[test]
#[ignore = "needs SWEEPERSIM_UNICORN_DIR with the patched Unicorn and its shims"]
fn the_yield_and_wfe_hints_carry_on() {
    let mut host = spawn(64);
    // yield; wfe; mov r0, #7; str r0, [r1]
    load(
        &mut host,
        &[
            UART0_LO,
            UART0_HI,
            0xE320_F001,
            0xE320_F002,
            0xE3A0_0007,
            0xE581_0000,
            HANG,
        ],
    );
    init(&mut host, 1);
    let (_, sent, _) = quantum(&mut host);
    assert_eq!(
        sent.iter().map(|event| event.value).collect::<Vec<_>>(),
        [7]
    );
}

#[test]
#[ignore = "needs SWEEPERSIM_UNICORN_DIR with the patched Unicorn and its shims"]
fn points_are_looked_up_set_read_and_watched() {
    use sweepersim_worker_link::proto::{Payload, PointValue, Text, Value};
    let mut host = spawn(64);
    // r1 = UART0: enable its receive interrupt, then wait.
    load(
        &mut host,
        &[UART0_LO, UART0_HI, 0xE3A0_0001, 0xE581_0004, HANG],
    );
    init(&mut host, 1);
    let mut point = |name: &str| {
        let mut text = Text::zeroed();
        text.set(name);
        let reply = host.call(op::POINT, &text).unwrap();
        (reply.status == status::OK).then(|| reply.get::<PointValue>().point)
    };
    let [listening, waiting, pin] =
        ["UART0", "UART0.waiting", "PG13"].map(|name| point(name).unwrap());
    assert_eq!(point("GPIO0_A0"), None);
    let get = |host: &mut Host, point| {
        let reply = host
            .call(op::GET_POINT, &PointValue::new(point, &Value::Open))
            .unwrap();
        reply.get::<PointValue>().value().unwrap()
    };
    assert_eq!(get(&mut host, listening), Value::Level(false));
    let refused = host
        .call(op::SET_POINT, &PointValue::new(pin, &Value::Level(true)))
        .unwrap();
    assert_eq!(refused.status, status::BAD_REQUEST);
    queue(&mut host, 0, b"ab");
    let mut request = QuantumRequest {
        step: 12_000,
        watch_count: 3,
        ..QuantumRequest::default()
    };
    request.watch[..3].copy_from_slice(&[listening, waiting, pin]);
    let reply: QuantumReply = host.call(op::RUN_QUANTUM, &request).unwrap().get();
    let read: Vec<_> = reply
        .readings()
        .iter()
        .map(|r| (r.point, r.value().unwrap()))
        .collect();
    assert_eq!(
        read,
        [
            (listening, Value::Level(true)),
            (waiting, Value::Numbers(vec![2.0])),
            (pin, Value::Open)
        ]
    );
    host.shutdown().unwrap();
}
