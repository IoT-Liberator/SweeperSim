// SPDX-License-Identifier: Apache-2.0
//! The adapter driven as a board drives any chip, on the hypervisor worker's
//! own guest and on a stock Linux. Ignored by default: they create a VM.

#![cfg(all(target_os = "macos", target_arch = "aarch64"))]

use super::*;
use crate::tick::PER_MS;
use sweepersim_hypervisor_worker::fdt::{self, Node, Tree};

std::arch::global_asm!(
    ".text",
    ".p2align 11",
    ".globl _rk3308_adapter_guest_start",
    "_rk3308_adapter_guest_start:",
    include_str!("../../../../hypervisor-worker/tests/rk3308_serve_guest.S"),
    ".globl _rk3308_adapter_guest_end",
    "_rk3308_adapter_guest_end:",
);

unsafe extern "C" {
    static rk3308_adapter_guest_start: u8;
    static rk3308_adapter_guest_end: u8;
}

fn guest() -> &'static [u8] {
    // SAFETY: two labels around one block of the text section.
    unsafe {
        let start = std::ptr::addr_of!(rk3308_adapter_guest_start);
        let end = std::ptr::addr_of!(rk3308_adapter_guest_end);
        std::slice::from_raw_parts(start, end as usize - start as usize)
    }
}

/// The worker as cargo builds it beside this test, signed with the entitlement
/// that creating a VM needs.
fn worker() -> PathBuf {
    let built = std::env::var_os("SWEEPERSIM_HYPERVISOR_WORKER")
        .map(PathBuf::from)
        .unwrap_or_else(|| crate::test_files::build_dir().join("sweepersim-hypervisor-worker"));
    let signed = built.with_file_name(format!(
        "sweepersim-hypervisor-worker-adapter-{}",
        std::process::id()
    ));
    std::fs::copy(&built, &signed)
        .unwrap_or_else(|e| panic!("{}: {e}; build the worker first", built.display()));
    let entitlements = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../hypervisor-worker/entitlements.plist"
    );
    let ran = std::process::Command::new("codesign")
        .args(["--force", "--sign", "-", "--entitlements", entitlements])
        .arg(&signed)
        .status()
        .unwrap();
    assert!(ran.success());
    signed
}

struct Files(PathBuf);

impl Files {
    fn new(name: &str) -> Self {
        let dir =
            std::env::temp_dir().join(format!("rk3308-adapter-{name}-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        Self(dir)
    }

    fn file(&self, name: &str, bytes: &[u8]) -> PathBuf {
        let path = self.0.join(name);
        std::fs::write(&path, bytes).unwrap();
        path
    }
}

impl Drop for Files {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

const RAM: u64 = 16 << 20;

/// Run in slices of 1 ms until `done` or `slices` have passed; what left UART
/// `port`, and why the chip ended if it did.
fn run(
    chip: &mut Rk3308,
    port: Point,
    slices: u32,
    done: impl Fn(&[u8]) -> bool,
) -> (Vec<u8>, Option<String>) {
    let (mut sent, mut out) = (Vec::new(), Vec::new());
    for _ in 0..slices {
        let began = chip.now();
        let until = began + PER_MS;
        assert_eq!(
            chip.begin(until).unwrap(),
            chip.now(),
            "nothing is promised"
        );
        let stopped = chip.finish(&mut out).unwrap();
        for happened in out.drain(..) {
            match happened {
                Happened::Byte {
                    port: from,
                    byte,
                    at,
                } if from == port => {
                    // When it left the port, not when the slice ended.
                    assert!((began..stopped).contains(&at), "{at} in {began}..{stopped}");
                    sent.push(byte);
                }
                // A guest that ended stopped there.
                Happened::Notice {
                    ends: Some(why), ..
                } => return (sent, Some(why)),
                _ => {}
            }
        }
        assert!(stopped >= until, "stopped at {stopped}, asked {until}");
        if done(&sent) {
            return (sent, None);
        }
    }
    panic!("only {:?}", String::from_utf8_lossy(&sent));
}

#[test]
#[ignore = "creates a VM and needs the built worker"]
fn the_rk3308_adapter_reaches_pins_serial_ports_parts_and_memory() {
    let files = Files::new("bare");
    let mut chip = Rk3308::open(Config {
        worker: Worker {
            program: worker(),
            args: Vec::new(),
        },
        ram_bytes: RAM,
        kernel: Some((
            files.file("Image", guest()),
            files.file("tree.dtb", &fdt::build(RAM, 1, "", None)),
        )),
        initrd: None,
        flash: None,
        bootargs: String::new(),
        cpus: 2,
        circuits: [
            "floor reflective SARADC_IN3 emitter=GPIO2_B4 dark=0.2",
            "scanner camsense_x2 UART1 supply=GPIO1_A2",
            "imu icm43600 I2C2 0x69 int=GPIO4_D0",
        ]
        .map(|line| line.parse().unwrap())
        .into(),
        end: None,
    })
    .unwrap();
    let point = |chip: &Rk3308, name: &str, kind| chip.point(name, kind).unwrap();
    for (name, kind) in [
        ("GPIO9_A0", PointKind::Pin),
        ("PWM5", PointKind::Pin),
        ("floor.flux", PointKind::Circuit),
    ] {
        assert!(chip.point(name, kind).is_err(), "{name}");
    }
    let uart = point(&chip, "UART2", PointKind::Serial);
    let adc = point(&chip, "SARADC_IN0", PointKind::Analog);
    let reflection = point(&chip, "floor.reflection", PointKind::Circuit);
    let ranges = point(&chip, "scanner.ranges", PointKind::Circuit);
    let driven = point(&chip, "GPIO0_A5", PointKind::Pin);
    let sensed = point(&chip, "GPIO0_A2", PointKind::Pin);
    let pwm = point(&chip, "PWM5", PointKind::PwmPin);
    let latency = point(&chip, "imu.latency", PointKind::Circuit);
    for round in 0..2 {
        assert_eq!(chip.get(uart), Value::Level(false));
        assert_eq!(chip.get(driven), Value::Open);
        let (sent, _) = run(&mut chip, uart, 2000, |sent| sent.len() >= 2);
        assert_eq!(sent, [b'>', 0x20], "round {round}");
        assert_eq!(chip.get(driven), Value::Open);
        chip.set(adc, Value::Share(0.5));
        chip.set(reflection, Value::Numbers(vec![1.4]));
        chip.set(sensed, Value::Level(true));
        chip.set(ranges, Value::Numbers(vec![1000.0; 400]));
        assert!(chip.send(uart, b'g').unwrap());
        assert_eq!(chip.waiting(uart), 1);
        let (sent, _) = run(&mut chip, uart, 2000, |sent| sent.len() >= 5);
        // Half of full scale; the floor sensor's emitter is dark: 0.2 V of
        // 1.8; the pad the board drives; the scanner's packet head.
        assert_eq!(sent, [128, 28, 1, 0x55, 0xaa]);
        assert_eq!(chip.waiting(uart), 0);
        assert_eq!(chip.get(driven), Value::Level(true));
        assert_eq!(chip.get(pwm), Value::Share(0.25));
        // The inertial chip as reset: its gyroscope's filter at 180 Hz.
        let filter = 1.0 / (std::f64::consts::TAU * 180.0);
        assert_eq!(chip.get(latency), Value::Numbers(vec![filter, 0.0]));
        assert!(chip.send(uart, b'k').unwrap());
        let (sent, ends) = run(&mut chip, uart, 2000, |_| false);
        assert_eq!(
            (sent, ends.as_deref()),
            (vec![b'k'], Some("guest requested power-off"))
        );
        // The kernel's image lies above the firmware's memory.
        let header = guest()[0x38..0x3c].to_vec();
        assert_eq!(&*chip.read(0x20_0038, 4).unwrap(), header);
        assert_eq!(chip.registers().len(), 2);
        let cost = chip.report();
        assert!(
            cost.quanta > 0 && cost.describe.contains("pid="),
            "{}",
            cost.line()
        );
        let now = chip.now();
        chip.reset(ResetCause::Software).unwrap();
        assert_eq!(chip.now(), now);
    }
}

#[test]
#[ignore = "creates a VM and needs the built worker"]
fn a_value_the_worker_refuses_at_once_fails_the_next_slice() {
    let files = Files::new("refused");
    let mut chip = Rk3308::open(Config {
        worker: Worker {
            program: worker(),
            args: Vec::new(),
        },
        ram_bytes: RAM,
        kernel: Some((
            files.file("Image", guest()),
            files.file("tree.dtb", &fdt::build(RAM, 1, "", None)),
        )),
        initrd: None,
        flash: None,
        bootargs: String::new(),
        cpus: 1,
        circuits: Vec::new(),
        end: None,
    })
    .unwrap();
    let pad = chip.point("GPIO0_A2", PointKind::Pin).unwrap();
    // Too long to go with a slice, and no value for a pad.
    chip.set(pad, Value::Numbers(vec![0.0; 4]));
    let why = chip.begin(chip.now() + PER_MS).unwrap_err().to_string();
    assert!(why.contains("does not take"), "{why}");
}

/// The part of `rk3308.dtsi` a stock kernel needs to talk on UART2.
fn console_tree() -> Vec<u8> {
    const GIC: u32 = 1;
    const XIN24M: u32 = 2;
    const GRF: u32 = 3;
    const CRU: u32 = 4;
    fn device<'a>(
        root: &'a mut Node,
        name: &str,
        compatible: &[&str],
        address: u32,
        size: u32,
    ) -> &'a mut Node {
        let node = root.child(&format!("{name}@{address:x}"));
        node.text("compatible", compatible)
            .cells("reg", &[0, address, 0, size]);
        node
    }
    let mut root = Node::default();
    root.text("compatible", &["sweepersim,rk3308-test", "rockchip,rk3308"])
        .cells("#address-cells", &[2])
        .cells("#size-cells", &[2])
        .cells("interrupt-parent", &[GIC]);
    root.child("aliases").text("serial2", &["/serial@ff0c0000"]);
    root.child("chosen")
        .text("stdout-path", &["serial2:1500000n8"]);
    let cpus = root.child("cpus");
    cpus.cells("#address-cells", &[1])
        .cells("#size-cells", &[0]);
    cpus.child("cpu@0")
        .text("device_type", &["cpu"])
        .text("compatible", &["arm,cortex-a35"])
        .cells("reg", &[0])
        .text("enable-method", &["psci"]);
    root.child("psci")
        .text("compatible", &["arm,psci-1.0"])
        .text("method", &["smc"]);
    root.child("timer")
        .text("compatible", &["arm,armv8-timer"])
        .cells(
            "interrupts",
            &[1, 13, 0x104, 1, 14, 0x104, 1, 11, 0x104, 1, 10, 0x104],
        );
    root.child("xin24m")
        .text("compatible", &["fixed-clock"])
        .cells("#clock-cells", &[0])
        .cells("clock-frequency", &[24_000_000])
        .text("clock-output-names", &["xin24m"])
        .cells("phandle", &[XIN24M]);
    root.child("interrupt-controller@ff581000")
        .text("compatible", &["arm,gic-400"])
        .cells(
            "reg",
            &[0, 0xff58_1000, 0, 0x1000, 0, 0xff58_2000, 0, 0x2000],
        )
        .cells("interrupt-controller", &[])
        .cells("#interrupt-cells", &[3])
        .cells("phandle", &[GIC]);
    device(
        &mut root,
        "grf",
        &["rockchip,rk3308-grf", "syscon", "simple-mfd"],
        0xff00_0000,
        0x8000,
    )
    .cells("phandle", &[GRF]);
    device(
        &mut root,
        "clock-controller",
        &["rockchip,rk3308-cru"],
        0xff50_0000,
        0x1000,
    )
    .cells("clocks", &[XIN24M])
    .text("clock-names", &["xin24m"])
    .cells("rockchip,grf", &[GRF])
    .cells("#clock-cells", &[1])
    .cells("#reset-cells", &[1])
    .cells("phandle", &[CRU]);
    device(
        &mut root,
        "serial",
        &["rockchip,rk3308-uart", "snps,dw-apb-uart"],
        0xff0c_0000,
        0x100,
    )
    .cells("interrupts", &[0, 20, 4])
    // SCLK_UART2 and PCLK_UART2 of `dt-bindings/clock/rk3308-cru.h`.
    .cells("clocks", &[CRU, 19, CRU, 199])
    .text("clock-names", &["baudclk", "apb_pclk"])
    .cells("reg-shift", &[2])
    .cells("reg-io-width", &[4]);
    Tree {
        reserve: Vec::new(),
        root,
    }
    .to_bytes()
}

fn file_of(variable: &str) -> Vec<u8> {
    let path = std::env::var(variable).unwrap_or_else(|_| panic!("set {variable}"));
    std::fs::read(&path).unwrap_or_else(|e| panic!("{path}: {e}"))
}

#[test]
#[ignore = "creates a VM and needs the built worker, VIRT_LINUX_IMAGE (a stock arm64 kernel) and VIRT_LINUX_INIT"]
fn a_stock_linux_boots_on_the_rk3308_adapter_and_powers_off() {
    let files = Files::new("linux");
    let init = file_of("VIRT_LINUX_INIT");
    let mut chip = Rk3308::open(Config {
        worker: Worker {
            program: worker(),
            args: Vec::new(),
        },
        ram_bytes: 256 << 20,
        kernel: Some((
            files.file("Image", &file_of("VIRT_LINUX_IMAGE")),
            files.file("tree.dtb", &console_tree()),
        )),
        initrd: Some(files.file(
            "initrd",
            &sweepersim_hypervisor_worker::linux::initramfs(&init, &[]),
        )),
        flash: None,
        bootargs: "console=ttyS2,1500000 rdinit=/init".into(),
        cpus: 4,
        circuits: Vec::new(),
        end: None,
    })
    .unwrap();
    let uart = chip.point("UART2", PointKind::Serial).unwrap();
    let ready = |sent: &[u8]| String::from_utf8_lossy(sent).contains("init: ready, ");
    run(&mut chip, uart, 60_000, ready);
    assert_eq!(chip.get(uart), Value::Level(true));
    for byte in *b"poweroff\n" {
        chip.send(uart, byte).unwrap();
    }
    let (_, ends) = run(&mut chip, uart, 60_000, |_| false);
    assert_eq!(ends.as_deref(), Some("guest requested power-off"));
}

#[test]
#[ignore = "creates a VM and needs the built worker"]
fn a_run_an_app_starts_goes_on_until_it_is_stopped() {
    use crate::{host::AppSession, session::*};
    let files = Files::new("app");
    let kernel = ImageArtifacts::Kernel {
        image: files.file("Image", guest()),
        tree: files.file("tree.dtb", &fdt::build(256 << 20, 4, "", None)),
        initrd: None,
    };
    let repository = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let robot = repository.join("robots/k10-plus/robot.sdf");
    let slots = [(
        SlotId("linux".into()),
        SlotImage::Custom { artifacts: kernel },
    )];
    let config = AppSession::config(
        robot.to_str().unwrap(),
        repository.join("crates/engine/tests/fixtures/room.json"),
        slots.into(),
    )
    .unwrap();
    std::env::set_var("SWEEPERSIM_HYPERVISOR_WORKER", worker());
    let run = std::sync::Arc::new(AppSession::open(config, Default::default(), None).unwrap());
    run.start().unwrap();
    run.resume().unwrap();
    let (ended, end) = std::sync::mpsc::channel();
    let reader = run.clone();
    std::thread::spawn(move || {
        let mut after = 0;
        while let Some(now) = reader.wait(after) {
            after = now;
        }
        let _ = ended.send(());
    });
    let open = end.recv_timeout(std::time::Duration::from_secs(2));
    assert!(
        open.is_err(),
        "the run ended while it should go on: {:?}",
        run.state()
    );
    assert_eq!(run.state().unwrap().state, SessionState::Running);
    assert_eq!(run.stop().unwrap().error, None);
    end.recv_timeout(std::time::Duration::from_secs(10))
        .expect("the run ends when it is stopped");
}

#[cfg(target_os = "macos")]
#[test]
fn the_hypervisor_is_there_when_macos_says_so() {
    let said = std::process::Command::new("sysctl")
        .args(["-n", "kern.hv_support"])
        .output()
        .unwrap();
    assert_eq!(super::hypervisor_present(), said.stdout == b"1\n");
}
