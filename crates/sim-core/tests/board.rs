// SPDX-License-Identifier: Apache-2.0
//! Each probe gets a new CPU, register bank and peripheral state in its own process.
use std::process::Command;

fn probe(args: &[&str]) -> String {
    let output = Command::new(env!("CARGO_BIN_EXE_sweepersim-bench"))
        .args(args)
        .output()
        .unwrap();
    let report = String::from_utf8(output.stdout).unwrap();
    assert!(
        output.status.success(),
        "{report}\n{}",
        String::from_utf8_lossy(&output.stderr)
    );
    report
}

#[test]
#[ignore = "requires a private M4.0.0 image at SWEEPERSIM_FIRMWARE"]
fn original_mcu_64k_version_and_reproducibility() {
    let run = probe(&[]);
    for milestone in [
        "Start-up CPU Test OK",
        "Start-up FLASH 32-bit CRC OK",
        "Full RAM Test OK",
        "Control Flow Checkpoint 2 OK",
        "VTOR=0x08008800",
        "MCU_VERSION_OK type=1 size=64 CRC_OK",
    ] {
        assert!(run.contains(milestone), "{milestone} missing in {run}");
    }
    assert_eq!(run, probe(&[]));
    println!("{run}");
}

#[test]
#[ignore = "requires a private M4.0.0 image at SWEEPERSIM_FIRMWARE"]
fn original_mcu_48k_fails_its_own_sram_test() {
    let run = probe(&["--sram", "48"]);
    assert!(run.contains("Start-up FLASH 32-bit CRC OK"));
    assert!(run.contains("RAM Test Failure"));
    assert!(!run.contains("MCU_VERSION_OK"));
    println!("{run}");
}

#[test]
#[ignore = "requires a private M4.0.0 image at SWEEPERSIM_FIRMWARE"]
fn original_mcu_reads_bosch_on_two_real_gpio_edges() {
    let run = probe(&["--imu"]);
    assert!(run.contains("EXTI15=2 data_bytes=[0, 12, 24]"));
    assert!(run.contains("IMU_TRANSFER_OK"));
    println!("{run}");
}

#[test]
fn usage_does_not_need_an_image() {
    assert!(probe(&["--help"]).contains("SWEEPERSIM_FIRMWARE"));
}
