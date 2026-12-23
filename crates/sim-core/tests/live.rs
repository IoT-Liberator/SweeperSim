// SPDX-License-Identifier: Apache-2.0
//! Exercise the desktop protocol as a caller. Read each line before sending
//! the next request so a missing flush or unsolicited banner is visible.
use std::io::{BufRead, BufReader, Write};
use std::process::{Command, Stdio};

fn session(args: &[&str], commands: &[&str]) -> Vec<String> {
    let mut child = Command::new(env!("CARGO_BIN_EXE_sweepersim-bench"))
        .arg("--live")
        .args(args)
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .spawn()
        .unwrap();
    let mut input = child.stdin.take().unwrap();
    let mut output = BufReader::new(child.stdout.take().unwrap()).lines();
    if args.starts_with(&["--firmware", "-"]) {
        let image = std::fs::read(std::env::var_os("SWEEPERSIM_FIRMWARE").unwrap()).unwrap();
        input
            .write_all(&(image.len() as u32).to_le_bytes())
            .unwrap();
        input.write_all(&image).unwrap();
    }
    let mut replies = Vec::new();
    for cmd in commands {
        writeln!(input, "{cmd}").unwrap();
        let reply = output.next().unwrap().unwrap();
        assert!(reply.starts_with("{\"ticks\":") && reply.ends_with('}'));
        let regs = reply
            .split_once("\"regs\":[")
            .unwrap()
            .1
            .split_once(']')
            .unwrap()
            .0;
        assert_eq!(
            regs.split(',').map(|n| n.parse::<u32>().unwrap()).count(),
            23
        );
        let peripheral_regs = reply
            .split_once("\"peripherals\":[")
            .unwrap()
            .1
            .split_once(']')
            .unwrap()
            .0;
        assert_eq!(peripheral_regs.split(',').count(), 13);
        replies.push(reply);
    }
    writeln!(input, "quit").unwrap();
    drop(input);
    assert!(output.next().is_none());
    assert!(child.wait().unwrap().success());
    replies
}

fn field(packet: &str, name: &str) -> u64 {
    packet
        .split_once(&format!("\"{name}\":"))
        .unwrap()
        .1
        .split(',')
        .next()
        .unwrap()
        .parse()
        .unwrap()
}

fn events(packet: &str) -> Vec<[u64; 4]> {
    let raw = packet
        .split_once("\"events\":[")
        .unwrap()
        .1
        .split_once("],\"error\":")
        .unwrap()
        .0;
    raw.split_terminator("],")
        .map(|event| {
            let mut bytes = event.trim_matches(['[', ']']).split(',');
            let row = std::array::from_fn(|_| bytes.next().unwrap().parse().unwrap());
            assert_eq!(bytes.next(), None);
            row
        })
        .collect()
}

#[test]
fn missing_image_is_a_single_escaped_reply_per_command() {
    let output = session(&["--firmware", "absent\"image\n.fw"], &["state", "step 1"]);
    assert_eq!(output[0], output[1]);
    assert!(output[0].contains("\"error\":\"absent\\\"image\\u000a.fw"));
    assert_eq!(field(&output[0], "ticks"), 0);
    assert!(events(&output[0]).is_empty());
}

#[test]
#[ignore = "requires a private M4.0.0 image at SWEEPERSIM_FIRMWARE"]
fn state_step_pause_and_invalid_command() {
    let output = session(
        &[],
        &["state", "step 1", "state", "step -1", "state", "step 7"],
    );
    assert_eq!(field(&output[0], "ticks"), 0);
    assert_eq!(field(&output[1], "ticks"), 1);
    assert_eq!(output[1], output[2]);
    assert!(output[3].contains("\"error\":\"expected"));
    assert_eq!(output[1], output[4]);
    assert_eq!(field(&output[5], "ticks"), 8);
}

#[test]
#[ignore = "requires a private M4.0.0 image at SWEEPERSIM_FIRMWARE"]
fn live_continues_after_version_and_reports_only_new_traffic() {
    let output = session(
        &["--sram", "64"],
        &["step 200000000", "state", "version", "step 2000000"],
    );
    let boot = &output[0];
    assert!(boot.contains("\"ready\":true,\"version\":true"));
    // The error field is null; ldsBumper and button follow it in the reply.
    assert!(boot.contains(",\"error\":null,"));
    assert_eq!(field(boot, "ticks"), 200_000_000);
    let periph = boot
        .split_once("\"peripherals\":[")
        .unwrap()
        .1
        .split_once(']')
        .unwrap()
        .0;
    let values: Vec<_> = periph
        .split(',')
        .map(|n| n.parse::<u32>().unwrap())
        .collect();
    for cr1 in [2, 7, 11] {
        assert_ne!(values[cr1], 0);
    }
    assert_eq!(field(boot, "replies"), 4);
    assert!(field(boot, "edges") >= 2 && field(boot, "dataBytes") >= 24);
    let trace = events(boot);
    let first_rx = trace.iter().find(|row| row[1] == 3).unwrap()[0];
    assert_eq!(trace.iter().filter(|row| row[1] == 3).count(), 24);
    assert!(trace.iter().any(|row| row[1] == 1));
    assert!(trace.iter().any(|row| row[1] == 2));
    assert!(trace.iter().any(|row| row[1] == 4 && row[3] == 0xd1));
    let rising: Vec<_> = trace
        .iter()
        .filter(|row| row[1] == 5 && row[2] == 1)
        .map(|row| row[0])
        .collect();
    assert_eq!(rising[0] - first_rx, 5 * 72_000);
    assert!(rising
        .windows(2)
        .all(|pair| pair[1] - pair[0] == 10 * 72_000));
    assert!(events(&output[1]).is_empty());
    assert_eq!(output[1], output[2]);
    assert_eq!(field(&output[3], "replies"), 8);
    assert_eq!(
        events(&output[3]).iter().filter(|row| row[1] == 3).count(),
        24
    );
    assert!(field(&output[3], "dataBytes") > field(boot, "dataBytes"));
}

#[test]
#[ignore = "requires a private M4.0.0 image at SWEEPERSIM_FIRMWARE"]
fn memory_failure_preserves_the_final_register_snapshot() {
    let output = session(&["--sram", "48"], &["step 10000000", "state", "step 1"]);
    assert!(output[0].contains("\"error\":\"RAM Test Failure\""));
    assert!(field(&output[0], "ticks") < 10_000_000);
    assert_eq!(field(&output[1], "ticks"), field(&output[0], "ticks"));
    assert!(events(&output[1]).is_empty());
    assert_eq!(output[1], output[2]);
}

#[test]
#[ignore = "requires a private M4.0.0 image at SWEEPERSIM_FIRMWARE"]
fn private_stdin_image_matches_read_only_file_boot() {
    let cmds = ["state", "step 1", "step 177120000", "state"];
    let file = session(&[], &cmds);
    let framed = session(&["--firmware", "-"], &cmds);
    assert!(framed[2].contains("\"version\":true"));
    for (a, b) in file.iter().zip(&framed) {
        assert!(
            a == b,
            "worker snapshots differ between file and memory loading"
        );
    }
}
