// SPDX-License-Identifier: Apache-2.0
//! Stands in for the radio processor (RTL8762C), which is not emulated, at its
//! end of the serial link to the Linux processor: the frames of the phone
//! app's commands, and what goes over the link in words.
//!
//! A frame is 68 01, the payload's length (u16, big endian, 1 to 4096), the
//! payload, CRC-16/MODBUS over all before it (big endian) and 97, which the
//! robot counts but does not check.

use crate::{messages::Message, processor::Point, session::RobotCommand};

/// The signal of the description's wires.
pub(super) const WIRE: &str = "radio_link";

pub(super) const COMMANDS: &[RobotCommand] = &[
    RobotCommand {
        id: "clean",
        title: Message::CommandClean,
    },
    RobotCommand {
        id: "dock",
        title: Message::CommandDock,
    },
];

const HEAD: [u8; 2] = [0x68, 0x01];
const TAIL: u8 = 0x97;
const LONGEST: usize = 4096;

/// The payload of a command: 04, then the last four bytes of the public
/// Bluetooth command 57 0f 5a 00 ff ff 70 01 or 02.
pub(super) fn payload(command: &str) -> Option<[u8; 5]> {
    match command {
        "clean" => Some([0x04, 0xff, 0xff, 0x70, 0x01]),
        "dock" => Some([0x04, 0xff, 0xff, 0x70, 0x02]),
        _ => None,
    }
}

pub(super) fn frame(payload: &[u8]) -> Vec<u8> {
    let mut frame = HEAD.to_vec();
    frame.extend((payload.len() as u16).to_be_bytes());
    frame.extend(payload);
    frame.extend(crc(&frame).to_be_bytes());
    frame.push(TAIL);
    frame
}

/// CRC-16/MODBUS.
fn crc(bytes: &[u8]) -> u16 {
    bytes.iter().fold(0xffff, |crc, &byte| {
        (0..8).fold(crc ^ u16::from(byte), |crc, _| {
            if crc & 1 == 1 {
                crc >> 1 ^ 0xa001
            } else {
                crc >> 1
            }
        })
    })
}

fn hex(bytes: &[u8]) -> String {
    bytes
        .iter()
        .map(|byte| format!("{byte:02x}"))
        .collect::<Vec<_>>()
        .join(" ")
}

/// The line that tells of a command sent.
pub(super) fn to_robot(command: &str, payload: &[u8]) -> String {
    format!("to the robot: {command} ({})", hex(payload))
}

/// The line that tells of a frame the robot sent.
fn from_robot(payload: &[u8]) -> String {
    let meaning = match payload {
        [0x50] => "accepted",
        [0x06] => "bad checksum",
        _ => return format!("from the robot: {} bytes ({})", payload.len(), hex(payload)),
    };
    format!("from the robot: {meaning} ({})", hex(payload))
}

/// The link's end at the stand-in.
pub(super) struct Radio {
    pub port: Point,
    /// What has arrived of a frame.
    heard: Vec<u8>,
}

impl Radio {
    pub(super) fn new(port: Point) -> Self {
        Self {
            port,
            heard: Vec::new(),
        }
    }

    /// Take a byte from the robot; the line of the frame it completes. What is
    /// no frame with a good checksum is passed over.
    pub(super) fn hear(&mut self, byte: u8) -> Option<String> {
        self.heard.push(byte);
        while !self.heard.is_empty() {
            let head = self.heard.len().min(HEAD.len());
            let length = match self.heard.get(2..4) {
                Some(&[high, low]) => usize::from(u16::from_be_bytes([high, low])),
                _ if self.heard[..head] == HEAD[..head] => return None,
                _ => 0,
            };
            if self.heard[..head] == HEAD[..head] && (1..=LONGEST).contains(&length) {
                // Head, length, payload, checksum and tail.
                let end = 4 + length;
                if self.heard.len() < end + 3 {
                    return None;
                }
                if self.heard[end..end + 2] == crc(&self.heard[..end]).to_be_bytes() {
                    let line = from_robot(&self.heard[4..end]);
                    self.heard.drain(..end + 3);
                    return Some(line);
                }
            }
            self.heard.remove(0);
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The check value that the CRC's catalogue gives, and whole frames worked
    /// out apart from this code.
    #[test]
    fn a_frame_carries_its_length_and_checksum() {
        assert_eq!(crc(b"123456789"), 0x4b37);
        let frames = [
            ("clean", "6801000504ffff70014f1197"),
            ("dock", "6801000504ffff70024e5197"),
        ];
        for (command, bytes) in frames {
            let made = frame(&payload(command).unwrap());
            assert_eq!(
                made.iter()
                    .map(|byte| format!("{byte:02x}"))
                    .collect::<String>(),
                bytes,
                "{command}"
            );
        }
    }

    #[test]
    fn every_command_listed_has_a_payload_and_no_other() {
        assert!(COMMANDS.iter().all(|command| payload(command.id).is_some()));
        assert_eq!(
            COMMANDS
                .iter()
                .map(|command| command.id)
                .collect::<Vec<_>>(),
            ["clean", "dock"]
        );
        assert_eq!(payload("pause"), None);
    }

    fn heard(radio: &mut Radio, bytes: &[u8]) -> Vec<String> {
        bytes.iter().filter_map(|&byte| radio.hear(byte)).collect()
    }

    #[test]
    fn what_the_robot_sends_is_told_frame_by_frame() {
        let mut radio = Radio::new(Point(0));
        let accepted = [0x68, 0x01, 0x00, 0x01, 0x50, 0x99, 0x45, 0x97];
        assert_eq!(
            heard(&mut radio, &accepted),
            ["from the robot: accepted (50)"]
        );
        // Noise before a frame, a head that does not go on, and a frame whose
        // checksum is wrong are passed over; the last byte is not checked.
        let mut stream = vec![0x00, 0x68, 0x68, 0x02];
        let mut bad = frame(&[0x50]);
        bad[5] ^= 1;
        stream.extend(bad);
        stream.extend(frame(&[0x06]));
        *stream.last_mut().unwrap() = 0;
        stream.extend(frame(&[0x02, 0x00, 0x01]));
        assert_eq!(
            heard(&mut radio, &stream),
            [
                "from the robot: bad checksum (06)",
                "from the robot: 3 bytes (02 00 01)"
            ]
        );
    }
}
