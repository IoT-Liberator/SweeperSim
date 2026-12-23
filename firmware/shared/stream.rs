// SPDX-License-Identifier: Apache-2.0
// Stand-alone synthetic transport. One fixed-size binary request per cycle.
use sweepersim_fw_kernel::{stream, System};
use std::io::{self, Read, Write};

fn process(mut input: impl Read, mut output: impl Write) -> io::Result<()> {
    let mut system = System::new(BOARD);
    let mut frame = [0u8; stream::FRAME_BYTES];
    loop {
        if input.read(&mut frame[..1])? == 0 {
            return Ok(());
        }
        input.read_exact(&mut frame[1..])?;
        let (s, request) = stream::decode(&frame).ok_or(io::ErrorKind::InvalidData)?;
        let reply = system
            .step(&s, &request)
            .map_err(|_| io::ErrorKind::InvalidData)?;
        output.write_all(&stream::encode(&reply))?;
        output.flush()?;
    }
}
fn main() -> io::Result<()> {
    process(io::stdin().lock(), io::stdout().lock())
}
