// SPDX-License-Identifier: MIT OR Apache-2.0
//! The command loop of a worker process: what each of the host's commands does
//! with the board it runs.

use crate::endpoint::{IpcError, Worker};
use crate::proto::{
    op, status, BoardStatus, BoardText, DrainReply, PointValue, QuantumReply, QuantumRequest, Regs,
};
use crate::Envelope;
use sweepersim_error::Error;

/// The board that a worker runs. An error is told to the host as text.
pub trait Served {
    fn quantum(
        &mut self,
        request: &QuantumRequest,
        worker: &mut Worker,
    ) -> Result<QuantumReply, Error>;
    /// Take what the host has put in the receive ring.
    fn deliver(&mut self, worker: &mut Worker) -> Result<BoardStatus, Error>;
    /// Send what waits for the transmit ring; how much still waits.
    fn drain(&mut self, worker: &mut Worker) -> Result<u64, Error>;
    fn regs(&self) -> Result<Regs, Error>;
    /// Look a point up, put a value on it or read it, as `opcode` says.
    fn point(&mut self, opcode: u32, command: &Envelope) -> Result<PointValue, Error>;
    /// The answer to a command of another generation than the current one.
    fn stale(_asked: u32, _current: u32) -> String {
        "stale generation".into()
    }
}

/// Serve the host until it sends `SHUTDOWN` or goes away. `open` makes the
/// board of an `INIT` from its text.
pub fn serve<B: Served>(
    worker: &mut Worker,
    mut open: impl FnMut(&Worker, &str) -> Result<(B, BoardStatus), Error>,
) -> Result<(), IpcError> {
    let mut board: Option<B> = None;
    loop {
        let command = *worker.next()?;
        let opcode = command.opcode;
        if !matches!(opcode, op::INIT | op::SHUTDOWN) && command.generation != worker.generation() {
            let why = B::stale(command.generation, worker.generation());
            worker.reply_text(status::STALE_GENERATION, &why)?;
            continue;
        }
        if opcode == op::SHUTDOWN {
            drop(board.take());
            worker.reply_empty(status::OK)?;
            worker.mark_exited();
            return Ok(());
        }
        if opcode == op::INIT {
            if command.generation <= worker.generation() {
                worker.reply_text(status::BAD_REQUEST, "INIT needs a newer generation")?;
                continue;
            }
            worker.set_generation(command.generation);
            // The old board closes before the new one maps the same RAM.
            drop(board.take());
            let text = command.get::<BoardText>().as_string();
            match open(worker, &text) {
                Ok((opened, reply)) => {
                    board = Some(opened);
                    worker.reply(status::OK, &reply)?;
                }
                Err(e) => worker.reply_text(status::ENGINE_ERROR, &e.to_string())?,
            }
            continue;
        }
        // Debug operations are reserved; any other opcode is unknown. Neither
        // ends the worker.
        if !matches!(
            opcode,
            op::RUN_QUANTUM
                | op::DELIVER
                | op::DRAIN
                | op::READ_REGS
                | op::POINT
                | op::SET_POINT
                | op::GET_POINT
        ) {
            worker.reply_empty(status::UNSUPPORTED)?;
            continue;
        }
        let Some(board) = board.as_mut() else {
            worker.reply_empty(status::NOT_INITIALIZED)?;
            continue;
        };
        match opcode {
            op::RUN_QUANTUM => match board.quantum(&command.get(), worker) {
                Ok(reply) => worker.reply(status::OK, &reply)?,
                Err(e) => worker.reply_text(status::ENGINE_ERROR, &e.to_string())?,
            },
            op::DELIVER => match board.deliver(worker) {
                Ok(reply) => worker.reply(status::OK, &reply)?,
                Err(e) => worker.reply_text(status::BAD_REQUEST, &e.to_string())?,
            },
            op::DRAIN => match board.drain(worker) {
                Ok(waiting) => worker.reply(status::OK, &DrainReply { waiting })?,
                Err(e) => worker.reply_text(status::BAD_REQUEST, &e.to_string())?,
            },
            op::READ_REGS => match board.regs() {
                Ok(regs) => worker.reply(status::OK, &regs)?,
                Err(e) => worker.reply_text(status::ENGINE_ERROR, &e.to_string())?,
            },
            _ => match board.point(opcode, &command) {
                Ok(reply) => worker.reply(status::OK, &reply)?,
                Err(e) => worker.reply_text(status::BAD_REQUEST, &e.to_string())?,
            },
        }
    }
}
