// SPDX-License-Identifier: Apache-2.0
use super::*;
use std::{cell::RefCell, collections::VecDeque, rc::Rc};

/// The text a reader of lines answers with.
#[derive(Clone, Default)]
struct Said(Rc<RefCell<Vec<u8>>>);

impl Write for Said {
    fn write(&mut self, bytes: &[u8]) -> std::io::Result<usize> {
        self.0.borrow_mut().extend_from_slice(bytes);
        Ok(bytes.len())
    }

    fn flush(&mut self) -> std::io::Result<()> {
        Ok(())
    }
}

impl Said {
    fn take(&self) -> String {
        String::from_utf8(std::mem::take(&mut *self.0.borrow_mut())).unwrap()
    }
}

const NOW: VirtualTime = VirtualTime(1_000_000);

/// A reader of `lines`, past the run it starts with.
fn reader(lines: &[&str]) -> (Lines<impl FnMut() -> Option<String>, Said>, Said) {
    let mut queue: VecDeque<String> = lines.iter().map(|line| line.to_string()).collect();
    let said = Said::default();
    let mut reader = Lines::new(move || queue.pop_front(), said.clone(), Vec::new(), SlotId("mcu".into()), Default::default());
    assert!(matches!(reader.try_next(NOW), Ok(Command::Run(RunUntil { deadline: None, reaching: None }))));
    (reader, said)
}

#[test]
fn a_run_pauses_and_resumes_and_keeps_a_pause_time_given_meanwhile() {
    let (mut reader, said) = reader(&["resume", "pause", "pause", "pause-at 5", "resume"]);
    // A run that goes needs no resume.
    assert!(matches!(reader.try_next(NOW), Ok(Command::Pause(PauseCause::Requested))));
    assert_eq!(said.take(), "");
    reader.done(Done::Paused);
    assert_eq!(said.take(), "CONTROL_PAUSE on\n");
    let Ok(Command::Run(RunUntil { deadline, .. })) = reader.try_next(NOW) else { panic!("no run") };
    assert_eq!(deadline, Some(VirtualTime(5)));
    assert_eq!(said.take(), "CONTROL_PAUSE off\n");
    assert!(matches!(reader.try_next(NOW), Err(TryRecvError::Empty)));
}

#[test]
fn a_fault_is_answered_with_the_number_of_its_line() {
    let (mut reader, said) = reader(&["fault 9 2000000 - lift robot on", "fault 7 - - nothing robot on"]);
    let Ok(Command::Inject { id, injection }) = reader.try_next(NOW) else { panic!("no fault") };
    assert_eq!(injection.when, Landing::At(VirtualTime(2_000_000)));
    assert!(matches!(reader.try_next(NOW), Err(TryRecvError::Empty)));
    assert_eq!(said.take(), format!("CONTROL_ERROR {}\n", linux::FAULT_USAGE));
    reader.done(Done::Applied { id, at: VirtualTime(2_000_000) });
    assert_eq!(said.take(), "CONTROL_FAULT id=9 at_ns=2000000\n");
    // Said once.
    reader.done(Done::Applied { id, at: VirtualTime(3_000_000) });
    assert_eq!(said.take(), "");
}

#[test]
fn an_inspection_is_answered_when_the_loop_has_read() {
    let (mut reader, said) = reader(&["inspect regs", "bogus"]);
    let Ok(Command::Inspect { slot, reply, .. }) = reader.try_next(NOW) else { panic!("no inspection") };
    assert_eq!(slot, SlotId("mcu".into()));
    reply.send(Ok(Inspected::Registers(vec![("pc".into(), 4)]))).unwrap();
    assert!(matches!(reader.try_next(NOW), Err(TryRecvError::Empty)));
    let text = said.take();
    assert!(text.starts_with("CONTROL_INSPECT ok pc=4\nCONTROL_ERROR expected key"), "{text}");
}

#[test]
fn replies_to_the_trace_and_the_deadline() {
    let (mut reader, said) = reader(&["trace on"]);
    assert!(matches!(reader.try_next(NOW), Ok(Command::Trace(true))));
    reader.done(Done::Traced(true));
    reader.done(Done::DeadlineReached { at: VirtualTime(1_000_000_000) });
    assert_eq!(said.take(), "CONTROL_TRACE on\nCONTROL_DEADLINE ticks=24000000\n");
}
