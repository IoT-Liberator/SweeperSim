// SPDX-License-Identifier: Apache-2.0
use super::*;

fn fails(run: impl FnOnce() + std::panic::UnwindSafe) -> String {
    let panic = std::panic::catch_unwind(run).expect_err("not caught");
    panic.downcast_ref::<String>().cloned().unwrap_or_default()
}

#[test]
fn a_reader_that_panics_is_shown_the_smallest_input_that_does_it() {
    let why = fails(|| {
        Fuzz::new("cut").run(&[b"length 12: hello world!"], |input| {
            if input.starts_with(b"len") {
                let _ = input[11];
            }
        });
    });
    assert!(why.starts_with("cut: Panic on 3 bytes: b\"len\""), "{why}");
}

#[test]
fn a_reader_that_takes_what_a_number_says_is_caught() {
    let why = fails(|| {
        Fuzz::new("greedy").memory(1 << 20).run(&[b"16"], |input| {
            let wanted = std::str::from_utf8(input)
                .ok()
                .and_then(|t| t.parse::<usize>().ok());
            std::hint::black_box(Vec::<u8>::with_capacity(wanted.unwrap_or(0).min(1 << 25)));
        });
    });
    assert!(why.starts_with("greedy: Memory("), "{why}");
}

#[test]
fn the_same_inputs_are_made_every_time() {
    let made = || {
        let mut rng = Rng::new(7);
        (0..100)
            .map(|_| mutate::changed(&mut rng, &[b"abc 123 def"], false))
            .collect::<Vec<_>>()
    };
    assert_eq!(made(), made());
}
