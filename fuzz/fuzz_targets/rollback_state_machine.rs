#![no_main]
#![forbid(unsafe_code)]

use hodox_fuzz::{corpus, fuzz_rollback_state_machine};

libfuzzer_sys::fuzz_target!(|data: &[u8]| corpus::exercise(
    data,
    fuzz_rollback_state_machine,
    corpus::rollback
));
