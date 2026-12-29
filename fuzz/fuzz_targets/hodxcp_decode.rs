#![no_main]
#![forbid(unsafe_code)]

use hodox_fuzz::{corpus, fuzz_hodxcp_decode};

libfuzzer_sys::fuzz_target!(|data: &[u8]| corpus::exercise(
    data,
    fuzz_hodxcp_decode,
    corpus::hodxcp
));
