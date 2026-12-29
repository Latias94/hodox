#![no_main]
#![forbid(unsafe_code)]

use hodox_fuzz::{corpus, fuzz_hodxdl_decode};

libfuzzer_sys::fuzz_target!(|data: &[u8]| corpus::exercise(
    data,
    fuzz_hodxdl_decode,
    corpus::hodxdl
));
