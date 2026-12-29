#![no_main]
#![forbid(unsafe_code)]

use hodox_fuzz::{corpus, fuzz_tier1_carve};

libfuzzer_sys::fuzz_target!(|data: &[u8]| corpus::exercise(data, fuzz_tier1_carve, corpus::tier1));
