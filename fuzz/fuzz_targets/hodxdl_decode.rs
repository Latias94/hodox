#![no_main]
#![forbid(unsafe_code)]

libfuzzer_sys::fuzz_target!(|data: &[u8]| hodox_fuzz::fuzz_hodxdl_decode(data));
