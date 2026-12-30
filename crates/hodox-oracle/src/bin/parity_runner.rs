//! Print target metadata and one comparable digest per line.
#![forbid(unsafe_code)]

use hodox_oracle::parity::run_gate_a_parity;
use std::env::consts::{ARCH, OS};
use verim::simd::{SimdLevel, SimdMode};

fn main() {
    let report = run_gate_a_parity();
    let simd = if cfg!(target_feature = "simd128") {
        "simd128"
    } else if cfg!(target_feature = "neon") {
        "neon"
    } else if cfg!(target_feature = "avx2") {
        "avx2"
    } else if cfg!(target_feature = "sse2") {
        "sse2"
    } else {
        "scalar"
    };
    let os = if cfg!(target_os = "wasi") { "wasi" } else { OS };
    println!("target={ARCH}-{os}+{simd}");
    println!(
        "wide4={:?} auto={:?}",
        SimdLevel::resolve(SimdMode::Wide4),
        SimdLevel::detect()
    );
    for (key, digest) in [
        ("scenario_1", report.scenario_1),
        ("scenario_2", report.scenario_2),
        ("scenario_3", report.scenario_3),
        ("scenario_4", report.scenario_4),
        ("scenario_5", report.scenario_5),
        ("gate_a_digest", report.gate_a_digest),
    ] {
        print!("{key}=");
        for byte in digest {
            print!("{byte:02x}");
        }
        println!();
    }
}
