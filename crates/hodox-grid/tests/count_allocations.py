"""Run zero_alloc.rs against the locked verim test allocator outside Cargo's test harness.

Run with CARGO_TARGET_DIR set, from the workspace or package directory. Cargo's
unsafe_code forbid applies even to integration tests. Only the existing upstream
allocator fixture implements GlobalAlloc. No extra package or manifest is needed.
"""

import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile


HERE = Path(__file__).resolve().parent


def main():
    target = Path(os.environ["CARGO_TARGET_DIR"]).resolve()
    build = subprocess.check_output(
        ["cargo", "build", "--locked", "-p", "hodox-grid", "--message-format=json", *sys.argv[1:]],
        text=True,
    )
    libs = {item["target"]["name"]: item for item in map(json.loads, build.splitlines())
            if item["reason"] == "compiler-artifact"}
    fixture = Path(libs["verim"]["manifest_path"]).parent / "tests/allocations.rs"
    source = fixture.read_text(encoding="utf-8")
    # Isolate the upstream type and impl, without its own test entry point.
    counter = source[source.index("struct CountingSystem("):source.index("#[global_allocator]")]
    counter = """
use std::alloc::{GlobalAlloc, Layout, System};
use core::sync::atomic::{AtomicUsize, Ordering};
""" + "pub " + counter + """
impl CountingSystem {
    pub const fn new() -> Self { Self(AtomicUsize::new(0)) }
    pub fn bytes(&self) -> usize { self.0.load(Ordering::Relaxed) }
}
"""
    grid = libs["hodox_grid"]["filenames"][0]
    dirs = {Path(f).parent for lib in libs.values() for f in lib["filenames"]}
    with tempfile.TemporaryDirectory(dir=target) as folder:
        library = Path(folder) / "libverim_counter.rlib"
        binary = Path(folder) / ("zero_alloc.exe" if os.name == "nt" else "zero_alloc")
        subprocess.run(["rustc", "--edition=2024", "--crate-name=verim_counter", "--crate-type=rlib",
                        "-o", library, "-"], input=counter, text=True, check=True)
        subprocess.run(["rustc", "--edition=2024", "--forbid=unsafe_code", HERE / "zero_alloc.rs",
                        "--extern", f"hodox_grid={grid}", "--extern", f"verim_counter={library}",
                        *(f"-Ldependency={d}" for d in sorted(dirs)), "-o", binary], check=True)
        subprocess.run([binary], check=True)


if __name__ == "__main__":
    main()
