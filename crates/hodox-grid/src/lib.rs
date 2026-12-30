//! Deterministic 2D discrete grid navigation for Square, Isometric and Hexagonal grids.
//!
//! Pure `#![no_std]` + `alloc` with zero unsafe code, depending only on `verim` and `blake3`.

#![forbid(unsafe_code)]
#![no_std]
#![cfg_attr(docsrs, feature(doc_cfg))]
#![doc(
    html_logo_url = "https://raw.githubusercontent.com/Latias94/hodox/main/docs/images/brand/hodox-mark-512.png",
    html_favicon_url = "https://raw.githubusercontent.com/Latias94/hodox/main/docs/images/brand/hodox-mark.svg"
)]

extern crate alloc;

pub use verim;
