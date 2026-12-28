//! Canonical, domain-separated simulation digests.
//!
//! Give each record type its own stable domain. Feed [`CanonicalHasher::field`]
//! in logical key order and encode numbers explicitly. Iteration order, padding
//! and transient handles can otherwise leak into a replay comparison.

/// BLAKE3 with explicit field framing and a stable domain.
#[derive(Debug, Clone)]
pub struct CanonicalHasher(blake3::Hasher);
impl CanonicalHasher {
    /// Separate incompatible schemas by domain and version.
    pub fn new(domain: &str) -> Self {
        let mut h = Self(blake3::Hasher::new_derive_key("hodox canonical state v1"));
        h.field(domain.as_bytes());
        h
    }

    /// Append a length-prefixed field in canonical byte order.
    pub fn field(&mut self, bytes: &[u8]) {
        self.0
            .update(&(bytes.len() as u64).to_le_bytes())
            .update(bytes);
    }

    /// Obtain the digest without consuming the stream.
    pub fn finish(&self) -> [u8; 32] {
        *self.0.finalize().as_bytes()
    }
}
