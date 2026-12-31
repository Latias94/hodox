//! Shared HODX primitives. The payload starts with a u8 directory count, then
//! (u8 tag, u64 length) entries and tightly packed bodies in ascending tag order.
//! Integers are little endian. Collection counts are u64, including on Wasm.
use crate::{BinaryBudget, CookError, CookedEnvelope};
use alloc::{
    boxed::Box,
    collections::{BTreeMap, BTreeSet},
    string::String,
    vec::Vec,
};
use hodox::{
    filter::*,
    identity::*,
    math::is_canonical_finite_f64,
    wire::{EnvelopeHeader, WireError, WireProtocol},
};

pub(crate) type Result<T> = core::result::Result<T, CookError>;

pub(crate) trait EncodeSink {
    fn put(&mut self, bytes: &[u8]);
    fn push(&mut self, byte: u8) {
        self.put(&[byte]);
    }
}
impl EncodeSink for Vec<u8> {
    fn put(&mut self, bytes: &[u8]) {
        self.extend_from_slice(bytes);
    }
}
struct ByteCount(u64);
impl EncodeSink for ByteCount {
    fn put(&mut self, bytes: &[u8]) {
        self.0 += bytes.len() as u64;
    }
}

// Coalesce small scalar writes on the stack. The hasher sees exactly the same
// stream as the vector sink, including the header and section directory.
struct HashWriter {
    hash: blake3::Hasher,
    buffer: [u8; 1024],
    used: usize,
}
impl EncodeSink for HashWriter {
    fn put(&mut self, bytes: &[u8]) {
        if bytes.len() > self.buffer.len() - self.used {
            self.hash.update(&self.buffer[..self.used]);
            self.used = 0;
            if bytes.len() >= self.buffer.len() {
                self.hash.update(bytes);
                return;
            }
        }
        let end = self.used + bytes.len();
        self.buffer[self.used..end].copy_from_slice(bytes);
        self.used = end;
    }
}

// The directory precedes every body. Measure with the same Wire implementation
// used to emit the bytes. HODXDL has the most sections of the three schemas.
#[derive(Default)]
struct Layout {
    entries: [[u8; 9]; 13],
    count: usize,
    body_len: u64,
}
impl Layout {
    fn header(&self, protocol: WireProtocol) -> EnvelopeHeader {
        EnvelopeHeader {
            protocol,
            payload_len: 1 + 9 * self.count as u64 + self.body_len,
        }
    }
    fn directory(&self, out: &mut impl EncodeSink) {
        out.push(self.count as u8);
        for entry in &self.entries[..self.count] {
            out.put(entry);
        }
    }
}

enum Pass<'a> {
    Measure(&'a mut Layout),
    Encode(&'a mut Vec<u8>),
    Hash(&'a mut HashWriter),
}
pub(crate) struct Frame<'a>(Pass<'a>);
impl Frame<'_> {
    pub fn section(&mut self, tag: u8, value: &impl Wire) {
        match &mut self.0 {
            Pass::Measure(layout) => {
                let mut size = ByteCount(0);
                value.write(&mut size);
                let len = size.0;
                let entry = &mut layout.entries[layout.count];
                entry[0] = tag;
                entry[1..].copy_from_slice(&len.to_le_bytes());
                layout.body_len += len;
                layout.count += 1;
            }
            Pass::Encode(bytes) => value.write(*bytes),
            Pass::Hash(hash) => value.write(*hash),
        }
    }
    pub fn encode(protocol: WireProtocol, sections: impl Fn(&mut Frame<'_>)) -> Result<Vec<u8>> {
        let mut layout = Layout::default();
        sections(&mut Frame(Pass::Measure(&mut layout)));
        let header = layout.header(protocol);
        let mut bytes = Vec::new();
        bytes
            .try_reserve_exact(header.frame_len()?)
            .map_err(|_| WireError::Overflow)?;
        bytes.put(&header.encode());
        layout.directory(&mut bytes);
        sections(&mut Frame(Pass::Encode(&mut bytes)));
        debug_assert_eq!(
            bytes.len() - EnvelopeHeader::LEN,
            header.payload_len as usize
        );
        Ok(bytes)
    }
    pub fn digest(protocol: WireProtocol, sections: impl Fn(&mut Frame<'_>)) -> [u8; 32] {
        let mut layout = Layout::default();
        sections(&mut Frame(Pass::Measure(&mut layout)));
        let mut writer = HashWriter {
            hash: blake3::Hasher::new(),
            buffer: [0; 1024],
            used: 0,
        };
        writer.put(&layout.header(protocol).encode());
        layout.directory(&mut writer);
        sections(&mut Frame(Pass::Hash(&mut writer)));
        writer.hash.update(&writer.buffer[..writer.used]);
        *writer.hash.finalize().as_bytes()
    }
}

pub(crate) struct Sections<'a, 'b> {
    directory: &'a [u8],
    body: Reader<'a, 'b>,
}
impl<'a, 'b> Sections<'a, 'b> {
    pub fn new(
        bytes: &'a [u8],
        budget: &'b mut BinaryBudget,
        protocol: WireProtocol,
    ) -> Result<Self> {
        let frame = CookedEnvelope::decode(bytes, budget)?;
        if frame.protocol != protocol {
            return Err(CookError::WrongProtocol);
        }
        let mut body = Reader {
            bytes: frame.payload,
            budget,
        };
        let count = usize::from(u8::read(&mut body)?);
        let directory = body.take(count.checked_mul(9).ok_or(WireError::Overflow)?)?;
        if directory
            .as_chunks::<9>()
            .0
            .iter()
            .map(|entry| entry[0])
            .try_fold(0, |prev, t| (t > prev).then_some(t))
            .is_none()
        {
            return Err(CookError::InvalidSection);
        }
        Ok(Self { directory, body })
    }
    pub fn has(&self, tag: u8) -> bool {
        self.directory.first() == Some(&tag)
    }
    pub fn read<T: Wire>(&mut self, tag: u8) -> Result<T> {
        if !self.has(tag) {
            return Err(CookError::InvalidSection);
        }
        let mut dir = Reader {
            bytes: self.directory,
            budget: self.body.budget,
        };
        dir.take(1)?;
        let len = dir.len()?;
        self.directory = dir.bytes;
        let mut section = Reader {
            bytes: self.body.take(len)?,
            budget: self.body.budget,
        };
        let value = T::read(&mut section)?;
        if !section.bytes.is_empty() {
            return Err(WireError::TrailingBytes.into());
        }
        Ok(value)
    }
    pub fn finish(self) -> Result<()> {
        if !self.directory.is_empty() {
            return Err(CookError::InvalidSection);
        }
        if !self.body.bytes.is_empty() {
            return Err(WireError::TrailingBytes.into());
        }
        Ok(())
    }
}

// alloc's B=6 tree has 11 key/value slots per node. Bound every node as
// internal (12 child pointers), plus four words for the parent pointer,
// parent index, length and padding. All wire types have alignment <= 8.
// Insertions only split nodes. The root holds at least one entry and every
// other node holds at least five, including immediately after a split.
pub(crate) fn tree_bytes<T>(entries: usize) -> Result<usize> {
    if entries == 0 {
        return Ok(0);
    }
    let nodes = 1 + (entries - 1) / 5;
    size_of::<T>()
        .checked_mul(11)
        .and_then(|slots| slots.checked_add(16 * size_of::<usize>()))
        .and_then(|node| node.checked_mul(nodes))
        .ok_or(WireError::Overflow.into())
}

pub(crate) struct Reader<'a, 'b> {
    bytes: &'a [u8],
    budget: &'b mut BinaryBudget,
}
impl<'a> Reader<'a, '_> {
    pub(crate) fn charge(&mut self, bytes: usize) -> Result<()> {
        self.budget.charge(bytes as u64).map_err(Into::into)
    }
    fn take(&mut self, n: usize) -> Result<&'a [u8]> {
        let (head, tail) = self.bytes.split_at_checked(n).ok_or(WireError::Truncated)?;
        self.bytes = tail;
        Ok(head)
    }
    fn len(&mut self) -> Result<usize> {
        usize::try_from(u64::read(self)?).map_err(|_| WireError::Overflow.into())
    }
    // Charge decoded storage in addition to the frame, before allocating. The
    // minimum encoded size prevents a tiny body from requesting a huge reserve.
    fn count<T: Wire>(&mut self, storage: fn(usize) -> Result<usize>) -> Result<usize> {
        let n = self.len()?;
        let min = n.checked_mul(T::MIN_BYTES).ok_or(WireError::Overflow)?;
        if min > self.bytes.len() {
            return Err(WireError::Truncated.into());
        }
        let bytes = storage(n)?;
        self.budget.charge(bytes as u64)?;
        Ok(n)
    }
}

fn vector_bytes<T>(n: usize) -> Result<usize> {
    n.checked_mul(size_of::<T>())
        .filter(|v| *v <= isize::MAX as usize)
        .ok_or(WireError::Overflow.into())
}

pub(crate) trait Wire: Sized {
    const MIN_BYTES: usize;
    fn write(&self, out: &mut impl EncodeSink);
    fn read(r: &mut Reader<'_, '_>) -> Result<Self>;
}
macro_rules! integer {
    ($($t:ty),*) => {$(
        impl Wire for $t {
            const MIN_BYTES: usize = size_of::<Self>();
            fn write(&self, out: &mut impl EncodeSink) {
                out.put(&self.to_le_bytes());
            }
            fn read(r: &mut Reader<'_, '_>) -> Result<Self> {
                let bytes = r.take(Self::MIN_BYTES)?.try_into().map_err(|_| WireError::Truncated)?;
                Ok(Self::from_le_bytes(bytes))
            }
        }
    )*};
}
integer!(u8, u16, u32, i32, u64);
impl<T: Wire> Wire for Box<T> {
    const MIN_BYTES: usize = T::MIN_BYTES;
    fn write(&self, out: &mut impl EncodeSink) {
        self.as_ref().write(out)
    }
    fn read(reader: &mut Reader<'_, '_>) -> Result<Self> {
        reader.charge(size_of::<T>())?;
        Ok(Box::new(T::read(reader)?))
    }
}
impl<T: Wire + Ord> Wire for BTreeSet<T> {
    const MIN_BYTES: usize = 8;
    fn write(&self, out: &mut impl EncodeSink) {
        (self.len() as u64).write(out);
        for value in self {
            value.write(out);
        }
    }
    fn read(reader: &mut Reader<'_, '_>) -> Result<Self> {
        let count = reader.count::<T>(tree_bytes::<(T, ())>)?;
        let mut values = Self::new();
        for _ in 0..count {
            let value = T::read(reader)?;
            if values.last().is_some_and(|prior| prior >= &value) {
                return Err(CookError::NonCanonical);
            }
            values.insert(value);
        }
        Ok(values)
    }
}
impl Wire for f64 {
    const MIN_BYTES: usize = 8;
    fn write(&self, out: &mut impl EncodeSink) {
        self.to_bits().write(out)
    }
    fn read(r: &mut Reader<'_, '_>) -> Result<Self> {
        let f = Self::from_bits(u64::read(r)?);
        is_canonical_finite_f64(f)
            .then_some(f)
            .ok_or(CookError::NonCanonical)
    }
}
impl Wire for bool {
    const MIN_BYTES: usize = 1;
    fn write(&self, out: &mut impl EncodeSink) {
        out.push(*self as u8)
    }
    fn read(r: &mut Reader<'_, '_>) -> Result<Self> {
        match u8::read(r)? {
            0 => Ok(false),
            1 => Ok(true),
            _ => Err(CookError::NonCanonical),
        }
    }
}
impl<T: Wire> Wire for Option<T> {
    const MIN_BYTES: usize = 1;
    fn write(&self, out: &mut impl EncodeSink) {
        self.is_some().write(out);
        if let Some(v) = self {
            v.write(out)
        }
    }
    fn read(r: &mut Reader<'_, '_>) -> Result<Self> {
        bool::read(r)?.then(|| T::read(r)).transpose()
    }
}
impl<A: Wire, B: Wire> Wire for (A, B) {
    const MIN_BYTES: usize = A::MIN_BYTES + B::MIN_BYTES;
    fn write(&self, out: &mut impl EncodeSink) {
        self.0.write(out);
        self.1.write(out)
    }
    fn read(r: &mut Reader<'_, '_>) -> Result<Self> {
        Ok((A::read(r)?, B::read(r)?))
    }
}
impl<T: Wire + Copy + Default, const N: usize> Wire for [T; N] {
    const MIN_BYTES: usize = N * T::MIN_BYTES;
    fn write(&self, out: &mut impl EncodeSink) {
        for v in self {
            v.write(out)
        }
    }
    fn read(r: &mut Reader<'_, '_>) -> Result<Self> {
        let mut a = [T::default(); N];
        for v in &mut a {
            *v = T::read(r)?
        }
        Ok(a)
    }
}
impl<T: Wire> Wire for Vec<T> {
    const MIN_BYTES: usize = 8;
    fn write(&self, out: &mut impl EncodeSink) {
        (self.len() as u64).write(out);
        for v in self {
            v.write(out)
        }
    }
    fn read(r: &mut Reader<'_, '_>) -> Result<Self> {
        read_vec(r, usize::MAX)
    }
}
pub(crate) fn read_vec<T: Wire>(r: &mut Reader<'_, '_>, limit: usize) -> Result<Vec<T>> {
    let n = r.count::<T>(vector_bytes::<T>)?;
    if n > limit {
        return Err(CookError::NonCanonical);
    }
    let mut v = Vec::new();
    v.try_reserve_exact(n).map_err(|_| WireError::Overflow)?;
    for _ in 0..n {
        v.push(T::read(r)?);
    }
    Ok(v)
}
impl<K: Wire + Ord, V: Wire> Wire for BTreeMap<K, V> {
    const MIN_BYTES: usize = 8;
    fn write(&self, out: &mut impl EncodeSink) {
        (self.len() as u64).write(out);
        for (k, v) in self {
            k.write(out);
            v.write(out)
        }
    }
    fn read(r: &mut Reader<'_, '_>) -> Result<Self> {
        let n = r.count::<(K, V)>(tree_bytes::<(K, V)>)?;
        let mut map = Self::new();
        for _ in 0..n {
            let k = K::read(r)?;
            if map.last_key_value().is_some_and(|(prev, _)| prev >= &k) {
                return Err(CookError::NonCanonical);
            }
            map.insert(k, V::read(r)?);
        }
        Ok(map)
    }
}
impl Wire for String {
    const MIN_BYTES: usize = 8;
    fn write(&self, out: &mut impl EncodeSink) {
        (self.len() as u64).write(out);
        out.put(self.as_bytes())
    }
    fn read(r: &mut Reader<'_, '_>) -> Result<Self> {
        let n = r.count::<u8>(vector_bytes::<u8>)?;
        Ok(core::str::from_utf8(r.take(n)?)
            .map_err(|_| CookError::NonCanonical)?
            .into())
    }
}
// A record declaration fixes field order for reading, writing and preflight.
macro_rules! record {
    ($name:ty, $($field:ident : $t:ty),+ $(,)?) => {
        impl Wire for $name {
            const MIN_BYTES: usize = 0 $(+ <$t as Wire>::MIN_BYTES)+;
            fn write(&self, out: &mut impl EncodeSink) {
                $(self.$field.write(out);)+
            }
            fn read(r: &mut Reader<'_, '_>) -> Result<Self> {
                Ok(Self { $($field: <$t as Wire>::read(r)?),+ })
            }
        }
    };
}
pub(crate) use record;
macro_rules! ids {
    ($($name:ident : $t:ty),* $(,)?) => {$(
        impl Wire for $name {
            const MIN_BYTES: usize = <$t as Wire>::MIN_BYTES;
            fn write(&self, out: &mut impl EncodeSink) {
                self.0.write(out)
            }
            fn read(r: &mut Reader<'_, '_>) -> Result<Self> {
                Ok(Self(<$t>::read(r)?))
            }
        }
    )*};
}
ids!(
    OffMeshKind: u32,
    IslandId: u64,
    IslandIncarnation: u64,
    SurfaceSheetId: u32,
    LogicalFaceId: u64,
    OffMeshLinkId: u64,
    TileVariantId: u16,
    ObstacleId: u64,
    CoupledGroupId: u64,
    TileEpoch: u64,
    TopologyRevision: u64,
    PoseRevision: u64,
    AdmissionRevision: u64,
);
record!(
    SurfaceKey,
    island: IslandId,
    incarnation: IslandIncarnation,
    tile: TileCoord,
    sheet: SurfaceSheetId,
    face: LogicalFaceId,
);
impl Wire for TileCoord {
    const MIN_BYTES: usize = 8;
    fn write(&self, out: &mut impl EncodeSink) {
        (self.0, self.1).write(out)
    }
    fn read(r: &mut Reader<'_, '_>) -> Result<Self> {
        Ok(Self(i32::read(r)?, i32::read(r)?))
    }
}
impl Wire for NavAreaId {
    const MIN_BYTES: usize = 1;
    fn write(&self, out: &mut impl EncodeSink) {
        out.push(self.index() as u8)
    }
    fn read(r: &mut Reader<'_, '_>) -> Result<Self> {
        Self::new(u8::read(r)?).ok_or(CookError::InvalidReference)
    }
}
impl Wire for OffMeshLinkPolicy {
    const MIN_BYTES: usize = 1;
    fn write(&self, out: &mut impl EncodeSink) {
        out.push(*self as u8)
    }
    fn read(r: &mut Reader<'_, '_>) -> Result<Self> {
        match u8::read(r)? {
            0 => Ok(Self::Open),
            1 => Ok(Self::DrainOnly),
            2 => Ok(Self::Closed),
            _ => Err(CookError::NonCanonical),
        }
    }
}

#[test]
fn measured_header_covers_directory_and_body() {
    for protocol in [
        WireProtocol::Bundle,
        WireProtocol::Checkpoint,
        WireProtocol::Delta,
    ] {
        let sections = |frame: &mut Frame<'_>| frame.section(1, &42u32);
        let bytes = Frame::encode(protocol, sections).unwrap();
        assert_eq!(
            EnvelopeHeader::decode(&bytes).unwrap(),
            EnvelopeHeader {
                protocol,
                payload_len: 14
            }
        );
        assert_eq!(
            Frame::digest(protocol, sections),
            *blake3::hash(&bytes).as_bytes()
        );
    }
}
