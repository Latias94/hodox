//! Offline structural and bit-level comparison of portable checkpoints and M0 frames.

use crate::CookedEnvelope;
use alloc::vec::Vec;
use hodox::wire::WireProtocol;

/// One differing field or payload byte. Missing data stays distinct from zero.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum FieldDiff {
    /// Different payload schemas.
    Protocol(WireProtocol, WireProtocol),
    /// Different declared payload lengths.
    Length(u64, u64),
    /// Offset and original bytes for bit inspection.
    Payload(usize, Option<u8>, Option<u8>),
}

/// Header differences followed by payload differences in offset order.
#[derive(Debug, Default, Clone, PartialEq, Eq)]
pub struct CheckpointDiff(pub Vec<FieldDiff>);
/// Report all differences without encoding temporary frames.
pub fn diff_envelopes(a: CookedEnvelope<'_>, b: CookedEnvelope<'_>) -> CheckpointDiff {
    let mut fields = Vec::new();
    if a.protocol != b.protocol {
        fields.push(FieldDiff::Protocol(a.protocol, b.protocol));
    }
    if a.payload.len() != b.payload.len() {
        fields.push(FieldDiff::Length(
            a.header().payload_len,
            b.header().payload_len,
        ));
    }
    for i in 0..a.payload.len().max(b.payload.len()) {
        let x = a.payload.get(i).copied();
        let y = b.payload.get(i).copied();
        if x != y {
            fields.push(FieldDiff::Payload(i, x, y));
        }
    }
    CheckpointDiff(fields)
}

use crate::{
    ActiveVariant, AuthoredLink, DirtyEntry, DynamicObstacle, PortableCheckpoint, StagedProgress,
    codec::Wire,
};
use alloc::{collections::BTreeMap, format, string::String};
use core::fmt::Debug;

/// Presence and equality are independent. Missing values never stand for zero.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DiffKind {
    /// Only the right checkpoint has this key.
    MissingLeft,
    /// Only the left checkpoint has this key.
    MissingRight,
    /// Both values exist and their bits differ.
    Changed,
}
/// One differing logical value. Byte vectors preserve the little-endian wire bits.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CheckpointDifference {
    /// Checkpoint section name.
    pub section: &'static str,
    /// Logical key, nested field and optional component index.
    pub path: String,
    /// Presence or bitwise change.
    pub kind: DiffKind,
    /// Original field or missing-record value bytes.
    pub left_bits: Option<Vec<u8>>,
    /// Replacement field or added-record value bytes.
    pub right_bits: Option<Vec<u8>>,
}
/// All differing fields in canonical section and logical key order.
#[derive(Debug, Default, Clone, PartialEq, Eq)]
pub struct CheckpointFieldDiff(pub Vec<CheckpointDifference>);
fn bits<T: Wire>(v: &T) -> Vec<u8> {
    let mut bytes = Vec::new();
    v.write(&mut bytes);
    bytes
}
struct Report<'a> {
    section: &'static str,
    fields: &'a mut Vec<CheckpointDifference>,
}
impl Report<'_> {
    fn field<T: Wire>(&mut self, path: String, a: Option<&T>, b: Option<&T>) {
        let left_bits = a.map(bits);
        let right_bits = b.map(bits);
        if left_bits == right_bits {
            return;
        }
        let kind = match (a, b) {
            (None, _) => DiffKind::MissingLeft,
            (_, None) => DiffKind::MissingRight,
            _ => DiffKind::Changed,
        };
        self.fields.push(CheckpointDifference {
            section: self.section,
            path,
            kind,
            left_bits,
            right_bits,
        });
    }
    fn array<T: Wire>(&mut self, path: &str, a: &[T], b: &[T]) {
        for i in 0..a.len().max(b.len()) {
            self.field(format!("{path}[{i}]"), a.get(i), b.get(i))
        }
    }
}
impl CheckpointFieldDiff {
    /// Whether no logical fields differ.
    pub fn is_empty(&self) -> bool {
        self.0.is_empty()
    }
    fn map<K: Debug + Ord, V: Wire>(
        &mut self,
        section: &'static str,
        a: &BTreeMap<K, V>,
        b: &BTreeMap<K, V>,
        compare: impl Fn(&mut Report<'_>, &str, &V, &V),
    ) {
        let mut r = Report {
            section,
            fields: &mut self.0,
        };
        let mut left = a.keys().peekable();
        let mut right = b.keys().peekable();
        while let Some(&key) = left.peek().into_iter().chain(right.peek()).min() {
            if left.peek() == Some(&key) {
                left.next();
            }
            if right.peek() == Some(&key) {
                right.next();
            }
            let path = format!("[{key:?}]");
            match (a.get(key), b.get(key)) {
                (Some(x), Some(y)) => compare(&mut r, &path, x, y),
                (x, y) => r.field(path, x, y),
            }
        }
    }
}
fn scalar<T: Wire>(r: &mut Report<'_>, path: &str, x: &T, y: &T) {
    r.field(path.into(), Some(x), Some(y))
}
macro_rules! fields {
    ($r:ident, $prefix:expr, $x:ident, $y:ident, $($field:ident),+) => {{
        let prefix = $prefix;
        $(scalar($r, &format!("{prefix}{}", stringify!($field)), &$x.$field, &$y.$field);)+
    }};
}
fn variant(r: &mut Report<'_>, p: &str, x: &ActiveVariant, y: &ActiveVariant) {
    fields!(r, format!("{p}."), x, y, variant, epoch)
}
fn link(r: &mut Report<'_>, p: &str, x: &AuthoredLink, y: &AuthoredLink) {
    r.array(&format!("{p}.start"), &x.start, &y.start);
    r.array(&format!("{p}.end"), &x.end, &y.end);
    fields!(
        r,
        format!("{p}."),
        x,
        y,
        bidirectional,
        cost_multiplier,
        area,
        tag,
        traversal,
        max_snap_distance
    )
}
fn obstacle(r: &mut Report<'_>, p: &str, x: &DynamicObstacle, y: &DynamicObstacle) {
    fields!(r, format!("{p}."), x, y, island);
    for i in 0..x.footprint.len().max(y.footprint.len()) {
        let path = format!("{p}.footprint[{i}]");
        match (x.footprint.get(i), y.footprint.get(i)) {
            (Some(a), Some(b)) => r.array(&path, a, b),
            (a, b) => r.field(path, a, b),
        }
    }
    r.array(&format!("{p}.heights"), &x.heights, &y.heights)
}
fn dirty(r: &mut Report<'_>, p: &str, x: &DirtyEntry, y: &DirtyEntry) {
    fields!(
        r,
        format!("{p}."),
        x,
        y,
        waiting_age,
        coupled_group,
        generation
    )
}
fn staged(r: &mut Report<'_>, p: &str, x: &StagedProgress, y: &StagedProgress) {
    fields!(r, format!("{p}."), x, y, generation, completed, total);
    r.array(
        &format!("{p}.result_digest"),
        &x.result_digest,
        &y.result_digest,
    )
}
/// Compare by logical key so insertions cannot shift the paths of later records.
pub fn diff_checkpoints(
    left: &PortableCheckpoint,
    right: &PortableCheckpoint,
) -> CheckpointFieldDiff {
    let mut out = CheckpointFieldDiff::default();
    let x = &left.meta;
    let y = &right.meta;
    let r = &mut Report {
        section: "META",
        fields: &mut out.0,
    };
    fields!(r, "", x, y, dimension);
    r.array("bundle_digest", &x.bundle_digest, &y.bundle_digest);
    r.array("origin", &x.origin, &y.origin);
    fields!(
        r,
        "",
        x,
        y,
        topology,
        pose,
        admission,
        next_link_id,
        next_obstacle_id,
        connectivity_complete
    );
    out.map("VARIANTS", &left.variants, &right.variants, variant);
    out.map("LINKS", &left.links, &right.links, link);
    out.map("POLICIES", &left.policies, &right.policies, scalar);
    out.map("OBSTACLES", &left.obstacles, &right.obstacles, obstacle);
    out.map("FACE_MASKS", &left.face_masks, &right.face_masks, scalar);
    out.map("SEAM_MASKS", &left.seam_masks, &right.seam_masks, scalar);
    out.map("DIRTY_QUEUE", &left.dirty_queue, &right.dirty_queue, dirty);
    out.map("STAGED", &left.staged, &right.staged, staged);
    out
}
