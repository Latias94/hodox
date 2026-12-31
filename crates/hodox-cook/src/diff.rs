//! Offline structural and bit-level comparison of portable checkpoints and M0 frames.

mod envelope;

pub use envelope::{CheckpointDiff, FieldDiff, diff_envelopes};

use crate::{checkpoint::*, codec::Wire};
use alloc::vec::Vec;
use alloc::{
    collections::{BTreeMap, BTreeSet},
    format,
    string::String,
};
use core::fmt::Debug;
use hodox::seam::SeamBinding;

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
    prefix: &'static str,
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
            path: format!("{}{path}", self.prefix),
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
    fn sequence<T: Wire>(
        &mut self,
        path: &str,
        left: &[T],
        right: &[T],
        compare: impl Fn(&mut Self, &str, &T, &T),
    ) {
        for index in 0..left.len().max(right.len()) {
            let path = format!("{path}[{index}]");
            self.optional(path, left.get(index), right.get(index), &compare);
        }
    }
    fn optional<T: Wire>(
        &mut self,
        path: String,
        left: Option<&T>,
        right: Option<&T>,
        compare: impl FnOnce(&mut Self, &str, &T, &T),
    ) {
        match (left, right) {
            (Some(left), Some(right)) => compare(self, &path, left, right),
            (left, right) => self.field(path, left, right),
        }
    }
    fn map<K: Debug + Ord, V: Wire>(
        &mut self,
        path: &str,
        left: &BTreeMap<K, V>,
        right: &BTreeMap<K, V>,
        compare: impl Fn(&mut Self, &str, &V, &V),
    ) {
        for (key, a, b) in merge(left, right) {
            self.optional(format!("{path}[{key:?}]"), a, b, &compare);
        }
    }
    fn set<K: Debug + Ord + Wire>(&mut self, left: &BTreeSet<K>, right: &BTreeSet<K>) {
        for (key, a, b) in merge(left.iter().map(|k| (k, k)), right.iter().map(|k| (k, k))) {
            self.field(format!("[{key:?}]"), a, b);
        }
    }
}

/// Walk the union of two strictly sorted inputs, retaining both values when
/// keys coincide. Each iterator advances once per entry without any tree probes.
pub(crate) fn merge<K: Ord + Copy, V>(
    left: impl IntoIterator<Item = (K, V)>,
    right: impl IntoIterator<Item = (K, V)>,
) -> impl Iterator<Item = (K, Option<V>, Option<V>)> {
    let mut left = left.into_iter().peekable();
    let mut right = right.into_iter().peekable();
    core::iter::from_fn(move || {
        let key = match (left.peek(), right.peek()) {
            (Some(a), Some(b)) => a.0.min(b.0),
            (Some(a), None) => a.0,
            (None, Some(b)) => b.0,
            (None, None) => return None,
        };
        let a = left.next_if(|e| e.0 == key).map(|e| e.1);
        let b = right.next_if(|e| e.0 == key).map(|e| e.1);
        Some((key, a, b))
    })
}
impl CheckpointFieldDiff {
    /// Whether no logical fields differ.
    pub fn is_empty(&self) -> bool {
        self.0.is_empty()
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
fn island(report: &mut Report<'_>, path: &str, left: &PortableIsland, right: &PortableIsland) {
    fields!(
        report,
        format!("{path}."),
        left,
        right,
        incarnation,
        yaw_rad,
        pose_revision
    );
    report.array(
        &format!("{path}.translation"),
        &left.translation,
        &right.translation,
    );
}
fn tile(report: &mut Report<'_>, path: &str, left: &PortableTileState, right: &PortableTileState) {
    fields!(report, format!("{path}."), left, right, variant, epoch);
    report.optional(
        format!("{path}.owner"),
        left.owner.as_ref(),
        right.owner.as_ref(),
        |report, path, left, right| {
            fields!(
                report,
                format!("{path}."),
                left,
                right,
                region,
                instance,
                generation
            )
        },
    );
    report.map(
        &format!("{path}.package_epochs"),
        &left.package_epochs,
        &right.package_epochs,
        scalar,
    );
    // An absent product map means no overrides. Report even the first or
    // last changed label at its individual half-edge.
    let empty = EdgeClearance::new();
    let (a, b) = (&left.variant_edge_clearance, &right.variant_edge_clearance);
    for (id, left_edges, right_edges) in merge(a, b) {
        report.map(
            &format!("{path}.variant_edge_clearance[{id:?}]"),
            left_edges.unwrap_or(&empty),
            right_edges.unwrap_or(&empty),
            scalar,
        );
    }
    report.optional(
        format!("{path}.overlay"),
        left.overlay.as_ref(),
        right.overlay.as_ref(),
        replacement,
    );
}
fn product(report: &mut Report<'_>, path: &str, left: &PortableNavTile, right: &PortableNavTile) {
    fields!(
        report,
        format!("{path}."),
        left,
        right,
        wall_clearance,
        epoch
    );
    let left_profile = left.profile;
    let right_profile = right.profile;
    for (field, left_value, right_value) in [
        ("radius", left_profile.radius(), right_profile.radius()),
        ("height", left_profile.height(), right_profile.height()),
        (
            "max_climb",
            left_profile.max_climb(),
            right_profile.max_climb(),
        ),
        (
            "max_slope_rad",
            left_profile.max_slope_rad(),
            right_profile.max_slope_rad(),
        ),
    ] {
        scalar(
            report,
            &format!("{path}.profile.{field}"),
            &left_value,
            &right_value,
        );
    }
    report.sequence(
        &format!("{path}.vertices"),
        &left.vertices,
        &right.vertices,
        |report, path, left, right| report.array(path, left, right),
    );
    report.sequence(
        &format!("{path}.triangles"),
        &left.triangles,
        &right.triangles,
        |report, path, left, right| report.array(path, left, right),
    );
    report.array(&format!("{path}.areas"), &left.areas, &right.areas);
    report.array(
        &format!("{path}.area_costs"),
        &left.area_costs,
        &right.area_costs,
    );
    report.array(
        &format!("{path}.logical_faces"),
        &left.logical_faces,
        &right.logical_faces,
    );
    report.array(&format!("{path}.sheets"), &left.sheets, &right.sheets);
    report.map(
        &format!("{path}.edge_clearance"),
        &left.edge_clearance,
        &right.edge_clearance,
        scalar,
    );
}
fn replacement(
    report: &mut Report<'_>,
    path: &str,
    left: &PortableReplacement,
    right: &PortableReplacement,
) {
    scalar(report, &format!("{path}.kind"), &left.kind(), &right.kind());
    report.optional(
        format!("{path}.origins"),
        left.origins(),
        right.origins(),
        |r, p, a, b| match (a, b) {
            (PortableFaceOrigins::Parents(x), PortableFaceOrigins::Parents(y)) => {
                r.array(&format!("{p}.parents"), x, y)
            }
            _ => scalar(r, p, a, b),
        },
    );
    report.optional(format!("{path}.tile"), left.tile(), right.tile(), product);
    report.sequence(
        &format!("{path}.seams"),
        left.seams(),
        right.seams(),
        |report, path, left, right| {
            fields!(report, format!("{path}."), left, right, border, edge);
            report.array(&format!("{path}.interval"), &left.interval, &right.interval);
        },
    );
}
fn seam(report: &mut Report<'_>, path: &str, left: &SeamBinding, right: &SeamBinding) {
    fields!(
        report,
        format!("{path}."),
        left,
        right,
        tile_a,
        edge_a,
        tile_b,
        edge_b
    );
    let left = &left.seam;
    let right = &right.seam;
    fields!(
        report,
        format!("{path}."),
        left,
        right,
        border,
        sheet,
        provenance
    );
    report.array(&format!("{path}.interval"), &left.interval, &right.interval);
    report.array(
        &format!("{path}.outgoing"),
        left.outgoing.knots(),
        right.outgoing.knots(),
    );
    report.array(
        &format!("{path}.incoming"),
        left.incoming.knots(),
        right.incoming.knots(),
    );
}
fn descriptor(r: &mut Report<'_>, p: &str, x: &PortableLinkDesc, y: &PortableLinkDesc) {
    anchor(r, &format!("{p}.start"), &x.start, &y.start);
    anchor(r, &format!("{p}.end"), &x.end, &y.end);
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
fn anchor(report: &mut Report<'_>, path: &str, left: &PortableAnchor, right: &PortableAnchor) {
    let island = |anchor| match anchor {
        PortableAnchor::World(_) => None,
        PortableAnchor::IslandLocal { island, .. } => Some(island),
    };
    let (a, b) = (island(*left), island(*right));
    scalar(report, &format!("{path}.kind"), &a.is_some(), &b.is_some());
    report.field(format!("{path}.island"), a.as_ref(), b.as_ref());
    report.array(&format!("{path}.point"), &left.point(), &right.point());
}
fn link(report: &mut Report<'_>, path: &str, left: &PortableLink, right: &PortableLink) {
    fields!(report, format!("{path}."), left, right, policy);
    report.optional(
        format!("{path}.binding"),
        left.binding.as_ref(),
        right.binding.as_ref(),
        |report, path, left, right| {
            descriptor(report, &format!("{path}.desc"), &left.desc, &right.desc);
            fields!(report, format!("{path}."), left, right, state);
            report.array(&format!("{path}.profiles"), &left.profiles, &right.profiles);
            for i in 0..2 {
                report.sequence(
                    &format!("{path}.incident_faces[{i}]"),
                    &left.incident_faces[i],
                    &right.incident_faces[i],
                    |report, path, left, right| {
                        fields!(
                            report,
                            format!("{path}."),
                            left,
                            right,
                            island,
                            incarnation,
                            tile,
                            sheet,
                            face
                        )
                    },
                );
            }
            report.sequence(
                &format!("{path}.local_points"),
                &left.local_points,
                &right.local_points,
                |report, path, left, right| report.array(path, left, right),
            );
            report.sequence(
                &format!("{path}.points"),
                &left.points,
                &right.points,
                |report, path, left, right| report.array(path, left, right),
            );
        },
    );
}
fn obstacle(
    report: &mut Report<'_>,
    path: &str,
    left: &PortableObstacle,
    right: &PortableObstacle,
) {
    use PortableObstacleShape::*;
    fields!(
        report,
        format!("{path}."),
        left,
        right,
        island,
        padding,
        active
    );
    let p = format!("{path}.shape");
    match (&left.shape, &right.shape) {
        (Aabb { min: a, max: b }, Aabb { min: c, max: d }) => {
            report.array(&format!("{p}.min"), a, c);
            report.array(&format!("{p}.max"), b, d);
        }
        (
            Obb {
                center: a,
                half_extents: b,
                yaw_rad: x,
            },
            Obb {
                center: c,
                half_extents: d,
                yaw_rad: y,
            },
        ) => {
            report.array(&format!("{p}.center"), a, c);
            report.array(&format!("{p}.half_extents"), b, d);
            scalar(report, &format!("{p}.yaw_rad"), x, y);
        }
        (
            Convex {
                footprint: a,
                height_span: b,
            },
            Convex {
                footprint: c,
                height_span: d,
            },
        ) => {
            report.sequence(&format!("{p}.footprint"), a, c, |r, path, x, y| {
                r.array(path, x, y)
            });
            report.array(&format!("{p}.height_span"), b, d);
        }
        (a, b) => scalar(report, &p, a, b),
    }
}
fn dirty(report: &mut Report<'_>, path: &str, left: &PortableDirtyWork, right: &PortableDirtyWork) {
    fields!(
        report,
        format!("{path}."),
        left,
        right,
        group,
        first_enqueued_tick,
        deferral_count
    );
    report.sequence(
        &format!("{path}.footprints"),
        &left.footprints,
        &right.footprints,
        obstacle,
    );
    report.array(&format!("{path}.sheets"), &left.sheets, &right.sheets);
    report.optional(
        format!("{path}.staged"),
        left.staged.as_ref(),
        right.staged.as_ref(),
        replacement,
    );
}

/// Compare by logical key so insertions cannot shift the paths of later records.
pub fn diff_checkpoints(
    left: &PortableCheckpoint,
    right: &PortableCheckpoint,
) -> CheckpointFieldDiff {
    let mut out = CheckpointFieldDiff::default();
    compare_root(&mut out.0, "", left, right);
    match (left.provisional.as_deref(), right.provisional.as_deref()) {
        (Some(left), Some(right)) => compare_root(&mut out.0, "provisional.", left, right),
        (left, right) => Report {
            section: "PROVISIONAL",
            prefix: "",
            fields: &mut out.0,
        }
        .field("candidate".into(), left, right),
    }
    out
}
fn compare_root(
    out: &mut Vec<CheckpointDifference>,
    prefix: &'static str,
    left: &PortableCheckpoint,
    right: &PortableCheckpoint,
) {
    let x = &left.meta;
    let y = &right.meta;
    let r = &mut Report {
        section: "META",
        prefix,
        fields: out,
    };
    fields!(r, "", x, y, dimension);
    match (&x.binding, &y.binding) {
        (ProductBinding::Empty { grid: a }, ProductBinding::Empty { grid: b }) => {
            r.array("binding.grid.origin", &a.origin, &b.origin);
            scalar(r, "binding.grid.tile_size", &a.tile_size, &b.tile_size);
        }
        (ProductBinding::Bundle { digest: a }, ProductBinding::Bundle { digest: b }) => {
            r.array("binding.digest", a, b)
        }
        (a, b) => scalar(r, "binding", a, b),
    }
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
        next_group,
        connectivity_complete
    );
    macro_rules! section {
        ($name:literal, $field:ident, $compare:expr) => {
            Report {
                section: $name,
                prefix,
                fields: out,
            }
            .map("", &left.$field, &right.$field, $compare)
        };
    }
    section!("ISLANDS", islands, island);
    section!(
        "RETIRED_ISLANDS",
        retired_islands,
        |report: &mut Report<'_>, path, left, right| scalar(
            report,
            &format!("{path}.incarnation"),
            left,
            right
        )
    );
    section!("TILES", tiles, tile);
    section!("SEAMS", seams, seam);
    section!("LINKS", links, link);
    section!("OBSTACLES", obstacles, obstacle);
    section!(
        "FACE_MASKS",
        face_masks,
        |report: &mut Report<'_>, path, left, right| report.array(path, left, right)
    );
    Report {
        section: "SEAM_MASKS",
        prefix,
        fields: out,
    }
    .set(&left.seam_masks, &right.seam_masks);
    section!("DIRTY_QUEUE", dirty_queue, dirty);
    let mut report = Report {
        section: "AREA_OVERRIDES",
        prefix,
        fields: out,
    };
    crate::delta::visit_area_changes(left, right, |key, face, a, b| {
        report.field(
            format!("area_overrides[{key:?}].face[{face}]"),
            a.as_ref(),
            b.as_ref(),
        )
    });
}
