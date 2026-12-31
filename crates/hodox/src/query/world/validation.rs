use super::*;
use crate::{math::collinear_interval, seam::climb_span};
use alloc::collections::BTreeSet;
use verim::DVec2;

type Edge = (u32, u8);
fn endpoints<V: SurfacePoint>(
    tile: &NavTile<V>,
    (face, side): Edge,
    sheet: SurfaceSheetId,
) -> Result<[V; 2], SurfaceError> {
    if tile
        .opposite()
        .get(face as usize)
        .and_then(|t| t.get(side as usize))
        != Some(&None)
        || tile.sheets()[face as usize] != sheet
    {
        return Err(SurfaceError::InvalidSeam);
    }
    let p = tile.points(face);
    Ok([p[side as usize], p[(side as usize + 1) % 3]])
}
pub(super) fn parameter([a, b]: [DVec2; 2], p: DVec2) -> Option<f64> {
    if p == a {
        return Some(0.);
    }
    if p == b {
        return Some(1.);
    }
    collinear_interval(a, b, p, &[[0., 1.]])?;
    let d = b - a;
    let t = if d.x.abs() > d.y.abs() {
        (p.x - a.x) / d.x
    } else {
        (p.y - a.y) / d.y
    };
    (0.0..=1.).contains(&t).then_some(t)
}

// A child wall inherits physical clearance only when the entire segment is
// on an original wall of that sheet. All new cuts bound agent centers.
pub(crate) fn check_clearance<V: SurfacePoint>(
    base: &NavTile<V>,
    tile: &mut Arc<NavTile<V>>,
    origins: &ReplacementFaceOrigins,
    seams: &BTreeSet<Edge>,
) -> Result<(), TransactionError> {
    classify_clearance(base, tile, origins, seams, true)
}

fn classify_clearance<V: SurfacePoint>(
    base: &NavTile<V>,
    tile: &mut Arc<NavTile<V>>,
    origins: &ReplacementFaceOrigins,
    seams: &BTreeSet<Edge>,
    validate_overrides: bool,
) -> Result<(), TransactionError> {
    for face in 0..tile.triangles().len() as u32 {
        let sheet = tile.sheets()[face as usize];
        for side in 0..3 {
            let Ok(pair) = endpoints(tile, (face, side), sheet) else {
                continue;
            };
            let mut expected = WallClearanceConvention::ErodedAgentCenter;
            let i = origins
                .parent(face)
                .ok_or(TransactionError::InvalidOverlay)?;
            for j in 0..3 {
                if !seams.contains(&(i, j))
                    && let Ok(parent) = endpoints(base, (i, j), sheet)
                    && pair
                        .iter()
                        .all(|p| parameter(parent.map(V::plane), p.plane()).is_some())
                {
                    expected = base.edge_clearance(i, j);
                }
            }
            if tile.edge_clearance(face, side) != expected {
                if validate_overrides && tile.edge_clearance_overrides().contains_key(&(face, side))
                {
                    return Err(TransactionError::InvalidOverlay);
                }
                Arc::make_mut(tile).set_clearance((face, side), expected);
            }
        }
    }
    Ok(())
}

struct Fragment<V> {
    edge: Edge,
    points: [V; 2],
    span: [f64; 2],
}
impl<V: SurfacePoint> Fragment<V> {
    fn new(
        tile: &NavTile<V>,
        edge: Edge,
        b: &SeamBinding,
        parent: [DVec2; 2],
        reverse: bool,
    ) -> Result<Self, SurfaceError> {
        let mut points = endpoints(tile, edge, b.seam.sheet)?;
        if reverse {
            points.reverse();
        }
        let [u, v] = points.map(|p| parameter(parent, p.plane()).ok_or(SurfaceError::InvalidSeam));
        let span = [u?, v?];
        if span[0] >= span[1] {
            return Err(SurfaceError::InvalidSeam);
        }
        Ok(Self { edge, points, span })
    }
}
impl<V: SurfacePoint> NavSnapshot<V> {
    fn check_inherited_edge(
        base: &NavTile<V>,
        tile: &NavTile<V>,
        origins: &ReplacementFaceOrigins,
        edge: Edge,
        sheet: SurfaceSheetId,
    ) -> Result<(), SurfaceError> {
        if origins.parent(edge.0) != Some(edge.0)
            || endpoints(tile, edge, sheet)? != endpoints(base, edge, sheet)?
        {
            return Err(SurfaceError::InvalidSeam);
        }
        Ok(())
    }
    pub(super) fn check_inherited(
        &self,
        key: TileKey,
        tile: &NavTile<V>,
        origins: &ReplacementFaceOrigins,
    ) -> Result<(), SurfaceError> {
        let base = self.mounted[&key].selected();
        for b in self.bindings(key) {
            let edge = if b.tile_a == key.1 {
                b.edge_a
            } else if b.tile_b == key.1 {
                b.edge_b
            } else {
                continue;
            };
            Self::check_inherited_edge(base, tile, origins, edge, b.seam.sheet)?;
        }
        Ok(())
    }
    // Check local geometry before accepting private progress. A bad first
    // member must not strand the group waiting for its peer to correct it.
    pub(super) fn check_fragments(
        &self,
        key: TileKey,
        tile: &NavTile<V>,
        seams: &[ReplacementSeam],
        origins: &ReplacementFaceOrigins,
    ) -> Result<(), SurfaceError> {
        let mut claimed = BTreeSet::new();
        let mut previous = None;
        for s in seams {
            let b = self
                .seams
                .get(&(key.0, s.border))
                .ok_or(SurfaceError::InvalidSeam)?;
            let parent = endpoints(
                self.mounted
                    .get(&(key.0, b.tile_a))
                    .ok_or(SurfaceError::InvalidSeam)?
                    .selected(),
                b.edge_a,
                b.seam.sheet,
            )?
            .map(V::plane);
            let reverse = key.1 == b.tile_b;
            let fragment = Fragment::new(tile, s.edge, b, parent, reverse)?;
            if origins.parent(s.edge.0) != Some(if reverse { b.edge_b.0 } else { b.edge_a.0 })
                || (!reverse && key.1 != b.tile_a)
                || !claimed.insert(s.edge)
                || fragment.span != s.interval
                || previous.is_some_and(|(border, end)| {
                    border > s.border || (border == s.border && end > s.interval[0])
                })
            {
                return Err(SurfaceError::InvalidSeam);
            }
            previous = Some((s.border, s.interval[1]));
        }
        Ok(())
    }
    fn fragments(
        &self,
        key: TileKey,
        source: Edge,
        b: &SeamBinding,
        parent: [DVec2; 2],
        reverse: bool,
    ) -> Result<Vec<Fragment<V>>, SurfaceError> {
        let fragment = |edge| Fragment::new(&self.tiles[&key], edge, b, parent, reverse);
        match &self.mounted[&key].overlay {
            Some(TileReplacement::FullyBlocked) => Ok(Vec::new()),
            Some(TileReplacement::Surface { seams, .. }) => seams
                .iter()
                .filter(|s| s.border == b.seam.border)
                .map(|s| {
                    let f = fragment(s.edge)?;
                    if f.span != s.interval {
                        return Err(SurfaceError::InvalidSeam);
                    }
                    Ok(f)
                })
                .collect(),
            overlay => {
                if let Some(TileReplacement::Inherited { tile, origins }) = overlay {
                    Self::check_inherited_edge(
                        self.mounted[&key].selected(),
                        tile,
                        origins,
                        source,
                        b.seam.sheet,
                    )?;
                }
                Ok(alloc::vec![fragment(source)?])
            }
        }
    }
    // Structural links and visible openings start with the very same immutable
    // product spans. Masks, fragments and area policies never affect snapping.
    pub(super) fn product_intervals(
        &self,
        island: IslandId,
        b: &SeamBinding,
    ) -> Result<Vec<[f64; 2]>, SurfaceError> {
        let left = self.mounted[&(island, b.tile_a)].selected();
        let right = self.mounted[&(island, b.tile_b)].selected();
        let x = endpoints(left, b.edge_a, b.seam.sheet)?;
        let y = endpoints(right, b.edge_b, b.seam.sheet)?;
        let heights = [0, 1].map(|i| y[1 - i].xyz().y - x[i].xyz().y);
        let Some([lo, hi]) = climb_span([0., 1.], heights, left.profile().max_climb()) else {
            return Ok(Vec::new());
        };
        let mut spans = b.seam.admissible_intervals(left.profile(), false);
        spans.retain_mut(|[l, h]| {
            *l = l.max(lo);
            *h = h.min(hi);
            *l < *h
        });
        Ok(spans)
    }
    fn bind_segments(
        &self,
        id: SeamKey,
        b: &SeamBinding,
    ) -> Result<Vec<(HalfEdge, BorderRef)>, SurfaceError> {
        let [lo, hi] = b.seam.interval;
        if b.tile_a == b.tile_b || lo == hi || ![lo, hi].iter().all(|v| (0.0..=1.).contains(v)) {
            return Err(SurfaceError::InvalidSeam);
        }
        let (a, c) = ((id.0, b.tile_a), (id.0, b.tile_b));
        let base = |key| {
            self.mounted
                .get(&key)
                .map(LogicalTile::selected)
                .ok_or(SurfaceError::InvalidSeam)
        };
        let (left, right) = (base(a)?, base(c)?);
        let profile = left.profile();
        if profile != right.profile() {
            return Err(SurfaceError::InvalidProfile);
        }
        let parent = endpoints(left, b.edge_a, b.seam.sheet)?.map(V::plane);
        let [q, p] = endpoints(right, b.edge_b, b.seam.sheet)?.map(V::plane);
        if parent != [p, q] {
            return Err(SurfaceError::InvalidSeam);
        }
        let lhs = self.fragments(a, b.edge_a, b, parent, false)?;
        let rhs = self.fragments(c, b.edge_b, b, parent, true)?;
        if (lhs.is_empty() && self.mounted[&c].overlay.is_none())
            || (rhs.is_empty() && self.mounted[&a].overlay.is_none())
            || [a, c]
                .iter()
                .any(|k| matches!(self.mounted[k].overlay, Some(TileReplacement::FullyBlocked)))
        {
            return Ok(Vec::new());
        }
        if lhs.len() != rhs.len() {
            return Err(SurfaceError::InvalidSeam);
        }
        let source_spans = self.product_intervals(id.0, b)?;
        let mut refs = Vec::new();
        for (part, (x, y)) in lhs.into_iter().zip(rhs).enumerate() {
            if x.span != y.span || x.points.map(V::plane) != y.points.map(V::plane) {
                return Err(SurfaceError::InvalidSeam);
            }
            let [u, v] = x.span;
            let heights = [0, 1].map(|i| y.points[i].xyz().y - x.points[i].xyz().y);
            let mut spans = source_spans.clone();
            if let Some([low, high]) = climb_span([0., 1.], heights, profile.max_climb()) {
                spans.retain_mut(|[l, h]| {
                    *l = ((l.max(u) - u) / (v - u)).max(low);
                    *h = ((h.min(v) - u) / (v - u)).min(high);
                    *l < *h
                });
            } else {
                spans.clear();
            }
            let elevations = x
                .points
                .into_iter()
                .chain(y.points)
                .map(|p| p.xyz().y)
                .fold([f64::INFINITY, f64::NEG_INFINITY], |[lo, hi], v| {
                    [lo.min(v), hi.max(v)]
                });
            let intervals: Arc<[[f64; 2]]> = spans.into();
            let (first, second) = ((a, x.edge), (c, y.edge));
            for (key, other, reverse) in [(first, second, false), (second, first, true)] {
                refs.push((
                    key,
                    BorderRef {
                        id,
                        other,
                        part: part as u32,
                        span: x.span,
                        elevations,
                        masked: false,
                        reverse,
                        intervals: intervals.clone(),
                    },
                ));
            }
        }
        Ok(refs)
    }
    // A source edit can turn a split-only product back into a physical wall,
    // or add a dependency on an obstacle already published by its peer.
    pub(super) fn refresh_seam_products(
        &mut self,
        old: &Self,
        products: &mut BTreeSet<TileKey>,
    ) -> Result<(), TransactionError> {
        let mut touched = BTreeSet::new();
        for (id, b) in old.seams.iter().chain(self.seams.iter()) {
            if self.seams.get(id) != old.seams.get(id) {
                touched.extend([(id.0, b.tile_a), (id.0, b.tile_b)]);
            }
        }
        for key in touched {
            let Some(mounted) = self.mounted.get(&key) else {
                continue;
            };
            if mounted.overlay.is_none() && !self.dirty.contains_key(&key) {
                continue;
            }
            // Reproject retained masks and revoke staged results through the
            // same path used for a changed immutable selection.
            products.insert(key);
            if mounted.overlay.is_none() {
                continue;
            }
            let base = mounted.selected().clone();
            let active = self.active_on(key);
            let edges = self.seam_edges(key);
            let m = self.mounted.get_mut(&key).unwrap();
            if !active {
                m.overlay = None;
            } else {
                if let Some(TileReplacement::Surface { seams, .. }) = &mut m.overlay {
                    seams.retain(|s| {
                        self.seams
                            .get(&(key.0, s.border))
                            .is_some_and(|b| b.tile_a == key.1 || b.tile_b == key.1)
                    });
                }
                if let Some(
                    TileReplacement::Surface { tile, origins, .. }
                    | TileReplacement::Inherited { tile, origins },
                ) = &mut m.overlay
                {
                    classify_clearance(&base, tile, origins, &edges, false)?;
                }
            }
            self.tiles.insert(key, m.product());
        }
        Ok(())
    }
    // Completing a group changes no source bindings. Only incident pairs can
    // change, including previously closed seams with no visible fragments.
    pub(super) fn publish_borders(
        &mut self,
        old: &Self,
        tiles: &BTreeSet<TileKey>,
        changed: &mut BTreeSet<TileKey>,
    ) -> Result<(), SurfaceError> {
        let mut ids = BTreeSet::new();
        for &key in tiles {
            self.face_count -= old.tiles[&key].triangles().len();
            self.face_count += self.tiles[&key].triangles().len();
            ids.extend(self.bindings(key).map(|b| (key.0, b.seam.border)));
            for (&edge, b) in old
                .borders
                .range((key, (0, 0))..=(key, (u32::MAX, u8::MAX)))
            {
                self.borders.remove(&edge);
                self.borders.remove(&b.other);
                if b.masked {
                    self.seam_masks.remove(&(b.id, b.part));
                }
            }
        }
        for id in ids {
            let b = &self.seams[&id];
            let mut spans = Vec::new();
            for (key, mut r) in self.bind_segments(id, b)? {
                // The peer may still be masked by an independent group.
                r.masked = self.seam_masked(key, &r);
                if !r.reverse {
                    if r.masked {
                        self.seam_masks.insert((id, r.part), ());
                        changed.extend([key.0, r.other.0]);
                    } else {
                        Self::extend_spans(&mut spans, &r);
                    }
                }
                if self.borders.insert(key, r).is_some() {
                    return Err(SurfaceError::DuplicateSeam);
                }
            }
            spans.sort_unstable_by(|a, b| a[0].total_cmp(&b[0]));
            if self.openings.get(&id).map(Arc::as_ref) != Some(spans.as_slice()) {
                self.openings.insert(id, spans.into());
                changed.extend([(id.0, b.tile_a), (id.0, b.tile_b)]);
            }
        }
        Ok(())
    }

    pub(super) fn validate_borders(
        &mut self,
        old: &Self,
        tiles: &BTreeSet<TileKey>,
    ) -> Result<(), SurfaceError> {
        if self.tiles.len() > u32::MAX as usize {
            return Err(SurfaceError::InvalidCount);
        }
        self.face_count = self.tiles.values().map(|t| t.triangles().len()).sum();
        let affected = |id: &SeamKey, b: &SeamBinding| {
            tiles.contains(&(id.0, b.tile_a))
                || tiles.contains(&(id.0, b.tile_b))
                || old.seams.get(id) != self.seams.get(id)
        };
        for (key, r) in old.borders.iter() {
            if affected(&r.id, &old.seams[&r.id]) {
                self.borders.remove(key);
                if !r.reverse && r.masked {
                    self.seam_masks.remove(&(r.id, r.part));
                }
            }
        }
        let mut claimed = BTreeSet::new();
        for (&id, b) in self.seams.iter() {
            if !claimed.insert(((id.0, b.tile_a), b.edge_a))
                || !claimed.insert(((id.0, b.tile_b), b.edge_b))
            {
                return Err(SurfaceError::DuplicateSeam);
            }
            if !affected(&id, b) {
                continue;
            }
            for (key, r) in self.bind_segments(id, b)? {
                if self.borders.insert(key, r).is_some() {
                    return Err(SurfaceError::DuplicateSeam);
                }
            }
        }
        Ok(())
    }
    // Closure follows the affected sheet through a transitive group merge.
    // A sheet can itself span multiple levels. Exclude vertically disjoint edges.
    fn seam_masked(&self, key: HalfEdge, r: &BorderRef) -> bool {
        let other = r.other;
        if self.masked(key.0, key.1.0) || self.masked(other.0, other.1.0) {
            return true;
        }
        let sheet = self.seams[&r.id].seam.sheet;
        let [low, high] = r.elevations;
        let group = |k: &TileKey| {
            let work = self.dirty.get(k)?;
            (work.sheets.binary_search(&sheet).is_ok()
                && work.footprints.iter().any(|o| {
                    let (lo, hi) = o.bounds(self.tiles[k].profile());
                    low <= hi.y && high >= lo.y
                }))
            .then_some(work.group)
        };
        group(&key.0).is_some_and(|g| group(&other.0) == Some(g))
    }
    fn extend_spans(spans: &mut Vec<[f64; 2]>, r: &BorderRef) {
        let [u, v] = r.span;
        spans.extend(
            r.intervals
                .iter()
                .map(|s| s.map(|t| if t == 1. { v } else { u + t * (v - u) })),
        );
    }
    // Keep public intervals in the source parameterization. Search and rays
    // consume the same spans in the corresponding child edge's domain.
    pub(super) fn refresh_openings(&mut self, old: &Self, changed: &mut BTreeSet<TileKey>) {
        let mut spans: BTreeMap<SeamKey, Vec<[f64; 2]>> = BTreeMap::new();
        for (&key, r) in self.borders.clone().iter() {
            if r.reverse {
                continue;
            }
            let masked = self.seam_masked(key, r);
            if masked != r.masked {
                if masked {
                    self.seam_masks.insert((r.id, r.part), ());
                } else {
                    self.seam_masks.remove(&(r.id, r.part));
                }
                self.borders.get_mut(&key).unwrap().masked = masked;
                self.borders.get_mut(&r.other).unwrap().masked = masked;
                changed.extend([key.0, r.other.0]);
            }
            if masked {
                continue;
            }
            Self::extend_spans(spans.entry(r.id).or_default(), r);
        }
        for (id, b) in old.seams.iter() {
            if self.seams.get(id) != Some(b) {
                self.openings.remove(id);
                changed.extend([(id.0, b.tile_a), (id.0, b.tile_b)]);
            }
        }
        for (&id, b) in self.seams.iter() {
            let mut values = spans.remove(&id).unwrap_or_default();
            values.sort_unstable_by(|a, b| a[0].total_cmp(&b[0]));
            if self.openings.get(&id).map(Arc::as_ref) != Some(values.as_slice()) {
                self.openings.insert(id, values.into());
                changed.extend([(id.0, b.tile_a), (id.0, b.tile_b)]);
            }
        }
    }
}
