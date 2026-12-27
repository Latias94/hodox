use super::*;
use crate::seam::climb_span;
use alloc::collections::BTreeSet;

// A clipped border retains the authored parameterization of its parent. Never
// stretch a partial permission or a height opening across a shorter edge.
fn source_span<V: SurfacePoint>(
    mounted: &Mounted<V>,
    (face, side): (u32, u8),
    p: V,
    q: V,
) -> Result<[f64; 2], SurfaceError> {
    if !mounted.overlay {
        return Ok([0., 1.]);
    }
    let base = mounted.selected();
    if base
        .opposite()
        .get(face as usize)
        .is_none_or(|edges| edges[side as usize].is_some())
    {
        return Err(SurfaceError::InvalidSeam);
    }
    let points = base.points(face).map(V::plane);
    let (a, b) = (points[side as usize], points[(side as usize + 1) % 3]);
    let d = b - a;
    let parameter = |v: V| {
        let x = v.plane();
        if crate::math::orient(a, b, x) != 0. {
            return Err(SurfaceError::InvalidSeam);
        }
        let u = if d.x.abs() > d.y.abs() {
            (x.x - a.x) / d.x
        } else {
            (x.y - a.y) / d.y
        };
        (0.0..=1.)
            .contains(&u)
            .then_some(u)
            .ok_or(SurfaceError::InvalidSeam)
    };
    let span = [parameter(p)?, parameter(q)?];
    (span[0] < span[1])
        .then_some(span)
        .ok_or(SurfaceError::InvalidSeam)
}

impl<V: SurfacePoint> NavSnapshot<V> {
    pub(super) fn validate_borders(
        &mut self,
        old: &Self,
        tiles: &BTreeSet<TileKey>,
    ) -> Result<(), SurfaceError> {
        if self.tiles.len() > u32::MAX as usize {
            return Err(SurfaceError::InvalidCount);
        }
        self.face_count = self.tiles.values().map(|t| t.triangles().len()).sum();
        // Keep unaffected border pages and their single shared interval arrays.
        let affected = |id: &SeamKey, b: &SeamBinding| {
            tiles.contains(&(id.0, b.tile_a))
                || tiles.contains(&(id.0, b.tile_b))
                || old.seams.get(id) != self.seams.get(id)
        };
        for (id, b) in old.seams.iter() {
            if affected(id, b) {
                self.borders.remove(&((id.0, b.tile_a), b.edge_a));
                self.borders.remove(&((id.0, b.tile_b), b.edge_b));
            }
        }
        for (&id, b) in self.seams.iter() {
            if !affected(&id, b) {
                continue;
            }
            let [lo, hi] = b.seam.interval;
            if b.tile_a == b.tile_b || lo == hi || ![lo, hi].iter().all(|v| (0.0..=1.).contains(v))
            {
                return Err(SurfaceError::InvalidSeam);
            }
            let edge = |coord, (face, side): (u32, u8)| {
                let t = self.tiles.get(&(id.0, coord))?;
                if t.opposite()
                    .get(face as usize)?
                    .get(side as usize)?
                    .is_some()
                    || t.sheets()[face as usize] != b.seam.sheet
                {
                    return None;
                }
                let p = t.points(face);
                Some((t.profile(), p[side as usize], p[(side as usize + 1) % 3]))
            };
            let (a, p, q) = edge(b.tile_a, b.edge_a).ok_or(SurfaceError::InvalidSeam)?;
            let (c, s, r) = edge(b.tile_b, b.edge_b).ok_or(SurfaceError::InvalidSeam)?;
            if a != c {
                return Err(SurfaceError::InvalidProfile);
            }
            if p.plane() != r.plane() || q.plane() != s.plane() {
                return Err(SurfaceError::InvalidSeam);
            }
            // The authored functions may add constraints between vertices. A stale
            // profile must never authorize a jump between distant mounted floors.
            let start = r.xyz().y - p.xyz().y;
            let end = s.xyz().y - q.xyz().y;
            // Absolute climb is symmetric. Both references share one sorted
            // array in A's domain, clipped against the actual mounted floors.
            let mut spans = b.seam.admissible_intervals(a, false);
            let [u, v] = source_span(&self.mounted[&(id.0, b.tile_a)], b.edge_a, p, q)?;
            source_span(&self.mounted[&(id.0, b.tile_b)], b.edge_b, s, r)?;
            if [u, v] != [0., 1.] {
                spans.retain_mut(|[l, h]| {
                    *l = (l.max(u) - u) / (v - u);
                    *h = (h.min(v) - u) / (v - u);
                    *l < *h
                });
            }
            if let Some([low, high]) = climb_span([0., 1.], [start, end], a.max_climb()) {
                spans.retain_mut(|[l, h]| {
                    *l = l.max(low);
                    *h = h.min(high);
                    *l < *h
                });
            } else {
                spans.clear();
            }
            let intervals: Arc<[[f64; 2]]> = spans.into();
            for key in [((id.0, b.tile_a), b.edge_a), ((id.0, b.tile_b), b.edge_b)] {
                if self
                    .borders
                    .insert(
                        key,
                        BorderRef {
                            id,
                            reverse: key.0.1 == b.tile_b,
                            intervals: intervals.clone(),
                        },
                    )
                    .is_some()
                {
                    return Err(SurfaceError::DuplicateSeam);
                }
            }
        }
        Ok(())
    }
}
