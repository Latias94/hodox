use super::*;
use crate::slicer::{check_face, common_edge, edge_id, xyz};
use alloc::collections::BTreeSet;

pub(super) type HalfEdge = (TileKey, (u32, u8));
impl<const D: usize> CookedTile<D> {
    pub(crate) fn validate(
        &self,
        profile: AgentProfile,
        bounds: [[f64; 2]; 2],
        key: TileKey,
        unverified: &mut BTreeSet<HalfEdge>,
    ) -> Result<()> {
        let n = self.triangles.len();
        if n == 0
            || n > u32::MAX as usize / 3
            || self.vertices.len() > u32::MAX as usize
            || self.vertices.len() != self.vertex_sources.len()
            || [
                self.sheets.len(),
                self.logical_faces.len(),
                self.areas.len(),
            ] != [n; 3]
            || !self.area_costs.iter().all(|&x| finite(x) && x > 0.)
        {
            return Err(CookError::InvalidGeometry);
        }
        for (&point, &source) in self.vertices.iter().zip(&self.vertex_sources) {
            let p = xyz(point);
            if !p.into_iter().all(finite)
                || (0..2).any(|i| p[i * 2] < bounds[i][0] || p[i * 2] > bounds[i][1])
                || source >> 32 > u64::from(source as u32)
            {
                return Err(CookError::InvalidGeometry);
            }
        }
        for (f, t) in self.triangles.iter().enumerate() {
            if t.iter().any(|&v| v as usize >= self.vertices.len()) {
                return Err(CookError::InvalidReference);
            }
            if check_face(t.map(|v| xyz(self.vertices[v as usize])), profile, f as u32)? < 0. {
                return Err(CookError::NonCanonical);
            }
        }
        // Reuse one bounded index array for both uniqueness checks. Only
        // endpoints requested by the seam directory need cross-tile storage.
        let mut order = Vec::new();
        let count = n.checked_mul(3).ok_or(hodox::wire::WireError::Overflow)?;
        order
            .try_reserve_exact(count)
            .map_err(|_| hodox::wire::WireError::Overflow)?;
        order.extend(0..n as u32);
        let logical = |&i: &u32| (self.sheets[i as usize], self.logical_faces[i as usize]);
        order.sort_unstable_by_key(logical);
        if order.windows(2).any(|w| logical(&w[0]) == logical(&w[1])) {
            return Err(CookError::InvalidReference);
        }
        order.clear();
        order.extend(0..count as u32);
        let ends = |i: u32| {
            let t = self.triangles[(i / 3) as usize];
            let side = (i % 3) as usize;
            [t[side], t[(side + 1) % 3]]
        };
        let undirected = |&i: &u32| {
            let [a, b] = ends(i);
            edge_id(a, b)
        };
        order.sort_unstable_by_key(undirected);
        for group in order.chunk_by(|a, b| undirected(a) == undirected(b)) {
            match *group {
                [i] => {
                    // An indexed source edge can be an exterior wall. Every
                    // other edge on a grid plane is a cut through a face and
                    // must have exactly one mate, verified in the reverse
                    // direction by the seam directory below.
                    let listed = unverified.remove(&(key, (i / 3, (i % 3) as u8)));
                    let [a, b] = ends(i).map(|id| id as usize);
                    if !listed
                        && common_edge(self.vertex_sources[a], self.vertex_sources[b]).is_none()
                    {
                        let [p, q] = [a, b].map(|id| xyz(self.vertices[id]));
                        if (0..2).any(|k| p[2 * k] == q[2 * k] && bounds[k].contains(&p[2 * k])) {
                            return Err(CookError::InvalidSeam);
                        }
                    }
                }
                [i, j]
                    if ends(i)[0] == ends(j)[1]
                        && self.sheets[(i / 3) as usize] == self.sheets[(j / 3) as usize] => {}
                _ => return Err(CookError::NonManifoldEdge(ends(group[0]))),
            }
        }
        Ok(())
    }
}
struct Endpoint {
    points: [[f64; 3]; 2],
    parent: u64,
    sources: [u64; 2],
    source: Option<u64>,
    profile: AgentProfile,
}
impl<const D: usize> CookedBundle<D> {
    /// Check geometry, manifold topology, source lineage and every reference.
    pub fn validate(&self) -> Result<()> {
        self.grid.validate()?;
        if !matches!(D, 2 | 3)
            || self.profiles.is_empty()
            || self.tiles.is_empty()
            || !self.profiles.windows(2).all(|p| p[0].key() < p[1].key())
        {
            return Err(CookError::NonCanonical);
        }
        let mut unverified = BTreeSet::new();
        for b in self.seams.values() {
            if !unverified.insert((b.tile_a, b.edge_a)) || !unverified.insert((b.tile_b, b.edge_b))
            {
                return Err(CookError::InvalidSeam);
            }
        }
        for (&key, tile) in &self.tiles {
            let base = self
                .tiles
                .get(&TileKey {
                    variant: TileVariantId(0),
                    ..key
                })
                .ok_or(CookError::InvalidReference)?;
            let p = self
                .profiles
                .get(tile.profile_index as usize)
                .ok_or(CookError::InvalidReference)?;
            if self
                .profiles
                .get(base.profile_index as usize)
                .map(|p| p.profile)
                != Some(p.profile)
            {
                return Err(CookError::InvalidReference);
            }
            tile.validate(
                p.profile,
                self.grid.bounds(key.coord)?,
                key,
                &mut unverified,
            )?;
        }
        if !unverified.is_empty() {
            return Err(CookError::InvalidSeam);
        }
        for (&id, b) in &self.seams {
            let seam = &b.seam;
            let [lo, hi] = seam.interval;
            if id != seam.border
                || b.tile_a >= b.tile_b
                || b.tile_a.island != b.tile_b.island
                || !finite(lo)
                || !finite(hi)
                || lo == hi
                || !(0.0..=1.).contains(&lo)
                || !(0.0..=1.).contains(&hi)
            {
                return Err(CookError::InvalidSeam);
            }
            let x = b.tile_a.coord;
            let y = b.tile_b.coord;
            if u64::from(x.0.abs_diff(y.0)) + u64::from(x.1.abs_diff(y.1)) != 1 {
                return Err(CookError::InvalidSeam);
            }
            // Both endpoints were proved to be boundary half-edges above.
            let endpoint = |key, edge: (u32, u8)| -> Result<Endpoint> {
                let tile = &self.tiles[&key];
                let f = edge.0 as usize;
                let s = edge.1 as usize;
                if tile.sheets[f] != seam.sheet {
                    return Err(CookError::InvalidSeam);
                }
                let pair = [s, (s + 1) % 3].map(|i| tile.triangles[f][i] as usize);
                let [u, v] = pair.map(|i| tile.vertex_sources[i]);
                Ok(Endpoint {
                    points: pair.map(|i| xyz(tile.vertices[i])),
                    parent: tile.logical_faces[f].0 as u32 as u64,
                    sources: [u, v],
                    source: common_edge(u, v),
                    profile: self.profiles[tile.profile_index as usize].profile,
                })
            };
            let a = endpoint(b.tile_a, b.edge_a)?;
            let mut c = endpoint(b.tile_b, b.edge_b)?;
            c.points.reverse();
            c.sources.reverse();
            if a.profile != c.profile {
                return Err(CookError::InvalidSeam);
            }
            for i in 0..2 {
                let p = a.points[i];
                let q = c.points[i];
                let t = i as f64;
                if p[0] != q[0]
                    || p[2] != q[2]
                    || seam.outgoing.height(t) != Some(p[1])
                    || seam.incoming.height(t) != Some(q[1])
                {
                    return Err(CookError::InvalidSeam);
                }
            }
            let valid = match seam.provenance {
                SeamProvenance::SharedSourceEdge(e) => {
                    a.parent != c.parent
                        && a.source == Some(e)
                        && c.source == Some(e)
                        && a.points == c.points
                        && a.sources == c.sources
                }
                SeamProvenance::ContinuousSourceFace(f) => {
                    a.parent == f
                        && c.parent == f
                        && a.source.is_none()
                        && c.source.is_none()
                        && a.points == c.points
                        && a.sources == c.sources
                }
                SeamProvenance::ExplicitBorderContract(_) => true,
                SeamProvenance::None => false,
            };
            if !valid {
                return Err(CookError::InvalidSeam);
            }
        }
        for link in self.links.values() {
            link.validate(D as u8)?
        }
        Ok(())
    }
}
