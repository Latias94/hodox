//! Validate each claimed parent directly, including adjacency across source edges.
use super::{
    mesh, planar,
    scene::{Parent, plane},
};
use crate::{NavTile, ReplacementFaceOrigins, SurfacePoint, math::orient};

// Includes exact plane evaluation across the binary64 exponent range.
const LIMIT: usize = 512;

pub(crate) fn contained<V: SurfacePoint>(
    base: &NavTile<V>,
    tile: &NavTile<V>,
    origins: &ReplacementFaceOrigins,
) -> bool {
    if matches!(origins, ReplacementFaceOrigins::Parents(p) if p.len() != tile.triangles().len())
        || base.cooked_costs() != tile.cooked_costs()
    {
        return false;
    }
    for face in 0..tile.triangles().len() {
        let Some(source) = origins.parent(face as u32) else {
            return false;
        };
        let i = source as usize;
        if base.sheets().get(i) != Some(&tile.sheets()[face])
            || base.areas()[i] != tile.areas()[face]
        {
            return false;
        }
        let xyz = tile.points(face as u32).map(V::xyz);
        let parent = base.points(source).map(V::xyz);
        let edges = mesh::triangle_edges(parent.map(plane));
        if edges
            .iter()
            .any(|&[a, b]| xyz.iter().any(|&p| orient(a, b, plane(p)) < 0.))
        {
            return false;
        }
        if parent.iter().all(|p| p.y == parent[0].y) {
            if xyz.iter().any(|p| p.y != parent[0].y) {
                return false;
            }
        } else {
            let Ok(parent) = Parent::new(parent, LIMIT) else {
                return false;
            };
            for p in xyz {
                let y = planar::point(plane(p), LIMIT)
                    .and_then(|q| parent.height.at(&q, LIMIT))
                    .and_then(|h| h.round(LIMIT));
                if !y.is_ok_and(|r| r.nearest == p.y) {
                    return false;
                }
            }
        }
        // Two children cannot open a wall simply by sharing vertex indices.
        for (side, [a, b]) in mesh::triangle_edges(xyz.map(plane)).into_iter().enumerate() {
            let Some(peer) = tile.opposite()[face][side] else {
                continue;
            };
            let other = origins.parent(peer / 3);
            if other != Some(source)
                && !edges.iter().enumerate().any(|(j, &[p, q])| {
                    orient(p, q, a) == 0.
                        && orient(p, q, b) == 0.
                        && base.opposite()[i][j].is_some_and(|edge| Some(edge / 3) == other)
                })
            {
                return false;
            }
        }
    }
    true
}
