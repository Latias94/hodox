//! Re-establish parent coverage when the producer's face mapping is unavailable.
use super::{
    CarveResult, mesh, planar,
    scene::{Parent, plane},
};
use crate::{NavTile, SurfacePoint, math::orient};
use alloc::vec::Vec;
use verim::DVec2;

// Binary64 inputs can span 2098 bits. Allow room for the products and
// divisions of exact plane evaluation and triangle intersections.
const LIMIT: usize = 512;

pub(crate) fn contained<V: SurfacePoint>(base: &NavTile<V>, tile: &NavTile<V>) -> bool {
    let mut parents = Vec::with_capacity(tile.triangles().len());
    for face in 0..tile.triangles().len() {
        let mut sources = Vec::new();
        if !covered(base, tile, face, &mut sources).unwrap_or(false) {
            return false;
        }
        parents.push(sources);
    }
    // Check both sides of every shared segment. A hand-built child can
    // span several coplanar parents, so check each contributing subsegment.
    for (face, sources) in parents.iter().enumerate() {
        let child = tile.points(face as u32).map(V::plane);
        for &source in sources {
            let tri = base.points(source).map(V::plane);
            for (side, [a, b]) in mesh::triangle_edges(tri).into_iter().enumerate() {
                if base.opposite()[source as usize][side].is_none() && crosses_interior(a, b, child)
                {
                    return false;
                }
            }
            for (i, [p, q]) in mesh::triangle_edges(child).into_iter().enumerate() {
                let Some(peer) = tile.opposite()[face][i] else {
                    continue;
                };
                let other = &parents[(peer / 3) as usize];
                if crosses_interior(p, q, tri) && !other.contains(&source) {
                    return false;
                }
                for (side, [a, b]) in mesh::triangle_edges(tri).into_iter().enumerate() {
                    if collinear_overlap(a, b, p, q)
                        && !base.opposite()[source as usize][side]
                            .is_some_and(|edge| other.contains(&(edge / 3)))
                    {
                        return false;
                    }
                }
            }
        }
    }
    true
}

// A common vertex alone cannot carry an interior adjacency.
fn collinear_overlap(a: DVec2, b: DVec2, p: DVec2, q: DVec2) -> bool {
    if orient(a, b, p) != 0. || orient(a, b, q) != 0. {
        return false;
    }
    let axis = |v: DVec2| if a.x != b.x { v.x } else { v.y };
    let [a, b, p, q] = [a, b, p, q].map(axis);
    a.min(b) < p.max(q) && p.min(q) < a.max(b)
}

// Strict separating axes for a boundary segment and a child triangle.
// Crossing a wall inside a child would bypass the shared-edge check.
fn crosses_interior(a: DVec2, b: DVec2, tri: [DVec2; 3]) -> bool {
    let sides = tri.map(|p| orient(a, b, p));
    sides.iter().any(|&d| d < 0.)
        && sides.iter().any(|&d| d > 0.)
        && mesh::triangle_edges(tri)
            .into_iter()
            .all(|[p, q]| orient(p, q, a) > 0. || orient(p, q, b) > 0.)
}

fn covered<V: SurfacePoint>(
    base: &NavTile<V>,
    tile: &NavTile<V>,
    face: usize,
    sources: &mut Vec<u32>,
) -> CarveResult<bool> {
    let xyz = tile.points(face as u32).map(V::xyz);
    let [a, b, c] = xyz;
    let mut candidates = Vec::new();
    base.visit_candidates(
        V::from_xyz(a.min(b).min(c)),
        V::from_xyz(a.max(b).max(c)),
        |i| {
            if base.sheets()[i as usize] == tile.sheets()[face]
                && base.areas()[i as usize] == tile.areas()[face]
            {
                candidates.push(i);
            }
        },
    );
    let projected = xyz.map(plane);
    let mut domains = Vec::new();
    for i in candidates {
        let points = base.points(i).map(V::xyz);
        let flat = points.map(plane);
        let inside = mesh::triangle_edges(flat)
            .iter()
            .all(|&[u, v]| projected.iter().all(|&p| orient(u, v, p) >= 0.));
        if !inside && !planar::positive_overlap(projected, &flat) {
            continue;
        }
        let level = points.iter().all(|p| p.y == points[0].y);
        if level && xyz.iter().any(|p| p.y != points[0].y) {
            continue;
        }
        if level && inside {
            sources.push(i);
            return Ok(true);
        }
        let parent = Parent::new(points, LIMIT)?;
        let mut matches = true;
        for p in xyz {
            let height = parent.height.at(&planar::point(plane(p), LIMIT)?, LIMIT)?;
            if height.round(LIMIT)?.nearest != p.y {
                matches = false;
                break;
            }
        }
        if matches {
            sources.push(i);
            if inside {
                return Ok(true);
            }
            domains.push(parent.edges);
        }
    }
    // A hand-built overlay may cross triangulation edges on one plane. Vertex
    // membership alone cannot rule out a hole or a concavity inside the child.
    if domains.is_empty() {
        return Ok(false);
    }
    let [a, b, c] = projected.map(|p| planar::point(p, LIMIT));
    let (remaining, _) = planar::subtract(
        &[a?, b?, c?],
        domains.iter().map(|edges| edges.as_slice()),
        super::CarveBudget::default().max_output_faces,
        LIMIT,
    )?;
    Ok(remaining.is_empty())
}
