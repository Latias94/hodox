//! Re-establish parent coverage when the producer's face mapping is unavailable.
use super::{
    CarveResult, mesh, planar,
    scene::{Parent, plane},
};
use crate::{NavTile, SurfacePoint, math::orient};
use alloc::vec::Vec;

// Binary64 inputs can span 2098 bits. Allow room for the products and
// divisions of exact plane evaluation and triangle intersections.
const LIMIT: usize = 512;

pub(crate) fn contained<V: SurfacePoint>(base: &NavTile<V>, tile: &NavTile<V>) -> bool {
    (0..tile.triangles().len()).all(|face| covered(base, tile, face).unwrap_or(false))
}

fn covered<V: SurfacePoint>(
    base: &NavTile<V>,
    tile: &NavTile<V>,
    face: usize,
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
