//! Independent ray crossing and indexed topology checks for every planar fixture.
use super::*;
use hodox_cook::RawMesh2d;

type Triangle = [[f64; 2]; 3];

// Positive barycentric weights (1, epsilon, epsilon^2), normalized by their
// sum. Each linear predicate takes its first nonzero exact sign, even when
// no rounded centroid would lie strictly inside a very thin face.
fn inside(ring: &Contour2d, sample: Triangle) -> bool {
    let above = |y: f64| sample.iter().find(|p| p[1] != y).is_some_and(|p| p[1] > y);
    let mut odd = false;
    for (&a, &b) in ring.iter().zip(ring.iter().cycle().skip(1)) {
        if above(a[1]) != above(b[1]) {
            let side = sample
                .into_iter()
                .map(|p| orient_2d([a, b, p]))
                .find(|&s| s != 0.)
                .unwrap();
            odd ^= (side > 0.) == (b[1] > a[1]);
        }
    }
    odd
}

fn label(input: &RawSurface2d, sample: Triangle) -> Option<NavAreaId> {
    let contains = |ring: &Contour2d| inside(ring, sample);
    let included = input
        .domains
        .iter()
        .any(|d| contains(&d.outer) && !d.holes.iter().any(contains));
    if !included || input.obstacles.iter().any(contains) {
        return None;
    }
    Some(
        input
            .regions
            .iter()
            .enumerate()
            .filter(|(_, r)| contains(&r.contour))
            .max_by_key(|(i, r)| (r.priority, *i))
            .map_or(input.default_area, |(_, r)| r.area),
    )
}

#[track_caller]
pub(super) fn verify(mesh: &RawMesh2d, expected: impl Fn(Triangle) -> Option<NavAreaId>) {
    assert_eq!(mesh.triangles.len(), mesh.areas.len());
    let mut incident = vec![Vec::new(); mesh.vertices.len()];
    for (&triangle, &area) in mesh.triangles.iter().zip(&mesh.areas) {
        let mut points = triangle.map(|i| mesh.vertices[i as usize]);
        assert!(orient_2d(points) > 0.);
        for (i, v) in triangle.into_iter().enumerate() {
            assert_eq!(expected(points), Some(area), "{points:?}");
            points.rotate_left(1);
            incident[v as usize].push([triangle[(i + 1) % 3], triangle[(i + 2) % 3]]);
        }
    }
    // The link of each used vertex must be a single path or cycle. Grow
    // from both ends through complete indexed edges, never by coordinates.
    for (v, mut links) in incident.into_iter().enumerate() {
        let [mut a, mut b] = links.pop().expect("unused vertex");
        while let Some(i) = links.iter().position(|&[u, w]| u == b || w == a) {
            let [u, w] = links.swap_remove(i);
            if u == b {
                b = w;
            } else {
                a = u;
            }
        }
        assert!(
            links.is_empty(),
            "disconnected fan at {:?}",
            mesh.vertices[v]
        );
    }
}

#[track_caller]
pub(super) fn checked_surface(input: &RawSurface2d) -> RawMesh2d {
    let mesh = bake_surface_2d(input).unwrap();
    verify(&mesh, |sample| label(input, sample));
    assert!(
        mesh.vertices
            .iter()
            .flatten()
            .all(|x| x.to_bits() != (-0.0f64).to_bits())
    );
    assert!(mesh.triangles.windows(2).all(|pair| pair[0] < pair[1]));
    assert!(mesh.triangles.iter().all(|[a, b, c]| a < b && a < c));
    mesh
}

#[track_caller]
pub(super) fn checked_bundle(input: &RawSurface2d, grid: TileGridSpec) -> CookedBundle2d {
    let mesh = checked_surface(input);
    let bundle = bake_surface_2d_to_bundle(input, grid).unwrap();
    assert_eq!(bundle, mesh.compile(grid).unwrap());
    bundle
}

pub(super) fn checked_grid(map: &Tilemap2d) -> Result<RawMesh2d, BakeError> {
    let mesh = bake_tilemap_2d(map)?;
    let [dx, dy] = map.cell_size;
    let cells: Vec<_> = map
        .cells
        .iter()
        .enumerate()
        .map(|(i, &area)| {
            let x = map.origin[0] + (i % map.width) as f64 * dx;
            let y = map.origin[1] + (i / map.width) as f64 * dy;
            (rect(x, y, dx, dy), area)
        })
        .collect();
    verify(&mesh, |sample| {
        cells
            .iter()
            .find(|(r, _)| inside(r, sample))
            .and_then(|(_, area)| *area)
    });
    Ok(mesh)
}
