use super::{
    CarveBudget, CarveError, CarvePolygon2d, CarveResult,
    mesh::{self, Mesh},
    planar::{self, Point, Polygon},
    rational::Interval,
    scene::{Blocker, Parent, Scene, plane},
    seams::{self, Edge, SeamPlan, Sources},
};
use crate::{
    DynamicObstacle, NavTile, ReplacementSeam, SurfacePoint, TileReplacement,
    hash::CanonicalHasher,
    identity::LogicalFaceId,
    math::{canonicalize_f64, orient},
};
use alloc::{
    collections::{BTreeMap, BTreeSet},
    sync::Arc,
    vec,
    vec::Vec,
};
use verim::{DVec2, DVec3};

type InteriorCuts = BTreeMap<[u32; 2], BTreeSet<Point>>;
type SeamPlans = BTreeMap<Edge, SeamPlan>;

struct Work {
    parent: Parent,
    pieces: Vec<Polygon>,
    blockers: Vec<Blocker>,
    cut: bool,
}

fn source_edge<V: SurfacePoint>(base: &NavTile<V>, face: u32, side: u8) -> [u32; 2] {
    let triangle = base.triangles()[face as usize];
    let [a, b] = [
        triangle[side as usize],
        triangle[(usize::from(side) + 1) % 3],
    ];
    [a.min(b), a.max(b)]
}

fn gather_cuts<V: SurfacePoint>(
    base: &NavTile<V>,
    work: &BTreeMap<u32, Work>,
    limit: usize,
) -> CarveResult<InteriorCuts> {
    let mut shared: InteriorCuts = BTreeMap::new();
    for (&face, work) in work {
        if !work.cut {
            continue;
        }
        for point in work.pieces.iter().flatten() {
            let on = work.parent.incident(point, limit)?;
            if on.count_ones() != 1 {
                continue;
            }
            for side in 0..3 {
                if on & (1 << side) != 0 && base.opposite()[face as usize][side].is_some() {
                    shared
                        .entry(source_edge(base, face, side as u8))
                        .or_default()
                        .insert(point.clone());
                }
            }
        }
    }
    Ok(shared)
}

#[derive(PartialEq, Eq, PartialOrd, Ord)]
enum VertexKey {
    Edge([u32; 2], Point),
    Parent(u32, Point),
}

fn snap(
    work: &Work,
    point: &Point,
    point_iv: Option<[Interval; 2]>,
    on: u8,
    fixed: Option<DVec2>,
    limit: usize,
) -> CarveResult<DVec3> {
    let edges = mesh::triangle_edges(work.parent.xyz.map(plane));
    let mut support = Vec::new();
    for blocker in &work.blockers {
        blocker.support(point, point_iv, limit, &mut support)?;
    }
    'candidates: for candidate in planar::corner_candidates(point, limit)? {
        if fixed.is_some_and(|point| candidate != point) {
            continue;
        }
        if edges.iter().enumerate().any(|(side, &[a, b])| {
            let winding = orient(a, b, candidate);
            winding < 0. || (on & (1 << side) != 0 && winding != 0.)
        }) {
            continue;
        }
        let exact = planar::point(candidate, limit)?;
        let candidate_iv = Some([Interval::point(candidate.x), Interval::point(candidate.y)]);
        for &(line, bounds) in &support {
            if line.side_sign_filtered(&exact, candidate_iv, bounds, limit)? > 0 {
                continue 'candidates;
            }
        }
        let height = work.parent.height.at(&exact, limit)?.round(limit)?.nearest;
        if !height.is_finite() {
            continue;
        }
        return Ok(DVec3::new(candidate.x, height, candidate.y));
    }
    Err(CarveError::PrecisionLoss)
}

struct Output<V> {
    registry: BTreeMap<VertexKey, u32>,
    source_vertex_remap: Vec<Option<u32>>,
    direct: Vec<bool>,
    vertices: Vec<V>,
    triangles: Vec<[u32; 3]>,
    parents: Vec<u32>,
    seams: Vec<ReplacementSeam>,
}

impl<V: SurfacePoint> Output<V> {
    fn new(base: &NavTile<V>) -> Self {
        Self {
            source_vertex_remap: vec![None; base.vertices().len()],
            direct: vec![false; base.triangles().len()],
            registry: BTreeMap::new(),
            vertices: Vec::new(),
            triangles: Vec::new(),
            parents: Vec::new(),
            seams: Vec::new(),
        }
    }

    fn source(&mut self, base: &NavTile<V>, i: u32) -> CarveResult<u32> {
        let slot = &mut self.source_vertex_remap[i as usize];
        if let Some(index) = *slot {
            return Ok(index);
        }
        let index = u32::try_from(self.vertices.len()).map_err(|_| CarveError::BudgetExceeded)?;
        self.vertices.push(base.vertices()[i as usize]);
        *slot = Some(index);
        Ok(index)
    }

    fn insert(&mut self, key: VertexKey, vertex: V) -> CarveResult<u32> {
        let next = u32::try_from(self.vertices.len()).map_err(|_| CarveError::BudgetExceeded)?;
        let index = *self.registry.entry(key).or_insert(next);
        if index == next {
            self.vertices.push(vertex);
        } else if self.vertices[index as usize] != vertex {
            return Err(CarveError::PrecisionLoss);
        }
        Ok(index)
    }

    fn passthrough(&mut self, base: &NavTile<V>, face: u32, plans: &SeamPlans) -> CarveResult<()> {
        let child = self.triangles.len() as u32;
        let [a, b, c] = base.triangles()[face as usize].map(|i| self.source(base, i));
        self.triangles.push([a?, b?, c?]);
        self.parents.push(face);
        self.direct[face as usize] = true;
        for (&(_, side), plan) in plans.range((face, 0)..=(face, 2)) {
            debug_assert!(plan.whole);
            self.seams.push(ReplacementSeam {
                border: plan.border,
                edge: (child, side),
                interval: [0., 1.],
            });
        }
        Ok(())
    }

    fn append(
        &mut self,
        base: &NavTile<V>,
        face: u32,
        work: &Work,
        mesh: &Mesh,
        plans: &SeamPlans,
        limit: usize,
    ) -> CarveResult<()> {
        let mut rounded = vec![None; mesh.points.len()];
        let mut indices = vec![None; mesh.points.len()];
        let mut used = BTreeSet::new();
        for &[first, second, third] in &mesh.triangles {
            for vertex in [first, second, third] {
                if indices[vertex].is_some() {
                    continue;
                }
                let point = &mesh.points[vertex];
                let on = mesh.incidence[vertex];
                let original = work.parent.points.iter().position(|base| point == base);
                let (output, xyz) = if let Some(index) = original {
                    (
                        self.source(base, base.triangles()[face as usize][index])?,
                        work.parent.xyz[index],
                    )
                } else {
                    let side = on.trailing_zeros() as u8;
                    let key = if on == 0 {
                        VertexKey::Parent(face, point.clone())
                    } else {
                        VertexKey::Edge(source_edge(base, face, side), point.clone())
                    };
                    let fixed = plans
                        .get(&(face, side))
                        .and_then(|plan| plan.knots.get(point))
                        .copied();
                    let fixed = fixed.or_else(|| {
                        plans.range((face, 0)..=(face, 2)).find_map(
                            |(&(parent, parent_side), plan)| {
                                (parent == face && on & (1 << parent_side) != 0)
                                    .then(|| plan.knots.get(point).copied())
                                    .flatten()
                            },
                        )
                    });
                    let xyz = snap(work, point, mesh.intervals[vertex], on, fixed, limit)?;
                    let vertex = V::from_xyz(xyz);
                    let stored = vertex.xyz();
                    let flat_parent = work.parent.xyz.iter().all(|p| p.y == work.parent.xyz[0].y);
                    if plane(stored).to_array() != plane(xyz).to_array().map(canonicalize_f64)
                        || ((V::HAS_ELEVATION || flat_parent)
                            && canonicalize_f64(stored.y).to_bits()
                                != canonicalize_f64(xyz.y).to_bits())
                    {
                        return Err(CarveError::PrecisionLoss);
                    }
                    (self.insert(key, vertex)?, xyz)
                };
                let flat = plane(xyz);
                if !used.insert(flat.to_array().map(f64::to_bits)) {
                    return Err(CarveError::PrecisionLoss);
                }
                rounded[vertex] = Some(flat);
                indices[vertex] = Some(output);
            }
        }
        mesh.check_boundary(&rounded)?;
        for triangle in &mesh.triangles {
            let [Some(a), Some(b), Some(c)] = triangle.map(|index| rounded[index]) else {
                return Err(CarveError::PrecisionLoss);
            };
            let winding = orient(a, b, c);
            if winding <= 0. || !winding.is_finite() {
                return Err(CarveError::PrecisionLoss);
            }
            // Check the actual rounded footprint on the immutable parent plane.
            // The reconstructed child's own plane may differ by a rounding error.
            if !work.blockers.is_empty() {
                let [u, v, w] = [a, b, c].map(|p| planar::point(p, limit));
                let exact = [u?, v?, w?];
                let exact_iv = [a, b, c].map(|p| [Interval::point(p.x), Interval::point(p.y)]);
                for blocker in &work.blockers {
                    if planar::intersects_filtered(
                        &exact,
                        &exact_iv,
                        &blocker.lines,
                        &blocker.bounds,
                        limit,
                    )? {
                        return Err(CarveError::PrecisionLoss);
                    }
                }
            }
            let [Some(a), Some(b), Some(c)] = triangle.map(|index| indices[index]) else {
                return Err(CarveError::PrecisionLoss);
            };
            let child = self.triangles.len() as u32;
            self.triangles.push([a, b, c]);
            self.parents.push(face);
            for (side, edge) in mesh::triangle_edges(*triangle).into_iter().enumerate() {
                let Some(plan) = mesh
                    .source_side(edge)
                    .and_then(|side| plans.get(&(face, side)))
                else {
                    continue;
                };
                let [Some(a), Some(b)] = edge.map(|index| rounded[index]) else {
                    return Err(CarveError::PrecisionLoss);
                };
                if let Some(fragment) = plan.fragment(
                    (child, side as u8),
                    edge.map(|index| &mesh.points[index]),
                    [a, b],
                )? {
                    self.seams.push(fragment);
                }
            }
        }
        Ok(())
    }

    fn finish(
        mut self,
        base: &NavTile<V>,
        scene: &Scene<'_, V>,
        plans: &SeamPlans,
    ) -> CarveResult<TileReplacement<V>> {
        if self.triangles.is_empty() {
            return Ok(TileReplacement::FullyBlocked);
        }
        let areas = self
            .parents
            .iter()
            .map(|&face| base.areas()[face as usize])
            .collect::<Vec<_>>();
        let sheets = self
            .parents
            .iter()
            .map(|&face| base.sheets()[face as usize])
            .collect::<Vec<_>>();
        let faces = child_ids(
            base,
            &self.parents,
            &self.vertices,
            &self.triangles,
            &self.direct,
        );
        let mut tile = Arc::new(
            NavTile::new_with_surfaces(
                self.vertices,
                self.triangles,
                areas,
                *base.cooked_costs(),
                base.profile(),
                base.wall_convention(),
                Some((sheets, faces)),
            )
            .map_err(|_| CarveError::PrecisionLoss)?
            .with_epoch(base.epoch()),
        );
        scene.validate(&tile)?;
        let origins = crate::ReplacementFaceOrigins::Parents(self.parents.into());
        crate::query::check_clearance(base, &mut tile, &origins, &plans.keys().copied().collect())
            .map_err(|_| CarveError::PrecisionLoss)?;
        self.seams.sort_unstable_by(|a, b| {
            a.border
                .cmp(&b.border)
                .then_with(|| a.interval[0].total_cmp(&b.interval[0]))
        });
        let mut expected: BTreeMap<_, _> = plans
            .values()
            .map(|plan| (plan.border, if plan.whole { 1 } else { plan.runs.len() }))
            .collect();
        for seam in &self.seams {
            let count = expected
                .get_mut(&seam.border)
                .ok_or(CarveError::InvalidSeam)?;
            *count = count.checked_sub(1).ok_or(CarveError::PrecisionLoss)?;
            if tile.opposite()[seam.edge.0 as usize][seam.edge.1 as usize].is_some() {
                return Err(CarveError::PrecisionLoss);
            }
        }
        if expected.values().any(|&count| count != 0)
            || self.seams.windows(2).any(|pair| {
                pair[0].border == pair[1].border && pair[0].interval[1] > pair[1].interval[0]
            })
        {
            return Err(CarveError::PrecisionLoss);
        }
        Ok(TileReplacement::Surface {
            tile,
            seams: self.seams,
            origins,
        })
    }
}

fn vertex_bits<V: SurfacePoint>(triangle: [V; 3]) -> [[u64; 3]; 3] {
    let mut bits = triangle.map(|v| {
        v.xyz()
            .to_array()
            .map(|x| crate::math::canonicalize_f64(x).to_bits())
    });
    bits.sort_unstable();
    bits
}

fn child_ids<V: SurfacePoint>(
    base: &NavTile<V>,
    parents: &[u32],
    vertices: &[V],
    triangles: &[[u32; 3]],
    direct: &[bool],
) -> Vec<LogicalFaceId> {
    // The immutable parent index already reserves every authored identity,
    // including those whose geometry is now completely blocked.
    let mut taken = BTreeSet::new();
    let mut counts = vec![0u64; base.triangles().len()];
    for &parent in parents {
        counts[parent as usize] += 1;
    }
    parents
        .iter()
        .zip(triangles)
        .map(|(&face, tri)| {
            let index = face as usize;
            let parent = base.logical_faces()[index];
            if direct[index] {
                return parent;
            }
            let bits = vertex_bits(tri.map(|i| vertices[i as usize]));
            if counts[index] == 1 && bits == vertex_bits(base.points(face)) {
                return parent;
            }
            let sheet = base.sheets()[index];
            let mut hash = CanonicalHasher::new("tier1 carve child");
            hash.field(&sheet.0.to_le_bytes());
            hash.field(&parent.0.to_le_bytes());
            for coordinate in bits.into_iter().flatten() {
                hash.field(&coordinate.to_le_bytes());
            }
            let digest = hash.finish();
            let mut id = LogicalFaceId(u64::from_le_bytes(core::array::from_fn(|index| {
                digest[index]
            })));
            while base
                .resolve_face(crate::identity::SurfaceKey {
                    sheet,
                    face: id,
                    ..Default::default()
                })
                .is_some()
                || !taken.insert((sheet, id))
            {
                id.0 = id.0.wrapping_add(1);
            }
            id
        })
        .collect()
}

pub(super) fn carve<V: SurfacePoint>(
    base: &Arc<NavTile<V>>,
    obstacles: impl IntoIterator<Item = DynamicObstacle<V>>,
    polygons: &[CarvePolygon2d],
    sources: Option<Sources<'_, V>>,
    budget: CarveBudget,
) -> CarveResult<TileReplacement<V>> {
    let limit = budget.max_limbs;
    let scene = Scene::new(base, sources, obstacles, polygons, limit)?;
    let max_faces = budget.max_output_faces.min(u32::MAX as usize / 3);
    let plans = sources
        .map(|sources| seams::plan(&scene, base, sources, max_faces, limit))
        .transpose()?
        .unwrap_or_default();
    let mut changed = plans.values().any(|plan| !plan.whole);
    if !changed && !scene.active_on(base) {
        return Ok(base.clone().into());
    }
    let mut candidates = BTreeSet::new();
    scene.candidates(base, |face| {
        candidates.insert(face);
    });
    candidates.extend(
        plans
            .iter()
            .filter_map(|(&(face, _), plan)| (!plan.whole).then_some(face)),
    );
    let mut minimum_faces = base.triangles().len() - candidates.len();
    let mut work = BTreeMap::new();
    for face in candidates {
        let parent = Parent::new(base.points(face).map(V::xyz), limit)?;
        let blockers = scene.blockers(&parent, limit)?;
        let (pieces, cut) = planar::subtract(
            &parent.points,
            blockers.iter().map(|blocker| blocker.lines.as_slice()),
            budget.max_pieces_per_face,
            limit,
        )?;
        for piece in &pieces {
            minimum_faces = minimum_faces.saturating_add(piece.len() - 2);
            if minimum_faces > max_faces {
                return Err(CarveError::BudgetExceeded);
            }
        }
        changed |= cut;
        if cut || plans.range((face, 0)..=(face, 2)).any(|(_, p)| !p.whole) {
            work.insert(
                face,
                Work {
                    parent,
                    pieces,
                    blockers,
                    cut,
                },
            );
        }
    }
    if minimum_faces > max_faces {
        return Err(CarveError::BudgetExceeded);
    }
    if !changed {
        scene.validate(base)?;
        return Ok(base.clone().into());
    }
    let shared = gather_cuts(base, &work, limit)?;
    let mut output = Output::new(base);
    for face in 0..base.triangles().len() as u32 {
        let uncut;
        let work = if let Some(w) = work.get(&face) {
            if w.pieces.is_empty() {
                continue;
            }
            w
        } else {
            let split = (0..3).any(|side| shared.contains_key(&source_edge(base, face, side)));
            if !split {
                if output.triangles.len() >= max_faces {
                    return Err(CarveError::BudgetExceeded);
                }
                output.passthrough(base, face, &plans)?;
                continue;
            }
            // A cut on the opposite face must also subdivide this parent.
            let parent = Parent::new(base.points(face).map(V::xyz), limit)?;
            let blockers = scene.blockers(&parent, limit)?;
            uncut = Work {
                pieces: vec![parent.points.to_vec()],
                parent,
                blockers,
                cut: false,
            };
            &uncut
        };
        let keep: BTreeSet<_> = plans
            .range((face, 0)..=(face, 2))
            .flat_map(|(_, plan)| plan.knots.keys())
            .collect();
        let extra = (0..3)
            .filter(|&side| base.opposite()[face as usize][side].is_some())
            .filter_map(|side| shared.get(&source_edge(base, face, side as u8)))
            .flatten()
            .chain(keep.iter().copied())
            .cloned();
        let remaining = max_faces - output.triangles.len();
        let mut mesh = Mesh::new(&work.parent, &work.pieces, extra, remaining, limit)?;
        mesh.simplify_boundary(
            base.opposite()[face as usize].map(|edge| edge.is_none()),
            &keep,
            limit,
        )?;
        output.append(base, face, work, &mesh, &plans, limit)?;
    }
    output.finish(base, &scene, &plans)
}

#[cfg(all(test, feature = "2d"))]
mod tests {
    use super::*;
    use crate::d2::prelude::*;

    #[test]
    fn distant_parent_keeps_authored_identity_and_avoids_exact_conversion() {
        let _guard = DeterministicFpGuard::enter();
        // The remote triangle would require a 17-limb denominator during clipping.
        let tiny = f64::from_bits(1);
        let tile = NavTile2d::from_triangles(
            [
                DVec2::ZERO,
                DVec2::X * 8.,
                DVec2::Y * 8.,
                DVec2::new(12., tiny),
                DVec2::new(14., 0.),
                DVec2::new(12., 2.),
            ],
            [[0, 1, 2], [3, 4, 5]],
            AgentProfile::humanoid_default(),
            WallClearanceConvention::SolidBoundary,
        )
        .unwrap()
        .with_surface_ids(None, Some(vec![LogicalFaceId(42), LogicalFaceId(17)]))
        .unwrap();
        let base = Arc::new(tile);
        let polygon = CarvePolygon2d::new([DVec2::ZERO, DVec2::X, DVec2::Y]).unwrap();
        let budget = CarveBudget {
            max_limbs: 4,
            ..Default::default()
        };
        let TileReplacement::Surface { tile, origins, .. } =
            crate::carve_tile_with_polygons(&base, [], &[polygon], budget).unwrap()
        else {
            panic!("expected a partial cut")
        };
        let i = tile.triangles().len() - 1;
        assert_eq!(origins.parent(i as u32), Some(1));
        assert_eq!(tile.logical_faces()[i], LogicalFaceId(17));
        assert_eq!(tile.sheets()[i], base.sheets()[1]);
        assert_eq!(tile.points(i as u32), base.points(1));
    }
}
