use super::{
    CarveBudget, CarveError, CarvePolygon2d, CarveResult,
    mesh::{self, Mesh},
    planar::{self, Point, Polygon},
    scene::{Blocker, Parent, Scene, plane},
    seams::{self, Edge, SeamPlan, Sources},
};
use crate::{
    DynamicObstacle, NavTile, ReplacementSeam, SurfacePoint, TileReplacement,
    hash::CanonicalHasher,
    identity::{LogicalFaceId, SurfaceSheetId},
    math::orient,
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
    work: &[Work],
    limit: usize,
) -> CarveResult<InteriorCuts> {
    let mut shared: InteriorCuts = BTreeMap::new();
    for (face, work) in work.iter().enumerate() {
        for point in work.pieces.iter().flatten() {
            let on = work.parent.incident(point, limit)?;
            for side in 0..3 {
                if on & (1 << side) != 0 && base.opposite()[face][side].is_some() {
                    shared
                        .entry(source_edge(base, face as u32, side as u8))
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
    Source(u32),
    Edge([u32; 2], Point),
    Parent(u32, Point),
}

fn snap(
    work: &Work,
    point: &Point,
    on: u8,
    fixed: Option<DVec2>,
    limit: usize,
) -> CarveResult<DVec3> {
    let edges = mesh::triangle_edges(work.parent.xyz.map(plane));
    let mut support = Vec::new();
    for blocker in &work.blockers {
        blocker.support(point, limit, &mut support)?;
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
        for line in &support {
            if line.at(&exact, limit)?.sign() > 0 {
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
    vertices: Vec<V>,
    triangles: Vec<[u32; 3]>,
    parents: Vec<u32>,
    seams: Vec<ReplacementSeam>,
}

impl<V: SurfacePoint> Output<V> {
    fn new() -> Self {
        Self {
            registry: BTreeMap::new(),
            vertices: Vec::new(),
            triangles: Vec::new(),
            parents: Vec::new(),
            seams: Vec::new(),
        }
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
                let (key, xyz) = if let Some(index) = original {
                    (
                        VertexKey::Source(base.triangles()[face as usize][index]),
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
                        plans.iter().find_map(|(&(parent, parent_side), plan)| {
                            (parent == face && on & (1 << parent_side) != 0)
                                .then(|| plan.knots.get(point).copied())
                                .flatten()
                        })
                    });
                    (key, snap(work, point, on, fixed, limit)?)
                };
                let flat = plane(xyz);
                if !used.insert(flat.to_array().map(f64::to_bits)) {
                    return Err(CarveError::PrecisionLoss);
                }
                rounded[vertex] = Some(flat);
                indices[vertex] = Some(self.insert(key, V::from_xyz(xyz))?);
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
                for blocker in &work.blockers {
                    if planar::intersects(&exact, &blocker.lines, limit)? {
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
        let faces = child_ids(base, &self.parents, &self.vertices, &self.triangles);
        let mut tile = Arc::new(
            NavTile::new_with_costs(
                self.vertices,
                self.triangles,
                areas,
                *base.cooked_costs(),
                base.profile(),
                base.wall_convention(),
            )
            .and_then(|tile| tile.with_surface_ids(Some(sheets), Some(faces)))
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
            .map(|plan| (plan.border, plan.runs.len()))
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
) -> Vec<LogicalFaceId> {
    let mut taken: BTreeSet<(SurfaceSheetId, LogicalFaceId)> = base
        .sheets()
        .iter()
        .copied()
        .zip(base.logical_faces().iter().copied())
        .collect();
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
            while !taken.insert((sheet, id)) {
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
    let mut minimum_faces = 0usize;
    let mut work = Vec::new();
    for face in 0..base.triangles().len() as u32 {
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
        work.push(Work {
            parent,
            pieces,
            blockers,
        });
    }
    if !changed {
        scene.validate(base)?;
        return Ok(base.clone().into());
    }
    let shared = gather_cuts(base, &work, limit)?;
    let mut output = Output::new();
    for (face, work) in work.iter().enumerate() {
        if work.pieces.is_empty() {
            continue;
        }
        let face = face as u32;
        let local: Vec<_> = plans
            .range((face, 0)..=(face, 2))
            .map(|(_, plan)| plan)
            .collect();
        let keep: BTreeSet<_> = local.iter().flat_map(|plan| plan.knots.keys()).collect();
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
