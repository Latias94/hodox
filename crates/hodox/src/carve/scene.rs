use super::{
    CarveError, CarvePolygon2d, CarveResult,
    planar::{self, Line, Point},
    rational::{ExactRat, Interval},
};
use crate::{
    DynamicObstacle, IslandPose, NavTile, ObstacleShape, SurfacePoint, identity::AgentProfile,
    math::sqrt_f64,
};
use alloc::vec::Vec;
use verim::{DVec2, DVec3};

pub(super) fn plane(point: DVec3) -> DVec2 {
    DVec2::new(point.x, point.z)
}

pub(super) struct Parent {
    pub xyz: [DVec3; 3],
    pub points: [Point; 3],
    pub edges: [Line; 3],
    pub height: Line,
}

impl Parent {
    pub(super) fn new(xyz: [DVec3; 3], limit: usize) -> CarveResult<Self> {
        let [first, second, third] = xyz.map(plane).map(|point| planar::point(point, limit));
        let points = [first?, second?, third?];
        let [original, left, right] = &points;
        let zero = ExactRat::word(0, limit)?;
        let first_height = ExactRat::from_f64(xyz[0].y, limit)?;
        let height = if xyz[0].y == xyz[1].y && xyz[0].y == xyz[2].y {
            Line([zero.clone(), zero, first_height])
        } else {
            let lx = left[0].sub(&original[0], limit)?;
            let lz = left[1].sub(&original[1], limit)?;
            let rx = right[0].sub(&original[0], limit)?;
            let rz = right[1].sub(&original[1], limit)?;
            let ly = ExactRat::from_f64(xyz[1].y, limit)?.sub(&first_height, limit)?;
            let ry = ExactRat::from_f64(xyz[2].y, limit)?.sub(&first_height, limit)?;
            let det = lx.mul(&rz, limit)?.sub(&rx.mul(&lz, limit)?, limit)?;
            let x = ly
                .mul(&rz, limit)?
                .sub(&ry.mul(&lz, limit)?, limit)?
                .div(&det, limit)?;
            let z = lx
                .mul(&ry, limit)?
                .sub(&rx.mul(&ly, limit)?, limit)?
                .div(&det, limit)?;
            let constant = first_height
                .sub(&x.mul(&original[0], limit)?, limit)?
                .sub(&z.mul(&original[1], limit)?, limit)?;
            Line([x, z, constant])
        };
        let edges = [
            Line::side(original, left, limit)?,
            Line::side(left, right, limit)?,
            Line::side(right, original, limit)?,
        ];
        Ok(Self {
            xyz,
            points,
            edges,
            height,
        })
    }

    pub(super) fn incident(&self, point: &Point, limit: usize) -> CarveResult<u8> {
        let mut mask = 0;
        for (side, line) in self.edges.iter().enumerate() {
            if line.side_sign(point, limit)? == 0 {
                mask |= 1 << side;
            }
        }
        Ok(mask)
    }
}

// Compute a conservative Euclidean normal length. Verify the rounded upper
// bound against the exact squared length before offsetting a support plane.
fn norm_up(x: &ExactRat, z: &ExactRat, limit: usize) -> CarveResult<ExactRat> {
    let squared = x.mul(x, limit)?.add(&z.mul(z, limit)?, limit)?;
    let [x, z] = [x.round(limit)?.nearest.abs(), z.round(limit)?.nearest.abs()];
    let scale = x.max(z);
    let ratio = x.min(z) / scale;
    let mut length = scale * sqrt_f64(1. + ratio * ratio);
    loop {
        let bound = ExactRat::from_f64(length, limit)?;
        if !bound.mul(&bound, limit)?.compare(&squared, limit)?.is_lt() {
            return Ok(bound);
        }
        length = length.next_up();
    }
}

struct Solid<V> {
    obstacle: DynamicObstacle<V>,
    lo: DVec3,
    hi: DVec3,
    sides: Vec<Line>,
    side_bounds: Vec<Option<[Interval; 3]>>,
}
impl<V: SurfacePoint> Solid<V> {
    fn new(obstacle: DynamicObstacle<V>, profile: AgentProfile, limit: usize) -> CarveResult<Self> {
        #[cfg(all(test, feature = "2d"))]
        tests::BUILDS.with(|count| count.set(count.get() + 1));
        let (lo, hi) = obstacle.bounds(profile);
        let exact = |x| ExactRat::from_f64(x, limit);
        let zero = exact(0.)?;
        let one = exact(1.)?;
        let d = exact(obstacle.expansion(profile))?;
        let mut sides = Vec::new();
        if let ObstacleShape::Obb {
            center,
            half_extents,
            yaw_rad,
        } = &obstacle.shape
        {
            let pose = IslandPose::new(*center, *yaw_rad).ok_or(CarveError::InvalidObstacle)?;
            let origin = planar::point(center.plane(), limit)?;
            for (axis, extent) in [
                (DVec3::X, half_extents.xyz().x),
                (DVec3::Z, half_extents.xyz().z),
            ] {
                let [x, z] =
                    planar::point(pose.local_dir_to_world(V::from_xyz(axis)).plane(), limit)?;
                let offset = norm_up(&x, &z, limit)?.mul(&exact(extent)?.add(&d, limit)?, limit)?;
                let center = x
                    .mul(&origin[0], limit)?
                    .add(&z.mul(&origin[1], limit)?, limit)?;
                sides.push(Line([x.clone(), z.clone(), offset.sub(&center, limit)?]));
                sides.push(Line([
                    x.negated(),
                    z.negated(),
                    offset.add(&center, limit)?,
                ]));
            }
        } else {
            // Axis supports also cap the miter at acute convex vertices.
            sides.extend([
                Line([one.clone(), zero.clone(), exact(lo.x)?.negated()]),
                Line([one.negated(), zero.clone(), exact(hi.x)?]),
                Line([zero.clone(), one.clone(), exact(lo.z)?.negated()]),
                Line([zero, one.negated(), exact(hi.z)?]),
            ]);
            if let ObstacleShape::Convex { footprint, .. } = &obstacle.shape {
                let vertices = footprint.vertices();
                for (&a, &b) in vertices.iter().zip(vertices.iter().cycle().skip(1)) {
                    let Line([x, z, c]) =
                        Line::side(&planar::point(a, limit)?, &planar::point(b, limit)?, limit)?;
                    let offset = norm_up(&x, &z, limit)?.mul(&d, limit)?;
                    sides.push(Line([x, z, c.add(&offset, limit)?]));
                }
            }
        }
        let side_bounds = sides.iter().map(|line| line.intervals(limit)).collect();
        Ok(Self {
            obstacle,
            lo,
            hi,
            sides,
            side_bounds,
        })
    }
    fn contact(&self, [first, second, third]: [DVec3; 3]) -> bool {
        let low = first.min(second).min(third);
        let high = first.max(second).max(third);
        low.min(self.hi) == low && high.max(self.lo) == high
    }
    fn slab(&self, height: &Line, limit: usize) -> CarveResult<[Line; 2]> {
        let [x, z, constant] = &height.0;
        Ok([
            Line([
                x.clone(),
                z.clone(),
                constant.sub(&ExactRat::from_f64(self.lo.y, limit)?, limit)?,
            ]),
            Line([
                x.negated(),
                z.negated(),
                ExactRat::from_f64(self.hi.y, limit)?.sub(constant, limit)?,
            ]),
        ])
    }
    fn blocker(&self, parent: &Parent, limit: usize) -> CarveResult<Blocker> {
        let mut lines = self.sides.clone();
        let mut bounds = self.side_bounds.clone();
        // contact() already tested the inclusive vertical range.
        if !flat(parent.xyz) {
            let slab = self.slab(&parent.height, limit)?;
            bounds.extend(slab.iter().map(|line| line.intervals(limit)));
            lines.extend(slab);
        }
        Ok(Blocker { lines, bounds })
    }
}

/// Reuse the exact support planes for validation on the actual child plane.
pub(crate) fn shape_intrudes<V: SurfacePoint>(
    tile: &NavTile<V>,
    o: &DynamicObstacle<V>,
) -> CarveResult<bool> {
    let limit = 512;
    let solid = Solid::new(o.clone(), tile.profile(), limit)?;
    solid_intrudes(tile, &solid, limit)
}
fn flat([a, b, c]: [DVec3; 3]) -> bool {
    a.y == b.y && a.y == c.y
}

// Directed coefficient bounds plus outward rounding after every operation
// give a conservative upper bound even with cancellation or subnormals.
fn separated(support: &[Interval; 3], vertices: [DVec3; 3]) -> bool {
    vertices.iter().all(|p| {
        Interval::linear2_sign(*support, [Interval::point(p.x), Interval::point(p.z)]) == Some(-1)
    })
}
fn solid_intrudes<V: SurfacePoint>(
    tile: &NavTile<V>,
    solid: &Solid<V>,
    limit: usize,
) -> CarveResult<bool> {
    let mut blocked = Ok(false);
    tile.visit_candidates(V::from_xyz(solid.lo), V::from_xyz(solid.hi), |i| {
        if blocked == Ok(false) {
            blocked = (|| {
                let xyz = tile.points(i).map(V::xyz);
                if !solid.contact(xyz)
                    || solid
                        .side_bounds
                        .iter()
                        .flatten()
                        .any(|s| separated(s, xyz))
                {
                    return Ok(false);
                }
                let parent = Parent::new(xyz, limit)?;
                if flat(xyz) {
                    let iv = xyz.map(|p| [Interval::point(p.x), Interval::point(p.z)]);
                    return planar::intersects_filtered(
                        &parent.points,
                        &iv,
                        &solid.sides,
                        &solid.side_bounds,
                        limit,
                    );
                }
                let slab = solid.slab(&parent.height, limit)?;
                planar::intersects(&parent.points, solid.sides.iter().chain(&slab), limit)
            })();
        }
    });
    blocked
}

#[derive(Clone)]
pub(super) struct Blocker {
    pub lines: Vec<Line>,
    pub bounds: Vec<Option<[Interval; 3]>>,
}

impl Blocker {
    pub(super) fn support<'a>(
        &'a self,
        point: &Point,
        point_iv: Option<[Interval; 2]>,
        limit: usize,
        output: &mut Vec<(&'a Line, Option<[Interval; 3]>)>,
    ) -> CarveResult<()> {
        let before = output.len();
        for (line, &bounds) in self.lines.iter().zip(&self.bounds) {
            match line.side_sign_filtered(point, point_iv, bounds, limit)? {
                -1 => {
                    output.truncate(before);
                    break;
                }
                0 => output.push((line, bounds)),
                _ => {}
            }
        }
        Ok(())
    }
}

struct Footprint<'a> {
    bounds: [DVec2; 2],
    polygon: &'a CarvePolygon2d,
    blocker: Blocker,
}

impl Footprint<'_> {
    fn candidates<V: SurfacePoint>(&self, tile: &NavTile<V>, visit: impl FnMut(u32)) {
        let [lo, hi] = self.bounds;
        tile.visit_candidates(
            V::from_xyz(DVec3::new(lo.x, f64::NEG_INFINITY, lo.y)),
            V::from_xyz(DVec3::new(hi.x, f64::INFINITY, hi.y)),
            visit,
        );
    }
}

pub(super) struct Scene<'a, V> {
    solids: Vec<Solid<V>>,
    footprints: Vec<Footprint<'a>>,
}

impl<'a, V: SurfacePoint> Scene<'a, V> {
    pub(super) fn new(
        base: &NavTile<V>,
        sources: Option<super::seams::Sources<'_, V>>,
        obstacles: impl IntoIterator<Item = DynamicObstacle<V>>,
        polygons: &'a [CarvePolygon2d],
        limit: usize,
    ) -> CarveResult<Self> {
        let mut solids = Vec::new();
        for obstacle in obstacles.into_iter().filter(|obstacle| obstacle.active) {
            if !obstacle.valid() {
                return Err(CarveError::InvalidObstacle);
            }
            let (lo, hi) = obstacle.bounds(base.profile());
            if !base.contacts_bounds(lo, hi)
                && !sources.is_some_and(|(_, peers)| {
                    peers.iter().any(|(_, peer)| peer.contacts_bounds(lo, hi))
                })
            {
                continue;
            }
            if !lo.is_finite() || !hi.is_finite() {
                return Err(CarveError::PrecisionLoss);
            }
            solids.push(Solid::new(obstacle, base.profile(), limit)?);
        }
        let mut footprints = Vec::new();
        for polygon in polygons {
            let vertices = polygon.vertices();
            let points = vertices
                .iter()
                .map(|&vertex| planar::point(vertex, limit))
                .collect::<CarveResult<Vec<_>>>()?;
            let lines = points
                .iter()
                .zip(points.iter().cycle().skip(1))
                .map(|(from, to)| Line::side(from, to, limit))
                .collect::<CarveResult<Vec<_>>>()?;
            let bounds = lines.iter().map(|line| line.intervals(limit)).collect();
            footprints.push(Footprint {
                bounds: planar::bounds(vertices),
                polygon,
                blocker: Blocker { lines, bounds },
            });
        }
        Ok(Self { solids, footprints })
    }

    pub(super) fn contact(&self, points: [V; 3]) -> bool {
        self.solids.iter().any(|s| s.contact(points.map(V::xyz)))
            || self
                .footprints
                .iter()
                .any(|p| planar::box_contact(planar::bounds(&points.map(V::plane)), p.bounds))
    }

    pub(super) fn candidates(&self, tile: &NavTile<V>, mut visit: impl FnMut(u32)) {
        for solid in &self.solids {
            tile.visit_candidates(V::from_xyz(solid.lo), V::from_xyz(solid.hi), &mut visit);
        }
        for footprint in &self.footprints {
            footprint.candidates(tile, &mut visit);
        }
    }

    pub(super) fn active_on(&self, tile: &NavTile<V>) -> bool {
        !self.footprints.is_empty()
            || self
                .solids
                .iter()
                .any(|bounds| crate::query::overlaps(tile, &bounds.obstacle, |_| {}))
    }

    pub(super) fn blockers(&self, parent: &Parent, limit: usize) -> CarveResult<Vec<Blocker>> {
        let mut blockers = Vec::new();
        for bounds in &self.solids {
            if bounds.contact(parent.xyz) {
                blockers.push(bounds.blocker(parent, limit)?);
            }
        }
        let projected = planar::bounds(&parent.xyz.map(plane));
        blockers.extend(
            self.footprints
                .iter()
                .filter(|p| planar::box_contact(projected, p.bounds))
                .map(|p| p.blocker.clone()),
        );
        Ok(blockers)
    }

    pub(super) fn validate(&self, tile: &NavTile<V>) -> CarveResult<()> {
        if self.solids.iter().any(|solid| match solid.obstacle.shape {
            ObstacleShape::Aabb { .. } => crate::query::intrudes(tile, &solid.obstacle),
            _ => solid_intrudes(tile, solid, 512).unwrap_or(true),
        }) {
            return Err(CarveError::PrecisionLoss);
        }
        for footprint in &self.footprints {
            let mut blocked = false;
            footprint.candidates(tile, |face| {
                blocked |= planar::positive_overlap(
                    tile.points(face).map(V::plane),
                    footprint.polygon.vertices(),
                );
            });
            if blocked {
                return Err(CarveError::PrecisionLoss);
            }
        }
        Ok(())
    }
}

#[cfg(all(test, feature = "2d"))]
mod tests {
    extern crate std;
    use super::*;
    use crate::d2::prelude::*;
    use core::cell::Cell;
    std::thread_local! {pub(super) static BUILDS: Cell<usize> = const { Cell::new(0) };}

    #[test]
    fn only_current_step_can_reuse_validation() {
        let _guard = DeterministicFpGuard::enter();
        let mut world = NavWorld2d::new();
        let mut tx = world.begin_transaction();
        for x in 0..2 {
            tx.mount_tile(
                TileCoord(x, 0),
                NavTile2d::from_triangles(
                    [DVec2::ZERO, DVec2::X, DVec2::ONE, DVec2::Y].map(|v| v * 8.),
                    [[0, 1, 2], [0, 2, 3]],
                    AgentProfile::humanoid_default(),
                    WallClearanceConvention::SolidBoundary,
                )
                .unwrap(),
            );
        }
        tx.upsert_obstacle(
            ObstacleId(7),
            DynamicObstacle2d::obb(DVec2::splat(4.), DVec2::splat(0.5), 0.),
        );
        world.commit(tx).unwrap();
        let pending = world.capture();
        for (steps, expected) in [([2, 0], 2), ([1, 1], 3)] {
            world.restore(&pending);
            BUILDS.with(|c| c.set(0));
            for n in steps {
                let report = world
                    .step_tier1_carving(n, crate::CarveBudget::default())
                    .unwrap();
                assert!(report.deferred.is_empty());
            }
            assert_eq!(world.view().dirty_tile_count(), 0);
            BUILDS.with(|c| assert_eq!(c.get(), expected));
        }
    }

    #[test]
    fn scene_reuses_supports_for_every_candidate_face() {
        let _guard = DeterministicFpGuard::enter();
        let tile = NavTile2d::from_triangles(
            [DVec2::ZERO, DVec2::X, DVec2::ONE, DVec2::Y],
            [[0, 1, 2], [0, 2, 3]],
            AgentProfile::humanoid_default(),
            WallClearanceConvention::SolidBoundary,
        )
        .unwrap();
        let obstacle = DynamicObstacle2d::obb(
            DVec2::splat(-0.4),
            DVec2::new(0.3, 0.02),
            -core::f64::consts::FRAC_PI_4,
        );
        BUILDS.with(|c| c.set(0));
        let scene = Scene::new(&tile, None, [obstacle], &[], 64).unwrap();
        assert_eq!(scene.solids.len(), 1);
        for _ in 0..2 {
            scene.validate(&tile).unwrap();
        }
        BUILDS.with(|c| assert_eq!(c.get(), 1));
    }
}
