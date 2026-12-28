use super::{
    CarveError, CarvePolygon2d, CarveResult,
    planar::{self, Line, Point},
    rational::ExactRat,
};
use crate::{DynamicObstacle, NavTile, SurfacePoint};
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
            if line.at(point, limit)?.sign() == 0 {
                mask |= 1 << side;
            }
        }
        Ok(mask)
    }
}

struct BoxBounds<V> {
    obstacle: DynamicObstacle<V>,
    lo: DVec3,
    hi: DVec3,
}

impl<V> BoxBounds<V> {
    fn contact(&self, [first, second, third]: [DVec3; 3]) -> bool {
        let low = first.min(second).min(third);
        let high = first.max(second).max(third);
        low.min(self.hi) == low && high.max(self.lo) == high
    }

    fn blocker(&self, height: &Line, limit: usize) -> CarveResult<Blocker> {
        let zero = ExactRat::word(0, limit)?;
        let one = ExactRat::word(1, limit)?;
        let exact = |value| ExactRat::from_f64(value, limit);
        let [x, z, constant] = &height.0;
        Ok(Blocker {
            lines: alloc::vec![
                Line([one.clone(), zero.clone(), exact(self.lo.x)?.negated()]),
                Line([one.negated(), zero.clone(), exact(self.hi.x)?]),
                Line([zero.clone(), one.clone(), exact(self.lo.z)?.negated()]),
                Line([zero, one.negated(), exact(self.hi.z)?]),
                Line([
                    x.clone(),
                    z.clone(),
                    constant.sub(&exact(self.lo.y)?, limit)?
                ]),
                Line([
                    x.negated(),
                    z.negated(),
                    exact(self.hi.y)?.sub(constant, limit)?
                ]),
            ],
        })
    }
}

#[derive(Clone)]
pub(super) struct Blocker {
    pub lines: Vec<Line>,
}

impl Blocker {
    pub(super) fn support<'a>(
        &'a self,
        point: &Point,
        limit: usize,
        output: &mut Vec<&'a Line>,
    ) -> CarveResult<()> {
        let before = output.len();
        for line in &self.lines {
            match line.at(point, limit)?.sign() {
                -1 => {
                    output.truncate(before);
                    break;
                }
                0 => output.push(line),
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

pub(super) struct Scene<'a, V> {
    boxes: Vec<BoxBounds<V>>,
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
        let mut boxes = Vec::new();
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
            boxes.push(BoxBounds { obstacle, lo, hi });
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
            footprints.push(Footprint {
                bounds: planar::bounds(vertices),
                polygon,
                blocker: Blocker { lines },
            });
        }
        Ok(Self { boxes, footprints })
    }

    pub(super) fn active_on(&self, tile: &NavTile<V>) -> bool {
        !self.footprints.is_empty()
            || self
                .boxes
                .iter()
                .any(|bounds| crate::query::overlaps(tile, bounds.obstacle, |_| {}))
    }

    pub(super) fn blockers(&self, parent: &Parent, limit: usize) -> CarveResult<Vec<Blocker>> {
        let mut blockers = Vec::new();
        for bounds in &self.boxes {
            if bounds.contact(parent.xyz) {
                blockers.push(bounds.blocker(&parent.height, limit)?);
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
        if self
            .boxes
            .iter()
            .any(|bounds| crate::query::intrudes(tile, bounds.obstacle))
        {
            return Err(CarveError::PrecisionLoss);
        }
        for footprint in &self.footprints {
            for face in 0..tile.triangles().len() as u32 {
                let points = tile.points(face).map(V::plane);
                if planar::box_contact(planar::bounds(&points), footprint.bounds)
                    && planar::positive_overlap(points, footprint.polygon.vertices())
                {
                    return Err(CarveError::PrecisionLoss);
                }
            }
        }
        Ok(())
    }
}
