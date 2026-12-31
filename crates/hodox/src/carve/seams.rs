use super::{
    CarveError, CarveResult,
    planar::{self, Point},
    rational::ExactRat,
    scene::{Parent, Scene},
};
use crate::{
    NavTile, ReplacementSeam, SurfacePoint,
    identity::{SurfaceSheetId, TileCoord},
    math::orient,
    seam::SeamBinding,
};
use alloc::{
    collections::{BTreeMap, BTreeSet},
    vec,
    vec::Vec,
};
use verim::DVec2;

pub(super) type Edge = (u32, u8);
pub(super) type Sources<'a, V> = (TileCoord, &'a [(&'a SeamBinding, &'a NavTile<V>)]);
type Span = [ExactRat; 2];

pub(super) struct SeamPlan {
    pub border: u64,
    pub whole: bool,
    pub runs: Vec<[Point; 2]>,
    pub knots: BTreeMap<Point, DVec2>,
    parent: [DVec2; 2],
    reverse: bool,
}

fn edge<V: SurfacePoint>(
    tile: &NavTile<V>,
    (face, side): Edge,
    sheet: SurfaceSheetId,
) -> CarveResult<[V; 2]> {
    if tile
        .opposite()
        .get(face as usize)
        .and_then(|row| row.get(side as usize))
        != Some(&None)
        || tile.sheets()[face as usize] != sheet
    {
        return Err(CarveError::InvalidSeam);
    }
    let points = tile.points(face);
    Ok([points[side as usize], points[(side as usize + 1) % 3]])
}

fn subtract_span(runs: &mut Vec<Span>, [lo, hi]: Span, limit: usize) -> CarveResult<()> {
    let mut next = Vec::new();
    for [begin, end] in core::mem::take(runs) {
        if !begin.compare(&hi, limit)?.is_lt() || !end.compare(&lo, limit)?.is_gt() {
            next.push([begin, end]);
        } else {
            if begin.compare(&lo, limit)?.is_lt() {
                next.push([begin, lo.clone()]);
            }
            if end.compare(&hi, limit)?.is_gt() {
                next.push([hi.clone(), end]);
            }
        }
    }
    *runs = next;
    Ok(())
}

fn blocked<V: SurfacePoint>(
    scene: &Scene<'_, V>,
    tile: &NavTile<V>,
    face: u32,
    source: &[Point; 2],
    runs: &mut Vec<Span>,
    limit: usize,
) -> CarveResult<()> {
    let parent = Parent::new(tile.points(face).map(V::xyz), limit)?;
    for blocker in scene.blockers(&parent, limit)? {
        let mut lo = ExactRat::word(0, limit)?;
        let mut hi = ExactRat::word(1, limit)?;
        for line in &blocker.lines {
            let start = line.at(&source[0], limit)?;
            let end = line.at(&source[1], limit)?;
            if start.sign() < 0 && end.sign() < 0 {
                hi = lo.clone();
                break;
            }
            if start.sign() < 0 || end.sign() < 0 {
                let cut = start.div(&start.sub(&end, limit)?, limit)?;
                if start.sign() < 0 && cut.compare(&lo, limit)?.is_gt() {
                    lo = cut;
                } else if end.sign() < 0 && cut.compare(&hi, limit)?.is_lt() {
                    hi = cut;
                }
            }
        }
        if lo.compare(&hi, limit)?.is_lt()
            && planar::intersects(&parent.points, &blocker.lines, limit)?
        {
            subtract_span(runs, [lo, hi], limit)?;
        }
    }
    Ok(())
}

fn dominant([a, b]: [DVec2; 2]) -> usize {
    let delta = b - a;
    usize::from(delta.x.abs() <= delta.y.abs())
}

fn snap_along(
    point: &Point,
    [from, to]: [DVec2; 2],
    toward_end: bool,
    limit: usize,
) -> CarveResult<DVec2> {
    let axis = dominant([from, to]);
    let increasing = (to.to_array()[axis] > from.to_array()[axis]) == toward_end;
    for candidate in planar::rounded_candidates(point, limit)? {
        if orient(from, to, candidate) != 0.
            || candidate.min(from.min(to)) != from.min(to)
            || candidate.max(from.max(to)) != from.max(to)
        {
            continue;
        }
        let order =
            ExactRat::from_f64(candidate.to_array()[axis], limit)?.compare(&point[axis], limit)?;
        if (increasing && !order.is_lt()) || (!increasing && !order.is_gt()) {
            return Ok(candidate);
        }
    }
    Err(CarveError::PrecisionLoss)
}

pub(super) fn plan<V: SurfacePoint>(
    scene: &Scene<'_, V>,
    base: &NavTile<V>,
    (coord, sources): Sources<'_, V>,
    max_runs: usize,
    limit: usize,
) -> CarveResult<BTreeMap<Edge, SeamPlan>> {
    let mut plans = BTreeMap::new();
    let mut borders = BTreeSet::new();
    for &(binding, peer) in sources {
        let reverse = coord == binding.tile_b;
        if binding.tile_a == binding.tile_b
            || (!reverse && coord != binding.tile_a)
            || peer.profile() != base.profile()
            || !borders.insert(binding.seam.border)
        {
            return Err(CarveError::InvalidSeam);
        }
        let (own, other) = if reverse {
            (binding.edge_b, binding.edge_a)
        } else {
            (binding.edge_a, binding.edge_b)
        };
        let mut parent = edge(base, own, binding.seam.sheet)?.map(V::plane);
        let mut remote = edge(peer, other, binding.seam.sheet)?.map(V::plane);
        if reverse {
            parent.reverse();
        } else {
            remote.reverse();
        }
        if parent != remote {
            return Err(CarveError::InvalidSeam);
        }
        let local_hit = scene.contact(base.points(own.0));
        let remote_hit = scene.contact(peer.points(other.0));
        if !local_hit && !remote_hit {
            if max_runs == 0 {
                return Err(CarveError::BudgetExceeded);
            }
            if plans
                .insert(
                    own,
                    SeamPlan {
                        border: binding.seam.border,
                        whole: true,
                        runs: Vec::new(),
                        knots: BTreeMap::new(),
                        parent,
                        reverse,
                    },
                )
                .is_some()
            {
                return Err(CarveError::InvalidSeam);
            }
            continue;
        }
        let source = [
            planar::point(parent[0], limit)?,
            planar::point(parent[1], limit)?,
        ];
        let full = [ExactRat::word(0, limit)?, ExactRat::word(1, limit)?];
        let mut spans = vec![full.clone()];
        if local_hit {
            blocked(scene, base, own.0, &source, &mut spans, limit)?;
        }
        if remote_hit {
            blocked(scene, peer, other.0, &source, &mut spans, limit)?;
        }
        let whole = spans.as_slice() == [full];
        if spans.len() > max_runs {
            return Err(CarveError::BudgetExceeded);
        }
        let mut knots = BTreeMap::new();
        let mut runs = Vec::new();
        for [lo, hi] in spans {
            let from = planar::lerp(&source[0], &source[1], &lo, limit)?;
            let to = planar::lerp(&source[0], &source[1], &hi, limit)?;
            let rounded = [
                snap_along(&from, parent, true, limit)?,
                snap_along(&to, parent, false, limit)?,
            ];
            let axis = dominant(parent);
            let [start, end] = parent.map(|point| point.to_array()[axis]);
            let [low, high] = rounded.map(|point| point.to_array()[axis]);
            if (start < end) != (low < high) || low == high {
                return Err(CarveError::PrecisionLoss);
            }
            knots.insert(from.clone(), rounded[0]);
            knots.insert(to.clone(), rounded[1]);
            runs.push([from, to]);
        }
        if plans
            .insert(
                own,
                SeamPlan {
                    border: binding.seam.border,
                    whole,
                    runs,
                    knots,
                    parent,
                    reverse,
                },
            )
            .is_some()
        {
            return Err(CarveError::InvalidSeam);
        }
    }
    Ok(plans)
}

impl SeamPlan {
    pub(super) fn fragment(
        &self,
        edge: Edge,
        mut points: [&Point; 2],
        mut rounded: [DVec2; 2],
    ) -> CarveResult<Option<ReplacementSeam>> {
        if self.reverse {
            points.reverse();
            rounded.reverse();
        }
        if self.whole && self.runs.is_empty() {
            return Ok((rounded == self.parent).then_some(ReplacementSeam {
                border: self.border,
                edge,
                interval: [0., 1.],
            }));
        }
        if !self.runs.iter().any(|[a, b]| points == [a, b]) {
            return Ok(None);
        }
        let [a, b] = self.parent;
        let axis = dominant(self.parent);
        let [from, to] = self.parent.map(|point| point.to_array()[axis]);
        let span = rounded.map(|point| {
            if point == a {
                0.
            } else if point == b {
                1.
            } else {
                (point.to_array()[axis] - from) / (to - from)
            }
        });
        if span[0] >= span[1] || !span.iter().all(|value| (0. ..=1.).contains(value)) {
            return Err(CarveError::PrecisionLoss);
        }
        Ok(Some(ReplacementSeam {
            border: self.border,
            interval: span,
            edge,
        }))
    }
}
