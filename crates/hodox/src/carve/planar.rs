use super::{CarveError, CarveResult, rational::ExactRat};
use alloc::{vec, vec::Vec};
use core::cmp::Ordering;
use verim::DVec2;

pub(super) type Point = [ExactRat; 2];
pub(super) type Polygon = Vec<Point>;

pub(super) fn point(value: DVec2, limit: usize) -> CarveResult<Point> {
    Ok([
        ExactRat::from_f64(value.x, limit)?,
        ExactRat::from_f64(value.y, limit)?,
    ])
}

pub(super) fn rounded_candidates(
    point: &Point,
    limit: usize,
) -> CarveResult<impl Iterator<Item = DVec2>> {
    let x = point[0].round(limit)?;
    let z = point[1].round(limit)?;
    Ok(nearest_grid(x, z))
}

// At a rotated corner all four nearest grid points can violate a support
// constraint. Try a small stencil at the coarser coordinate's spacing, even
// when the coordinates are orders of magnitude apart. The caller still
// checks all exact support lines, edge incidence and triangle winding.
pub(super) fn corner_candidates(
    point: &Point,
    limit: usize,
) -> CarveResult<impl Iterator<Item = DVec2>> {
    let x = point[0].round(limit)?;
    let z = point[1].round(limit)?;
    let center = DVec2::new(x.nearest, z.nearest);
    let scale = center.x.abs().max(center.y.abs());
    let step = scale.next_up() - scale;
    let offsets = [-1., 0., 1.];
    let stencil = [step, 2. * step].into_iter().flat_map(move |d| {
        offsets.into_iter().flat_map(move |dx| {
            offsets
                .into_iter()
                .map(move |dz| center + DVec2::new(dx, dz) * d)
        })
    });
    Ok(nearest_grid(x, z).chain(stencil.filter(|p| p.is_finite())))
}
fn nearest_grid(
    x: super::rational::Rounded,
    z: super::rational::Rounded,
) -> impl Iterator<Item = DVec2> {
    [x.nearest, x.down, x.up]
        .into_iter()
        .flat_map(move |x| {
            [z.nearest, z.down, z.up]
                .into_iter()
                .map(move |z| DVec2::new(x, z))
        })
        .filter(|point| point.is_finite())
}

#[derive(Clone)]
pub(super) struct Line(pub [ExactRat; 3]);

impl Line {
    pub(super) fn side(from: &Point, to: &Point, limit: usize) -> CarveResult<Self> {
        let dx = to[0].sub(&from[0], limit)?;
        let dz = to[1].sub(&from[1], limit)?;
        let constant = dz
            .mul(&from[0], limit)?
            .sub(&dx.mul(&from[1], limit)?, limit)?;
        Ok(Self([dz.negated(), dx, constant]))
    }

    pub(super) fn side_sign(&self, point: &Point, limit: usize) -> CarveResult<i8> {
        let [x, z, c] = &self.0;
        let a = x.mul(&point[0], limit)?;
        let b = z.mul(&point[1], limit)?;
        if c.sign() == 0 {
            a.sum_sign(&b, limit)
        } else {
            a.add(&b, limit)?.sum_sign(c, limit)
        }
    }

    pub(super) fn at(&self, point: &Point, limit: usize) -> CarveResult<ExactRat> {
        let [x, z, constant] = &self.0;
        x.mul(&point[0], limit)?
            .add(&z.mul(&point[1], limit)?, limit)?
            .add(constant, limit)
    }
}

pub(super) fn between(
    value: &ExactRat,
    a: &ExactRat,
    b: &ExactRat,
    limit: usize,
) -> CarveResult<bool> {
    let first = value.compare(a, limit)?;
    let last = value.compare(b, limit)?;
    Ok(first == Ordering::Equal || last == Ordering::Equal || first != last)
}

pub(super) fn lerp(a: &Point, b: &Point, t: &ExactRat, limit: usize) -> CarveResult<Point> {
    let coordinate =
        |axis: usize| a[axis].add(&b[axis].sub(&a[axis], limit)?.mul(t, limit)?, limit);
    Ok([coordinate(0)?, coordinate(1)?])
}

fn push_distinct(points: &mut Polygon, point: Point) {
    if points.last() != Some(&point) {
        points.push(point);
    }
}

pub(super) fn orient_sign(a: &Point, b: &Point, c: &Point, limit: usize) -> CarveResult<i8> {
    Line::side(a, b, limit)?.side_sign(c, limit)
}

// Keep the original ring borrowed until the first crossing. A zero-valued
// closing endpoint starts the next ring, as in the original directed clip.
fn split<'a>(
    subject: &[Point],
    lines: impl IntoIterator<Item = &'a Line>,
    mut outside: Option<(&mut Vec<Polygon>, usize)>,
    values: &mut Vec<ExactRat>,
    limit: usize,
) -> CarveResult<bool> {
    let mut ring = alloc::borrow::Cow::Borrowed(subject);
    let mut start = 0;
    let mut overflow = false;
    for line in lines {
        values.clear();
        let (mut positive, mut negative) = (false, false);
        for p in ring.iter() {
            let value = line.at(p, limit)?;
            positive |= value.sign() > 0;
            negative |= value.sign() < 0;
            values.push(value);
        }
        let n = ring.len();
        if n < 3 {
            return Ok(false);
        }
        let mut prev = (start + n - 1) % n;
        if !negative {
            if values[prev].sign() == 0 {
                start = prev;
            }
            continue;
        }
        if !positive {
            return Ok(false);
        }
        let mut inside = Vec::with_capacity(n + 1);
        let mut part = Vec::new();
        for i in (start..n).chain(0..start) {
            let (before, after) = (&values[prev], &values[i]);
            let crossing = if before.sign() * after.sign() < 0 {
                let t = before.div(&before.sub(after, limit)?, limit)?;
                Some(lerp(&ring[prev], &ring[i], &t, limit)?)
            } else if before.sign() == 0 {
                Some(ring[prev].clone())
            } else {
                None
            };
            if let Some(p) = crossing {
                if outside.is_some() {
                    push_distinct(&mut part, p.clone());
                }
                push_distinct(&mut inside, p);
            }
            if after.sign() >= 0 {
                push_distinct(&mut inside, ring[i].clone());
            }
            if outside.is_some() && after.sign() <= 0 {
                push_distinct(&mut part, ring[i].clone());
            }
            prev = i;
        }
        if inside.first() == inside.last() {
            inside.pop();
        }
        if let Some((parts, max)) = &mut outside {
            if part.first() == part.last() {
                part.pop();
            }
            // Strict signs on both sides of a convex ring guarantee area.
            // A later separating line discards all tentative fragments.
            if parts.len() >= *max {
                overflow = true;
            } else {
                parts.push(part);
            }
        }
        ring = alloc::borrow::Cow::Owned(inside);
        start = 0;
    }
    let intersects = has_area(&ring, limit)?;
    if intersects && overflow {
        return Err(CarveError::BudgetExceeded);
    }
    Ok(intersects)
}

pub(super) fn has_area(polygon: &[Point], limit: usize) -> CarveResult<bool> {
    if polygon.len() < 3 {
        return Ok(false);
    }
    let line = Line::side(&polygon[0], &polygon[1], limit)?;
    for vertex in &polygon[2..] {
        if line.side_sign(vertex, limit)? != 0 {
            return Ok(true);
        }
    }
    Ok(false)
}

pub(super) fn intersects<'a>(
    subject: &[Point],
    lines: impl IntoIterator<Item = &'a Line>,
    limit: usize,
) -> CarveResult<bool> {
    split(subject, lines, None, &mut Vec::new(), limit)
}

pub(super) fn subtract<'a>(
    parent: &[Point; 3],
    blockers: impl IntoIterator<Item = &'a [Line]>,
    max_pieces: usize,
    limit: usize,
) -> CarveResult<(Vec<Polygon>, bool)> {
    let mut pieces = vec![parent.to_vec()];
    let mut changed = false;
    let mut values = Vec::new();
    for lines in blockers {
        let mut next = Vec::new();
        for piece in pieces {
            let mark = next.len();
            if split(
                &piece,
                lines,
                Some((&mut next, max_pieces)),
                &mut values,
                limit,
            )? {
                changed = true;
            } else {
                next.truncate(mark);
                next.push(piece);
            }
            if next.len() > max_pieces {
                return Err(CarveError::BudgetExceeded);
            }
        }
        pieces = next;
    }
    Ok((pieces, changed))
}

pub(super) fn bounds(polygon: &[DVec2]) -> [DVec2; 2] {
    polygon.iter().fold(
        [DVec2::splat(f64::INFINITY), DVec2::splat(f64::NEG_INFINITY)],
        |[min, max], &point| [min.min(point), max.max(point)],
    )
}

pub(super) fn box_contact([min, max]: [DVec2; 2], [lo, hi]: [DVec2; 2]) -> bool {
    min.x <= hi.x && min.y <= hi.y && max.x >= lo.x && max.y >= lo.y
}

pub(super) fn positive_overlap(triangle: [DVec2; 3], polygon: &[DVec2]) -> bool {
    let separates = |ring: &[DVec2], other: &[DVec2]| {
        ring.iter()
            .zip(ring.iter().cycle().skip(1))
            .any(|(&from, &to)| {
                other
                    .iter()
                    .all(|&point| crate::math::orient(from, to, point) <= 0.)
            })
    };
    !separates(&triangle, polygon) && !separates(polygon, &triangle)
}
