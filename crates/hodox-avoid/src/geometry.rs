//! Filtered predicates for binary32 wall coordinates and swept displacements.
use verim::DVec2;

/// Knuth's TwoSum returns the rounded sum and its exact residual.
pub(super) fn two_sum(a: f64, b: f64) -> (f64, f64) {
    let sum = a + b;
    let rounded = sum - a;
    (sum, (a - (sum - rounded)) + (b - rounded))
}

// Keep the displacement separate: even binary64 can lose it in p + v * t.
// Each term is either a binary32 coordinate or an exact binary32 product.
#[derive(Debug, Clone, Copy)]
pub(super) struct Offset([DVec2; 3]);

impl Offset {
    pub fn between(to: DVec2, from: DVec2) -> Self {
        Self([to, -from, DVec2::ZERO])
    }

    fn shifted(mut self, delta: DVec2) -> Self {
        self.0[2] = delta;
        self
    }

    pub fn left(self) -> Self {
        Self(self.0.map(|v| DVec2::new(-v.y, v.x)))
    }

    fn value(self) -> DVec2 {
        self.0[0] + self.0[1] + self.0[2]
    }

    fn magnitude(self) -> DVec2 {
        let base = self.0[0] + self.0[1];
        DVec2::new(
            base.x.abs() + self.0[2].x.abs(),
            base.y.abs() + self.0[2].y.abs(),
        )
    }

    pub fn dot(self, other: Self) -> f64 {
        let dot = self.value().dot(other.value());
        let scale = self.magnitude().dot(other.magnitude());
        // Two additions per component, a product and a sum. Refine when
        // cancellation could exhaust the precision needed for binary32.
        const FILTER: f64 = 8.0 * f64::EPSILON / f32::EPSILON as f64;
        if scale == 0.0 || dot.abs() > FILTER * scale {
            dot
        } else {
            self.exact_dot(other).estimate()
        }
    }

    fn exact_dot(self, other: Self) -> Expansion<37> {
        // At most 3 x 3 vector pairs, two products each, two parts per
        // product, plus one slot for a squared radius.
        let mut sum = Expansion::new();
        for a in self.0 {
            for b in other.0 {
                sum.add_product(a.x, b.x);
                sum.add_product(a.y, b.y);
            }
        }
        sum
    }

    fn outside_disc(self, r2: f64) -> bool {
        let d2 = self.value().length_squared();
        let error = 16.0 * f64::EPSILON * (self.magnitude().length_squared() + r2);
        if (d2 - r2).abs() > error {
            return d2 > r2;
        }
        let mut gap = self.exact_dot(self);
        gap.add(-r2);
        gap.estimate() >= 0.0
    }

    // Compare (axis · offset)^2 with r² |axis|² without normalizing the axis.
    fn outside_strip(self, axis: Self, r2: f64) -> bool {
        let dot = self.value().dot(axis.value());
        let limit = r2 * axis.value().length_squared();
        let scale = self.magnitude().dot(axis.magnitude());
        let gap = dot * dot - limit;
        if gap.abs() > 32.0 * f64::EPSILON * (scale * scale + limit) {
            return gap > 0.0;
        }
        self.exact_strip_test(axis, r2)
    }

    #[inline(never)]
    fn exact_strip_test(self, axis: Self, r2: f64) -> bool {
        // The axis is a difference of two binary32 points or a velocity.
        // Its dot with the offset has at most 8 exact coordinate products
        // and 4 two-part displacement products. |axis|² has at most 8 terms.
        let projection = self.exact_dot(axis);
        let mut gap = Expansion::<{ 2 * (16 * 16 + 8) }>::new();
        for &a in projection.terms() {
            for &b in projection.terms() {
                gap.add_product(a, b);
            }
        }
        for &a in axis.exact_dot(axis).terms() {
            gap.add_product(a, -r2);
        }
        gap.estimate() >= 0.0
    }
}

// An in-place, zero-eliminating floating-point expansion. Even the squared
// swept determinant has degree at most six in binary32 inputs, so all parts
// (down to 2^-894) and the splitter intermediates fit normal binary64.
struct Expansion<const N: usize> {
    parts: [f64; N],
    len: usize,
}

impl<const N: usize> Expansion<N> {
    fn new() -> Self {
        Self {
            parts: [0.0; N],
            len: 0,
        }
    }

    fn terms(&self) -> &[f64] {
        &self.parts[..self.len]
    }

    fn estimate(&self) -> f64 {
        self.terms().iter().sum()
    }

    fn add(&mut self, mut value: f64) {
        if value == 0.0 {
            return;
        }
        let mut n = 0;
        for i in 0..self.len {
            let part = self.parts[i];
            let (sum, error) = two_sum(value, part);
            if error != 0.0 {
                self.parts[n] = error;
                n += 1;
            }
            value = sum;
        }
        if value != 0.0 {
            self.parts[n] = value;
            n += 1;
        }
        self.len = n;
    }

    fn add_product(&mut self, a: f64, b: f64) {
        if a == 0.0 || b == 0.0 {
            return;
        }
        // Dekker's split recovers the product residual without an FMA.
        let split = |x: f64| {
            let c = 134_217_729.0 * x;
            let hi = c - (c - x);
            (hi, x - hi)
        };
        let (ah, al) = split(a);
        let (bh, bl) = split(b);
        let product = a * b;
        self.add((((ah * bh - product) + al * bh) + ah * bl) + al * bl);
        self.add(product);
    }
}

fn opposite(a: f64, b: f64) -> bool {
    (a < 0.0 && b > 0.0) || (a > 0.0 && b < 0.0)
}

// Distance from a point to the segment whose endpoints have offsets u and v
// from that point. The axis need only be a positive multiple of v - u.
fn clear_point(u: Offset, v: Offset, axis: Offset, r2: f64) -> bool {
    if u.dot(axis) >= 0.0 {
        u.outside_disc(r2)
    } else if v.dot(axis) <= 0.0 {
        v.outside_disc(r2)
    } else {
        u.outside_strip(axis.left(), r2)
    }
}

/// Test the two closed segments independently of the LP support plane.
pub(super) fn clear_sweep(
    p: DVec2,
    velocity: DVec2,
    time: f64,
    [a, b]: [DVec2; 2],
    radius: f64,
) -> bool {
    let edge = Offset::between(b, a);
    let normal = edge.left();
    let delta = velocity * time;
    let ap = Offset::between(p, a);
    let bp = Offset::between(p, b);
    let aq = ap.shifted(delta);
    let bq = bp.shifted(delta);
    let start = normal.dot(ap);
    let end = normal.dot(aq);
    let motion = Offset::between(velocity, DVec2::ZERO);
    let crosses = opposite(start, end);
    if crosses {
        // Crossing the supporting line misses the finite wall only when
        // both endpoints lie strictly on the same side of the trajectory.
        let side_a = motion.left().dot(ap);
        let side_b = motion.left().dot(bp);
        if side_a == 0.0 || side_b == 0.0 || opposite(side_a, side_b) {
            return false;
        }
    }
    if radius == 0.0 {
        // A zero radius permits contact, but not crossing. A center starting
        // on the segment must leave on the directed left side or stay on it.
        return start != 0.0 || end >= 0.0 || edge.dot(ap) < 0.0 || edge.dot(bp) > 0.0;
    }
    let r2 = radius * radius;
    if !crosses && ap.outside_strip(normal, r2) && aq.outside_strip(normal, r2) {
        return true;
    }
    // Disjoint planar segments attain their minimum at an endpoint of at
    // least one segment. Include the two possible mid-tick endpoint grazes.
    clear_point(ap, bp, Offset::between(a, b), r2)
        && clear_point(aq, bq, Offset::between(a, b), r2)
        && clear_point(ap, aq, motion, r2)
        && clear_point(bp, bq, motion, r2)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn exact_offsets_recover_signs_after_cancellation() {
        let far = DVec2::splat(-f64::from(f32::MAX));
        let edge = Offset::between(DVec2::X, far);
        let inward = Offset::between(DVec2::Y, DVec2::X);
        // The two rounded products cancel. The discarded end coordinate
        // determines the sign of both the projection and the orientation.
        assert_eq!(edge.dot(inward), -1.0);
        assert_eq!(edge.left().dot(inward.left()), -1.0);
        assert_eq!(
            edge.left().dot(Offset::between(DVec2::ONE, DVec2::ZERO)),
            1.0
        );
    }

    #[test]
    fn sweep_distinguishes_mid_step_contacts_from_crossings_and_near_misses() {
        let wall = [DVec2::ZERO, DVec2::Y];
        let sweep = |y, r| clear_sweep(DVec2::new(-1.0, y), DVec2::X * 2.0, 1.0, wall, r);
        assert!(!sweep(0.5, 0.0));
        assert!(sweep(-0.25, 0.0));
        assert!(!sweep(-0.25, 0.5));
        assert!(sweep(-0.5, 0.5));
        assert!(!sweep(1.25, 0.5));
        assert!(sweep(1.5, 0.5));
    }

    #[test]
    fn exact_strip_test_detects_a_sub_ulp_motion_at_contact() {
        let wall = [-DVec2::X, DVec2::X];
        let velocity = DVec2::Y * f64::from(f32::MIN_POSITIVE);
        let time = f64::from(f32::MIN_POSITIVE);
        assert!(clear_sweep(DVec2::Y, velocity, time, wall, 1.0));
        assert!(!clear_sweep(DVec2::Y, -velocity, time, wall, 1.0));
    }
}
