//! Independent exact reference arithmetic for small geometry fixtures.

mod integer;
use core::ops::{Add, Mul, Sub};
pub use integer::BigInt;

/// Reduced fraction with positive denominator and unique zero.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct BigRational {
    numerator: BigInt,
    denominator: BigInt,
}

impl BigRational {
    /// Construct a reduced fraction, rejecting a zero denominator.
    pub fn new(n: BigInt, d: BigInt) -> Option<Self> {
        let (numerator, denominator) = BigInt::reduce(n, d)?;
        Some(Self {
            numerator,
            denominator,
        })
    }

    /// Exact rational value of a finite binary64 input, including subnormals.
    pub fn from_f64(value: f64) -> Option<Self> {
        if !value.is_finite() {
            return None;
        }
        if value == 0. {
            return Some(0.into());
        }
        let bits = value.to_bits();
        let exponent = ((bits >> 52) & 0x7ff) as i32;
        let significand = (bits & ((1 << 52) - 1)) | (u64::from(exponent != 0) << 52);
        let mut numerator = BigInt::from(i128::from(significand) * if value < 0. { -1 } else { 1 });
        let mut denominator = BigInt::from(1);
        let power = exponent.max(1) - 1075;
        let scale = if power < 0 {
            &mut denominator
        } else {
            &mut numerator
        };
        for _ in 0..power.unsigned_abs() {
            *scale = &*scale + &*scale;
        }
        Self::new(numerator, denominator)
    }

    /// Signed numerator in lowest terms.
    pub fn numerator(&self) -> &BigInt {
        &self.numerator
    }

    /// Positive denominator in lowest terms.
    pub fn denominator(&self) -> &BigInt {
        &self.denominator
    }

    /// Sign of the exact value.
    pub fn sign(&self) -> i8 {
        self.numerator.sign()
    }
    fn quotient(&self, b: &Self) -> Option<Self> {
        Self::new(
            &self.numerator * &b.denominator,
            &self.denominator * &b.numerator,
        )
    }
}

impl From<i128> for BigRational {
    fn from(n: i128) -> Self {
        Self {
            numerator: n.into(),
            denominator: 1.into(),
        }
    }
}

impl Add for &BigRational {
    type Output = BigRational;
    fn add(self, b: Self) -> BigRational {
        let n = &(&self.numerator * &b.denominator) + &(&b.numerator * &self.denominator);
        BigRational::new(n, &self.denominator * &b.denominator).expect("positive denominators")
    }
}

impl Sub for &BigRational {
    type Output = BigRational;
    fn sub(self, b: Self) -> BigRational {
        let n = &(&self.numerator * &b.denominator) - &(&b.numerator * &self.denominator);
        BigRational::new(n, &self.denominator * &b.denominator).expect("positive denominators")
    }
}

impl Mul for &BigRational {
    type Output = BigRational;
    fn mul(self, b: Self) -> BigRational {
        BigRational::new(
            &self.numerator * &b.numerator,
            &self.denominator * &b.denominator,
        )
        .expect("positive denominators")
    }
}

/// Exact planar point or vector.
pub type Point = [BigRational; 2];
fn delta(a: &Point, b: &Point) -> Point {
    [&a[0] - &b[0], &a[1] - &b[1]]
}

fn cross(a: &Point, b: &Point) -> BigRational {
    &(&a[0] * &b[1]) - &(&a[1] * &b[0])
}

fn squared(a: &Point) -> BigRational {
    &(&a[0] * &a[0]) + &(&a[1] * &a[1])
}

/// Signed double area, positive for counterclockwise order.
pub fn orient2d_exact(a: &Point, b: &Point, c: &Point) -> BigRational {
    cross(&delta(b, a), &delta(c, a))
}

/// Intersection of two nonparallel closed segments, including endpoint contact.
/// Parallel and collinear supporting lines return `None`.
pub fn segment_intersection_exact(a: &Point, b: &Point, c: &Point, d: &Point) -> Option<Point> {
    let r = delta(b, a);
    let s = delta(d, c);
    let q = delta(c, a);
    let det = cross(&r, &s);
    let t = cross(&q, &s).quotient(&det)?;
    let u = cross(&q, &r).quotient(&det)?;
    if [&t, &u]
        .iter()
        .any(|&v| v.sign() < 0 || v.numerator() > v.denominator())
    {
        return None;
    }
    Some([&a[0] + &(&t * &r[0]), &a[1] + &(&t * &r[1])])
}

/// Signed incircle determinant, positive inside a counterclockwise triangle's circle.
pub fn incircle_exact(a: &Point, b: &Point, c: &Point, p: &Point) -> BigRational {
    let a = delta(a, p);
    let b = delta(b, p);
    let c = delta(c, p);
    let x = &squared(&a) * &cross(&b, &c);
    let y = &squared(&b) * &cross(&c, &a);
    let z = &squared(&c) * &cross(&a, &b);
    &(&x + &y) + &z
}
