mod integer;

use super::{CarveError, CarveResult};
use core::cmp::Ordering;
use integer::ExactInt;

#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub(crate) struct ExactRat {
    negative: bool,
    numerator: ExactInt,
    denominator: Denom,
}

pub(crate) struct Rounded {
    pub nearest: f64,
    pub down: f64,
    pub up: f64,
}

// General is always positive, reduced and never a power of two.
#[derive(Clone, Debug, PartialEq, Eq)]
enum Denom {
    Pow2(usize),
    General(ExactInt),
}

impl PartialOrd for Denom {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}
impl Ord for Denom {
    fn cmp(&self, other: &Self) -> Ordering {
        // Compare virtual little-endian limbs, including the low zero words.
        match (self, other) {
            (Self::Pow2(p), Self::Pow2(q)) => (q / 64).cmp(&(p / 64)).then_with(|| p.cmp(q)),
            (Self::General(a), Self::General(b)) => a.cmp(b),
            (Self::Pow2(p), Self::General(b)) => core::iter::repeat_n(0, p / 64)
                .chain(core::iter::once(1u64 << (p % 64)))
                .cmp(b.as_slice().iter().copied()),
            (Self::General(_), Self::Pow2(_)) => other.cmp(self).reverse(),
        }
    }
}
impl Denom {
    fn pow2(p: usize, limit: usize) -> CarveResult<Self> {
        if p / 64 >= limit {
            return Err(CarveError::BudgetExceeded);
        }
        Ok(Self::Pow2(p))
    }
    fn from_int(d: ExactInt) -> Self {
        if d.is_power_of_two() {
            Self::Pow2(d.bits() - 1)
        } else {
            Self::General(d)
        }
    }
    fn scale(&self, n: &ExactInt, limit: usize) -> CarveResult<ExactInt> {
        match self {
            Self::Pow2(p) => n.shl(*p, limit),
            Self::General(d) => n.mul(d, limit),
        }
    }
    fn mul(&self, rhs: &Self, limit: usize) -> CarveResult<Self> {
        match (self, rhs) {
            (Self::Pow2(p), Self::Pow2(q)) => {
                Self::pow2(p.checked_add(*q).ok_or(CarveError::BudgetExceeded)?, limit)
            }
            (Self::General(d), other) | (other, Self::General(d)) => {
                Ok(Self::General(other.scale(d, limit)?))
            }
        }
    }
    // Return both denominators divided by their common factor.
    fn factors(&self, rhs: &Self, limit: usize) -> CarveResult<(Self, Self)> {
        match (self, rhs) {
            (Self::Pow2(p), Self::Pow2(q)) => Ok((
                Self::Pow2(p.saturating_sub(*q)),
                Self::Pow2(q.saturating_sub(*p)),
            )),
            (Self::General(a), Self::General(b)) => {
                let (a, b) = cancel(a.clone(), b.clone(), limit)?;
                Ok((Self::from_int(a), Self::from_int(b)))
            }
            (Self::General(d), Self::Pow2(p)) | (Self::Pow2(p), Self::General(d)) => {
                let shift = d.trailing_zeros().min(*p);
                let mut d = d.clone();
                d.shr_bits(shift);
                let pair = (Self::General(d), Self::Pow2(p - shift));
                Ok(if matches!(self, Self::General(_)) {
                    pair
                } else {
                    (pair.1, pair.0)
                })
            }
        }
    }
    fn reduce(&self, mut n: ExactInt, limit: usize) -> CarveResult<(ExactInt, Self)> {
        match self {
            Self::Pow2(p) => {
                let shift = n.trailing_zeros().min(*p);
                n.shr_bits(shift);
                Ok((n, Self::Pow2(p - shift)))
            }
            Self::General(d) => {
                let (n, d) = cancel(n, d.clone(), limit)?;
                Ok((n, Self::from_int(d)))
            }
        }
    }
}

// Both inputs are nonzero. Strip shared binary factors before odd reduction.
fn cancel(mut a: ExactInt, mut b: ExactInt, limit: usize) -> CarveResult<(ExactInt, ExactInt)> {
    let shift = a.trailing_zeros().min(b.trailing_zeros());
    a.shr_bits(shift);
    b.shr_bits(shift);
    if a.is_power_of_two() || b.is_power_of_two() {
        return Ok((a, b));
    }
    if a == b {
        let one = ExactInt::word(1, limit)?;
        return Ok((one.clone(), one));
    }
    if let Some(pair) = a.reduced_native(&b) {
        return Ok(pair);
    }
    let gcd = ExactInt::gcd(a.clone(), b.clone(), limit)?;
    if gcd.one() {
        Ok((a, b))
    } else {
        Ok((a.div_rem(&gcd, limit)?.0, b.div_rem(&gcd, limit)?.0))
    }
}

fn check_shift(n: &ExactInt, shift: usize, limit: usize) -> CarveResult<()> {
    if n.bits().saturating_add(shift).div_ceil(64) > limit {
        Err(CarveError::BudgetExceeded)
    } else {
        Ok(())
    }
}

impl ExactRat {
    pub(crate) fn word(value: u64, limit: usize) -> CarveResult<Self> {
        Ok(Self {
            negative: false,
            numerator: ExactInt::word(value, limit)?,
            denominator: Denom::pow2(0, limit)?,
        })
    }

    pub(crate) fn from_f64(value: f64, limit: usize) -> CarveResult<Self> {
        if !value.is_finite() {
            return Err(CarveError::PrecisionLoss);
        }
        let bits = value.to_bits();
        let exponent = ((bits >> 52) & 0x7ff) as i32;
        let mantissa = (bits & ((1 << 52) - 1)) | (u64::from(exponent != 0) << 52);
        if mantissa == 0 {
            return Self::word(0, limit);
        }
        let trailing = mantissa.trailing_zeros();
        let power = exponent.max(1) - 1075 + trailing as i32;
        Ok(Self {
            negative: bits >> 63 != 0,
            numerator: ExactInt::word(mantissa >> trailing, limit)?
                .shl(power.max(0) as usize, limit)?,
            denominator: Denom::pow2((-power).max(0) as usize, limit)?,
        })
    }

    pub(crate) fn sign(&self) -> i8 {
        if self.numerator.zero() {
            0
        } else if self.negative {
            -1
        } else {
            1
        }
    }

    pub(crate) fn negated(&self) -> Self {
        let mut result = self.clone();
        if !result.numerator.zero() {
            result.negative = !result.negative;
        }
        result
    }

    pub(crate) fn compare(&self, rhs: &Self, limit: usize) -> CarveResult<Ordering> {
        let sign = self.sign().cmp(&rhs.sign());
        if !sign.is_eq() || self == rhs {
            return Ok(sign);
        }
        let order = self.compare_magnitude(rhs, limit)?;
        Ok(if self.negative {
            order.reverse()
        } else {
            order
        })
    }

    fn compare_magnitude(&self, rhs: &Self, limit: usize) -> CarveResult<Ordering> {
        if self.denominator == rhs.denominator {
            return Ok(self.numerator.compare(&rhs.numerator));
        }
        if let (Denom::Pow2(p), Denom::Pow2(q)) = (&self.denominator, &rhs.denominator) {
            // Retain the old cross-product budget even though we cancel the common shift.
            check_shift(&self.numerator, *q, limit)?;
            check_shift(&rhs.numerator, *p, limit)?;
            let widths = (self.numerator.bits() + q).cmp(&(rhs.numerator.bits() + p));
            if widths != Ordering::Equal {
                return Ok(widths);
            }
            return Ok(self
                .numerator
                .shl(q.saturating_sub(*p), limit)?
                .compare(&rhs.numerator.shl(p.saturating_sub(*q), limit)?));
        }
        Ok(rhs
            .denominator
            .scale(&self.numerator, limit)?
            .compare(&self.denominator.scale(&rhs.numerator, limit)?))
    }

    pub(super) fn sum_sign(&self, rhs: &Self, limit: usize) -> CarveResult<i8> {
        if self.sign() == 0 {
            return Ok(rhs.sign());
        }
        if rhs.sign() == 0 || self.negative == rhs.negative {
            return Ok(self.sign());
        }
        let order = if self.denominator == rhs.denominator {
            self.numerator.compare(&rhs.numerator)
        } else {
            let (a, b) = self.denominator.factors(&rhs.denominator, limit)?;
            b.scale(&self.numerator, limit)?
                .compare(&a.scale(&rhs.numerator, limit)?)
        };
        Ok(match order {
            Ordering::Equal => 0,
            Ordering::Less => rhs.sign(),
            Ordering::Greater => self.sign(),
        })
    }
    pub(crate) fn add(&self, rhs: &Self, limit: usize) -> CarveResult<Self> {
        self.add_signed(rhs, false, limit)
    }
    pub(crate) fn sub(&self, rhs: &Self, limit: usize) -> CarveResult<Self> {
        self.add_signed(rhs, true, limit)
    }
    fn add_signed(&self, rhs: &Self, negate_rhs: bool, limit: usize) -> CarveResult<Self> {
        if rhs.numerator.zero() {
            return Ok(self.clone());
        }
        let right_negative = rhs.negative ^ negate_rhs;
        if self.numerator.zero() {
            return Ok(Self {
                negative: right_negative,
                ..rhs.clone()
            });
        }
        let (mut left, mut right, denominator) = if self.denominator == rhs.denominator {
            (
                self.numerator.clone(),
                rhs.numerator.clone(),
                self.denominator.clone(),
            )
        } else {
            let (a, b) = self.denominator.factors(&rhs.denominator, limit)?;
            (
                b.scale(&self.numerator, limit)?,
                a.scale(&rhs.numerator, limit)?,
                self.denominator.mul(&b, limit)?,
            )
        };
        let (negative, n) = if self.negative == right_negative {
            (self.negative, left.add(&right, limit)?)
        } else {
            match left.compare(&right) {
                Ordering::Equal => return Self::word(0, limit),
                Ordering::Less => {
                    right.sub_assign(&left);
                    (right_negative, right)
                }
                Ordering::Greater => {
                    left.sub_assign(&right);
                    (self.negative, left)
                }
            }
        };
        let (numerator, denominator) = denominator.reduce(n, limit)?;
        Ok(Self {
            negative,
            numerator,
            denominator,
        })
    }
    pub(crate) fn mul(&self, rhs: &Self, limit: usize) -> CarveResult<Self> {
        if self.numerator.zero() || rhs.numerator.zero() {
            return Self::word(0, limit);
        }
        let (a, d) = rhs.denominator.reduce(self.numerator.clone(), limit)?;
        let (b, c) = self.denominator.reduce(rhs.numerator.clone(), limit)?;
        Ok(Self {
            negative: self.negative != rhs.negative,
            numerator: a.mul(&b, limit)?,
            denominator: c.mul(&d, limit)?,
        })
    }
    pub(crate) fn div(&self, rhs: &Self, limit: usize) -> CarveResult<Self> {
        if rhs.numerator.zero() {
            return Err(CarveError::PrecisionLoss);
        }
        if self.numerator.zero() {
            return Self::word(0, limit);
        }
        let (a, b) = cancel(self.numerator.clone(), rhs.numerator.clone(), limit)?;
        let (c, d) = self.denominator.factors(&rhs.denominator, limit)?;
        Ok(Self {
            negative: self.negative != rhs.negative,
            numerator: d.scale(&a, limit)?,
            denominator: c.mul(&Denom::from_int(b), limit)?,
        })
    }

    pub(crate) fn round(&self, limit: usize) -> CarveResult<Rounded> {
        if self.numerator.zero() {
            return Ok(Rounded {
                nearest: 0.,
                down: 0.,
                up: 0.,
            });
        }
        let n = &self.numerator;
        let bits = match &self.denominator {
            Denom::Pow2(p) => p + 1,
            Denom::General(d) => d.bits(),
        };
        let diff = n.bits() as i128 - bits as i128;
        if diff > 1024 {
            return Err(CarveError::PrecisionLoss);
        }
        let exponent = if diff < -1075 {
            -1076
        } else if let Denom::General(d) = &self.denominator {
            let order = if diff >= 0 {
                n.compare(&d.shl(diff as usize, limit)?)
            } else {
                n.shl((-diff) as usize, limit)?.compare(d)
            };
            diff as i32 - i32::from(order.is_lt())
        } else {
            diff as i32
        };
        if exponent > 1023 {
            return Err(CarveError::PrecisionLoss);
        }
        let unit = exponent.max(-1022);
        let shift = 52 - unit;
        let (floor, inexact, half) = match &self.denominator {
            Denom::Pow2(p) => {
                let right = p + (-shift).max(0) as usize;
                let left = shift.max(0) as usize;
                check_shift(n, left, limit)?;
                Denom::pow2(right, limit)?;
                if right >= left {
                    n.split_bits(right - left)
                } else {
                    (n.low_word() << (left - right), false, Ordering::Less)
                }
            }
            Denom::General(d) => {
                let numerator = n.shl(shift.max(0) as usize, limit)?;
                let mut denominator = d.shl((-shift).max(0) as usize, limit)?;
                let (quotient, remainder) = numerator.div_rem(&denominator, limit)?;
                denominator.sub_assign(&remainder);
                (
                    quotient.low_word(),
                    !remainder.zero(),
                    remainder.compare(&denominator),
                )
            }
        };
        let ceil = floor + u64::from(inexact);
        let nearest = floor + u64::from(half.is_gt() || (half.is_eq() && floor % 2 != 0));
        let encode = |significand| {
            let offset = if exponent < -1022 {
                0
            } else {
                ((unit + 1022) as u64) << 52
            };
            let bits = offset + significand;
            f64::from_bits(bits | (u64::from(self.negative && bits != 0) << 63))
        };
        Ok(Rounded {
            nearest: encode(nearest),
            down: encode(if self.negative { ceil } else { floor }),
            up: encode(if self.negative { floor } else { ceil }),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ieee_round_trip_including_extreme_exponents() {
        for value in [
            0.,
            -0.,
            1.,
            -0.1,
            16_777_216.,
            f64::from_bits(1),
            f64::MIN_POSITIVE,
            f64::MAX,
        ] {
            let rounded = ExactRat::from_f64(value, 40).unwrap().round(40).unwrap();
            for actual in [rounded.nearest, rounded.down, rounded.up] {
                assert_eq!(actual.to_bits(), (value + 0.).to_bits());
            }
        }
    }

    #[test]
    fn rounds_midpoints_even_and_directs_negative_values() {
        let one = ExactRat::word(1, 4).unwrap();
        let two = ExactRat::word(2, 4).unwrap();
        let next = ExactRat::from_f64(1.0f64.next_up(), 4).unwrap();
        let midpoint = one.add(&next, 4).unwrap().div(&two, 4).unwrap();
        let rounded = midpoint.negated().round(4).unwrap();
        assert_eq!(rounded.nearest, -1.);
        assert_eq!(rounded.up, -1.);
        assert_eq!(rounded.down, -1.0f64.next_up());
        let subnormal = ExactRat::from_f64(f64::from_bits(1), 40).unwrap();
        let tie = subnormal.div(&two, 40).unwrap().round(40).unwrap();
        assert_eq!(tie.nearest.to_bits(), 0);
        assert_eq!(tie.up.to_bits(), 1);
    }

    #[test]
    fn compact_denominators_reproduce_little_endian_structural_order() {
        let one = ExactInt::word(1, 20).unwrap();
        for p in [0, 1, 32, 63, 64, 65, 127, 128, 255, 256, 1074] {
            let left = one.shl(p, 20).unwrap();
            for q in [0, 1, 63, 64, 65, 127, 128, 255, 256, 1074] {
                for k in [1, 3, 11] {
                    let right = ExactInt::word(k, 20).unwrap().shl(q, 20).unwrap();
                    assert_eq!(
                        Denom::Pow2(p).cmp(&Denom::from_int(right.clone())),
                        left.as_slice().cmp(right.as_slice())
                    );
                }
            }
        }
        assert_eq!(
            ExactRat::from_f64(f64::from_bits(1), 16),
            Err(CarveError::BudgetExceeded)
        );
        assert_eq!(ExactRat::from_f64(0., 0), Err(CarveError::BudgetExceeded));
    }

    #[test]
    fn mixed_reduction_and_signed_operations_are_canonical() {
        let int = |n| ExactRat::word(n, 8).unwrap();
        for a in 1..=20 {
            for b in 1..=24 {
                let ratio = int(a).div(&int(b), 8).unwrap();
                assert_eq!(ratio.round(8).unwrap().nearest, a as f64 / b as f64);
                assert_eq!(ratio.mul(&int(b), 8).unwrap(), int(a));
                let half = ExactRat::from_f64(0.5, 8).unwrap();
                let sum = ratio.add(&half, 8).unwrap();
                assert_eq!(sum, int(2 * a + b).div(&int(2 * b), 8).unwrap());
                assert_eq!(half.sub(&sum, 8).unwrap(), ratio.negated());
                assert_eq!(
                    ratio.sum_sign(&half.negated(), 8).unwrap(),
                    (2 * a).cmp(&b) as i8
                );
            }
        }
    }

    #[test]
    fn wide_exact_products_are_budgeted_before_carry() {
        let scale = ExactRat::from_f64(2.0f64.powi(64), 3).unwrap();
        assert_eq!(scale.mul(&scale, 2), Err(CarveError::BudgetExceeded));
        let wide = scale.mul(&scale, 3).unwrap();
        assert_eq!(wide.numerator.bits(), 129);
        assert_eq!(wide.div(&scale, 3).unwrap(), scale);
    }
}
