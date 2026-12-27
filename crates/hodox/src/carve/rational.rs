mod integer;

use super::{CarveError, CarveResult};
use core::cmp::Ordering;
use integer::ExactInt;

#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub(super) struct ExactRat {
    negative: bool,
    numerator: ExactInt,
    denominator: ExactInt,
}

pub(super) struct Rounded {
    pub nearest: f64,
    pub down: f64,
    pub up: f64,
}

impl ExactRat {
    fn new(
        negative: bool,
        numerator: ExactInt,
        denominator: ExactInt,
        limit: usize,
    ) -> CarveResult<Self> {
        if denominator.zero() {
            return Err(CarveError::PrecisionLoss);
        }
        if numerator.zero() {
            return Self::word(0, limit);
        }
        let gcd = ExactInt::gcd(numerator.clone(), denominator.clone(), limit)?;
        Ok(Self {
            negative,
            numerator: numerator.div_rem(&gcd, limit)?.0,
            denominator: denominator.div_rem(&gcd, limit)?.0,
        })
    }

    pub(super) fn word(value: u64, limit: usize) -> CarveResult<Self> {
        Ok(Self {
            negative: false,
            numerator: ExactInt::word(value, limit)?,
            denominator: ExactInt::word(1, limit)?,
        })
    }

    pub(super) fn from_f64(value: f64, limit: usize) -> CarveResult<Self> {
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
            denominator: ExactInt::word(1, limit)?.shl((-power).max(0) as usize, limit)?,
        })
    }

    pub(super) fn sign(&self) -> i8 {
        if self.numerator.zero() {
            0
        } else if self.negative {
            -1
        } else {
            1
        }
    }

    pub(super) fn negated(&self) -> Self {
        let mut result = self.clone();
        if !result.numerator.zero() {
            result.negative = !result.negative;
        }
        result
    }

    pub(super) fn compare(&self, rhs: &Self, limit: usize) -> CarveResult<Ordering> {
        let sign = self.sign().cmp(&rhs.sign());
        if !sign.is_eq() || self == rhs {
            return Ok(sign);
        }
        let order = if self.denominator == rhs.denominator {
            self.numerator.compare(&rhs.numerator)
        } else {
            self.numerator
                .mul(&rhs.denominator, limit)?
                .compare(&rhs.numerator.mul(&self.denominator, limit)?)
        };
        Ok(if self.negative {
            order.reverse()
        } else {
            order
        })
    }

    pub(super) fn add(&self, rhs: &Self, limit: usize) -> CarveResult<Self> {
        if self.numerator.zero() {
            return Ok(rhs.clone());
        }
        if rhs.numerator.zero() {
            return Ok(self.clone());
        }
        let (left, right, denominator) = if self.denominator == rhs.denominator {
            (
                self.numerator.clone(),
                rhs.numerator.clone(),
                self.denominator.clone(),
            )
        } else {
            let gcd = ExactInt::gcd(self.denominator.clone(), rhs.denominator.clone(), limit)?;
            let left_factor = self.denominator.div_rem(&gcd, limit)?.0;
            let right_factor = rhs.denominator.div_rem(&gcd, limit)?.0;
            (
                self.numerator.mul(&right_factor, limit)?,
                rhs.numerator.mul(&left_factor, limit)?,
                self.denominator.mul(&right_factor, limit)?,
            )
        };
        let (negative, magnitude) = if self.negative == rhs.negative {
            (self.negative, left.add(&right, limit)?)
        } else if left.compare(&right).is_lt() {
            (rhs.negative, right.sub(&left))
        } else {
            (self.negative, left.sub(&right))
        };
        Self::new(negative, magnitude, denominator, limit)
    }

    pub(super) fn sub(&self, rhs: &Self, limit: usize) -> CarveResult<Self> {
        self.add(&rhs.negated(), limit)
    }

    pub(super) fn mul(&self, rhs: &Self, limit: usize) -> CarveResult<Self> {
        if self.numerator.zero() || rhs.numerator.zero() {
            return Self::word(0, limit);
        }
        let left = ExactInt::gcd(self.numerator.clone(), rhs.denominator.clone(), limit)?;
        let right = ExactInt::gcd(rhs.numerator.clone(), self.denominator.clone(), limit)?;
        Ok(Self {
            negative: self.negative != rhs.negative,
            numerator: self
                .numerator
                .div_rem(&left, limit)?
                .0
                .mul(&rhs.numerator.div_rem(&right, limit)?.0, limit)?,
            denominator: self
                .denominator
                .div_rem(&right, limit)?
                .0
                .mul(&rhs.denominator.div_rem(&left, limit)?.0, limit)?,
        })
    }

    pub(super) fn div(&self, rhs: &Self, limit: usize) -> CarveResult<Self> {
        if rhs.numerator.zero() {
            return Err(CarveError::PrecisionLoss);
        }
        self.mul(
            &Self {
                negative: rhs.negative,
                numerator: rhs.denominator.clone(),
                denominator: rhs.numerator.clone(),
            },
            limit,
        )
    }

    pub(super) fn round(&self, limit: usize) -> CarveResult<Rounded> {
        if self.numerator.zero() {
            return Ok(Rounded {
                nearest: 0.,
                down: 0.,
                up: 0.,
            });
        }
        let bit_diff = self.numerator.bits() as i128 - self.denominator.bits() as i128;
        if bit_diff > 1024 {
            return Err(CarveError::PrecisionLoss);
        }
        let exponent = if bit_diff < -1075 {
            -1076
        } else {
            let order = if bit_diff >= 0 {
                self.numerator
                    .compare(&self.denominator.shl(bit_diff as usize, limit)?)
            } else {
                self.numerator
                    .shl((-bit_diff) as usize, limit)?
                    .compare(&self.denominator)
            };
            bit_diff as i32 - i32::from(order.is_lt())
        };
        if exponent > 1023 {
            return Err(CarveError::PrecisionLoss);
        }
        let unit = exponent.max(-1022);
        let shift = 52 - unit;
        let (numerator, denominator) = if shift >= 0 {
            (
                self.numerator.shl(shift as usize, limit)?,
                self.denominator.clone(),
            )
        } else {
            (
                self.numerator.clone(),
                self.denominator.shl((-shift) as usize, limit)?,
            )
        };
        let (quotient, remainder) = numerator.div_rem(&denominator, limit)?;
        let floor = quotient.low_word();
        let ceil = floor + u64::from(!remainder.zero());
        let half = remainder.compare(&denominator.sub(&remainder));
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
    fn wide_exact_products_are_budgeted_before_carry() {
        let scale = ExactRat::from_f64(2.0f64.powi(64), 3).unwrap();
        assert_eq!(scale.mul(&scale, 2), Err(CarveError::BudgetExceeded));
        let wide = scale.mul(&scale, 3).unwrap();
        assert_eq!(wide.numerator.bits(), 129);
        assert_eq!(wide.div(&scale, 3).unwrap(), scale);
    }
}
