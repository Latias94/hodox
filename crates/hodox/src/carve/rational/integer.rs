use super::{CarveError, CarveResult};
use alloc::{vec, vec::Vec};
use core::cmp::Ordering;

#[derive(Clone, Debug, Default, PartialEq, Eq, PartialOrd, Ord)]
pub(super) struct ExactInt(Vec<u64>);

impl ExactInt {
    pub(super) fn word(word: u64, limit: usize) -> CarveResult<Self> {
        if word == 0 {
            return Ok(Self::default());
        }
        if limit == 0 {
            return Err(CarveError::BudgetExceeded);
        }
        Ok(Self(vec![word]))
    }

    fn trim(mut words: Vec<u64>) -> Self {
        while words.last() == Some(&0) {
            words.pop();
        }
        Self(words)
    }

    pub(super) fn zero(&self) -> bool {
        self.0.is_empty()
    }

    pub(super) fn one(&self) -> bool {
        self.0 == [1]
    }

    pub(super) fn low_word(&self) -> u64 {
        self.0.first().copied().unwrap_or(0)
    }

    pub(super) fn bits(&self) -> usize {
        self.0.last().map_or(0, |word| {
            (self.0.len() - 1) * 64 + (64 - word.leading_zeros() as usize)
        })
    }

    pub(super) fn compare(&self, rhs: &Self) -> Ordering {
        self.0
            .len()
            .cmp(&rhs.0.len())
            .then_with(|| self.0.iter().rev().cmp(rhs.0.iter().rev()))
    }

    fn append(words: &mut Vec<u64>, carry: u64, limit: usize) -> CarveResult<()> {
        if carry != 0 {
            if words.len() == limit {
                return Err(CarveError::BudgetExceeded);
            }
            words.push(carry);
        }
        Ok(())
    }

    pub(super) fn add(&self, rhs: &Self, limit: usize) -> CarveResult<Self> {
        let count = self.0.len().max(rhs.0.len());
        let mut words = Vec::with_capacity(count);
        let mut carry = 0;
        for index in 0..count {
            let left = self.0.get(index).copied().unwrap_or(0);
            let right = rhs.0.get(index).copied().unwrap_or(0);
            let sum = u128::from(left) + u128::from(right) + u128::from(carry);
            words.push(sum as u64);
            carry = (sum >> 64) as u64;
        }
        Self::append(&mut words, carry, limit)?;
        Ok(Self(words))
    }

    pub(super) fn sub(&self, rhs: &Self) -> Self {
        let mut words = self.0.clone();
        let mut borrow = false;
        for (index, word) in words.iter_mut().enumerate() {
            let (diff, first) = word.overflowing_sub(rhs.0.get(index).copied().unwrap_or(0));
            let (diff, second) = diff.overflowing_sub(u64::from(borrow));
            *word = diff;
            borrow = first || second;
        }
        Self::trim(words)
    }

    pub(super) fn mul(&self, rhs: &Self, limit: usize) -> CarveResult<Self> {
        if self.zero() || rhs.zero() {
            return Ok(Self::default());
        }
        if self.one() || rhs.one() {
            return Ok(if self.one() { rhs } else { self }.clone());
        }
        let capacity = self
            .0
            .len()
            .checked_add(rhs.0.len())
            .ok_or(CarveError::BudgetExceeded)?;
        if capacity - 1 > limit {
            return Err(CarveError::BudgetExceeded);
        }
        let mut words = vec![0; capacity.min(limit)];
        for (index, &left) in self.0.iter().enumerate() {
            let mut carry = 0;
            for (offset, &right) in rhs.0.iter().enumerate() {
                let word = &mut words[index + offset];
                let product =
                    u128::from(left) * u128::from(right) + u128::from(*word) + u128::from(carry);
                *word = product as u64;
                carry = (product >> 64) as u64;
            }
            if let Some(word) = words.get_mut(index + rhs.0.len()) {
                *word = carry;
            } else if carry != 0 {
                return Err(CarveError::BudgetExceeded);
            }
        }
        Ok(Self::trim(words))
    }

    pub(super) fn shl(&self, shift: usize, limit: usize) -> CarveResult<Self> {
        if self.zero() || shift == 0 {
            return Ok(self.clone());
        }
        let count = self
            .bits()
            .checked_add(shift)
            .ok_or(CarveError::BudgetExceeded)?
            .div_ceil(64);
        if count > limit {
            return Err(CarveError::BudgetExceeded);
        }
        let mut words = vec![0; shift / 64];
        let mut carry = 0;
        let bits = shift % 64;
        for &word in &self.0 {
            words.push((word << bits) | carry);
            carry = if bits == 0 { 0 } else { word >> (64 - bits) };
        }
        Self::append(&mut words, carry, limit)?;
        Ok(Self(words))
    }

    fn shr_one(&mut self) {
        let mut carry = 0;
        for word in self.0.iter_mut().rev() {
            let next = *word << 63;
            *word = (*word >> 1) | carry;
            carry = next;
        }
        if self.0.last() == Some(&0) {
            self.0.pop();
        }
    }

    pub(super) fn div_rem(&self, divisor: &Self, limit: usize) -> CarveResult<(Self, Self)> {
        if divisor.zero() {
            return Err(CarveError::PrecisionLoss);
        }
        if self.compare(divisor).is_lt() {
            return Ok((Self::default(), self.clone()));
        }
        if divisor.0.len() == 1 {
            let divisor = u128::from(divisor.low_word());
            let mut words = self.0.clone();
            let mut carry = 0;
            for word in words.iter_mut().rev() {
                let value = (carry << 64) | u128::from(*word);
                *word = (value / divisor) as u64;
                carry = value % divisor;
            }
            return Ok((Self::trim(words), Self::word(carry as u64, limit)?));
        }
        let shift = self.bits() - divisor.bits();
        let mut shifted = divisor.shl(shift, limit)?;
        let mut remainder = self.clone();
        let mut quotient = vec![0; shift / 64 + 1];
        for bit in (0..=shift).rev() {
            if !remainder.compare(&shifted).is_lt() {
                remainder = remainder.sub(&shifted);
                quotient[bit / 64] |= 1 << (bit % 64);
            }
            shifted.shr_one();
        }
        Ok((Self::trim(quotient), remainder))
    }

    pub(super) fn gcd(mut left: Self, mut right: Self, limit: usize) -> CarveResult<Self> {
        while !right.zero() && !right.one() {
            let (_, remainder) = left.div_rem(&right, limit)?;
            left = right;
            right = remainder;
        }
        Ok(if right.zero() { left } else { right })
    }
}
