use super::{CarveError, CarveResult};
use alloc::{vec, vec::Vec};
use core::cmp::Ordering;

const INLINE: usize = 4;

#[derive(Clone, Debug)]
pub(super) enum ExactInt {
    Inline { words: [u64; INLINE], len: u8 },
    Large(Vec<u64>),
}

impl Default for ExactInt {
    fn default() -> Self {
        Self::zeros(0)
    }
}

// Interning compares the canonical little-endian slices, not numeric values.
impl PartialEq for ExactInt {
    fn eq(&self, other: &Self) -> bool {
        self.as_slice() == other.as_slice()
    }
}
impl Eq for ExactInt {}
impl PartialOrd for ExactInt {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}
impl Ord for ExactInt {
    fn cmp(&self, other: &Self) -> Ordering {
        self.as_slice().cmp(other.as_slice())
    }
}

impl ExactInt {
    fn zeros(count: usize) -> Self {
        if count <= INLINE {
            Self::Inline {
                words: [0; INLINE],
                len: count as u8,
            }
        } else {
            Self::Large(vec![0; count])
        }
    }
    pub(super) fn as_slice(&self) -> &[u64] {
        match self {
            Self::Inline { words, len } => &words[..*len as usize],
            Self::Large(words) => words,
        }
    }
    fn words_mut(&mut self) -> &mut [u64] {
        match self {
            Self::Inline { words, len } => &mut words[..*len as usize],
            Self::Large(words) => words,
        }
    }
    fn truncate(&mut self, n: usize) {
        match self {
            Self::Inline { len, .. } => *len = n as u8,
            Self::Large(v) if n > INLINE => v.truncate(n),
            Self::Large(v) => {
                let mut out = Self::zeros(n);
                out.words_mut().copy_from_slice(&v[..n]);
                *self = out;
            }
        }
    }
    fn trim(&mut self) {
        let n = self
            .as_slice()
            .iter()
            .rposition(|&x| x != 0)
            .map_or(0, |i| i + 1);
        self.truncate(n);
    }
    pub(super) fn word(word: u64, limit: usize) -> CarveResult<Self> {
        if word != 0 && limit == 0 {
            return Err(CarveError::BudgetExceeded);
        }
        Ok(Self::from_native(word as u128))
    }
    fn from_native(value: u128) -> Self {
        let hi = (value >> 64) as u64;
        Self::Inline {
            words: [value as u64, hi, 0, 0],
            len: u8::from(value != 0) + u8::from(hi != 0),
        }
    }
    fn native(&self) -> u128 {
        u128::from(self.low_word()) | (u128::from(self.get(1)) << 64)
    }
    fn get(&self, index: usize) -> u64 {
        self.as_slice().get(index).copied().unwrap_or(0)
    }
    pub(super) fn zero(&self) -> bool {
        self.as_slice().is_empty()
    }
    pub(super) fn one(&self) -> bool {
        self.as_slice() == [1]
    }
    pub(super) fn low_word(&self) -> u64 {
        self.get(0)
    }
    pub(super) fn bits(&self) -> usize {
        let words = self.as_slice();
        words
            .last()
            .map_or(0, |word| words.len() * 64 - word.leading_zeros() as usize)
    }
    pub(super) fn trailing_zeros(&self) -> usize {
        self.as_slice()
            .iter()
            .enumerate()
            .find(|(_, x)| **x != 0)
            .map_or(0, |(i, x)| i * 64 + x.trailing_zeros() as usize)
    }
    pub(super) fn is_power_of_two(&self) -> bool {
        self.as_slice()
            .split_last()
            .is_some_and(|(last, lower)| last.is_power_of_two() && lower.iter().all(|&x| x == 0))
    }
    pub(super) fn compare(&self, rhs: &Self) -> Ordering {
        let (a, b) = (self.as_slice(), rhs.as_slice());
        a.len()
            .cmp(&b.len())
            .then_with(|| a.iter().rev().cmp(b.iter().rev()))
    }
    fn append(&mut self, carry: u64, limit: usize) -> CarveResult<()> {
        if carry == 0 {
            return Ok(());
        }
        if self.as_slice().len() >= limit {
            return Err(CarveError::BudgetExceeded);
        }
        match self {
            Self::Inline { words, len } if (*len as usize) < INLINE => {
                words[*len as usize] = carry;
                *len += 1;
            }
            Self::Inline { words, .. } => {
                let mut v = Vec::with_capacity(INLINE + 1);
                v.extend_from_slice(words);
                v.push(carry);
                *self = Self::Large(v);
            }
            Self::Large(v) => v.push(carry),
        }
        Ok(())
    }
    pub(super) fn add(&self, rhs: &Self, limit: usize) -> CarveResult<Self> {
        let count = self.as_slice().len().max(rhs.as_slice().len());
        let mut out = Self::zeros(count);
        let mut carry = 0;
        for (i, word) in out.words_mut().iter_mut().enumerate() {
            let sum = u128::from(self.get(i)) + u128::from(rhs.get(i)) + carry;
            *word = sum as u64;
            carry = sum >> 64;
        }
        out.append(carry as u64, limit)?;
        Ok(out)
    }
    pub(super) fn sub_assign(&mut self, rhs: &Self) {
        let mut borrow = false;
        for (i, word) in self.words_mut().iter_mut().enumerate() {
            let (diff, first) = word.overflowing_sub(rhs.get(i));
            let (diff, second) = diff.overflowing_sub(u64::from(borrow));
            *word = diff;
            borrow = first || second;
        }
        debug_assert!(!borrow);
        self.trim();
    }
    pub(super) fn mul(&self, rhs: &Self, limit: usize) -> CarveResult<Self> {
        if self.zero() || rhs.zero() {
            return Ok(Self::default());
        }
        if self.one() || rhs.one() {
            return Ok(if self.one() { rhs } else { self }.clone());
        }
        let (a, b) = (self.as_slice(), rhs.as_slice());
        let count = a.len() + b.len() - 1;
        if count > limit {
            return Err(CarveError::BudgetExceeded);
        }
        let mut out = Self::zeros(count);
        let words = out.words_mut();
        let mut top = 0;
        for (i, &left) in a.iter().enumerate() {
            let mut carry = 0;
            for (word, &right) in words[i..].iter_mut().zip(b) {
                let product = u128::from(left) * u128::from(right) + u128::from(*word) + carry;
                *word = product as u64;
                carry = product >> 64;
            }
            if let Some(word) = words.get_mut(i + b.len()) {
                *word = carry as u64;
            } else {
                top = carry as u64;
            }
        }
        out.append(top, limit)?;
        Ok(out)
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
        let mut out = Self::zeros(count);
        let dest = &mut out.words_mut()[shift / 64..];
        let bits = shift % 64;
        if bits == 0 {
            dest.copy_from_slice(self.as_slice());
        } else {
            let mut carry = 0;
            for (word, &src) in dest.iter_mut().zip(self.as_slice()) {
                *word = (src << bits) | carry;
                carry = src >> (64 - bits);
            }
            if carry != 0 {
                dest[self.as_slice().len()] = carry;
            }
        }
        Ok(out)
    }
    fn shr_one(&mut self) {
        self.shr_bits(1);
    }
    pub(super) fn shr_bits(&mut self, shift: usize) {
        if shift == 0 {
            return;
        }
        let words = self.words_mut();
        let start = (shift / 64).min(words.len());
        let n = words.len() - start;
        let bits = shift % 64;
        if bits == 0 {
            words.copy_within(start.., 0);
        } else {
            for i in 0..n {
                words[i] = (words[i + start] >> bits)
                    | (words.get(i + start + 1).copied().unwrap_or(0) << (64 - bits));
            }
        }
        let trim = n > 0 && words[n - 1] == 0;
        self.truncate(n - usize::from(trim));
    }
    // Low quotient word and the fractional part's relation to half an ulp.
    pub(super) fn split_bits(&self, shift: usize) -> (u64, bool, Ordering) {
        let bits = shift % 64;
        let mut floor = self.get(shift / 64) >> bits;
        if bits != 0 {
            floor |= self.get(shift / 64 + 1) << (64 - bits);
        }
        let sticky = self.trailing_zeros();
        let half = if shift == 0 || self.get((shift - 1) / 64) & (1 << ((shift - 1) % 64)) == 0 {
            Ordering::Less
        } else if sticky == shift - 1 {
            Ordering::Equal
        } else {
            Ordering::Greater
        };
        (floor, sticky < shift, half)
    }
    pub(super) fn div_rem(&self, divisor: &Self, limit: usize) -> CarveResult<(Self, Self)> {
        if divisor.zero() {
            return Err(CarveError::PrecisionLoss);
        }
        if divisor.one() {
            return Ok((self.clone(), Self::default()));
        }
        if self.compare(divisor).is_lt() {
            return Ok((Self::default(), self.clone()));
        }
        if divisor.is_power_of_two() {
            let shift = divisor.bits() - 1;
            let mut q = self.clone();
            q.shr_bits(shift);
            let mut r = Self::zeros(shift.div_ceil(64));
            let words = r.words_mut();
            words.copy_from_slice(&self.as_slice()[..words.len()]);
            if shift % 64 != 0 {
                words[shift / 64] &= (1 << (shift % 64)) - 1;
            }
            r.trim();
            return Ok((q, r));
        }
        if self.as_slice().len() <= 2 {
            let (n, d) = (self.native(), divisor.native());
            return Ok((Self::from_native(n / d), Self::from_native(n % d)));
        }
        if divisor.as_slice().len() == 1 {
            let d = u128::from(divisor.low_word());
            let mut q = self.clone();
            let mut carry = 0;
            for word in q.words_mut().iter_mut().rev() {
                let value = (carry << 64) | u128::from(*word);
                *word = (value / d) as u64;
                carry = value % d;
            }
            q.trim();
            return Ok((q, Self::word(carry as u64, limit)?));
        }
        let shift = self.bits() - divisor.bits();
        let mut shifted = divisor.shl(shift, limit)?;
        let mut remainder = self.clone();
        let mut quotient = Self::zeros(shift / 64 + 1);
        for bit in (0..=shift).rev() {
            if !remainder.compare(&shifted).is_lt() {
                remainder.sub_assign(&shifted);
                quotient.words_mut()[bit / 64] |= 1 << (bit % 64);
            }
            shifted.shr_one();
        }
        quotient.trim();
        Ok((quotient, remainder))
    }
    // Native ratios avoid constructing a wide reciprocal. An exact quotient
    // needs no further reduction. Otherwise an odd factor may survive (1/3).
    pub(super) fn reduced_native(&self, rhs: &Self) -> Option<(Self, Self)> {
        let width = self.as_slice().len().max(rhs.as_slice().len());
        if width > 2 {
            return None;
        }
        if width == 1 {
            let (a, b) = (self.low_word(), rhs.low_word());
            let gcd = if a % b == 0 { b } else { binary_gcd64(a, b) };
            return Some((
                Self::from_native(u128::from(a / gcd)),
                Self::from_native(u128::from(b / gcd)),
            ));
        }
        let (a, b) = (self.native(), rhs.native());
        let gcd = if a % b == 0 { b } else { binary_gcd128(a, b) };
        Some((Self::from_native(a / gcd), Self::from_native(b / gcd)))
    }
    pub(super) fn gcd(mut left: Self, mut right: Self, limit: usize) -> CarveResult<Self> {
        if left.zero() {
            return Ok(right);
        }
        if right.zero() {
            return Ok(left);
        }
        let width = left.as_slice().len().max(right.as_slice().len());
        if width == 1 {
            return Self::word(binary_gcd64(left.low_word(), right.low_word()), limit);
        }
        if width == 2 {
            return Ok(Self::from_native(binary_gcd128(
                left.native(),
                right.native(),
            )));
        }
        let a = left.trailing_zeros();
        let b = right.trailing_zeros();
        left.shr_bits(a);
        right.shr_bits(b);
        while left != right {
            if left.compare(&right).is_lt() {
                core::mem::swap(&mut left, &mut right);
            }
            left.sub_assign(&right);
            left.shr_bits(left.trailing_zeros());
        }
        if a.min(b) == 0 {
            Ok(left)
        } else {
            left.shl(a.min(b), limit)
        }
    }
}

macro_rules! binary_gcd {
    ($name:ident, $ty:ty) => {
        fn $name(mut a: $ty, mut b: $ty) -> $ty {
            let shift = (a | b).trailing_zeros();
            a >>= a.trailing_zeros();
            loop {
                b >>= b.trailing_zeros();
                if a > b {
                    core::mem::swap(&mut a, &mut b);
                }
                b -= a;
                if b == 0 {
                    return a << shift;
                }
            }
        }
    };
}
binary_gcd!(binary_gcd64, u64);
binary_gcd!(binary_gcd128, u128);

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn inline_boundary_and_structural_order_follow_canonical_limbs() {
        let one = ExactInt::word(1, 8).unwrap();
        let a = one.shl(255, 8).unwrap();
        assert!(matches!(a, ExactInt::Inline { len: 4, .. }));
        assert_eq!(a.add(&a, 4), Err(CarveError::BudgetExceeded));
        let mut b = a.add(&a, 5).unwrap();
        assert!(matches!(b, ExactInt::Large(_)));
        assert!(b < a && b.compare(&a).is_gt());
        b.sub_assign(&one);
        assert!(matches!(b, ExactInt::Inline { len: 4, .. }));
        assert_eq!(b.as_slice(), &[u64::MAX; 4]);
        b.shr_bits(193);
        assert_eq!(b.as_slice(), &[u64::MAX >> 1]);
        b.shr_bits(64);
        assert_eq!(b, ExactInt::default());
        assert!(!b.is_power_of_two());
    }

    #[test]
    fn wide_division_and_binary_gcd_across_word_boundaries() {
        const LIMIT: usize = 24;
        let word = |w| ExactInt::word(w, LIMIT).unwrap();
        for shift in [0, 1, 63, 64, 65, 127, 128, 191, 192, 255, 256, 321] {
            let power = word(1).shl(shift, LIMIT).unwrap();
            let odd = power.add(&word(19), LIMIT).unwrap();
            let common = odd.shl(shift, LIMIT).unwrap();
            let a = common.mul(&word(35), LIMIT).unwrap();
            let b = common.mul(&word(39), LIMIT).unwrap();
            assert_eq!(ExactInt::gcd(a.clone(), b, LIMIT).unwrap(), common);
            let q = word(u64::MAX)
                .shl(shift, LIMIT)
                .unwrap()
                .add(&word(3), LIMIT)
                .unwrap();
            for d in [power, odd, word(17)] {
                let mut r = d.clone();
                r.sub_assign(&word(1));
                let n = q.mul(&d, LIMIT).unwrap().add(&r, LIMIT).unwrap();
                assert_eq!(n.div_rem(&d, LIMIT).unwrap(), (q.clone(), r));
            }
        }
    }
}
