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
        Ok(self.div_rem_knuth(divisor))
    }

    // Knuth Algorithm D (TAOCP Vol. 2, 4.3.1) in base 2^64.
    // Precondition: self >= divisor, self.len() > 2, divisor.len() >= 2.
    fn div_rem_knuth(&self, divisor: &Self) -> (Self, Self) {
        let u = self.as_slice();
        let v = divisor.as_slice();
        let n = v.len();
        let m = u.len() - n;
        let shift = v[n - 1].leading_zeros();

        // Keep stack scratch up to 16 limbs (1,024 bits) allocation-free.
        const STACK: usize = 16;
        let mut un_stack = [0u64; STACK];
        let mut vn_stack = [0u64; STACK];
        let mut un_heap = Vec::new();
        let mut vn_heap = Vec::new();
        let (un, vn): (&mut [u64], &mut [u64]) = if u.len() < STACK {
            (&mut un_stack[..u.len() + 1], &mut vn_stack[..n])
        } else {
            un_heap.resize(u.len() + 1, 0);
            vn_heap.resize(n, 0);
            (&mut un_heap, &mut vn_heap)
        };

        if shift == 0 {
            vn.copy_from_slice(v);
            un[..u.len()].copy_from_slice(u);
            un[u.len()] = 0;
        } else {
            let rshift = 64 - shift;
            vn[0] = v[0] << shift;
            for i in 1..n {
                vn[i] = (v[i] << shift) | (v[i - 1] >> rshift);
            }
            un[0] = u[0] << shift;
            for i in 1..u.len() {
                un[i] = (u[i] << shift) | (u[i - 1] >> rshift);
            }
            un[u.len()] = u[u.len() - 1] >> rshift;
        }

        let mut quotient = Self::zeros(m + 1);
        let q = quotient.words_mut();
        let vn1 = u128::from(vn[n - 1]);
        let vn2 = u128::from(vn[n - 2]);

        for j in (0..=m).rev() {
            let hi = un[j + n];
            let lo = un[j + n - 1];
            let (mut qhat, mut rhat) = if hi >= vn[n - 1] {
                (u128::from(u64::MAX), u128::from(lo) + vn1)
            } else {
                let top = (u128::from(hi) << 64) | u128::from(lo);
                (top / vn1, top % vn1)
            };
            while rhat < (1u128 << 64) && qhat * vn2 > (rhat << 64) | u128::from(un[j + n - 2]) {
                qhat -= 1;
                rhat += vn1;
            }
            let q_word = qhat as u64;
            let mut borrow = 0u128;
            for i in 0..n {
                let prod = u128::from(q_word) * u128::from(vn[i]) + borrow;
                let (diff, underflow) = un[j + i].overflowing_sub(prod as u64);
                un[j + i] = diff;
                borrow = (prod >> 64) + u128::from(underflow);
            }
            let (diff, neg) = un[j + n].overflowing_sub(borrow as u64);
            un[j + n] = diff;
            let mut q_final = q_word;
            if neg {
                q_final -= 1;
                let mut carry = 0u128;
                for i in 0..n {
                    let sum = u128::from(un[j + i]) + u128::from(vn[i]) + carry;
                    un[j + i] = sum as u64;
                    carry = sum >> 64;
                }
                un[j + n] = un[j + n].wrapping_add(carry as u64);
            }
            q[j] = q_final;
        }

        let mut remainder = Self::zeros(n);
        let r = remainder.words_mut();
        if shift == 0 {
            r.copy_from_slice(&un[..n]);
        } else {
            let lshift = 64 - shift;
            for i in 0..n {
                r[i] = (un[i] >> shift) | if i + 1 < n { un[i + 1] << lshift } else { 0 };
            }
        }
        quotient.trim();
        remainder.trim();
        (quotient, remainder)
    }

    fn top_bits(&self, shift: usize) -> u64 {
        let word = shift / 64;
        let bits = shift % 64;
        let lo = self.get(word) >> bits;
        if bits == 0 {
            lo
        } else {
            lo | (self.get(word + 1) << (64 - bits))
        }
    }

    fn mul_word_unbounded(&self, factor: u64) -> Self {
        if factor == 0 || self.zero() {
            return Self::default();
        }
        if factor == 1 {
            return self.clone();
        }
        let src = self.as_slice();
        let mut out = Self::zeros(src.len() + 1);
        let dst = out.words_mut();
        let mut carry = 0u128;
        for (slot, &word) in dst.iter_mut().zip(src) {
            let prod = u128::from(word) * u128::from(factor) + carry;
            *slot = prod as u64;
            carry = prod >> 64;
        }
        dst[src.len()] = carry as u64;
        out.trim();
        out
    }

    // Native ratios avoid constructing a wide reciprocal. Skip u128 division
    // completely when inputs are already coprime (the common case).
    pub(super) fn reduced_native(&self, rhs: &Self) -> Option<(Self, Self)> {
        let width = self.as_slice().len().max(rhs.as_slice().len());
        if width > 2 {
            return None;
        }
        if width == 1 {
            let (a, b) = (self.low_word(), rhs.low_word());
            let gcd = binary_gcd64(a, b);
            if gcd == 1 {
                return Some((self.clone(), rhs.clone()));
            }
            return Some((
                Self::from_native(u128::from(a / gcd)),
                Self::from_native(u128::from(b / gcd)),
            ));
        }
        let (a, b) = (self.native(), rhs.native());
        let gcd = binary_gcd128(a, b);
        if gcd == 1 {
            return Some((self.clone(), rhs.clone()));
        }
        Some((Self::from_native(a / gcd), Self::from_native(b / gcd)))
    }

    pub(super) fn gcd(mut left: Self, mut right: Self, limit: usize) -> CarveResult<Self> {
        if left.zero() {
            return Ok(right);
        }
        if right.zero() {
            return Ok(left);
        }
        loop {
            if left.compare(&right).is_lt() {
                core::mem::swap(&mut left, &mut right);
            }
            if right.zero() {
                return Ok(left);
            }
            let width = left.as_slice().len();
            if width == 1 {
                return Self::word(binary_gcd64(left.low_word(), right.low_word()), limit);
            }
            if width == 2 {
                return Ok(Self::from_native(binary_gcd128(
                    left.native(),
                    right.native(),
                )));
            }
            if right.as_slice().len() <= 2 {
                let (_, rem) = left.div_rem(&right, width)?;
                left = right;
                right = rem;
                continue;
            }
            // Lehmer-Euclid step (Knuth TAOCP Vol. 2, 4.5.2 Algorithm L) using
            // top 62 bits so all signed cofactors fit cleanly without overflow.
            let shift = left.bits().saturating_sub(62);
            let mut x = i128::from(left.top_bits(shift));
            let mut y = i128::from(right.top_bits(shift));
            let (mut a, mut b, mut c, mut d): (i128, i128, i128, i128) = (1, 0, 0, 1);
            loop {
                let (yc, yd) = (y + c, y + d);
                if yc <= 0 || yd <= 0 {
                    break;
                }
                let (xa, xb) = (x + a, x + b);
                if xa < 0 || xb < 0 {
                    break;
                }
                let q = xa / yc;
                if q != xb / yd {
                    break;
                }
                let r = x - q * y;
                x = y;
                y = r;
                let (na, nb) = (c, d);
                c = a - q * c;
                d = b - q * d;
                a = na;
                b = nb;
            }
            if b == 0 {
                let (_, rem) = left.div_rem_knuth(&right);
                left = right;
                right = rem;
            } else {
                let next_left = if a >= 0 {
                    let mut pos = left.mul_word_unbounded(a.unsigned_abs() as u64);
                    let neg = right.mul_word_unbounded(b.unsigned_abs() as u64);
                    pos.sub_assign(&neg);
                    pos
                } else {
                    let mut pos = right.mul_word_unbounded(b.unsigned_abs() as u64);
                    let neg = left.mul_word_unbounded(a.unsigned_abs() as u64);
                    pos.sub_assign(&neg);
                    pos
                };
                let next_right = if d >= 0 {
                    let mut pos = right.mul_word_unbounded(d.unsigned_abs() as u64);
                    let neg = left.mul_word_unbounded(c.unsigned_abs() as u64);
                    pos.sub_assign(&neg);
                    pos
                } else {
                    let mut pos = left.mul_word_unbounded(c.unsigned_abs() as u64);
                    let neg = right.mul_word_unbounded(d.unsigned_abs() as u64);
                    pos.sub_assign(&neg);
                    pos
                };
                left = next_left;
                right = next_right;
            }
        }
    }
}

fn binary_gcd64(mut a: u64, mut b: u64) -> u64 {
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

fn binary_gcd128(mut a: u128, mut b: u128) -> u128 {
    let shift = (a | b).trailing_zeros();
    a >>= a.trailing_zeros();
    loop {
        b >>= b.trailing_zeros();
        if (a | b) <= u128::from(u64::MAX) {
            return u128::from(binary_gcd64(a as u64, b as u64)) << shift;
        }
        if a > b {
            core::mem::swap(&mut a, &mut b);
        }
        b -= a;
        if b == 0 {
            return a << shift;
        }
    }
}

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

    #[test]
    fn knuth_div_and_lehmer_gcd_cover_add_back_and_multi_limb_coprime() {
        const LIMIT: usize = 32;
        let from_words = |words: &[u64]| -> ExactInt {
            let mut acc = ExactInt::default();
            for &w in words.iter().rev() {
                acc = acc
                    .shl(64, LIMIT)
                    .unwrap()
                    .add(&ExactInt::word(w, LIMIT).unwrap(), LIMIT)
                    .unwrap();
            }
            acc
        };
        // Classic Knuth Algorithm D add-back trigger (q_hat overestimates by 1
        // even after the two-limb refinement check).
        let u = from_words(&[0, 0, u64::MAX - 1, u64::MAX >> 1]);
        let v = from_words(&[1, u64::MAX, (u64::MAX >> 1) + 1]);
        let (q, r) = u.div_rem(&v, LIMIT).unwrap();
        assert!(r.compare(&v).is_lt());
        assert_eq!(q.mul(&v, LIMIT).unwrap().add(&r, LIMIT).unwrap(), u);

        // Multi-limb Fibonacci-like pairs (worst-case Lehmer cofactors) and shared factors.
        let mut f0 = ExactInt::word(1, LIMIT).unwrap();
        let mut f1 = ExactInt::word(1, LIMIT).unwrap();
        for _ in 0..420 {
            let next = f0.add(&f1, LIMIT).unwrap();
            f0 = f1;
            f1 = next;
        }
        assert_eq!(
            ExactInt::gcd(f1.clone(), f0.clone(), LIMIT).unwrap(),
            ExactInt::word(1, LIMIT).unwrap()
        );

        let factor = from_words(&[
            0x9e37_79b9_7f4a_7c15,
            0xbf58_476d_1ce4_e5b9,
            0x94d0_49bb_1331_11eb,
        ]);
        let a = f1.mul(&factor, LIMIT).unwrap();
        let b = f0.mul(&factor, LIMIT).unwrap();
        assert_eq!(ExactInt::gcd(a.clone(), b.clone(), LIMIT).unwrap(), factor);
        let (qa, ra) = a.div_rem(&factor, LIMIT).unwrap();
        assert_eq!((qa, ra), (f1, ExactInt::default()));
    }
}
