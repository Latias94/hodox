use core::{
    cmp::Ordering,
    ops::{Add, Mul, Sub},
};

/// Signed arbitrary-precision integer in normalized little-endian base 2^32.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct BigInt {
    negative: bool,
    limbs: Vec<u32>,
}

impl From<i128> for BigInt {
    fn from(value: i128) -> Self {
        let mut n = value.unsigned_abs();
        let mut limbs = Vec::new();
        while n != 0 {
            limbs.push(n as u32);
            n >>= 32;
        }
        Self {
            negative: value < 0,
            limbs,
        }
    }
}

impl BigInt {
    /// Parse an optionally signed decimal integer without a fixed precision limit.
    pub fn decimal(text: &str) -> Option<Self> {
        let digits = text.strip_prefix('-').unwrap_or(text);
        if digits.is_empty() {
            return None;
        }
        let mut n = Self::default();
        for b in digits.bytes() {
            if !b.is_ascii_digit() {
                return None;
            }
            n = &(&n * &Self::from(10)) + &Self::from(i128::from(b - b'0'));
        }
        n.negative = text.starts_with('-') && !n.limbs.is_empty();
        Some(n)
    }

    /// Return -1, 0 or 1.
    pub fn sign(&self) -> i8 {
        if self.limbs.is_empty() {
            0
        } else if self.negative {
            -1
        } else {
            1
        }
    }

    /// Significant bits of the magnitude.
    pub fn bits(&self) -> usize {
        self.limbs
            .last()
            .map_or(0, |hi| self.limbs.len() * 32 - hi.leading_zeros() as usize)
    }
    fn normalize(&mut self) {
        while self.limbs.last() == Some(&0) {
            self.limbs.pop();
        }
        if self.limbs.is_empty() {
            self.negative = false;
        }
    }
    fn cmp_abs(&self, b: &Self) -> Ordering {
        self.limbs
            .len()
            .cmp(&b.limbs.len())
            .then_with(|| self.limbs.iter().rev().cmp(b.limbs.iter().rev()))
    }
    fn limb(&self, i: usize) -> u64 {
        u64::from(self.limbs.get(i).copied().unwrap_or(0))
    }
    // Magnitude subtraction requires |self| >= |b|.
    fn subtract_abs(&mut self, b: &Self) {
        let mut borrow = 0;
        for (i, digit) in self.limbs.iter_mut().enumerate() {
            let (diff, underflow) = u64::from(*digit).overflowing_sub(b.limb(i) + borrow);
            *digit = diff as u32;
            borrow = u64::from(underflow);
        }
        debug_assert_eq!(borrow, 0);
        self.normalize();
    }
    // Binary long division on magnitudes for Euclidean reduction.
    fn div_rem(&self, b: &Self) -> (Self, Self) {
        assert_ne!(b.sign(), 0);
        let mut q = Self {
            negative: false,
            limbs: vec![0; self.limbs.len()],
        };
        let mut r = Self::default();
        for i in (0..self.bits()).rev() {
            let mut carry = (self.limbs[i / 32] >> (i % 32)) & 1;
            for limb in &mut r.limbs {
                let next = *limb >> 31;
                *limb = (*limb << 1) | carry;
                carry = next;
            }
            if carry != 0 {
                r.limbs.push(carry);
            }
            if r.cmp_abs(b) != Ordering::Less {
                r.subtract_abs(b);
                q.limbs[i / 32] |= 1 << (i % 32);
            }
        }
        q.normalize();
        (q, r)
    }
    pub(super) fn reduce(mut n: Self, mut d: Self) -> Option<(Self, Self)> {
        if d.sign() == 0 {
            return None;
        }
        n.negative = (n.negative != d.negative) && n.sign() != 0;
        d.negative = false;
        if d == Self::from(1) {
            return Some((n, d));
        }
        let mut a = n.clone();
        let mut b = d.clone();
        while b.sign() != 0 {
            let r = a.div_rem(&b).1;
            a = b;
            b = r;
        }
        let mut numerator = n.div_rem(&a).0;
        numerator.negative = n.negative;
        Some((numerator, d.div_rem(&a).0))
    }
}

impl Ord for BigInt {
    fn cmp(&self, b: &Self) -> Ordering {
        self.sign().cmp(&b.sign()).then_with(|| {
            if self.negative {
                b.cmp_abs(self)
            } else {
                self.cmp_abs(b)
            }
        })
    }
}

impl PartialOrd for BigInt {
    fn partial_cmp(&self, b: &Self) -> Option<Ordering> {
        Some(self.cmp(b))
    }
}

impl Add for &BigInt {
    type Output = BigInt;
    fn add(self, b: Self) -> BigInt {
        if self.negative != b.negative {
            let (large, small) = if self.cmp_abs(b) == Ordering::Less {
                (b, self)
            } else {
                (self, b)
            };
            let mut out = large.clone();
            out.subtract_abs(small);
            return out;
        }
        let mut limbs = Vec::new();
        let mut carry = 0;
        for i in 0..self.limbs.len().max(b.limbs.len()) {
            let sum = self.limb(i) + b.limb(i) + carry;
            limbs.push(sum as u32);
            carry = sum >> 32;
        }
        if carry != 0 {
            limbs.push(carry as u32);
        }
        BigInt {
            negative: self.negative,
            limbs,
        }
    }
}

impl Sub for &BigInt {
    type Output = BigInt;
    fn sub(self, b: Self) -> BigInt {
        let mut opposite = b.clone();
        opposite.negative = b.sign() > 0;
        self + &opposite
    }
}

impl Mul for &BigInt {
    type Output = BigInt;
    fn mul(self, b: Self) -> BigInt {
        let mut limbs = vec![0; self.limbs.len() + b.limbs.len()];
        for (i, &x) in self.limbs.iter().enumerate() {
            let mut carry = 0;
            for (j, &y) in b.limbs.iter().enumerate() {
                // The product plus one digit and carry fits exactly in u64.
                let sum = u64::from(x) * u64::from(y) + u64::from(limbs[i + j]) + carry;
                limbs[i + j] = sum as u32;
                carry = sum >> 32;
            }
            limbs[i + b.limbs.len()] = carry as u32;
        }
        let mut out = BigInt {
            negative: self.negative != b.negative,
            limbs,
        };
        out.normalize();
        out
    }
}
