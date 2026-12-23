//! Small outward-rounded intervals used internally by the surface enclosure.
//! Non-finite results must widen a bound or make it unavailable, never
//! silently become a curvature witness.
use std::ops::{Add, Div, Mul, Neg, Sub};

#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct I {
    pub lo: f64,
    pub hi: f64,
}

pub(super) type V3 = [I; 3];

impl I {
    pub const ZERO: Self = Self::exact(0.);
    pub const ONE: Self = Self::exact(1.);
    pub const ANY: Self = Self {
        lo: f64::NEG_INFINITY,
        hi: f64::INFINITY,
    };
    pub const fn exact(x: f64) -> Self {
        Self { lo: x, hi: x }
    }
    pub fn out(lo: f64, hi: f64) -> Self {
        if lo.is_nan() || hi.is_nan() || lo > hi {
            return Self::ANY;
        }
        Self {
            lo: lo.next_down(),
            hi: hi.next_up(),
        }
    }
    pub fn hull(self, b: Self) -> Self {
        Self {
            lo: self.lo.min(b.lo),
            hi: self.hi.max(b.hi),
        }
    }
    pub fn abs(self) -> Self {
        if self.hi <= 0. {
            -self
        } else if self.lo >= 0. {
            self
        } else {
            Self {
                lo: 0.,
                hi: self.hi.max(-self.lo),
            }
        }
    }
    pub fn sq(self) -> Self {
        let x = self.abs();
        let r = Self::out(x.lo * x.lo, x.hi * x.hi);
        Self {
            lo: r.lo.max(0.),
            hi: r.hi,
        }
    }
    pub fn sqrt(self) -> Self {
        let r = Self::out(self.lo.max(0.).sqrt(), self.hi.sqrt());
        Self {
            lo: r.lo.max(0.),
            hi: r.hi,
        }
    }
    pub fn mid(self) -> f64 {
        self.lo.midpoint(self.hi)
    }
    pub fn finite(self) -> bool {
        self.lo.is_finite() && self.hi.is_finite()
    }
    pub fn between(self, x: f64) -> bool {
        self.lo <= x && x <= self.hi
    }
}
impl Neg for I {
    type Output = Self;
    fn neg(self) -> Self {
        Self {
            lo: -self.hi,
            hi: -self.lo,
        }
    }
}
impl Add for I {
    type Output = Self;
    fn add(self, b: Self) -> Self {
        if self == Self::ZERO {
            return b;
        }
        if b == Self::ZERO {
            return self;
        }
        Self::out(self.lo + b.lo, self.hi + b.hi)
    }
}
impl Sub for I {
    type Output = Self;
    fn sub(self, b: Self) -> Self {
        if self.lo == self.hi && self == b && self.finite() {
            return Self::ZERO;
        }
        if b == Self::ZERO {
            return self;
        }
        Self::out(self.lo - b.hi, self.hi - b.lo)
    }
}
impl Mul for I {
    type Output = Self;
    fn mul(self, b: Self) -> Self {
        if self == Self::ONE {
            return b;
        }
        if b == Self::ONE {
            return self;
        }
        if self == Self::ZERO || b == Self::ZERO {
            return Self::ZERO;
        }
        let p = [
            self.lo * b.lo,
            self.lo * b.hi,
            self.hi * b.lo,
            self.hi * b.hi,
        ];
        if p.iter().any(|v| v.is_nan()) {
            return Self::ANY;
        }
        Self::out(
            p[0].min(p[1]).min(p[2]).min(p[3]),
            p[0].max(p[1]).max(p[2]).max(p[3]),
        )
    }
}
impl Div for I {
    type Output = Self;
    fn div(self, b: Self) -> Self {
        if b == Self::ONE {
            return self;
        }
        if b.between(0.) {
            return Self::ANY;
        }
        self * Self::out(1. / b.hi, 1. / b.lo)
    }
}
pub(super) fn dot(a: V3, b: V3) -> I {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
pub(super) fn sub(a: V3, b: V3) -> V3 {
    std::array::from_fn(|k| a[k] - b[k])
}
pub(super) fn cross(a: V3, b: V3) -> V3 {
    std::array::from_fn(|k| a[(k + 1) % 3] * b[(k + 2) % 3] - a[(k + 2) % 3] * b[(k + 1) % 3])
}
pub(super) fn len2(a: V3) -> I {
    a[0].sq() + a[1].sq() + a[2].sq()
}
pub(super) fn normal(a: V3) -> Option<V3> {
    let d = len2(a).sqrt();
    if d.lo <= 0. || !d.finite() {
        None
    } else {
        Some(a.map(|x| x / d))
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn rounded_primitives() {
        let x = I::out(-1., 3.);
        let y = I::out(2., 4.);
        assert!((x * y).between(-4.));
        assert!((x * y).between(12.));
        assert!((x / y).between(1.5));
        assert!((y / x) == I::ANY);
        assert_eq!(x.sq().lo, 0.);
        let r = y.sqrt();
        assert!(r.sq().between(2.) && r.sq().between(4.));
        let a = I::exact(1.);
        let b = I::exact(f64::EPSILON / 4.);
        assert!((a + b).hi > 1.);
    }
}
