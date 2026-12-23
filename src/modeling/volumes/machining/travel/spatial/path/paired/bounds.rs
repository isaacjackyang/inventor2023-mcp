//! Intervals and first/second derivatives on a closed parameter range.
//! A zero-containing denominator is handled by subdividing the domain.
use super::*;
use std::ops::{Add, Mul, Neg, Sub};

#[derive(Clone, Copy, Debug)]
pub(super) struct I(pub f64, pub f64);
impl I {
    pub fn at(x: f64) -> Self {
        Self(x, x)
    }
    pub fn widen(a: f64, b: f64) -> Self {
        Self(a.next_down(), b.next_up())
    }
    pub fn size(self) -> f64 {
        self.0.abs().max(self.1.abs())
    }
    pub fn square(self) -> Self {
        let low = if self.0 <= 0. && self.1 >= 0. {
            0.
        } else {
            self.0.abs().min(self.1.abs())
        };
        Self::widen(low * low, self.size() * self.size())
    }
    pub fn inv(self) -> Self {
        debug_assert!(self.0 > 0.);
        Self::widen(1. / self.1, 1. / self.0)
    }
    fn trig(self, f: fn(f64) -> f64) -> Self {
        let t = (self.0 + self.1) * 0.5;
        let r = (self.1 - t).max(t - self.0) + 8. * f64::EPSILON;
        Self::widen((f(t) - r).max(-1.), (f(t) + r).min(1.))
    }
}
impl Add for I {
    type Output = Self;
    fn add(self, b: Self) -> Self {
        Self::widen(self.0 + b.0, self.1 + b.1)
    }
}
impl Sub for I {
    type Output = Self;
    fn sub(self, b: Self) -> Self {
        Self::widen(self.0 - b.1, self.1 - b.0)
    }
}
impl Neg for I {
    type Output = Self;
    fn neg(self) -> Self {
        Self(-self.1, -self.0)
    }
}
impl Mul for I {
    type Output = Self;
    fn mul(self, b: Self) -> Self {
        let (x, y, z, w) = (self.0 * b.0, self.1 * b.0, self.0 * b.1, self.1 * b.1);
        Self::widen(x.min(y).min(z).min(w), x.max(y).max(z).max(w))
    }
}

#[derive(Clone, Copy)]
pub(super) struct J(pub I, pub I, pub I);
impl J {
    pub fn c(v: f64) -> Self {
        Self(I::at(v), I::at(0.), I::at(0.))
    }
    pub fn var(t: I) -> Self {
        Self(t, I::at(1.), I::at(0.))
    }
    fn compose(self, y: I, d: I, h: I) -> Self {
        Self(y, d * self.1, h * self.1.square() + d * self.2)
    }
    pub fn sqrt(self) -> Self {
        let r = I::widen(self.0.0.sqrt(), self.0.1.sqrt());
        let a = r.inv();
        self.compose(r, I::at(0.5) * a, I::at(-0.25) * a * a * a)
    }
    pub fn inv(self) -> Self {
        let a = self.0.inv();
        self.compose(a, -a * a, I::at(2.) * a * a * a)
    }
    pub fn trig(self) -> (Self, Self) {
        let s = self.0.trig(f64::sin);
        let c = self.0.trig(f64::cos);
        (self.compose(s, c, -s), self.compose(c, -s, -c))
    }
}
impl Add for J {
    type Output = Self;
    fn add(self, b: Self) -> Self {
        Self(self.0 + b.0, self.1 + b.1, self.2 + b.2)
    }
}
impl Sub for J {
    type Output = Self;
    fn sub(self, b: Self) -> Self {
        Self(self.0 - b.0, self.1 - b.1, self.2 - b.2)
    }
}
impl J {
    fn product(self, b: Self) -> Self {
        Self(
            self.0 * b.0,
            self.1 * b.0 + self.0 * b.1,
            self.2 * b.0 + I::at(2.) * self.1 * b.1 + self.0 * b.2,
        )
    }
}

impl Mul for J {
    type Output = Self;
    fn mul(self, b: Self) -> Self {
        self.product(b)
    }
}
pub(super) type JetVec = [J; 3];
pub(super) fn vec3(a: P3) -> JetVec {
    a.map(J::c)
}
pub(super) fn plus(a: JetVec, b: JetVec) -> JetVec {
    std::array::from_fn(|i| a[i] + b[i])
}
pub(super) fn minus(a: JetVec, b: JetVec) -> JetVec {
    std::array::from_fn(|i| a[i] - b[i])
}
pub(super) fn times(a: JetVec, b: J) -> JetVec {
    a.map(|v| v * b)
}
pub(super) fn inner(a: JetVec, b: JetVec) -> J {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
pub(super) fn outer(a: JetVec, b: JetVec) -> JetVec {
    std::array::from_fn(|i| {
        let j = (i + 1) % 3;
        let k = (i + 2) % 3;
        a[j] * b[k] - a[k] * b[j]
    })
}
pub(super) fn norm_max(a: [I; 3]) -> f64 {
    a.map(|i| i.size().powi(2)).into_iter().sum::<f64>().sqrt()
}
pub(super) fn val(a: I) -> f64 {
    (a.0 + a.1) * 0.5
}
pub(super) fn values(a: JetVec) -> P3 {
    a.map(|j| val(j.0))
}
