//! The interval operations of the certified SSI (`certified::Iv` add, sub, mul, div) against exact arithmetic, under
//! the exact-zero rule (a bound that is an exact zero stays zero) and the old rule (every bound widened by an ulp).
//! Random intervals weighted to +-0, subnormals, values whose products and quotients underflow, huge values and exact
//! cancellations. Each result must hold the exact result of every corner of its inputs (dyadic arithmetic, no
//! rounding). The new result must lie inside the old one, and differ from it only where the old bound was the smallest
//! subnormal and the new one is 0. The underflow branches of mul and div (a zero that is not exact must still be
//! widened) are counted, so the test fails if they are never reached.
use ck_ops::intersect::certified::{set_widen_exact_zero, Iv};
use std::cmp::Ordering;

/// An exact dyadic number `(-1)^neg * mag * 2^exp` (`mag` little-endian 32-bit limbs, empty for zero).
#[derive(Clone)]
struct D {
    neg: bool,
    mag: Vec<u32>,
    exp: i64,
}

fn trim(mut m: Vec<u32>) -> Vec<u32> {
    while m.last() == Some(&0) {
        m.pop();
    }
    m
}
fn shl(m: &[u32], k: u64) -> Vec<u32> {
    let (w, b) = ((k / 32) as usize, (k % 32) as u32);
    let mut out = vec![0u32; m.len() + w + 1];
    for (i, &x) in m.iter().enumerate() {
        let v = (x as u64) << b;
        out[i + w] |= v as u32;
        out[i + w + 1] |= (v >> 32) as u32;
    }
    trim(out)
}
fn cmp_mag(a: &[u32], b: &[u32]) -> Ordering {
    a.len().cmp(&b.len()).then_with(|| a.iter().rev().cmp(b.iter().rev()))
}
fn add_mag(a: &[u32], b: &[u32]) -> Vec<u32> {
    let mut out = Vec::with_capacity(a.len().max(b.len()) + 1);
    let mut c = 0u64;
    for i in 0..a.len().max(b.len()) {
        let s = *a.get(i).unwrap_or(&0) as u64 + *b.get(i).unwrap_or(&0) as u64 + c;
        out.push(s as u32);
        c = s >> 32;
    }
    out.push(c as u32);
    trim(out)
}
/// `a - b` for `a >= b`.
fn sub_mag(a: &[u32], b: &[u32]) -> Vec<u32> {
    let mut out = Vec::with_capacity(a.len());
    let mut borrow = 0i64;
    for i in 0..a.len() {
        let mut s = a[i] as i64 - *b.get(i).unwrap_or(&0) as i64 - borrow;
        borrow = (s < 0) as i64;
        if s < 0 {
            s += 1 << 32;
        }
        out.push(s as u32);
    }
    trim(out)
}
fn mul_mag(a: &[u32], b: &[u32]) -> Vec<u32> {
    let mut out = vec![0u64; a.len() + b.len() + 1];
    for (i, &x) in a.iter().enumerate() {
        let mut c = 0u64;
        for (j, &y) in b.iter().enumerate() {
            let t = out[i + j] + x as u64 * y as u64 + c;
            out[i + j] = t & 0xffff_ffff;
            c = t >> 32;
        }
        let mut k = i + b.len();
        while c > 0 {
            let t = out[k] + c;
            out[k] = t & 0xffff_ffff;
            c = t >> 32;
            k += 1;
        }
    }
    trim(out.into_iter().map(|x| x as u32).collect())
}

impl D {
    fn of(x: f64) -> D {
        if x == 0.0 {
            return D { neg: false, mag: vec![], exp: 0 };
        }
        let bits = x.to_bits();
        let eb = ((bits >> 52) & 0x7ff) as i64;
        let fr = bits & ((1u64 << 52) - 1);
        let (m, e) = if eb == 0 { (fr, -1074) } else { (fr | (1u64 << 52), eb - 1075) };
        D { neg: x < 0.0, mag: trim(vec![m as u32, (m >> 32) as u32]), exp: e }
    }
    fn is_zero(&self) -> bool {
        self.mag.is_empty()
    }
    fn negated(&self) -> D {
        D { neg: !self.neg && !self.is_zero(), mag: self.mag.clone(), exp: self.exp }
    }
    fn add(&self, o: &D) -> D {
        if self.is_zero() {
            return o.clone();
        }
        if o.is_zero() {
            return self.clone();
        }
        let e = self.exp.min(o.exp);
        let (a, b) = (shl(&self.mag, (self.exp - e) as u64), shl(&o.mag, (o.exp - e) as u64));
        if self.neg == o.neg {
            return D { neg: self.neg, mag: add_mag(&a, &b), exp: e };
        }
        match cmp_mag(&a, &b) {
            Ordering::Equal => D { neg: false, mag: vec![], exp: 0 },
            Ordering::Greater => D { neg: self.neg, mag: sub_mag(&a, &b), exp: e },
            Ordering::Less => D { neg: o.neg, mag: sub_mag(&b, &a), exp: e },
        }
    }
    fn sub(&self, o: &D) -> D {
        self.add(&o.negated())
    }
    fn mul(&self, o: &D) -> D {
        if self.is_zero() || o.is_zero() {
            return D { neg: false, mag: vec![], exp: 0 };
        }
        D { neg: self.neg != o.neg, mag: mul_mag(&self.mag, &o.mag), exp: self.exp + o.exp }
    }
    fn le(&self, o: &D) -> bool {
        let d = self.sub(o);
        d.is_zero() || d.neg
    }
}

/// xorshift, fixed seed.
struct Rng(u64);
impl Rng {
    fn u(&mut self) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0
    }
    fn below(&mut self, n: u64) -> u64 {
        self.u() % n
    }
    fn unit(&mut self) -> f64 {
        (self.u() >> 11) as f64 / (1u64 << 53) as f64
    }
}

/// Values weighted to the edge cases; recent values come back (or negated) for exact cancellations.
struct Gen {
    r: Rng,
    recent: Vec<f64>,
}
impl Gen {
    fn val(&mut self) -> f64 {
        let s = if self.r.below(2) == 0 { 1.0 } else { -1.0 };
        let x = match self.r.below(14) {
            0 => 0.0,
            1 => -0.0,
            2 => s * f64::from_bits(1 + self.r.below(4)),
            3 => s * f64::from_bits(self.r.u() & ((1u64 << 52) - 1)),
            4 => s * f64::MIN_POSITIVE * (1.0 + self.r.unit()),
            5 => s * 1e-170 * (1.0 + self.r.unit()),
            6 => s * 1e-300 * (1.0 + self.r.unit()),
            7 => self.r.below(5) as f64 - 2.0,
            8 => s * (1.0 + self.r.unit()) * 2f64.powi(self.r.below(2080) as i32 - 1060),
            9 => s * 5.0 * self.r.unit(),
            10 => s * 1e300 * (1.0 + self.r.unit()),
            _ if self.recent.is_empty() => 1.0,
            _ => {
                let v = self.recent[self.r.below(self.recent.len() as u64) as usize];
                if self.r.below(2) == 0 {
                    v
                } else {
                    -v
                }
            }
        };
        if self.recent.len() < 32 {
            self.recent.push(x);
        } else {
            let i = self.r.below(32) as usize;
            self.recent[i] = x;
        }
        x
    }
    fn iv(&mut self) -> Iv {
        let a = self.val();
        if self.r.below(3) == 0 {
            return Iv::pt(a);
        }
        let b = self.val();
        if a <= b {
            Iv::new(a, b)
        } else {
            Iv::new(b, a)
        }
    }
}

fn apply(op: usize, a: Iv, b: Iv, widen: bool) -> Option<Iv> {
    set_widen_exact_zero(widen);
    let r = match op {
        0 => Some(a.add(b)),
        1 => Some(a.sub(b)),
        2 => Some(a.mul(b)),
        _ => a.div(b),
    };
    set_widen_exact_zero(false);
    r
}

/// Does `r` hold the exact result of `op` at every corner of `a` x `b` (and so, by monotonicity in each argument, over
/// the whole box)?
fn encloses(op: usize, a: &Iv, b: &Iv, r: &Iv) -> bool {
    let (lo, hi) = (D::of(r.lo), D::of(r.hi));
    let corners = [(a.lo, b.lo), (a.lo, b.hi), (a.hi, b.lo), (a.hi, b.hi)];
    corners.iter().all(|&(x, y)| {
        let (dx, dy) = (D::of(x), D::of(y));
        match op {
            0 => lo.le(&dx.add(&dy)) && dx.add(&dy).le(&hi),
            1 => lo.le(&dx.sub(&dy)) && dx.sub(&dy).le(&hi),
            2 => lo.le(&dx.mul(&dy)) && dx.mul(&dy).le(&hi),
            // q = x / y lies in [lo, hi] iff lo y <= x <= hi y (y > 0), the reverse for y < 0
            _ => {
                let (l, h) = (lo.mul(&dy), hi.mul(&dy));
                if y > 0.0 {
                    l.le(&dx) && dx.le(&h)
                } else {
                    dx.le(&l) && h.le(&dx)
                }
            }
        }
    })
}

#[test]
fn interval_ops_enclose_the_exact_result_and_stay_inside_the_old_rule() {
    let tiny = f64::from_bits(1);
    let mut g = Gen { r: Rng(0x9e37_79b9_7f4a_7c15), recent: vec![] };
    // per op: results checked, exact-zero bounds kept at 0, zero bounds the new rule still widened (underflow)
    let mut checked = [0usize; 4];
    let mut kept_zero = [0usize; 4];
    let mut widened_zero = [0usize; 4];
    for trial in 0..20_000 {
        let (a, b) = (g.iv(), g.iv());
        for op in 0..4 {
            let (old, new) = (apply(op, a, b, true), apply(op, a, b, false));
            assert_eq!(old.is_some(), new.is_some(), "trial {trial} op {op}");
            let (Some(old), Some(new)) = (old, new) else { continue };
            let finite = |x: &Iv| x.lo.is_finite() && x.hi.is_finite();
            if !(finite(&new) && finite(&old)) {
                continue; // overflow to infinity: nothing exact to compare
            }
            checked[op] += 1;
            assert!(new.lo <= new.hi, "trial {trial} op {op}: empty {new:?}");
            assert!(encloses(op, &a, &b, &new), "trial {trial} op {op}: {new:?} misses the exact result of {a:?}, {b:?}");
            assert!(encloses(op, &a, &b, &old), "trial {trial} op {op}: old {old:?}");
            assert!(new.lo >= old.lo && new.hi <= old.hi, "trial {trial} op {op}: {new:?} not inside {old:?}");
            let same_or_zeroed = |n: f64, o: f64| n.to_bits() == o.to_bits() || (n == 0.0 && (o == 0.0 || o.abs() == tiny));
            assert!(same_or_zeroed(new.lo, old.lo) && same_or_zeroed(new.hi, old.hi), "trial {trial} op {op}: {new:?} vs {old:?}");
            kept_zero[op] += (new.lo == 0.0 && old.lo != 0.0) as usize + (new.hi == 0.0 && old.hi != 0.0) as usize;
            widened_zero[op] += (new.lo == -tiny) as usize + (new.hi == tiny) as usize;
        }
    }
    eprintln!("checked {checked:?}, exact zeros kept {kept_zero:?}, zeros still widened {widened_zero:?}");
    // every op ran on thousands of cases and kept exact zeros; mul and div also met zeros from underflow, which must
    // stay widened (an add or sub that rounds to zero is always exact, so it never widens a zero)
    for op in 0..4 {
        assert!(checked[op] > 5_000, "op {op}: {checked:?}");
        assert!(kept_zero[op] > 0, "op {op}: {kept_zero:?}");
    }
    assert!(widened_zero[2] > 0 && widened_zero[3] > 0, "underflow branches not reached: {widened_zero:?}");
}
