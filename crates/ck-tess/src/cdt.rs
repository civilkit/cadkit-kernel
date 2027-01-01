//! Constrained Delaunay triangulation in 2D (ck-tess/src/cdt.rs).
//!
//! Ported from the author's own zero-dep mesher in sectionprops-rs
//! (`src/mesher/cdt.rs` + `predicates.rs`, MIT), which is "written from the
//! technique" (Lawson flips, Sloan segment recovery, Shewchuk-style
//! adaptive predicates).
//!
//! Evidence the original used the same predicate family: kernel.wasm
//! functions f3300 (orient2d) and f3311 (incircle) inside the ck-tess range
//! carry the error-bound constants 3.3306690738754716e-16 (ccwerrboundA)
//! and 1.1102230246251577e-15 (iccerrboundA).
//!
//! On top of the ported core: [`triangulate`] (points + constrained
//! segments -> classified triangulation, inside = odd constrained-crossing
//! depth from the super triangle) and interior Steiner insertion used by
//! face refinement.
//!
//! A constrained Delaunay triangulation with local edit operations, the data structure under the mesher.
//!
//! Triangles are counter-clockwise with `n[k]` the neighbour across the edge opposite vertex `k` (that edge runs from `v[(k+1)%3]` to
//! `v[(k+2)%3]`) and `c[k]` marking that edge as a constrained segment. Vertices 0..3 are the corners of an enclosing super-triangle so every
//! real vertex is interior and every real edge has two triangles. Points go in by splitting a triangle or an edge and then restoring the
//! Delaunay property with Lawson flips; a segment goes in by flipping the edges it crosses (S. W. Sloan, "A fast algorithm for generating
//! constrained Delaunay triangulations", 1993) and is then never flipped. All sign decisions use exact predicates.

/// Exact-sign predicates (orient2d / incircle).
pub mod predicates {
    //! Exact-sign geometric predicates: `orient2d` and `incircle`.
    //!
    //! Each tries a plain floating-point evaluation first and accepts it when its magnitude clears a forward error bound; otherwise it redoes the
    //! determinant exactly with floating-point expansions (a value is a sum of non-overlapping doubles, so sums and products of doubles are
    //! exact; the sign of the whole is the sign of its largest component). The error bounds are the standard ones for these two determinants
    //! (from the analysis in J. R. Shewchuk, "Adaptive Precision Floating-Point Arithmetic and Fast Robust Geometric Predicates", 1997);
    //! the code below is written from the technique, not copied from the published implementation.
    //!
    //! WHY exact: library sections are rectangles and arcs, so cocircular and collinear point sets are the common case, not the corner case.
    //! An inconsistent in-circle answer on cocircular points can make edge flipping loop; an exact answer cannot.

    type Pt = [f64; 2];
    const EPS: f64 = 1.1102230246251565e-16; // 2^-53

    #[inline]
    fn two_sum(a: f64, b: f64) -> (f64, f64) {
        let x = a + b;
        let bv = x - a;
        let av = x - bv;
        (x, (a - av) + (b - bv))
    }
    #[inline]
    fn fast_two_sum(a: f64, b: f64) -> (f64, f64) {
        let x = a + b;
        (x, b - (x - a))
    }
    #[inline]
    fn two_diff(a: f64, b: f64) -> (f64, f64) { two_sum(a, -b) }
    #[inline]
    fn two_prod(a: f64, b: f64) -> (f64, f64) {
        let x = a * b;
        // wasm has no fma instruction: mul_add is a ~50x slower software routine
        // there, so use Dekker's exact split product (same error term)
        #[cfg(target_arch = "wasm32")]
        {
            const SPLIT: f64 = 134217729.0; // 2^27 + 1
            if a.abs() < 1e150 && b.abs() < 1e150 {
                let (ca, cb) = (SPLIT * a, SPLIT * b);
                let (ah, bh) = (ca - (ca - a), cb - (cb - b));
                let (al, bl) = (a - ah, b - bh);
                return (x, ((ah * bh - x) + ah * bl + al * bh) + al * bl);
            }
        }
        (x, a.mul_add(b, -x))
    }

    /// Stack-backed expansion buffer: stores up to `N` components inline without zero-initialising
    /// the array (no `memset` on entry), spilling to a `Vec` only if an expansion ever exceeds `N`.
    struct ExpBuf<const N: usize> {
        inline: [std::mem::MaybeUninit<f64>; N],
        len: usize,
        spill: Vec<f64>,
    }

    impl<const N: usize> ExpBuf<N> {
        #[inline]
        fn new() -> Self {
            Self { inline: [const { std::mem::MaybeUninit::uninit() }; N], len: 0, spill: Vec::new() }
        }
        #[inline]
        fn clear(&mut self) {
            self.len = 0;
            self.spill.clear();
        }
        #[inline]
        fn is_empty(&self) -> bool {
            self.len == 0 && self.spill.is_empty()
        }
        #[inline]
        fn push(&mut self, v: f64) {
            if self.spill.is_empty() {
                if self.len < N {
                    self.inline[self.len].write(v);
                    self.len += 1;
                } else {
                    self.spill.reserve(N * 2);
                    // SAFETY: `self.inline[..self.len]` is initialised.
                    let cur = unsafe { std::slice::from_raw_parts(self.inline.as_ptr().cast::<f64>(), self.len) };
                    self.spill.extend_from_slice(cur);
                    self.spill.push(v);
                }
            } else {
                self.spill.push(v);
            }
        }
        #[inline]
        fn as_slice(&self) -> &[f64] {
            if self.spill.is_empty() {
                // SAFETY: `self.inline[..self.len]` is always initialised by `push` / `copy_from_slice`.
                unsafe { std::slice::from_raw_parts(self.inline.as_ptr().cast::<f64>(), self.len) }
            } else {
                &self.spill
            }
        }
        #[inline]
        fn as_mut_slice(&mut self) -> &mut [f64] {
            if self.spill.is_empty() {
                // SAFETY: `self.inline[..self.len]` is always initialised by `push` / `copy_from_slice`.
                unsafe { std::slice::from_raw_parts_mut(self.inline.as_mut_ptr().cast::<f64>(), self.len) }
            } else {
                &mut self.spill
            }
        }
        #[inline]
        fn copy_from_slice(&mut self, src: &[f64]) {
            self.spill.clear();
            if src.len() <= N {
                for (dst, &v) in self.inline[..src.len()].iter_mut().zip(src) {
                    dst.write(v);
                }
                self.len = src.len();
            } else {
                self.len = 0;
                self.spill.extend_from_slice(src);
            }
        }
    }

    /// An expansion: non-overlapping components in increasing magnitude.
    ///
    /// The exact stages below build every expansion into stack-backed buffers they reuse (`Bufs`), not a fresh `Vec` per step:
    /// the arithmetic, and so every component and the value returned, is that of the plain versions kept in `oracle` (the
    /// test module checks the two agree bit for bit); only the heap allocations are gone.
    #[inline]
    fn grow_into<const N: usize>(e: &[f64], b: f64, h: &mut ExpBuf<N>) {
        h.clear();
        let mut q = b;
        for &c in e {
            let (s, t) = two_sum(q, c);
            q = s;
            if t != 0.0 { h.push(t); }
        }
        if q != 0.0 || h.is_empty() { h.push(q); }
    }

    /// `r = add(r, f)` (grow `r` by each component of `f` in turn); `tmp` is scratch.
    #[inline]
    fn add_assign<const N: usize>(r: &mut ExpBuf<N>, f: &[f64], tmp: &mut ExpBuf<N>) {
        let mut cur: &mut ExpBuf<N> = r;
        let mut nxt: &mut ExpBuf<N> = tmp;
        for &c in f {
            grow_into(cur.as_slice(), c, nxt);
            std::mem::swap(&mut cur, &mut nxt);
        }
        if !f.len().is_multiple_of(2) {
            nxt.copy_from_slice(cur.as_slice());
        }
    }

    #[inline]
    fn scale_into<const N: usize>(e: &[f64], b: f64, h: &mut ExpBuf<N>) {
        h.clear();
        let (mut q, hh) = two_prod(e[0], b);
        if hh != 0.0 { h.push(hh); }
        for &c in &e[1..] {
            let (t1, t0) = two_prod(c, b);
            let (s, hh) = two_sum(q, t0);
            if hh != 0.0 { h.push(hh); }
            let (q2, hh2) = fast_two_sum(t1, s);
            if hh2 != 0.0 { h.push(hh2); }
            q = q2;
        }
        if q != 0.0 || h.is_empty() { h.push(q); }
    }

    /// `out = mul(e, f)` using `s` and `tmp` of matching capacity `N`.
    #[inline]
    fn mul_into<const N: usize>(e: &[f64], f: &[f64], out: &mut ExpBuf<N>, s: &mut ExpBuf<64>, tmp: &mut ExpBuf<N>) {
        out.clear();
        out.push(0.0);
        for &c in f {
            scale_into(e, c, s);
            add_assign(out, s.as_slice(), tmp);
        }
    }

    /// `out = add(mul(a, b), neg(mul(c, d)))` (`m`, `s`, `tmp` scratch).
    #[inline]
    fn det2_into<const N: usize>(
        a: &[f64],
        b: &[f64],
        c: &[f64],
        d: &[f64],
        out: &mut ExpBuf<N>,
        m: &mut ExpBuf<N>,
        s: &mut ExpBuf<64>,
        tmp: &mut ExpBuf<N>,
    ) {
        mul_into(a, b, out, s, tmp);
        mul_into(c, d, m, s, tmp);
        for x in m.as_mut_slice().iter_mut() { *x = -*x; }
        add_assign(out, m.as_slice(), tmp);
    }

    /// An expansion of at most two components, on the stack: `(len, [low, high])` as `exp_from2` orders them.
    #[inline]
    fn diff2(a: f64, b: f64) -> ([f64; 2], usize) {
        let (x, y) = two_diff(a, b);
        if y == 0.0 { ([x, 0.0], 1) } else { ([y, x], 2) }
    }

    fn sign(e: &[f64]) -> f64 {
        for &c in e.iter().rev() { if c != 0.0 { return c; } }
        0.0
    }

    /// The first, allocating, form of the exact stages: the reference the buffered ones are tested against.
    #[cfg(test)]
    pub(super) mod oracle {
        use super::{fast_two_sum, two_diff, two_prod, two_sum, Pt};
        type Exp = Vec<f64>;

        fn exp_from2(x: f64, y: f64) -> Exp { if y == 0.0 { vec![x] } else { vec![y, x] } }

        fn grow(e: &[f64], b: f64) -> Exp {
            let mut h = Vec::with_capacity(e.len() + 1);
            let mut q = b;
            for &c in e {
                let (s, t) = two_sum(q, c);
                q = s;
                if t != 0.0 { h.push(t); }
            }
            if q != 0.0 || h.is_empty() { h.push(q); }
            h
        }

        fn add(e: &[f64], f: &[f64]) -> Exp {
            let mut r = e.to_vec();
            for &c in f { r = grow(&r, c); }
            r
        }

        fn neg(e: &[f64]) -> Exp { e.iter().map(|x| -x).collect() }

        fn scale(e: &[f64], b: f64) -> Exp {
            let mut h = Vec::with_capacity(2 * e.len());
            let (mut q, hh) = two_prod(e[0], b);
            if hh != 0.0 { h.push(hh); }
            for &c in &e[1..] {
                let (t1, t0) = two_prod(c, b);
                let (s, hh) = two_sum(q, t0);
                if hh != 0.0 { h.push(hh); }
                let (q2, hh2) = fast_two_sum(t1, s);
                if hh2 != 0.0 { h.push(hh2); }
                q = q2;
            }
            if q != 0.0 || h.is_empty() { h.push(q); }
            h
        }

        fn mul(e: &[f64], f: &[f64]) -> Exp {
            let mut r: Exp = vec![0.0];
            for &c in f { r = add(&r, &scale(e, c)); }
            r
        }

        fn sign(e: &[f64]) -> f64 {
            for &c in e.iter().rev() { if c != 0.0 { return c; } }
            0.0
        }

        fn exp_from2_diff(a: f64, b: f64) -> Exp { let (x, y) = two_diff(a, b); exp_from2(x, y) }

        pub fn orient2d_exact(a: Pt, b: Pt, c: Pt) -> f64 {
            let acx = exp_from2_diff(a[0], c[0]);
            let acy = exp_from2_diff(a[1], c[1]);
            let bcx = exp_from2_diff(b[0], c[0]);
            let bcy = exp_from2_diff(b[1], c[1]);
            let d = add(&mul(&acx, &bcy), &neg(&mul(&acy, &bcx)));
            sign(&d)
        }

        pub fn incircle_exact(a: Pt, b: Pt, c: Pt, d: Pt) -> f64 {
            let ex = |p: f64, q: f64| exp_from2_diff(p, q);
            let (adx, ady) = (ex(a[0], d[0]), ex(a[1], d[1]));
            let (bdx, bdy) = (ex(b[0], d[0]), ex(b[1], d[1]));
            let (cdx, cdy) = (ex(c[0], d[0]), ex(c[1], d[1]));
            let lift = |x: &Exp, y: &Exp| add(&mul(x, x), &mul(y, y));
            let (al, bl, cl) = (lift(&adx, &ady), lift(&bdx, &bdy), lift(&cdx, &cdy));
            let m1 = add(&mul(&bdx, &cdy), &neg(&mul(&cdx, &bdy)));
            let m2 = add(&mul(&cdx, &ady), &neg(&mul(&adx, &cdy)));
            let m3 = add(&mul(&adx, &bdy), &neg(&mul(&bdx, &ady)));
            let t = add(&add(&mul(&al, &m1), &mul(&bl, &m2)), &mul(&cl, &m3));
            sign(&t)
        }
    }

    thread_local! {
        static EXACT: std::cell::Cell<u64> = const { std::cell::Cell::new(0) };
    }

    /// How many exact stages this thread has run: each takes as long as dozens of the plain ones.
    pub fn exact_runs() -> u64 {
        EXACT.with(|e| e.get())
    }

    /// The exact sign stage of [`orient2d`].
    fn orient2d_exact(a: Pt, b: Pt, c: Pt) -> f64 {
        EXACT.with(|e| e.set(e.get() + 1));
        let (acx, n1) = diff2(a[0], c[0]);
        let (acy, n2) = diff2(a[1], c[1]);
        let (bcx, n3) = diff2(b[0], c[0]);
        let (bcy, n4) = diff2(b[1], c[1]);
        let (mut d, mut m, mut s, mut tmp) = (ExpBuf::<32>::new(), ExpBuf::<32>::new(), ExpBuf::<64>::new(), ExpBuf::<32>::new());
        det2_into(&acx[..n1], &bcy[..n4], &acy[..n2], &bcx[..n3], &mut d, &mut m, &mut s, &mut tmp);
        sign(d.as_slice())
    }

    /// The exact sign stage of [`incircle`] (kept for bit-for-bit oracle tests; runtime uses [`incircle_linear_exact`]).
    #[cfg(test)]
    fn incircle_exact(a: Pt, b: Pt, c: Pt, d: Pt) -> f64 {
        let (adx, n_adx) = diff2(a[0], d[0]);
        let (ady, n_ady) = diff2(a[1], d[1]);
        let (bdx, n_bdx) = diff2(b[0], d[0]);
        let (bdy, n_bdy) = diff2(b[1], d[1]);
        let (cdx, n_cdx) = diff2(c[0], d[0]);
        let (cdy, n_cdy) = diff2(c[1], d[1]);
        let (adx, ady, bdx, bdy, cdx, cdy) = (&adx[..n_adx], &ady[..n_ady], &bdx[..n_bdx], &bdy[..n_bdy], &cdx[..n_cdx], &cdy[..n_cdy]);
        let mut s_buf = ExpBuf::<64>::new();
        let mut tmp_sm = ExpBuf::<32>::new();
        let mut tmp_lg = ExpBuf::<256>::new();
        let (mut lift, mut lm, mut m, mut mm) = (ExpBuf::<32>::new(), ExpBuf::<32>::new(), ExpBuf::<32>::new(), ExpBuf::<32>::new());
        let (mut t, mut term) = (ExpBuf::<256>::new(), ExpBuf::<256>::new());
        // t = add(add(mul(al, m1), mul(bl, m2)), mul(cl, m3)), al = add(mul(adx, adx), mul(ady, ady)), m1 = bdx cdy - cdx bdy, ...
        let parts: [(&[f64], &[f64], &[f64], &[f64], &[f64], &[f64]); 3] =
            [(adx, ady, bdx, cdy, cdx, bdy), (bdx, bdy, cdx, ady, adx, cdy), (cdx, cdy, adx, bdy, bdx, ady)];
        for (i, &(x, y, p, q, r, s)) in parts.iter().enumerate() {
            mul_into(x, x, &mut lift, &mut s_buf, &mut tmp_sm);
            mul_into(y, y, &mut lm, &mut s_buf, &mut tmp_sm);
            add_assign(&mut lift, lm.as_slice(), &mut tmp_sm);
            det2_into(p, q, r, s, &mut m, &mut mm, &mut s_buf, &mut tmp_sm);
            if i == 0 {
                mul_into(lift.as_slice(), m.as_slice(), &mut t, &mut s_buf, &mut tmp_lg);
            } else {
                mul_into(lift.as_slice(), m.as_slice(), &mut term, &mut s_buf, &mut tmp_lg);
                add_assign(&mut t, term.as_slice(), &mut tmp_lg);
            }
        }
        sign(t.as_slice())
    }

    /// Positive when `a`, `b`, `c` turn counter-clockwise, negative clockwise, zero exactly collinear.
    pub fn orient2d(a: Pt, b: Pt, c: Pt) -> f64 {
        let l = (a[0] - c[0]) * (b[1] - c[1]);
        let r = (a[1] - c[1]) * (b[0] - c[0]);
        let det = l - r;
        let bound = 3.3306690738754716e-16 * (l.abs() + r.abs());
        if det > bound || -det > bound { return det; }
        if l == 0.0 && r == 0.0 { return 0.0; }
        orient2d_exact(a, b, c)
    }

    /// Shewchuk's `fast_expansion_sum_zeroelim`: exact sum of two non-overlapping expansions in
    /// O(|e| + |f|) time (Theorem 13 of Shewchuk 1997). Output is non-overlapping with the exact
    /// same mathematical sum and sign.
    #[inline]
    fn fast_sum_into<const N: usize>(e: &[f64], f: &[f64], h: &mut ExpBuf<N>) {
        h.clear();
        let (mut ei, mut fi) = (0usize, 0usize);
        let (en, fn_) = (e.len(), f.len());
        let mut enow = e[0];
        let mut fnow = f[0];
        let mut q;
        if (fnow > enow) == (fnow > -enow) {
            q = enow;
            ei += 1;
            if ei < en { enow = e[ei]; }
        } else {
            q = fnow;
            fi += 1;
            if fi < fn_ { fnow = f[fi]; }
        }
        if ei < en && fi < fn_ {
            let hh;
            if (fnow > enow) == (fnow > -enow) {
                (q, hh) = fast_two_sum(enow, q);
                ei += 1;
                if ei < en { enow = e[ei]; }
            } else {
                (q, hh) = fast_two_sum(fnow, q);
                fi += 1;
                if fi < fn_ { fnow = f[fi]; }
            }
            if hh != 0.0 { h.push(hh); }
            while ei < en && fi < fn_ {
                let hh;
                if (fnow > enow) == (fnow > -enow) {
                    (q, hh) = two_sum(q, enow);
                    ei += 1;
                    if ei < en { enow = e[ei]; }
                } else {
                    (q, hh) = two_sum(q, fnow);
                    fi += 1;
                    if fi < fn_ { fnow = f[fi]; }
                }
                if hh != 0.0 { h.push(hh); }
            }
        }
        while ei < en {
            let hh;
            (q, hh) = two_sum(q, e[ei]);
            ei += 1;
            if hh != 0.0 { h.push(hh); }
        }
        while fi < fn_ {
            let hh;
            (q, hh) = two_sum(q, f[fi]);
            fi += 1;
            if hh != 0.0 { h.push(hh); }
        }
        if q != 0.0 || h.is_empty() { h.push(q); }
    }

    /// Exact product of two expansions using linear-time [`fast_sum_into`].
    #[inline]
    fn fast_mul_into<const N: usize>(e: &[f64], f: &[f64], out: &mut ExpBuf<N>, s: &mut ExpBuf<64>, tmp: &mut ExpBuf<N>) {
        if f.len() == 1 {
            scale_into(e, f[0], out);
            return;
        }
        scale_into(e, f[0], out);
        let mut cur: &mut ExpBuf<N> = out;
        let mut nxt: &mut ExpBuf<N> = tmp;
        for &c in &f[1..] {
            scale_into(e, c, s);
            fast_sum_into(cur.as_slice(), s.as_slice(), nxt);
            std::mem::swap(&mut cur, &mut nxt);
        }
        if (f.len() - 1) % 2 == 1 {
            nxt.copy_from_slice(cur.as_slice());
        }
    }

    /// Linear-time exact `incircle` sign (exact mathematical sum via [`fast_sum_into`]).
    fn incircle_linear_exact(a: Pt, b: Pt, c: Pt, d: Pt) -> f64 {
        let (adx, n_adx) = diff2(a[0], d[0]);
        let (ady, n_ady) = diff2(a[1], d[1]);
        let (bdx, n_bdx) = diff2(b[0], d[0]);
        let (bdy, n_bdy) = diff2(b[1], d[1]);
        let (cdx, n_cdx) = diff2(c[0], d[0]);
        let (cdy, n_cdy) = diff2(c[1], d[1]);
        let (adx, ady, bdx, bdy, cdx, cdy) = (&adx[..n_adx], &ady[..n_ady], &bdx[..n_bdx], &bdy[..n_bdy], &cdx[..n_cdx], &cdy[..n_cdy]);
        let mut s_buf = ExpBuf::<64>::new();
        let mut tmp_sm = ExpBuf::<32>::new();
        let mut tmp_lg = ExpBuf::<256>::new();
        let (mut x2, mut y2, mut lift) = (ExpBuf::<32>::new(), ExpBuf::<32>::new(), ExpBuf::<32>::new());
        let (mut pq, mut rs, mut m) = (ExpBuf::<32>::new(), ExpBuf::<32>::new(), ExpBuf::<32>::new());
        let (mut t, mut term, mut t_next) = (ExpBuf::<256>::new(), ExpBuf::<256>::new(), ExpBuf::<256>::new());
        let parts: [(&[f64], &[f64], &[f64], &[f64], &[f64], &[f64]); 3] =
            [(adx, ady, bdx, cdy, cdx, bdy), (bdx, bdy, cdx, ady, adx, cdy), (cdx, cdy, adx, bdy, bdx, ady)];
        for (i, &(x, y, p, q, r, s)) in parts.iter().enumerate() {
            fast_mul_into(x, x, &mut x2, &mut s_buf, &mut tmp_sm);
            fast_mul_into(y, y, &mut y2, &mut s_buf, &mut tmp_sm);
            fast_sum_into(x2.as_slice(), y2.as_slice(), &mut lift);
            fast_mul_into(p, q, &mut pq, &mut s_buf, &mut tmp_sm);
            fast_mul_into(r, s, &mut rs, &mut s_buf, &mut tmp_sm);
            for v in rs.as_mut_slice().iter_mut() { *v = -*v; }
            fast_sum_into(pq.as_slice(), rs.as_slice(), &mut m);
            if i == 0 {
                fast_mul_into(lift.as_slice(), m.as_slice(), &mut t, &mut s_buf, &mut tmp_lg);
            } else {
                fast_mul_into(lift.as_slice(), m.as_slice(), &mut term, &mut s_buf, &mut tmp_lg);
                fast_sum_into(t.as_slice(), term.as_slice(), &mut t_next);
                std::mem::swap(&mut t, &mut t_next);
            }
        }
        sign(t.as_slice())
    }

    /// Positive when `d` lies strictly inside the circle through counter-clockwise `a`, `b`, `c`, negative outside, zero exactly on it.
    pub fn incircle(a: Pt, b: Pt, c: Pt, d: Pt) -> f64 {
        let (adx, ady) = (a[0] - d[0], a[1] - d[1]);
        let (bdx, bdy) = (b[0] - d[0], b[1] - d[1]);
        let (cdx, cdy) = (c[0] - d[0], c[1] - d[1]);
        let (bdxcdy, cdxbdy) = (bdx * cdy, cdx * bdy);
        let alift = adx * adx + ady * ady;
        let (cdxady, adxcdy) = (cdx * ady, adx * cdy);
        let blift = bdx * bdx + bdy * bdy;
        let (adxbdy, bdxady) = (adx * bdy, bdx * ady);
        let clift = cdx * cdx + cdy * cdy;
        let det = alift * (bdxcdy - cdxbdy) + blift * (cdxady - adxcdy) + clift * (adxbdy - bdxady);
        let permanent = (bdxcdy.abs() + cdxbdy.abs()) * alift + (cdxady.abs() + adxcdy.abs()) * blift + (adxbdy.abs() + bdxady.abs()) * clift;
        let bound = (10.0 + 96.0 * EPS) * EPS * permanent;
        if det > bound || -det > bound { return det; }
        incircle_linear_exact(a, b, c, d)
    }

    #[cfg(test)]
    mod tests {
        use super::*;
        #[test]
        fn exact_on_degenerate_inputs() {
            // collinear points that a naive evaluation misjudges
            let a = [0.1, 0.1];
            let b = [0.3, 0.3];
            let c = [0.7, 0.7];
            assert_eq!(orient2d(a, b, c), 0.0);
            // cocircular: unit-circle points
            assert_eq!(incircle([1.0, 0.0], [0.0, 1.0], [-1.0, 0.0], [0.0, -1.0]), 0.0);
            assert!(incircle([1.0, 0.0], [0.0, 1.0], [-1.0, 0.0], [0.0, -0.999]) > 0.0);
            assert!(incircle([1.0, 0.0], [0.0, 1.0], [-1.0, 0.0], [0.0, -1.001]) < 0.0);
            // nearly collinear with a tiny but nonzero turn
            assert!(orient2d([0.0, 0.0], [1e15, 1e15], [2e15, 2e15 + 0.25]) > 0.0);
        }

        /// The buffered exact stages give the very value (bits) of the allocating ones, on near-degenerate inputs (cocircular and
        /// collinear grid points nudged by an ulp or two, the inputs that take the exact path) and on random ones.
        #[test]
        fn buffered_exact_matches_oracle() {
            let mut seed = 0x9e37_79b9_7f4a_7c15u64;
            let mut rnd = || {
                seed ^= seed << 13;
                seed ^= seed >> 7;
                seed ^= seed << 17;
                seed
            };
            let nudge = |x: f64, k: u64| match k % 5 {
                0 => x,
                1 => f64::from_bits(x.to_bits() + 1),
                2 => f64::from_bits(x.to_bits().wrapping_sub(1)),
                3 => x * (1.0 + 1e-15),
                _ => x + 1e-300,
            };
            let mut n = 0;
            for i in 0..20_000u64 {
                let r = rnd();
                let scale = [1.0, 1e-7, 3.7, 1e6, 0.1][(r % 5) as usize];
                let (ox, oy) = (((r >> 8) % 1000) as f64 * 0.013, ((r >> 20) % 1000) as f64 * 0.007);
                // a rectangle's corners (cocircular), an arc's points, or random ones; some nudged
                let pts: [Pt; 4] = match i % 3 {
                    0 => {
                        let (w, h) = (((r >> 32) % 97 + 1) as f64 * 0.11 * scale, ((r >> 40) % 89 + 1) as f64 * 0.17 * scale);
                        [[ox, oy], [ox + w, oy], [ox + w, oy + h], [ox, oy + h]]
                    }
                    1 => {
                        let rad = ((r >> 32) % 50 + 1) as f64 * 0.3 * scale;
                        let ang = |k: u64| ((r >> (k * 6)) % 64) as f64 * std::f64::consts::TAU / 64.0;
                        [0, 1, 2, 3].map(|k| [ox + rad * ang(k).cos(), oy + rad * ang(k).sin()])
                    }
                    _ => [0, 1, 2, 3].map(|_| { let q = rnd(); [((q % 10_007) as f64 - 5000.0) * scale * 1e-3, (((q >> 20) % 10_009) as f64 - 5000.0) * scale * 1e-3] }),
                };
                let k = rnd();
                let p: Vec<Pt> = pts.iter().enumerate().map(|(j, q)| [nudge(q[0], k >> (j * 3)), nudge(q[1], k >> (j * 3 + 12))]).collect();
                for perm in [[0, 1, 2, 3], [1, 2, 3, 0], [2, 0, 1, 3], [3, 1, 0, 2]] {
                    let (a, b, c, d) = (p[perm[0]], p[perm[1]], p[perm[2]], p[perm[3]]);
                    let ref_ic = oracle::incircle_exact(a, b, c, d);
                    assert_eq!(incircle_exact(a, b, c, d).to_bits(), ref_ic.to_bits(), "incircle {a:?} {b:?} {c:?} {d:?}");
                    let lin_ic = incircle_linear_exact(a, b, c, d);
                    if ref_ic.is_nan() {
                        assert!(lin_ic.is_nan(), "linear incircle NaN {a:?} {b:?} {c:?} {d:?}: {lin_ic}");
                    } else {
                        assert_eq!(lin_ic.total_cmp(&0.0), ref_ic.total_cmp(&0.0), "linear incircle sign {a:?} {b:?} {c:?} {d:?}: {lin_ic} vs {ref_ic}");
                    }
                    assert_eq!(orient2d_exact(a, b, c).to_bits(), oracle::orient2d_exact(a, b, c).to_bits(), "orient2d {a:?} {b:?} {c:?}");
                    n += 1;
                }
            }
            assert_eq!(n, 80_000);
        }
    }

}

use self::predicates::{incircle, orient2d};
use std::cell::Cell;
use std::collections::VecDeque;

pub type Pt = [f64; 2];
pub const NONE: u32 = u32::MAX;
/// Region value of a triangle not yet classified.
pub const UNSET: i32 = -2;

/// Triangle record (the original's 0x20-byte slot: v[3], n[3], c[3], alive, inside flag).
#[derive(Clone, Copy, Debug)]
pub struct Tri {
    pub v: [u32; 3],
    pub n: [u32; 3],
    pub c: [bool; 3],
    pub region: i32,
    pub alive: bool,
}

/// Where a point falls (original f3299/f3303): inside a triangle, on its edge `k`, or on (within `eps` of) an existing vertex id.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Loc {
    In(u32),
    Edge(u32, usize),
    Vertex(u32),
}

/// Constrained Delaunay triangulation. A line-by-line port of the original's cdt.rs (kernel.wasm f3295..f3312): deterministic
/// last-triangle-hint walk, point snap tolerance `eps`, Lawson flips from an explicit stack, Sloan segment recovery with a FIFO queue
/// and a swap-until-stable pass over the new edges.
pub struct Cdt {
    pub eps: f64,
    pub pts: Vec<Pt>,
    pub tris: Vec<Tri>,
    pub vt: Vec<u32>,
    /// Last triangle created by an insertion: the start of the next point location (f3303).
    pub hint: u32,
    /// Count of segments that could not be recovered (original: field at +0x30).
    pub failed: u32,
    /// Steps left (see [`StepScope`]): at nothing the segments still to come fail instead of being looked for.
    left: Cell<u64>,
    /// The flip stack of [`Cdt::legalize`], kept between insertions so that each one does not allocate its own.
    lstack: Vec<(u32, usize)>,
}

impl Cdt {
    /// An empty triangulation whose super-triangle encloses `bounds = (min_x, min_y, max_x, max_y)` (original f3312, R = 32 * diagonal).
    pub fn new(bounds: (f64, f64, f64, f64), eps: f64) -> Cdt {
        let (minx, miny, maxx, maxy) = bounds;
        let cx = (minx + maxx) * 0.5;
        let cy = (miny + maxy) * 0.5;
        let mut d = ((maxx - minx) * (maxx - minx) + (maxy - miny) * (maxy - miny)).sqrt();
        if d.is_nan() || d <= 1e-9 {
            d = 1e-9;
        }
        let r = d * 0.5 * 64.0;
        let lo = cy - r;
        let r2 = r + r;
        let pts = vec![[cx - r2, lo], [cx + r2, lo], [cx, cy + r2]];
        let t = Tri { v: [0, 1, 2], n: [NONE; 3], c: [false; 3], region: 0, alive: true };
        Cdt { eps, pts, tris: vec![t], vt: vec![0, 0, 0], hint: 0, failed: 0, left: Cell::new(u64::MAX), lstack: Vec::new() }
    }

    pub fn is_super(&self, v: u32) -> bool { v < 3 }

    fn push_tri(&mut self, t: Tri) -> u32 {
        self.tris.push(t);
        (self.tris.len() - 1) as u32
    }

    pub fn orient(&self, a: u32, b: u32, c: u32) -> f64 { orient2d(self.pts[a as usize], self.pts[b as usize], self.pts[c as usize]) }

    fn spend(&self, n: u64) {
        self.left.set(self.left.get().saturating_sub(n));
    }

    /// Whether the steps are used up.
    pub fn spent(&self) -> bool {
        self.left.get() == 0
    }

    /// Makes the neighbour's pointer for the edge `(a, b)` of a new triangle (seen from the neighbour as `(b, a)`) point at `t`
    /// (original: the first of n[0..3] equal to the old triangle id is overwritten; same effect for a consistent mesh).
    fn fix_back(&mut self, nb: u32, a: u32, b: u32, t: u32) {
        if nb == NONE { return; }
        let tr = &mut self.tris[nb as usize];
        for i in 0..3 {
            if tr.v[(i + 1) % 3] == b && tr.v[(i + 2) % 3] == a { tr.n[i] = t; return; }
        }
        panic!("fix_back: edge not found");
    }


    fn pos(tr: &Tri, u: u32) -> usize {
        if tr.v[0] == u { 0 } else if tr.v[1] == u { 1 } else { 2 }
    }

    /// The triangle holding the edge between `u` and `v` and the index of that edge in it (original f3278): fan walk from `vt[u]`,
    /// preferring the triangle where the edge runs `u -> v`.
    pub fn find_edge(&self, u: u32, v: u32) -> Option<(u32, usize)> {
        let mut steps = 1;
        let r = self.fan_edge(u, v, &mut steps);
        self.spend(steps);
        r
    }

    fn fan_edge(&self, u: u32, v: u32, steps: &mut u64) -> Option<(u32, usize)> {
        let start = self.vt[u as usize];
        if start == NONE { return None; }
        let mut cur = start;
        let mut cnt = 0u32;
        loop {
            if cur as usize >= self.tris.len() { panic!("find_edge: index out of range"); }
            let tr = &self.tris[cur as usize];
            let k = Self::pos(tr, u);
            let (k1, k2) = ((k + 1) % 3, (k + 2) % 3);
            if tr.v[k1] == v { return Some((cur, k2)); }
            let nxt = tr.n[k1];
            if tr.v[k2] == v {
                let mut res = (cur, k1);
                if nxt != NONE {
                    let nb = &self.tris[nxt as usize];
                    if nb.v[1] == u && nb.v[2] == v { res = (nxt, 0); }
                    else if nb.v[2] == u && nb.v[0] == v { res = (nxt, 1); }
                    else if nb.v[0] == u && nb.v[1] == v { res = (nxt, 2); }
                }
                return Some(res);
            }
            if nxt != NONE && nxt != start && cnt < 0xfff {
                cnt += 1;
                *steps += 1;
                cur = nxt;
            } else {
                break;
            }
        }
        let mut cur = start;
        let mut cnt = 0u32;
        loop {
            let tr = &self.tris[cur as usize];
            let k = Self::pos(tr, u);
            let (k1, k2) = ((k + 1) % 3, (k + 2) % 3);
            if tr.v[k1] == v { return Some((cur, k2)); }
            if tr.v[k2] == v { return Some((cur, k1)); }
            let nxt = tr.n[k2];
            if nxt != NONE && nxt != start && cnt < 0xfff {
                cnt += 1;
                *steps += 1;
                cur = nxt;
            } else {
                return None;
            }
        }
    }

    /// Marks edge `k` of triangle `t` (and the twin) constrained (original f3306).
    fn mark_edge(&mut self, t: u32, k: usize) {
        self.tris[t as usize].c[k] = true;
        let tr = self.tris[t as usize];
        let nb = tr.n[k];
        if nb != NONE {
            let j = (0..3).find(|&j| self.tris[nb as usize].n[j] == t);
            if let Some(j) = j { self.tris[nb as usize].c[j] = true; }
        }
    }

    fn unmark_edge(&mut self, t: u32, k: usize) {
        self.tris[t as usize].c[k] = false;
        let nb = self.tris[t as usize].n[k];
        if nb != NONE {
            let j = (0..3).find(|&j| self.tris[nb as usize].n[j] == t);
            if let Some(j) = j { self.tris[nb as usize].c[j] = false; }
        }
    }

    fn mark_segment(&mut self, a: u32, b: u32) {
        if let Some((t, k)) = self.find_edge(a, b) { self.mark_edge(t, k); }
    }

    // ------------------------------------------------------------------------------------------------------------------------------
    // point location
    // ------------------------------------------------------------------------------------------------------------------------------

    /// Classifies `p` known to lie in triangle `t` (original f3299): snap to a vertex within `eps`, else exact-zero edge tests, else inside.
    fn classify(&self, t: u32, p: Pt) -> Loc {
        let tr = self.tris[t as usize];
        for k in 0..3 {
            let q = self.pts[tr.v[k] as usize];
            let d = ((q[0] - p[0]) * (q[0] - p[0]) + (q[1] - p[1]) * (q[1] - p[1])).sqrt();
            if !(self.eps < d) { return Loc::Vertex(tr.v[k]); }
        }
        let (a, b, c) = (self.pts[tr.v[0] as usize], self.pts[tr.v[1] as usize], self.pts[tr.v[2] as usize]);
        if orient2d(b, c, p) == 0.0 { return Loc::Edge(t, 0); }
        if orient2d(c, a, p) == 0.0 { return Loc::Edge(t, 1); }
        if orient2d(a, b, p) == 0.0 { return Loc::Edge(t, 2); }
        Loc::In(t)
    }

    /// Walks from the hint triangle to the one holding `p` (original f3303): the first edge tested rotates 1,2,0,1,... per step.
    pub fn locate(&self, p: Pt) -> Loc {
        crate::tr!(4, 0, 0, p[0], p[1]);
        if let Some(t) = self.walk(self.hint, p) {
            return self.classify(t, p);
        }
        self.locate_scan(p)
    }

    /// [`Cdt::locate`] with the walk started at triangle `start` instead of the hint. A point strictly inside a triangle lies in
    /// that one triangle only, so every walk that ends ends there and the answer does not depend on the start: such an answer
    /// (`Loc::In`) is taken from this walk. Any other (the point on an edge or at a vertex, where the triangle a walk ends in
    /// can depend on where it began, or a walk that gives up) is asked again of [`Cdt::locate`], so the result is always
    /// the one `locate` gives.
    pub fn locate_from(&self, start: u32, p: Pt) -> Loc {
        if (start as usize) < self.tris.len() && self.tris[start as usize].alive {
            if let Some(t) = self.walk(start, p) {
                if let Loc::In(t) = self.classify(t, p) {
                    return Loc::In(t);
                }
            }
        }
        self.locate(p)
    }

    /// The visibility walk of [`Cdt::locate`] from `start`: the triangle it ends in, or `None` when it leaves the
    /// triangulation or runs past its step cap.
    fn walk(&self, start: u32, p: Pt) -> Option<u32> {
        let mut t = start;
        let mut first = 0usize;
        let cap = 4 * self.tris.len() + 0x40;
        let mut steps = 0usize;
        'walk: loop {
            if steps >= cap { return None; }
            steps += 1;
            if t as usize >= self.tris.len() { panic!("locate: index out of range"); }
            let tr = self.tris[t as usize];
            let e1 = if first != 2 { first + 1 } else { 0 };
            for i in 0..3 {
                let e = (e1 + i) % 3;
                let (a, b) = (self.pts[tr.v[(e + 1) % 3] as usize], self.pts[tr.v[(e + 2) % 3] as usize]);
                if orient2d(a, b, p) < 0.0 {
                    let nb = tr.n[e];
                    if nb == NONE { return None; }
                    t = nb;
                    first = e1;
                    continue 'walk;
                }
            }
            WALKED.with(|w| w.set(w.get() + steps as u64));
            return Some(t);
        }
    }

    fn locate_scan(&self, p: Pt) -> Loc {
        // original f3301: brute-force scan in triangle order
        WALKED.with(|w| w.set(w.get() + 5 * self.tris.len() as u64));
        for (i, tr) in self.tris.iter().enumerate() {
            if !tr.alive { continue; }
            let (a, b, c) = (self.pts[tr.v[0] as usize], self.pts[tr.v[1] as usize], self.pts[tr.v[2] as usize]);
            if orient2d(b, c, p) >= 0.0 && orient2d(c, a, p) >= 0.0 && orient2d(a, b, p) >= 0.0 {
                return self.classify(i as u32, p);
            }
        }
        Loc::In(0)
    }

    // ------------------------------------------------------------------------------------------------------------------------------
    // edits
    // ------------------------------------------------------------------------------------------------------------------------------

    /// Swaps the diagonal of the quadrilateral across edge `k` of triangle `t` (original f3309). Returns `(t, s)`.
    fn flip(&mut self, t: u32, k: usize) -> (u32, u32) {
        crate::tr!(3, 0, 0, t, k);
        let tr = self.tris[t as usize];
        let (w, u, v) = (tr.v[k], tr.v[(k + 1) % 3], tr.v[(k + 2) % 3]);
        let s = tr.n[k];
        let ts = self.tris[s as usize];
        let j = (0..3).find(|&j| ts.n[j] == t).expect("flip: neighbour does not point back");
        let x = ts.v[j];
        let (a_n, a_c) = (tr.n[(k + 2) % 3], tr.c[(k + 2) % 3]); // across (w,u)
        let (b_n, b_c) = (tr.n[(k + 1) % 3], tr.c[(k + 1) % 3]); // across (v,w)
        let (c_n, c_c) = (ts.n[(j + 1) % 3], ts.c[(j + 1) % 3]); // across (u,x)
        let (d_n, d_c) = (ts.n[(j + 2) % 3], ts.c[(j + 2) % 3]); // across (x,v)
        self.tris[t as usize] = Tri { v: [w, u, x], n: [c_n, s, a_n], c: [c_c, false, a_c], region: tr.region, alive: true };
        self.tris[s as usize] = Tri { v: [w, x, v], n: [d_n, b_n, t], c: [d_c, b_c, false], region: ts.region, alive: true };
        self.fix_back(c_n, u, x, t); // (u,x) now belongs to t
        self.fix_back(b_n, v, w, s); // (v,w) now belongs to s
        self.vt[w as usize] = t; self.vt[u as usize] = t; self.vt[x as usize] = t; self.vt[v as usize] = s;
        (t, s)
    }

    /// Restores the Delaunay property from an explicit stack (original f3298): pop, flip if the opposite vertex is strictly inside the
    /// circle, then push `(t,0)` and `(s,0)`.
    fn legalize(&mut self, start: &[(u32, usize)]) {
        let mut stack = std::mem::take(&mut self.lstack);
        stack.clear();
        stack.extend_from_slice(start);
        self.legalize_from(&mut stack);
        self.lstack = stack;
    }

    fn legalize_from(&mut self, stack: &mut Vec<(u32, usize)>) {
        let mut budget = 1_000_001i64;
        while let Some((t, k)) = stack.pop() {
            budget -= 1;
            if budget <= 0 { return; }
            self.spend(1);
            let tr = self.tris[t as usize];
            if !tr.alive || tr.c[k] { continue; }
            let s = tr.n[k];
            if s == NONE { continue; }
            let j = match (0..3).find(|&j| self.tris[s as usize].n[j] == t) { Some(j) => j, None => continue };
            let x = self.tris[s as usize].v[j];
            let inside = incircle(self.pts[tr.v[0] as usize], self.pts[tr.v[1] as usize], self.pts[tr.v[2] as usize], self.pts[x as usize]);
            if inside > 0.0 {
                let (a, b) = self.flip(t, k);
                stack.push((a, 0));
                stack.push((b, 0));
            }
        }
    }

    fn add_vertex(&mut self, p: Pt) -> u32 {
        let pi = self.pts.len() as u32;
        self.pts.push(p);
        self.vt.push(NONE);
        pi
    }

    /// Inserts the point strictly inside triangle `t` (original f3305); returns the new vertex index.
    pub fn insert_in_tri(&mut self, t: u32, p: Pt) -> u32 {
        crate::tr!(1, 0, t, self.pts.len(), 0);
        let pi = self.add_vertex(p);
        let tr = self.tris[t as usize];
        let (a, b, c) = (tr.v[0], tr.v[1], tr.v[2]);
        let (n0, n1, n2) = (tr.n[0], tr.n[1], tr.n[2]);
        let (c0, c1, c2) = (tr.c[0], tr.c[1], tr.c[2]);
        let r = tr.region;
        let t1 = self.push_tri(Tri { v: [b, c, pi], n: [NONE; 3], c: [false; 3], region: r, alive: true });
        let t2 = self.push_tri(Tri { v: [c, a, pi], n: [NONE; 3], c: [false; 3], region: r, alive: true });
        self.tris[t as usize] = Tri { v: [a, b, pi], n: [t1, t2, n2], c: [false, false, c2], region: r, alive: true };
        self.tris[t1 as usize] = Tri { v: [b, c, pi], n: [t2, t, n0], c: [false, false, c0], region: r, alive: true };
        self.tris[t2 as usize] = Tri { v: [c, a, pi], n: [t, t1, n1], c: [false, false, c1], region: r, alive: true };
        self.fix_back(n0, b, c, t1);
        self.fix_back(n1, c, a, t2);
        self.vt[a as usize] = t; self.vt[b as usize] = t; self.vt[c as usize] = t1; self.vt[pi as usize] = t;
        self.hint = t;
        self.legalize(&[(t, 2), (t1, 2), (t2, 2)]);
        pi
    }

    /// Splits edge `k` of triangle `t` (and the triangle across it) at `p` (original f3295). A constrained edge becomes two.
    pub fn insert_on_edge(&mut self, t: u32, k: usize, p: Pt) -> u32 {
        crate::tr!(2, 0, t, k, self.pts.len());
        let pi = self.add_vertex(p);
        let tr = self.tris[t as usize];
        let (w, u, v) = (tr.v[k], tr.v[(k + 1) % 3], tr.v[(k + 2) % 3]);
        let s = tr.n[k];
        let c_uv = tr.c[k];
        let (au_n, au_c) = (tr.n[(k + 2) % 3], tr.c[(k + 2) % 3]); // across (w,u)
        let (bv_n, bv_c) = (tr.n[(k + 1) % 3], tr.c[(k + 1) % 3]); // across (v,w)
        let rt = tr.region;
        if s == NONE {
            let t2 = self.push_tri(Tri { v: [w, pi, v], n: [NONE; 3], c: [false; 3], region: rt, alive: true });
            self.tris[t as usize] = Tri { v: [w, u, pi], n: [NONE, t2, au_n], c: [c_uv, false, au_c], region: rt, alive: true };
            self.tris[t2 as usize] = Tri { v: [w, pi, v], n: [NONE, bv_n, t], c: [c_uv, bv_c, false], region: rt, alive: true };
            self.fix_back(bv_n, v, w, t2);
            self.vt[w as usize] = t; self.vt[u as usize] = t; self.vt[v as usize] = t2; self.vt[pi as usize] = t;
            self.hint = t;
            self.legalize(&[(t, 2), (t2, 1)]);
            return pi;
        }
        let ts = self.tris[s as usize];
        let j = (0..3).find(|&j| ts.n[j] == t).expect("insert_on_edge: neighbour does not point back");
        let x = ts.v[j];
        let (dxv_n, dxv_c) = (ts.n[(j + 2) % 3], ts.c[(j + 2) % 3]); // across (x,v)
        let (cux_n, cux_c) = (ts.n[(j + 1) % 3], ts.c[(j + 1) % 3]); // across (u,x)
        let rs = ts.region;
        let t2 = self.push_tri(Tri { v: [w, pi, v], n: [NONE; 3], c: [false; 3], region: rt, alive: true });
        let s2 = self.push_tri(Tri { v: [x, pi, u], n: [NONE; 3], c: [false; 3], region: rs, alive: true });
        let t1 = t;
        let s1 = s;
        self.tris[t1 as usize] = Tri { v: [w, u, pi], n: [s2, t2, au_n], c: [c_uv, false, au_c], region: rt, alive: true };
        self.tris[t2 as usize] = Tri { v: [w, pi, v], n: [s1, bv_n, t1], c: [c_uv, bv_c, false], region: rt, alive: true };
        self.tris[s1 as usize] = Tri { v: [x, v, pi], n: [t2, s2, dxv_n], c: [c_uv, false, dxv_c], region: rs, alive: true };
        self.tris[s2 as usize] = Tri { v: [x, pi, u], n: [t1, cux_n, s1], c: [c_uv, cux_c, false], region: rs, alive: true };
        self.fix_back(bv_n, v, w, t2);
        self.fix_back(cux_n, u, x, s2);
        self.vt[w as usize] = t1; self.vt[u as usize] = t1; self.vt[v as usize] = t2; self.vt[x as usize] = s1; self.vt[pi as usize] = t1;
        self.hint = t1;
        self.legalize(&[(s1, 2), (s2, 1), (t1, 2), (t2, 1)]);
        pi
    }

    /// Inserts a point wherever it falls; returns its vertex index, or the existing vertex it snaps to (original f3310).
    pub fn insert_point(&mut self, p: Pt) -> u32 {
        match self.locate(p) {
            Loc::In(t) => self.insert_in_tri(t, p),
            Loc::Edge(t, k) => self.insert_on_edge(t, k, p),
            Loc::Vertex(v) => v,
        }
    }

    /// Recovers segment `a`-`b` as a constrained edge (original f3307): a work stack of sub-segments; the crossed edges are flipped out
    /// FIFO (Sloan), then the new edges are swapped to Delaunay in passes.
    pub fn insert_segment(&mut self, a0: u32, b0: u32) {
        crate::tr!(6, 0, a0, b0, 0);
        let mut work: Vec<(u32, u32)> = vec![(a0, b0)];
        let mut iters = 0u32;
        // crossings that were put beside the edge they are on
        let mut beside = 0u32;
        // Work budget in iterations (no clock: the wasm host's clock is not trusted to fire): a legitimate segment is split once per
        // constrained edge it crosses, so a few multiples of the point count is generous. A segment that keeps splitting (two nearly
        // overlapping constraints whose crossing point creeps along them, one new point per round, each round walking the whole fan)
        // used to spend 100 000 rounds on a mesh that grew with every one; it is a failed segment instead.
        let cap = (2_000 + 8 * self.pts.len() as u32).min(100_001);
        while let Some((a, b)) = work.pop() {
            iters += 1;
            if iters >= cap || self.spent() { self.failed += 1; break; }
            if a == b { continue; }
            if let Some((t, k)) = self.find_edge(a, b) {
                self.mark_edge(t, k);
                continue;
            }
            match self.segment_walk(a, b) {
                Walk::Split(m) => { work.push((m, b)); work.push((a, m)); }
                Walk::Beside(p, q, m) => {
                    work.push((m, b));
                    work.push((a, m));
                    // the crossing point is rounded, so `m` is a hair beside the edge p-q, which is still whole: the segment crosses it
                    // again a hair further on. Mostly that ends after a few. Two edges that nearly lie on each other went on for
                    // thousands of points, with a fan at `p` that took minutes to flip out: so p-q is led through `m` as well.
                    beside += 1;
                    if beside > BESIDE {
                        if let Some((t, k)) = self.find_edge(p, q) { self.unmark_edge(t, k); }
                        work.push((m, q));
                        work.push((p, m));
                    }
                }
                Walk::Touch(p, q, v) => {
                    // the segment ends (within rounding) on the constrained edge p-q: split that edge at the vertex `v`
                    // (a or b) and retry both halves and the segment
                    if let Some((t, k)) = self.find_edge(p, q) { self.unmark_edge(t, k); }
                    work.push((a, b));
                    work.push((v, q));
                    work.push((p, v));
                }
                Walk::Fail => { self.failed += 1; }
                Walk::Recovered => {}
            }
        }
    }

    fn dot_ab(&self, a: u32, b: u32, p: u32) -> f64 {
        let (pa, pb, pp) = (self.pts[a as usize], self.pts[b as usize], self.pts[p as usize]);
        (pb[0] - pa[0]) * (pp[0] - pa[0]) + (pb[1] - pa[1]) * (pp[1] - pa[1])
    }

    fn segment_walk(&mut self, a: u32, b: u32) -> Walk {
        // --- 1. the wedge at `a` holding the direction to `b`: CCW fan first (with the on-segment vertex test), then CW
        let start = self.vt[a as usize];
        let mut wedge: Option<(u32, usize)> = None;
        let mut cur = start;
        let mut cnt = 0u32;
        loop {
            let tr = self.tris[cur as usize];
            let k = Self::pos(&tr, a);
            let (p, q) = (tr.v[(k + 1) % 3], tr.v[(k + 2) % 3]);
            let op = self.orient(a, b, p);
            let oq = self.orient(a, b, q);
            if op == 0.0 && p != b && self.dot_ab(a, b, p) > 0.0 { return Walk::Split(p); }
            if oq == 0.0 && q != b && self.dot_ab(a, b, q) > 0.0 { return Walk::Split(q); }
            if op < 0.0 && oq > 0.0 { wedge = Some((cur, k)); break; }
            let nxt = tr.n[(k + 1) % 3];
            if nxt != NONE && nxt != start && cnt < 0xfff { cnt += 1; cur = nxt; } else { break; }
        }
        self.spend(cnt as u64);
        if wedge.is_none() {
            let mut cur = start;
            let mut cnt = 0u32;
            loop {
                let tr = self.tris[cur as usize];
                let k = Self::pos(&tr, a);
                let (p, q) = (tr.v[(k + 1) % 3], tr.v[(k + 2) % 3]);
                if self.orient(a, b, p) < 0.0 && self.orient(a, b, q) > 0.0 { wedge = Some((cur, k)); break; }
                let nxt = tr.n[(k + 2) % 3];
                if nxt != NONE && nxt != start && cnt < 0xfff { cnt += 1; cur = nxt; } else { break; }
            }
        }
        let (mut cur, mut k) = match wedge { Some(w) => w, None => { if std::env::var("CK_CDTDBG").is_ok() { eprintln!("CDTFAIL nowedge a={:?} b={:?}", self.pts[a as usize], self.pts[b as usize]); } return Walk::Fail } };

        // --- 2. walk across the triangles the segment crosses, recording the crossed edges
        let mut crossed: Vec<(u32, u32)> = vec![];
        let mut count = 1u32;
        loop {
            let tr = self.tris[cur as usize];
            let (p, q) = (tr.v[(k + 1) % 3], tr.v[(k + 2) % 3]);
            if tr.c[k] {
                // crosses another constrained edge: split both at the intersection point
                let (pa, pb, pp, pq) = (self.pts[a as usize], self.pts[b as usize], self.pts[p as usize], self.pts[q as usize]);
                let den = (pb[0] - pa[0]) * (pq[1] - pp[1]) - (pb[1] - pa[1]) * (pq[0] - pp[0]);
                let mut s = if den == 0.0 { 0.5 } else { ((pp[0] - pa[0]) * (pq[1] - pp[1]) - (pp[1] - pa[1]) * (pq[0] - pp[0])) / den };
                s = if 0.0 <= s { s } else { 0.0 };
                s = if s <= 1.0 { s } else { 1.0 };
                let pt = [pa[0] + (pb[0] - pa[0]) * s, pa[1] + (pb[1] - pa[1]) * s];
                // a crossing within rounding of an end of the segment is that end (nearly overlapping constraints: the crossing point is
                // ill-conditioned and would otherwise creep along them, one new point a hair from the last each round)
                let eps = 1e-9 * (1.0 + pa[0].abs().max(pa[1].abs()).max(pb[0].abs()).max(pb[1].abs()));
                let near = |q: [f64; 2]| (pt[0] - q[0]).abs().max((pt[1] - q[1]).abs()) < eps;
                let (m, on) = if near(pa) {
                    (a, true)
                } else if near(pb) {
                    (b, true)
                } else {
                    match self.locate(pt) {
                        Loc::In(t) => (self.insert_in_tri(t, pt), false),
                        Loc::Edge(t, k) => (self.insert_on_edge(t, k, pt), true),
                        Loc::Vertex(v) => (v, true),
                    }
                };
                if m == a || m == b {
                    if p == m || q == m || p == a || p == b || q == a || q == b { return Walk::Fail; }
                    return Walk::Touch(p, q, m);
                }
                return if on { Walk::Split(m) } else { Walk::Beside(p, q, m) };
            }
            crossed.push((p, q));
            let nb = tr.n[k];
            if nb == NONE { if std::env::var("CK_CDTDBG").is_ok() { eprintln!("CDTFAIL hull a={:?} b={:?}", self.pts[a as usize], self.pts[b as usize]); } return Walk::Fail; }
            let j = (0..3).find(|&j| self.tris[nb as usize].n[j] == cur).expect("segment walk: neighbour does not point back");
            let r = self.tris[nb as usize].v[j];
            if r == b { break; }
            let o = self.orient(a, b, r);
            if o == 0.0 { return Walk::Split(r); }
            k = if o > 0.0 { (j + 1) % 3 } else { (j + 2) % 3 };
            cur = nb;
            count += 1;
            self.spend(1);
            if count == 1_000_001 || self.spent() { return Walk::Fail; }
        }

        // --- 3. flip the crossed edges out, FIFO
        let mut queue: VecDeque<(u32, u32)> = crossed.into_iter().collect();
        let mut fresh: Vec<(u32, u32)> = vec![];
        let mut popped = 0u32;
        while let Some((u, v)) = queue.pop_front() {
            popped += 1;
            if popped == 200_000 || self.spent() { return Walk::Fail; }
            let mut requeue = true;
            if let Some((t, k)) = self.find_edge(u, v) {
                let tr = self.tris[t as usize];
                let s = tr.n[k];
                if s != NONE {
                    let j = (0..3).find(|&j| self.tris[s as usize].n[j] == t).expect("flip phase: neighbour does not point back");
                    let x = self.tris[s as usize].v[j];
                    let (w, eu, ev) = (tr.v[k], tr.v[(k + 1) % 3], tr.v[(k + 2) % 3]);
                    if self.orient(w, eu, x) > 0.0 && self.orient(x, ev, w) > 0.0 {
                        self.flip(t, k);
                        let (fw, fx) = (self.orient(a, b, w), self.orient(a, b, x));
                        let (gw, gx) = (self.orient(w, x, a), self.orient(w, x, b));
                        if 0.0 <= fw * fx || 0.0 <= gw * gx { fresh.push((w, x)); } else { queue.push_back((w, x)); }
                        requeue = false;
                    }
                }
            }
            if requeue { queue.push_back((u, v)); }
        }
        self.mark_segment(a, b);

        // --- 4. swap the new edges to Delaunay, pass after pass
        if !fresh.is_empty() {
            let mut pass = 0u32;
            loop {
                let mut changed = false;
                for e in 0..fresh.len() {
                    let (u, v) = fresh[e];
                    if (u == a && v == b) || (u == b && v == a) { continue; }
                    let (t, k) = match self.find_edge(u, v) { Some(r) => r, None => continue };
                    let tr = self.tris[t as usize];
                    if tr.c[k] { continue; }
                    let s = tr.n[k];
                    if s == NONE { continue; }
                    let j = (0..3).find(|&j| self.tris[s as usize].n[j] == t).expect("swap phase: neighbour does not point back");
                    let x = self.tris[s as usize].v[j];
                    let inside = incircle(self.pts[tr.v[0] as usize], self.pts[tr.v[1] as usize], self.pts[tr.v[2] as usize], self.pts[x as usize]);
                    if inside > 0.0 {
                        let w = tr.v[k];
                        self.flip(t, k);
                        fresh[e] = (w, x);
                        changed = true;
                    }
                }
                if !changed || pass > 0x3e || self.spent() { break; }
                pass += 1;
            }
        }
        self.mark_segment(a, b);
        Walk::Recovered
    }
}

/// So often a segment may miss the edges it crosses before those are led through the crossing points too.
const BESIDE: u32 = 8;

/// Steps (triangles looked at or flipped) one triangulation may take: so many for each point, and at least so many. Meshes of real faces
/// take under 200 a point; past it the triangulation is given up ([`GAVE_UP`]).
const STEPS: (u64, u64) = (20_000, 20_000_000);

thread_local! {
    static SCOPE: Cell<Option<u64>> = const { Cell::new(None) };
    /// How often something was left out for want of steps or time ([`StepScope::cuts`]).
    static CUTS: Cell<u64> = const { Cell::new(0) };
    /// Triangles passed on the way to a point.
    static WALKED: Cell<u64> = const { Cell::new(0) };
}

/// Fewer steps for all triangulations until it ends (a frame of a drag has no time for a hard one).
pub struct StepScope {
    prev: Option<u64>,
    given: u64,
}

impl StepScope {
    pub fn start(steps: u64) -> StepScope {
        let prev = SCOPE.with(|s| s.get());
        let given = prev.map_or(steps, |p| p.min(steps));
        SCOPE.with(|s| s.set(Some(given)));
        StepScope { prev, given }
    }

    /// Steps left in the innermost scope.
    pub fn left() -> Option<u64> {
        SCOPE.with(|s| s.get())
    }

    /// Take `n` steps for work outside a triangulation. False once they are used up; without a scope always true.
    pub fn take(n: u64) -> bool {
        SCOPE.with(|s| match s.get() {
            None => true,
            Some(left) => {
                s.set(Some(left.saturating_sub(n)));
                if left <= n {
                    StepScope::cut();
                }
                left > n
            }
        })
    }

    fn cut() {
        CUTS.with(|c| c.set(c.get().wrapping_add(1)));
    }

    /// Changes when a limit on the steps made a triangulation leave something out: such a mesh may be coarse, or missing, where one without
    /// the limit is not.
    pub fn cuts() -> u64 {
        CUTS.with(|c| c.get())
    }
}

/// What an exact sign and an evaluation of a surface count for, in steps.
const DEAR: (u64, u64) = (16, 6);

/// Takes what is done beside the steps off a [`StepScope`]: exact signs and evaluations. Does nothing without a scope.
pub struct Meter {
    on: bool,
    seen: (u64, u64),
    stop: u64,
}

impl Meter {
    /// `keep`: the share of the steps left now that has to stay for what comes after.
    pub fn start(keep: f64) -> Meter {
        let left = StepScope::left();
        WALKED.with(|w| w.set(0));
        Meter { on: left.is_some(), seen: (predicates::exact_runs(), ck_core::budget::evals()), stop: left.map_or(0, |l| (l as f64 * keep) as u64) }
    }

    /// Count what was done since the last call and `n` steps. True when no more should be done, by the steps or by the clock.
    pub fn over(&mut self, n: u64) -> bool {
        if !self.on {
            return false;
        }
        let now = (predicates::exact_runs(), ck_core::budget::evals());
        let n = n + WALKED.with(|w| w.replace(0)) + DEAR.0 * now.0.wrapping_sub(self.seen.0) + DEAR.1 * now.1.wrapping_sub(self.seen.1);
        self.seen = now;
        StepScope::take(n);
        let over = StepScope::left().map_or(false, |l| l <= self.stop) || ck_core::budget::time_ran_out();
        if over {
            StepScope::cut();
        }
        over
    }
}

/// What [`triangulate`] answers when it used up its steps before every segment was in: the outline folds over itself, and what
/// follows from half of it is not worth the time.
pub const GAVE_UP: &str = "the outline folds over itself: given up";

impl Drop for StepScope {
    fn drop(&mut self) {
        // (what was used in here is used of the scope around it too)
        SCOPE.with(|s| s.set(self.prev.map(|p| p - self.given.saturating_sub(s.get().unwrap_or(0)))));
    }
}

enum Walk {
    Recovered,
    /// The segment touches the constrained edge `(p, q)` at its own end vertex `v`.
    Touch(u32, u32, u32),
    /// Re-queue the segment as `(a, m)` and `(m, b)`.
    Split(u32),
    /// The same, but `m` came to lie beside the constrained edge `(p, q)` that is crossed there.
    Beside(u32, u32, u32),
    Fail,
}


// ---------------------------------------------------------------------------------------------------------------------------------------
// ck-tess layer: PSLG triangulation with parity classification + interior Steiner points
// ---------------------------------------------------------------------------------------------------------------------------------------

/// Region of a triangle inside the PSLG after [`Cdt::classify_parity`].
pub const INSIDE: i32 = 1;
/// Region of a triangle outside (or in a hole).
pub const OUTSIDE: i32 = -1;

impl Cdt {
    /// Classifies every live triangle by the parity of constrained edges crossed on the way from the super triangle: odd = inside.
    /// Works for any number of nested loops regardless of their orientation.
    pub fn classify_parity(&mut self) {
        for t in self.tris.iter_mut() {
            t.region = UNSET;
        }
        // start: a live triangle touching a super vertex
        let start = match (0..self.tris.len()).find(|&i| self.tris[i].alive && self.tris[i].v.iter().any(|&v| v < 3)) {
            Some(s) => s as u32,
            None => return,
        };
        let mut depth: Vec<u32> = vec![u32::MAX; self.tris.len()];
        let mut cur: VecDeque<u32> = VecDeque::new();
        let mut next: VecDeque<u32> = VecDeque::new();
        depth[start as usize] = 0;
        cur.push_back(start);
        let mut d = 0u32;
        while !cur.is_empty() {
            while let Some(t) = cur.pop_front() {
                let tr = self.tris[t as usize];
                for k in 0..3 {
                    let nb = tr.n[k];
                    if nb == NONE || !self.tris[nb as usize].alive || depth[nb as usize] != u32::MAX {
                        continue;
                    }
                    if tr.c[k] {
                        // crossing a segment: next depth level (claimed lazily so a same-depth path wins)
                        next.push_back(nb);
                    } else {
                        depth[nb as usize] = d;
                        cur.push_back(nb);
                    }
                }
            }
            d += 1;
            for t in next.drain(..) {
                if depth[t as usize] == u32::MAX {
                    depth[t as usize] = d;
                    cur.push_back(t);
                }
            }
        }
        for (i, t) in self.tris.iter_mut().enumerate() {
            if !t.alive {
                continue;
            }
            let has_super = t.v.iter().any(|&v| v < 3);
            t.region = if depth[i] != u32::MAX && depth[i] % 2 == 1 && !has_super { INSIDE } else { OUTSIDE };
        }
    }

    /// Debug: every live triangle that does not touch the super triangle.
    pub fn all_tris_dbg(&self) -> Vec<(u32, [u32; 3])> {
        self.tris.iter().enumerate().filter(|(_, t)| t.alive && t.v.iter().all(|&v| v >= 3)).map(|(i, t)| (i as u32, t.v)).collect()
    }

    /// Live triangles with `region == INSIDE`, as vertex index triples (super vertices excluded, indices are into `pts`).
    pub fn inside_tris(&self) -> Vec<(u32, [u32; 3])> {
        let mut out = vec![];
        for (i, t) in self.tris.iter().enumerate() {
            if t.alive && t.region == INSIDE {
                out.push((i as u32, t.v));
            }
        }
        out
    }

    /// Data-dependent edge flips. For every unconstrained edge between two INSIDE triangles whose quadrilateral is strictly
    /// convex, `want(w, u, v, x)` is asked (the edge is `u-v`, the other diagonal would be `w-x`) and the edge is flipped when
    /// it says so. Repeats until a pass flips nothing (at most `passes`). Returns the number of flips.
    pub fn optimize_edges(&mut self, want: &mut dyn FnMut(u32, u32, u32, u32) -> bool, passes: usize) -> usize {
        let mut total = 0;
        for _ in 0..passes {
            let mut flipped = 0;
            for t in 0..self.tris.len() as u32 {
                for k in 0..3 {
                    let tr = self.tris[t as usize];
                    if !tr.alive || tr.region != INSIDE || tr.c[k] {
                        continue;
                    }
                    let s = tr.n[k];
                    if s == NONE || self.tris[s as usize].region != INSIDE {
                        continue;
                    }
                    let Some(j) = (0..3).find(|&j| self.tris[s as usize].n[j] == t) else { continue };
                    let x = self.tris[s as usize].v[j];
                    let (w, u, v) = (tr.v[k], tr.v[(k + 1) % 3], tr.v[(k + 2) % 3]);
                    if self.orient(w, u, x) <= 0.0 || self.orient(w, x, v) <= 0.0 {
                        continue;
                    }
                    if want(w, u, v, x) {
                        self.flip(t, k);
                        flipped += 1;
                        break; // the triangle changed: its remaining edges are looked at in the next pass
                    }
                }
            }
            total += flipped;
            if flipped == 0 {
                break;
            }
        }
        total
    }

    /// Inserts a Steiner point inside or on an edge of an INSIDE triangle (original f3302). Returns the new vertex, or None when the
    /// point snaps to a vertex or lands in/beside only OUTSIDE triangles.
    pub fn insert_interior(&mut self, p: Pt) -> Option<u32> {
        let at = self.locate(p);
        self.insert_interior_at(at, p)
    }

    /// [`Cdt::insert_interior`] with the point located by a walk from triangle `start` ([`Cdt::locate_from`]: the same
    /// answer, found in a few steps when `start` is near `p`).
    pub fn insert_interior_from(&mut self, start: u32, p: Pt) -> Option<u32> {
        let at = self.locate_from(start, p);
        self.insert_interior_at(at, p)
    }

    fn insert_interior_at(&mut self, at: Loc, p: Pt) -> Option<u32> {
        match at {
            Loc::Edge(t, k) => {
                if self.tris[t as usize].region != INSIDE {
                    let nb = self.tris[t as usize].n[k];
                    if nb == NONE || self.tris[nb as usize].region != INSIDE { return None; }
                }
                Some(self.insert_on_edge(t, k, p))
            }
            Loc::Vertex(_) => None,
            Loc::In(t) => {
                if self.tris[t as usize].region != INSIDE { return None; }
                Some(self.insert_in_tri(t, p))
            }
        }
    }
}

/// Result of [`triangulate`].
pub struct Triangulation {
    pub cdt: Cdt,
    /// Map from caller point index to CDT vertex index (duplicates collapse onto one vertex).
    pub vmap: Vec<u32>,
}

/// Point count from which [`triangulate`] inserts in BRIO order (smaller faces keep the original's boundary order).
const BRIO_MIN: usize = 1000;

/// Hilbert curve index of the cell `(x, y)` of a `2^16 x 2^16` grid.
fn hilbert(mut x: u32, mut y: u32) -> u64 {
    let mut d = 0u64;
    let mut s = 1u32 << 15;
    while s > 0 {
        let rx = u32::from(x & s != 0);
        let ry = u32::from(y & s != 0);
        d += (s as u64) * (s as u64) * ((3 * rx) ^ ry) as u64;
        if ry == 0 {
            if rx == 1 {
                x = (1 << 16) - 1 - x;
                y = (1 << 16) - 1 - y;
            }
            std::mem::swap(&mut x, &mut y);
        }
        s >>= 1;
    }
    d
}

/// Biased randomised insertion order (Amenta-Choi-Rote): round `r` holds about `n / 2^r` points chosen pseudo-randomly,
/// the earliest rounds are the sparsest, and each round is sorted along a Hilbert curve so consecutive points are close.
fn brio_order(pts: &[Pt], b: (f64, f64, f64, f64)) -> Vec<usize> {
    let n = pts.len();
    let (sx, sy) = (65535.0 / (b.2 - b.0).max(1e-300), 65535.0 / (b.3 - b.1).max(1e-300));
    let mut keyed: Vec<(u32, u64, usize)> = (0..n)
        .map(|i| {
            // splitmix64 of the index: deterministic, platform independent
            let mut z = (i as u64).wrapping_add(0x9E37_79B9_7F4A_7C15).wrapping_mul(0xBF58_476D_1CE4_E5B9);
            z = (z ^ (z >> 30)).wrapping_mul(0x94D0_49BB_1331_11EB);
            z ^= z >> 31;
            // round: trailing zeros of the hash (geometric), latest round first
            let round = z.trailing_zeros().min(40);
            let hx = (((pts[i][0] - b.0) * sx) as u32).min(65535);
            let hy = (((pts[i][1] - b.1) * sy) as u32).min(65535);
            (u32::MAX - round, hilbert(hx, hy), i)
        })
        .collect();
    keyed.sort_unstable();
    keyed.into_iter().map(|k| k.2).collect()
}

/// Triangulates the PSLG `pts` + constrained `segs` (pairs of indices into `pts`) and classifies triangles by parity.
pub fn triangulate(pts: &[Pt], segs: &[(usize, usize)]) -> Result<Triangulation, String> {
    if pts.len() < 3 {
        return Err("fewer than 3 points".into());
    }
    let mut b = (f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
    for p in pts {
        if !(p[0].is_finite() && p[1].is_finite()) {
            return Err("non-finite point".into());
        }
        b = (b.0.min(p[0]), b.1.min(p[1]), b.2.max(p[0]), b.3.max(p[1]));
    }
    let mut mx = 0.0f64;
    for p in pts {
        mx = mx.max(p[0].abs()).max(p[1].abs());
    }
    let eps = mx.max(1e-9) * 1e-13;
    let mut cdt = Cdt::new(b, eps);
    let scope = SCOPE.with(|s| s.get());
    let own = (STEPS.0 * pts.len() as u64).max(STEPS.1);
    let steps = scope.map_or(own, |s| s.min(own));
    if steps == 0 {
        return Err(GAVE_UP.into());
    }
    cdt.left.set(steps);
    // (where the steps are limited, exact signs count too, and the clock is looked at)
    let mut dear = predicates::exact_runs();
    let mut over = |cdt: &Cdt| {
        scope.is_some() && {
            let now = predicates::exact_runs();
            cdt.spend(1 + WALKED.with(|w| w.replace(0)) + DEAR.0 * (now - dear));
            dear = now;
            if ck_core::budget::time_ran_out() {
                cdt.left.set(0);
            }
            cdt.spent()
        }
    };
    let mut vmap = vec![0; pts.len()];
    // Big faces: insertion in boundary order makes every new point a hull extension of a long thin strip, so each
    // insertion flips O(n) edges around the far super-triangle corners (quadratic). Insert in a spatially coherent
    // randomised order (BRIO) instead; vertices are numbered in insertion order, `vmap` maps the caller's indices.
    let order = if pts.len() >= BRIO_MIN { brio_order(pts, b) } else { (0..pts.len()).collect() };
    for i in order {
        if over(&cdt) {
            break;
        }
        vmap[i] = cdt.insert_point(pts[i]);
    }
    for &(a, b) in segs {
        if over(&cdt) {
            break;
        }
        cdt.insert_segment(vmap[a], vmap[b]);
    }
    if let Some(s) = scope {
        SCOPE.with(|x| x.set(Some(s.saturating_sub(steps - cdt.left.get()))));
    }
    if cdt.spent() {
        return Err(GAVE_UP.into());
    }
    // (what refines the face later has limits of its own)
    cdt.left.set(u64::MAX);
    cdt.classify_parity();
    Ok(Triangulation { cdt, vmap })
}

#[cfg(test)]
mod layer_tests {
    use super::*;

    /// A closed outline of 55 points on a lattice of 0.1, each off by some 1e-11: many edges nearly lie on each other.
    const FOLDED: [Pt; 55] = [
        [0.10000000001470553, 0.10000000000509184],
        [0.20000000001339263, 0.5000000000038057],
        [0.5000000000168404, 4.72705085191383e-12],
        [0.10000000000153646, 0.400000000014133],
        [0.10000000002082765, 0.3000000000210879],
        [2.0123773799412706e-11, 0.5000000000078729],
        [0.30000000001186544, 0.10000000001948153],
        [0.500000000012425, 0.40000000000727226],
        [0.3000000000206438, 0.10000000000195772],
        [1.0104068290496038e-11, 0.3000000000054952],
        [0.30000000000753135, 0.30000000000557187],
        [2.2778145780611268e-11, 0.20000000001807353],
        [0.30000000000446203, 0.5000000000093583],
        [4.979328528224797e-12, 0.3000000000018874],
        [1.4347150253378875e-11, 0.5000000000032807],
        [0.3000000000034864, 0.10000000000772868],
        [0.40000000000056135, 0.30000000000026167],
        [0.5000000000175063, 0.30000000000204824],
        [0.3000000000125972, 1.2575299023378207e-11],
        [0.20000000000735801, 0.10000000000969142],
        [0.400000000018667, 0.3000000000036293],
        [0.10000000002191244, 0.30000000000203486],
        [0.20000000001929277, 0.20000000000002377],
        [0.20000000002093488, 0.10000000000943485],
        [0.5000000000216797, 0.5000000000206475],
        [0.5000000000085907, 0.30000000000902993],
        [0.40000000001571223, 0.20000000001228893],
        [0.20000000001302076, 0.30000000001397276],
        [0.20000000001872043, 0.20000000000155438],
        [0.20000000000867285, 0.2000000000080355],
        [2.1100703939615517e-11, 0.2000000000091366],
        [0.4000000000049168, 0.30000000001026567],
        [0.20000000001449597, 3.7631512476327045e-12],
        [0.3000000000094851, 0.10000000000801375],
        [2.2384327683244273e-11, 5.967606178471936e-12],
        [0.2000000000089983, 0.20000000001767598],
        [0.1000000000181315, 0.5000000000157838],
        [0.20000000001391244, 9.619582765408683e-12],
        [0.40000000000936425, 0.3000000000176918],
        [0.10000000002158607, 0.5000000000025774],
        [9.545358697574982e-12, 0.5000000000165008],
        [0.500000000016041, 0.2000000000158121],
        [2.2612760606560173e-11, 0.4000000000052651],
        [8.155796188756845e-13, 0.40000000001070757],
        [0.40000000000929703, 0.10000000002188705],
        [0.20000000000429344, 0.30000000000997024],
        [0.10000000000184361, 0.20000000001099438],
        [0.10000000000732236, 0.5000000000102659],
        [0.10000000001587413, 0.10000000000779226],
        [0.20000000001066584, 5.6103934102097035e-12],
        [0.5000000000045492, 0.400000000018681],
        [0.30000000002068244, 1.9835953195341884e-11],
        [0.20000000001117632, 0.30000000002081895],
        [9.129839747538018e-12, 0.5000000000048661],
        [0.4000000000005309, 0.4000000000149706],
    ];

    #[test]
    fn edges_that_nearly_lie_on_each_other_end_soon() {
        // (without leading the crossed edges through the crossing points: over 6,000 rounds, 3,000 points, 600,000 flips tried)
        let segs: Vec<(usize, usize)> = (0..FOLDED.len()).map(|i| (i, (i + 1) % FOLDED.len())).collect();
        let _s = StepScope::start(u64::MAX - 1);
        let t = triangulate(&FOLDED, &segs).unwrap();
        let used = u64::MAX - 1 - StepScope::left().unwrap();
        assert!(used < 100_000 && t.cdt.pts.len() < 1_000 && t.cdt.failed == 0, "{used} steps, {} points, {} failed", t.cdt.pts.len(), t.cdt.failed);
    }

    #[test]
    fn a_triangulation_gives_up_when_its_steps_are_used_up() {
        let segs: Vec<(usize, usize)> = (0..FOLDED.len()).map(|i| (i, (i + 1) % FOLDED.len())).collect();
        let all = triangulate(&FOLDED, &segs).unwrap().cdt.pts.len();
        {
            let _s = StepScope::start(1_500);
            assert!(triangulate(&FOLDED, &segs).err().as_deref() == Some(GAVE_UP) && StepScope::left() == Some(0));
        }
        assert!(StepScope::left().is_none() && triangulate(&FOLDED, &segs).unwrap().cdt.pts.len() == all);
    }

    /// A walk started anywhere gives the location the walk from the hint gives: on random points, on grid points and edge
    /// midpoints of a triangulated lattice (exactly on edges and vertices), from every kind of start triangle.
    #[test]
    fn locate_from_any_start_is_locate() {
        let mut seed = 0x2545_f491_4f6c_dd1du64;
        let mut rnd = || {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            (seed >> 11) as f64 / (1u64 << 53) as f64
        };
        let mut pts: Vec<Pt> = vec![];
        for i in 0..=8 {
            for j in 0..=8 {
                pts.push([i as f64 * 0.25, j as f64 * 0.125]);
            }
        }
        let segs: Vec<(usize, usize)> = vec![(0, 8), (8, 80), (80, 72), (72, 0)];
        let mut t = triangulate(&pts, &segs).unwrap();
        for _ in 0..60 {
            let p = [rnd() * 2.0, rnd()];
            let _ = t.cdt.insert_interior(p);
        }
        let mut probes: Vec<Pt> = (0..400).map(|_| [rnd() * 2.2 - 0.1, rnd() * 1.2 - 0.1]).collect();
        probes.extend(pts.iter().copied());
        for i in 0..8 {
            for j in 0..8 {
                let (x, y) = (i as f64 * 0.25, j as f64 * 0.125);
                probes.extend([[x + 0.125, y], [x, y + 0.0625], [x + 0.125, y + 0.0625]]);
            }
        }
        let n = t.cdt.tris.len() as u32;
        let mut checked = 0;
        for p in probes {
            let want = t.cdt.locate(p);
            for start in [0, 1, n / 3, n / 2, n - 1, n + 5, (rnd() * n as f64) as u32] {
                assert_eq!(t.cdt.locate_from(start, p), want, "p {p:?} start {start}");
                checked += 1;
            }
        }
        assert!(checked > 3000);
    }

    fn area(c: &Cdt) -> f64 {
        c.inside_tris()
            .iter()
            .map(|(_, v)| {
                let (a, b, d) = (c.pts[v[0] as usize], c.pts[v[1] as usize], c.pts[v[2] as usize]);
                0.5 * ((b[0] - a[0]) * (d[1] - a[1]) - (b[1] - a[1]) * (d[0] - a[0]))
            })
            .sum()
    }

    #[test]
    fn square_with_hole() {
        let pts = [[0.0, 0.0], [4.0, 0.0], [4.0, 4.0], [0.0, 4.0], [1.0, 1.0], [1.0, 3.0], [3.0, 3.0], [3.0, 1.0]];
        let segs = [(0, 1), (1, 2), (2, 3), (3, 0), (4, 5), (5, 6), (6, 7), (7, 4)];
        let t = triangulate(&pts, &segs).unwrap();
        let n = t.cdt.inside_tris().len();
        // n_pts + 2*holes - 2 = 8 + 2 - 2
        assert_eq!(n, 8);
        assert!((area(&t.cdt) - 12.0).abs() < 1e-12);
    }

    #[test]
    fn regular_polygon_fan_count() {
        let n = 35;
        let pts: Vec<Pt> = (0..n).map(|i| {
            let a = std::f64::consts::TAU * i as f64 / n as f64;
            [a.cos(), a.sin()]
        }).collect();
        let segs: Vec<(usize, usize)> = (0..n).map(|i| (i, (i + 1) % n)).collect();
        let t = triangulate(&pts, &segs).unwrap();
        assert_eq!(t.cdt.inside_tris().len(), n - 2);
    }

    #[test]
    fn steiner_inside() {
        let pts = [[0.0, 0.0], [4.0, 0.0], [4.0, 4.0], [0.0, 4.0]];
        let segs = [(0, 1), (1, 2), (2, 3), (3, 0)];
        let mut t = triangulate(&pts, &segs).unwrap();
        assert!(t.cdt.insert_interior([1.0, 1.5]).is_some());
        assert!(t.cdt.insert_interior([9.0, 1.5]).is_none());
        assert_eq!(t.cdt.inside_tris().len(), 4);
        assert!((area(&t.cdt) - 16.0).abs() < 1e-12);
    }
}
