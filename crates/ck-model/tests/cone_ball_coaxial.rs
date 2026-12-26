//! A pointed cone cut by a ball centred on its axis: the ball's caps above and below the waist where it bulges out of the
//! cone stay as dimples, so the cone falls in two. The volume is checked against a quadrature of the removed part that
//! shares nothing with the kernel: by Pappus, the slice at height h is a disc of radius min(cone, ball).
use ck_model::features::Brep;
use ck_model::regen::{self, RegenOpts};
use ck_model::Part;

const RC: f64 = 30.0;
const H: f64 = 40.0;

fn run(at: [f64; 3], hc: f64, rb: f64) -> (Vec<String>, f64, usize) {
    let [x, y, z] = at;
    let src = format!(
        r#"{{"format":"ck-part","version":1,"features":[
{{"type":"plane","mode":"frame","origin":[{x},{y},{z}],"xDir":[0,1,0],"yDir":[0,0,1],"id":"F1"}},
{{"type":"sketch","plane":{{"kind":"feature","id":"F1"}},"points":[{{"id":"p1","x":0,"y":0}},{{"id":"p2","x":{RC},"y":0}},{{"id":"p3","x":0,"y":{H}}},{{"id":"a1","x":0,"y":0,"fixed":true}},{{"id":"a2","x":0,"y":{H}}}],"entities":[{{"id":"e1","type":"line","p1":"p1","p2":"p2"}},{{"id":"e2","type":"line","p1":"p2","p2":"p3"}},{{"id":"e3","type":"line","p1":"p3","p2":"p1"}},{{"id":"ax","type":"line","p1":"a1","p2":"a2","construction":true}}],"constraints":[],"id":"F2"}},
{{"op":"newBody","body":"A","type":"revolve","sketch":"F2","axis":"ax","end":"blind","angle":360,"id":"F3"}},
{{"op":"cut","target":[{{"body":"A"}}],"type":"sphere","center":[{x},{y},{}],"radius":{rb},"id":"F4"}}]}}"#,
        z + hc
    );
    let part = Part::from_json(&ck_json::parse(&src).unwrap()).unwrap();
    let mut ex = Brep::new();
    let r = regen::regen(&part, &RegenOpts::default(), &mut ex);
    let errs = r.errors.iter().map(|e| e.error.describe()).collect();
    let b = ex.body.as_ref().unwrap();
    assert!(ck_check::validate(b, 1e-6).is_empty(), "ball at {hc} r {rb}: invalid body");
    (errs, ck_topo::mass::mass_props(b).volume, b.num_lumps())
}

/// Gauss-Legendre (8 points) on `[a, b]` split into `n` equal panels: the integrand is smooth between the cuts.
fn gauss(f: &dyn Fn(f64) -> f64, a: f64, b: f64, n: usize) -> f64 {
    const X: [f64; 4] = [0.1834346424956498, 0.525_532_409_916_329, 0.7966664774136267, 0.9602898564975363];
    const W: [f64; 4] = [0.362_683_783_378_362, 0.3137066458778873, 0.2223810344533745, 0.1012285362903763];
    let h = (b - a) / n as f64;
    let mut s = 0.0;
    for i in 0..n {
        let m = a + h * (i as f64 + 0.5);
        for k in 0..4 {
            s += W[k] * (f(m - 0.5 * h * X[k]) + f(m + 0.5 * h * X[k]));
        }
    }
    0.5 * h * s
}

/// Volume of the cone (base radius RC at 0, apex at H) inside the ball of radius rb centred on the axis at hc. Between
/// the cuts (where the cone's radius equals the ball's, and the ball's ends) the slice area is a polynomial in h
/// (either π (RC (1 - h/H))² or π (rb² - (h - hc)²)), so Gauss is exact to rounding.
fn removed(hc: f64, rb: f64) -> f64 {
    let pi = std::f64::consts::PI;
    let cone = |h: f64| RC * (1.0 - h / H);
    let f = |h: f64| {
        let q = rb * rb - (h - hc) * (h - hc);
        if !(0.0..=H).contains(&h) || q <= 0.0 {
            return 0.0;
        }
        pi * (cone(h) * cone(h)).min(q)
    };
    // (RC - k h)² = rb² - (h - hc)², k = RC / H
    let k = RC / H;
    let (qa, qb, qc) = (k * k + 1.0, -2.0 * RC * k - 2.0 * hc, RC * RC + hc * hc - rb * rb);
    let disc = qb * qb - 4.0 * qa * qc;
    let mut cuts = vec![(hc - rb).max(0.0), (hc + rb).min(H)];
    if disc > 0.0 {
        for sg in [-1.0, 1.0] {
            let h = (-qb + sg * disc.sqrt()) / (2.0 * qa);
            if h > cuts[0] && h < cuts[1] {
                cuts.push(h);
            }
        }
    }
    cuts.sort_by(|a, b| a.total_cmp(b));
    cuts.windows(2).map(|w| gauss(&f, w[0], w[1], 16)).sum()
}

#[test]
fn ball_on_the_cone_axis_cut() {
    let cone = std::f64::consts::PI * RC * RC * H / 3.0;
    for at in [[0.0, 0.0, 0.0], [100000.0, -200000.0, 50000.0]] {
        // the corpus pair (two pieces) and a smaller ball higher up (the tip above it, the base below)
        for (hc, rb, lumps) in [(20.0, 16.0, 2), (28.0, 10.0, 2)] {
            let (errs, v, n) = run(at, hc, rb);
            assert!(errs.is_empty(), "ball at {hc} r {rb}: {errs:?}");
            assert_eq!(n, lumps, "ball at {hc} r {rb}");
            let want = cone - removed(hc, rb);
            assert!((v - want).abs() < 1e-9 * cone, "ball at {hc} r {rb} at {at:?}: {v} want {want} ({:e})", v - want);
        }
    }
}
