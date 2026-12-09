// Adapted from springrep v2.2.1 (04ec834), src/loft/developable.rs.
// Copyright (c) 2026 Springcraft, Inc. MIT OR Apache-2.0 (used here under MIT).
// Changes: types mapped onto ck-geom / ck-ops loft stations (Geom3 pieces, Chain, Stations), errors mapped to LoftError,
// the result is a pair of matched chains (a piece collapsed to a point where one section holds a corner) that the
// ordinary loft face construction turns into faces; tolerances kept at the source's values.

//! The developable loft between two convex sections on parallel planes: every ruling joins a point
//! of one section to the point of the other where the tangent runs the same way. The plane through
//! the ruling and those two parallel tangents touches the side along the whole ruling, so the side
//! is developable, and the solid is the convex hull of the two sections.
//!
//! Each section's outline, taken by the direction of its tangent, sweeps once round the circle: a
//! straight edge holds one direction, a curved edge a range, and a corner the range between the
//! edges it joins. The two outlines are cut at every direction where either has a corner or the
//! end of an edge; a straight edge is paired with what the other holds at its direction, and each
//! range between cuts with what the other holds over it. So an edge is paired with an edge (a
//! trapezoid, or a ruled patch between curves), and a corner with an edge (a triangle, or a cone
//! over a curve with its apex at the corner).

use super::stations::{Chain, Geom3, Piece, Stations};
use super::LoftError;
use ck_geom::Vec3;
use std::f64::consts::{PI, TAU};

/// Tangent directions closer than this are one direction.
const SAME_DIRECTION: f64 = 1e-9;
/// Samples along an edge where its tangent's direction is read.
const SAMPLES: usize = 64;

fn refuse(detail: &str, hint: &str) -> LoftError {
    LoftError::failed(detail, hint)
}

fn not_convex() -> LoftError {
    refuse("a developable loft needs convex sections", "draw both sections as convex outlines (no dent, no hole), or use the ordinary loft")
}

/// What an outline holds over a stretch of tangent directions.
enum Hold {
    /// Piece `i`, curved: its direction turns through `turn` (cumulative, at `SAMPLES + 1` points).
    Curve { i: usize, turn: Vec<f64> },
    /// Piece `i`, straight (or turning by no more than `SAME_DIRECTION`).
    Straight { i: usize },
    /// The corner at `p`.
    Corner { p: Vec3 },
}

struct Stretch {
    a0: f64,
    a1: f64,
    hold: Hold,
}

/// An outline taken by its tangent's direction.
struct Gauss {
    stretches: Vec<Stretch>,
    /// The direction the first edge starts in, from `x` about the section normal.
    base: f64,
    x: Vec3,
    y: Vec3,
}

/// What an outline holds at a direction: a part of an edge, or a point.
enum Held {
    Part(Geom3),
    Point(Vec3),
}

fn direction(d: Vec3, x: Vec3, y: Vec3) -> f64 {
    d.dot(y).atan2(d.dot(x))
}

/// `a` brought into `(-pi, pi]`.
fn wrapped(a: f64) -> f64 {
    PI - (PI - a).rem_euclid(TAU)
}

fn angle_close(a: f64, b: f64) -> bool {
    let d = (a - b).rem_euclid(TAU);
    d.min(TAU - d) <= SAME_DIRECTION
}

/// The unit tangent along the travel direction of `g` at `s`.
fn tangent(g: &Geom3, s: f64) -> Vec3 {
    let c = g.to_nurbs();
    let d = c.derivs(s, 1).get(1).copied().unwrap_or(Vec3::new(0.0, 0.0, 0.0));
    d.try_normalize().unwrap_or(d)
}

impl Gauss {
    fn of(pieces: &[Geom3], x: Vec3, y: Vec3) -> Result<Gauss, LoftError> {
        let dir = |g: &Geom3, s: f64| direction(tangent(g, s), x, y);
        let base = dir(&pieces[0], 0.0);
        let mut at = 0.0;
        let mut stretches = Vec::new();
        let k = pieces.len();
        for (i, g) in pieces.iter().enumerate() {
            let a = (dir(g, 0.0) - base - at).rem_euclid(TAU);
            // A corner turns forward by under a half turn; a direction just behind the last is the same one read across the cut.
            let a = if a > TAU - SAME_DIRECTION { 0.0 } else { a };
            if a >= PI {
                return Err(not_convex());
            }
            if a > SAME_DIRECTION {
                stretches.push(Stretch { a0: at, a1: at + a, hold: Hold::Corner { p: g.at(0.0) } });
                at += a;
            }
            let start = at;
            let mut turn = Vec::with_capacity(SAMPLES + 1);
            turn.push(0.0);
            let mut prev = 0.0;
            let mut last = dir(g, 0.0);
            for m in 1..=SAMPLES {
                let d = dir(g, m as f64 / SAMPLES as f64);
                let step = wrapped(d - last);
                last = d;
                let t = prev + step;
                if t + SAME_DIRECTION < prev {
                    return Err(not_convex());
                }
                prev = t.max(prev);
                turn.push(prev);
            }
            if prev <= SAME_DIRECTION {
                stretches.push(Stretch { a0: start, a1: start, hold: Hold::Straight { i } });
            } else {
                at += prev;
                stretches.push(Stretch { a0: start, a1: at, hold: Hold::Curve { i, turn } });
            }
            if i + 1 == k {
                let a = (base + TAU - (base + at)).rem_euclid(TAU);
                let close = if a > TAU - SAME_DIRECTION { 0.0 } else { a };
                if close >= PI || (at + close - TAU).abs() > 1e-6 {
                    return Err(not_convex());
                }
                if close > SAME_DIRECTION {
                    stretches.push(Stretch { a0: at, a1: at + close, hold: Hold::Corner { p: pieces[0].at(0.0) } });
                }
            }
        }
        Ok(Gauss { stretches, base, x, y })
    }

    /// `a`, a direction from `x`, counted on from the first edge's start.
    fn local(&self, a: f64) -> f64 {
        let t = (a - self.base).rem_euclid(TAU);
        if t > TAU - SAME_DIRECTION {
            0.0
        } else {
            t
        }
    }

    /// Every direction, from `x`, where a stretch starts or ends.
    fn cuts(&self) -> Vec<f64> {
        self.stretches.iter().flat_map(|s| [s.a0, s.a1]).map(|a| a + self.base).collect()
    }

    fn straight_at(&self, a: f64) -> Option<usize> {
        let t = self.local(a);
        self.stretches.iter().find_map(|s| match s.hold {
            Hold::Straight { i } if angle_close(s.a0, t) => Some(i),
            _ => None,
        })
    }

    /// The parameter (in [0, 1] of the piece) where its direction has turned `dt` from its start, between the samples of `turn`
    /// that bracket it.
    fn curve_param(&self, g: &Geom3, turn: &[f64], dt: f64) -> f64 {
        let m = turn.partition_point(|&v| v < dt).clamp(1, SAMPLES);
        let (mut lo, mut hi) = ((m - 1) as f64 / SAMPLES as f64, m as f64 / SAMPLES as f64);
        let from = direction(tangent(g, lo), self.x, self.y);
        let base = turn[m - 1];
        for _ in 0..80 {
            let mid = 0.5 * (lo + hi);
            let got = base + wrapped(direction(tangent(g, mid), self.x, self.y) - from);
            if got < dt {
                lo = mid
            } else {
                hi = mid
            }
        }
        0.5 * (lo + hi)
    }

    /// What the outline holds over `a0` to `a1` (`a0 < a1`), or at `a0` when they are equal.
    fn held(&self, pieces: &[Geom3], a0: f64, a1: f64) -> Result<Held, LoftError> {
        let width = a1 - a0;
        let (t0, mid) = (self.local(a0), self.local(a0 + 0.5 * width));
        let found = self.stretches.iter().filter(|s| s.a1 - s.a0 > SAME_DIRECTION).find(|s| {
            let t = if width > 0.0 { mid } else { t0 };
            s.a0 - SAME_DIRECTION <= t && t <= s.a1 + SAME_DIRECTION
        });
        match found.map(|s| (s, &s.hold)) {
            Some((s, Hold::Curve { i, turn })) => {
                let g = &pieces[*i];
                let from = if width > 0.0 { mid - 0.5 * width - s.a0 } else { t0 - s.a0 };
                let from = from.max(0.0);
                let s0 = self.curve_param(g, turn, from);
                if width <= 0.0 {
                    return Ok(Held::Point(g.at(s0)));
                }
                let s1 = self.curve_param(g, turn, from + width);
                let (s0, s1) = (
                    if from <= SAME_DIRECTION { 0.0 } else { s0 },
                    if from + width >= s.a1 - s.a0 - SAME_DIRECTION { 1.0 } else { s1 },
                );
                Ok(Held::Part(g.sub(s0, s1)))
            }
            Some((_, Hold::Corner { p })) => Ok(Held::Point(*p)),
            Some((_, Hold::Straight { .. })) | None => {
                // Between stretches that meet with no corner: the point they share.
                let Some(s) = self.stretches.iter().find(|s| angle_close(s.a1, t0) || angle_close(s.a0, t0)) else {
                    return Err(refuse("the developable pairing lost a direction", "the sections may not be convex: redraw them"));
                };
                let p = match &s.hold {
                    Hold::Curve { i, .. } | Hold::Straight { i } => {
                        let at_end = angle_close(s.a1, t0) && s.a1 > s.a0;
                        pieces[*i].at(if at_end { 1.0 } else { 0.0 })
                    }
                    Hold::Corner { p } => *p,
                };
                Ok(Held::Point(p))
            }
        }
    }
}

/// The two sections brought to matched pieces for a developable loft, or the reason there is none. The sections must be
/// closed, convex, in parallel planes; a piece is collapsed to a point where its section holds a corner.
pub fn stations(chains: Vec<Chain>) -> Result<Stations, LoftError> {
    if chains.len() != 2 {
        return Err(refuse("a developable loft joins exactly two sections", "use two sections, or the ordinary loft for more"));
    }
    if chains.iter().any(|c| !c.closed || c.pieces.is_empty() || c.is_point()) {
        return Err(refuse("a developable loft joins two closed outlines", "use two closed convex sections (not a point)"));
    }
    let mut chains = chains;
    let (Some(n0), Some(n1)) = (chains[0].normal().try_normalize(), chains[1].normal().try_normalize()) else {
        return Err(refuse("a section has no area", "redraw the section"));
    };
    if n0.cross(n1).len() > 1e-9 {
        return Err(refuse("a developable loft's sections lie on parallel planes", "put both sections on parallel planes, or use the ordinary loft"));
    }
    // both outlines run the same way about the common normal
    if n1.dot(n0) < 0.0 {
        chains[1] = chains[1].reversed();
    }
    let x = n0.any_perp().try_normalize().ok_or_else(|| refuse("a section has no area", "redraw the section"))?;
    let y = n0.cross(x);
    let gs: Vec<Vec<Geom3>> = chains.iter().map(|c| c.pieces.iter().map(|p| p.g.clone()).collect()).collect();
    let gauss: Vec<Gauss> = gs.iter().map(|g| Gauss::of(g, x, y)).collect::<Result<_, _>>()?;
    let base = gauss[0].base;
    let mut cuts: Vec<f64> = gauss
        .iter()
        .flat_map(Gauss::cuts)
        .map(|a| (a - base).rem_euclid(TAU))
        .map(|a| if a > TAU - SAME_DIRECTION { 0.0 } else { a })
        .collect();
    cuts.sort_by(f64::total_cmp);
    cuts.dedup_by(|a, b| *a - *b <= SAME_DIRECTION);
    let m = cuts.len();
    // rows: (piece of section 0, piece of section 1, origin piece index in section 0 / 1)
    let mut rows: Vec<[Held; 2]> = vec![];
    let mut push = |row: [Held; 2]| {
        if matches!(row[0], Held::Point(_)) && matches!(row[1], Held::Point(_)) {
            return;
        }
        rows.push(row);
    };
    for c in 0..m {
        let a0 = base + cuts[c];
        let a1 = base + if c + 1 < m { cuts[c + 1] } else { cuts[0] + TAU };
        let straight: Vec<Option<usize>> = gauss.iter().map(|g| g.straight_at(a0)).collect();
        if straight.iter().any(Option::is_some) {
            let mut row = vec![];
            for r in 0..2 {
                row.push(match straight[r] {
                    Some(i) => Held::Part(gs[r][i].clone()),
                    None => gauss[r].held(&gs[r], a0, a0)?,
                });
            }
            let b = row.pop().unwrap();
            let a = row.pop().unwrap();
            push([a, b]);
        }
        if a1 - a0 > SAME_DIRECTION {
            let a = gauss[0].held(&gs[0], a0, a1)?;
            let b = gauss[1].held(&gs[1], a0, a1)?;
            push([a, b]);
        }
    }
    if rows.len() < 3 {
        return Err(refuse("the sections have too few sides for a developable loft", "use sections with at least three sides or a curved outline"));
    }
    // names: after the first section's own piece; a corner row takes the piece before it
    let tags0: Vec<String> = chains[0].pieces.iter().map(|p| p.tag.clone()).collect();
    let tag_of = |g: &Geom3| -> usize {
        // the first section piece that holds the row's start (its midpoint nearest on the piece's own outline)
        let q = g.at(0.5);
        (0..gs[0].len())
            .min_by(|&a, &b| {
                let da = (0..=8).map(|k| gs[0][a].at(k as f64 / 8.0).dist(q)).fold(f64::INFINITY, f64::min);
                let db = (0..=8).map(|k| gs[0][b].at(k as f64 / 8.0).dist(q)).fold(f64::INFINITY, f64::min);
                da.total_cmp(&db)
            })
            .unwrap_or(0)
    };
    let mut tags: Vec<String> = vec![];
    let mut chain0: Vec<Piece> = vec![];
    let mut chain1: Vec<Piece> = vec![];
    for row in &rows {
        let (g0, g1) = match row {
            [Held::Part(a), Held::Part(b)] => (a.clone(), b.clone()),
            [Held::Point(p), Held::Part(b)] => (b.collapsed(*p), b.clone()),
            [Held::Part(a), Held::Point(p)] => (a.clone(), a.collapsed(*p)),
            _ => unreachable!(),
        };
        let tag = match row {
            [Held::Part(a), _] => tags0[tag_of(a)].clone(),
            _ => tags.last().cloned().unwrap_or_else(|| tags0[0].clone()),
        };
        tags.push(tag.clone());
        chain0.push(Piece { tag: tag.clone(), g: g0 });
        chain1.push(Piece { tag, g: g1 });
    }
    let (c0, c1) = (Chain { closed: true, pieces: chain0 }, Chain { closed: true, pieces: chain1 });
    let ts = vec![0.0, c0.centroid().dist(c1.centroid())];
    Ok(Stations { closed: true, tags, chains: vec![c0, c1], ts, dense: vec![] })
}
