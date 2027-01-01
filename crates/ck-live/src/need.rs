//! Which samples to build next.

use crate::canon;
use crate::change::Change;
use crate::path::{Path, SampleInfo};
use crate::turned::Back;

impl Path {
    /// The next change of structure from the sample at `from` on the way to `end`, computed from how its body goes.
    fn change_from(&mut self, from: f64, end: f64) -> Option<Change> {
        let g = self.samples().iter().find(|x| x.s == from)?.group;
        let g = &self.groups[g];
        let i = g.cols.iter().position(|c| c.s == from)?;
        let j = if end > from { i.checked_sub(1).unwrap_or(i + 1) } else if i + 1 < g.cols.len() { i + 1 } else { i.wrapping_sub(1) };
        let key = canon::hash(&[g.epoch as f64, from, g.cols.get(j)?.s, end].iter().flat_map(|x| x.to_bits().to_le_bytes()).collect::<Vec<_>>());
        if let Some(x) = self.changes.iter().find(|x| x.0 == key) {
            return x.1;
        }
        let c = g.next_change(i, end);
        if self.changes.len() >= 64 {
            self.changes.remove(0);
        }
        self.changes.push((key, c));
        c
    }

    /// The next change of structure on either side of `s` within `lo..hi`, as far as the samples tell: below, above.
    pub fn next_changes(&mut self, lo: f64, hi: f64, s: f64) -> [Option<Change>; 2] {
        let mut out = self.ends_change(lo, hi, s);
        // (nearer ones hide between two samples of the structure itself; told to a ten thousandth of the way)
        for x in self.samples().iter().filter_map(|x| self.runs_back(x.s)).collect::<Vec<_>>() {
            for (at, rate) in [(x.from, x.rates.0), (x.to, x.rates.1)] {
                let side = &mut out[(at > s) as usize];
                if side.map_or(true, |c| (at - s).abs() < (c.at - s).abs()) {
                    *side = Some(Change { at, kind: "edge", rate: rate.min(200.0 / (hi - lo).abs().max(1e-9)) });
                }
            }
        }
        out
    }

    /// The stretch behind the sample at `s` in which something runs backwards though the next sample has the same structure.
    fn runs_back(&self, s: f64) -> Option<Back> {
        let g = &self.groups[self.samples.iter().find(|x| x.s == s)?.group];
        let i = g.cols.iter().position(|c| c.s == s).filter(|i| i + 1 < g.cols.len())?;
        // (a sample in there says it better)
        let next = g.cols[i + 1].s;
        g.looked_at(i)?.back.filter(|_| !self.samples.iter().any(|x| s < x.s && x.s < next))
    }

    fn ends_change(&mut self, lo: f64, hi: f64, s: f64) -> [Option<Change>; 2] {
        let sm = self.samples();
        let Some(k) = (0..sm.len()).min_by(|&i, &j| (sm[i].s - s).abs().total_cmp(&(sm[j].s - s).abs())) else { return [None; 2] };
        let (mut a, mut b) = (k, k);
        while a > 0 && sm[a - 1].group == sm[k].group {
            a -= 1;
        }
        while b + 1 < sm.len() && sm[b + 1].group == sm[k].group {
            b += 1;
        }
        let ends = (if a > 0 { sm[a - 1].s } else { lo.min(hi) }, sm.get(b + 1).map_or(lo.max(hi), |x| x.s));
        [self.change_from(sm[a].s, ends.0), self.change_from(sm[b].s, ends.1)]
    }

    /// Values of `s` in `lo..hi` worth building next, best first: the end points of what is known around `s`, a third
    /// sample to prove a straight line, and the inside of a structure change.
    pub fn need(&mut self, lo: f64, hi: f64, s: f64) -> Vec<f64> {
        self.need_within(lo, hi, s, &|| false).0
    }

    /// [`Path::need`] until it is `late`: then false, and some gaps were not looked at. What was found is kept, so asking again
    /// gets further.
    pub fn need_within(&mut self, lo: f64, hi: f64, s: f64, late: &dyn Fn() -> bool) -> (Vec<f64>, bool) {
        let mut done = true;
        let mut out: Vec<f64> = vec![];
        let have: Vec<f64> = self.samples().iter().map(|x| x.s).collect();
        let span = (hi - lo).abs().max(1e-9);
        let mut push = |x: f64, out: &mut Vec<f64>| {
            let x = x.clamp(lo.min(hi), lo.max(hi));
            if have.iter().chain(out.iter()).all(|h| (h - x).abs() > 1e-6 * span) {
                out.push(x);
            }
        };
        // (off the middle: with both ends it tells a curve from a straight line, the middle itself does not)
        push(lo + 0.4 * (hi - lo), &mut out);
        push(s, &mut out);
        push(lo, &mut out);
        push(hi, &mut out);
        // around every gap (the nearest ones): a change of structure is halved, a run that is not proven gets one more sample
        let sm = self.samples();
        let mut near: Vec<&[SampleInfo]> = sm.windows(2).filter(|w| w[1].s - w[0].s > 1e-4 * span).collect();
        let off = |w: &&[SampleInfo]| (w[0].s - s).max(s - w[1].s).max(0.0);
        near.sort_by(|a, b| off(a).total_cmp(&off(b)));
        let mut gaps: Vec<(f64, f64)> = vec![];
        for (k, w) in near.into_iter().take(8).enumerate() {
            if k > 0 && late() {
                done = false;
                break;
            }
            let (a, b) = (w[0].s, w[1].s);
            if w[0].group != w[1].group {
                // just before and just after the place where things meet, seen from either side; else the middle
                let gap = b - a;
                let mut told = false;
                for c in [self.change_from(a, b), self.change_from(b, a)].into_iter().flatten() {
                    let d = c.margin(span);
                    // (both sides of it are there already, or it is over a sample)
                    told |= gap <= 2.5 * d;
                    for x in [c.at - d, c.at + d] {
                        if x > a + 0.5 * d && x < b - 0.5 * d {
                            told = true;
                            gaps.push(((x - s).abs() - gap, x));
                        }
                    }
                }
                if !told {
                    let x = 0.5 * (a + b);
                    gaps.push(((x - s).abs() - gap, x));
                }
            } else {
                // (a third one in the middle of two would lie evenly, and prove nothing)
                let mid = a + (b - a) * if self.groups[w[0].group].cols.len() == 2 { 0.4 } else { 0.5 };
                let proves = self.would_prove(mid);
                if let Some(x) = self.runs_back(a) {
                    // (between two samples that look alike the structure is another one)
                    let x = 0.5 * (x.from + x.to);
                    gaps.push(((x - s).abs() - (b - a), x));
                } else if !proves {
                    gaps.push(((mid - s).abs() - (b - a), mid));
                }
            }
        }
        // where the structure will change, before any sample shows it
        if !sm.is_empty() && !(done && late()) {
            for c in self.next_changes(lo, hi, s).into_iter().flatten() {
                let d = c.margin(span);
                for x in [c.at - d, c.at + d] {
                    if sm.first().map_or(true, |f| x < f.s) || sm.last().map_or(true, |l| x > l.s) {
                        gaps.push(((x - s).abs() - d, x));
                    }
                }
            }
        }
        gaps.sort_by(|x, y| x.0.total_cmp(&y.0));
        for (_, x) in gaps {
            push(x, &mut out);
        }
        (out, done)
    }
}
