//! A rational B-spline surface as a chart: its points and derivatives, the
//! parameters of a point on it, and how fine it needs to be cut.

use super::{
    add, dot, extent, lerp, mul, norm, slack, step, sub, Raw, Unfilled, AT_APEX, INNER, INNER_SAG,
    LINE_STEP, MOST, MOST_DEGREE, OFF, P3, STEP, TURN,
};
use std::collections::HashMap;
use step_io::scene::NurbsSurface;

/// The ends of a direction this close are one line, and a side no longer than this is
/// a point: by the size of the face or of the surface, whichever is smaller.
const JOINED: f64 = 1e-4;
/// Newton's result is taken when it is this close, by the face's size; else the
/// whole surface is searched.
const NEAR: f64 = 1e-4;
/// The most places a point is searched from before it is given up.
const APART: usize = 20;
/// How far from a crease its two sides are cut, by the length across it.
const BESIDE: f64 = 1e-4;
/// Two boundary points this much further apart on the surface than in space, by the
/// face's size, lie on two sheets of it.
const LEAP: f64 = 1e-2;
/// How far the chart's straight line between two boundary points may stray from
/// the boundary, by the points' distance.
const BENT: f64 = 1e-2;

/// A surface's point and its derivatives by the two parameters.
#[derive(Clone, Copy)]
struct Jet {
    p: P3,
    d: [P3; 2],
    /// Second ones: uu, uv, vv.
    dd: [P3; 3],
}

struct Net {
    degree: [usize; 2],
    count: [usize; 2],
    knots: [Vec<f64>; 2],
    /// One over the length from each knot to the first, second, ... after it, in turn.
    per: [Vec<f64>; 2],
    /// The control points times their weights, and the weights; v runs fastest.
    points: Vec<[f64; 4]>,
    /// How far out along its normal the surface itself lies.
    out: f64,
}

impl Net {
    fn new(s: &NurbsSurface, out: f64) -> Option<Net> {
        let degree = [s.degree_u, s.degree_v];
        let count = [s.control_points.len(), s.control_points.first()?.len()];
        let even = s.control_points.iter().all(|r| r.len() == count[1])
            && s.weights.len() == count[0]
            && s.weights.iter().all(|r| r.len() == count[1]);
        if !even || !out.is_finite() {
            return None;
        }
        let knots = [s.knots_u.clone(), s.knots_v.clone()];
        for k in 0..2 {
            let (p, n, t) = (degree[k], count[k], &knots[k]);
            let sound = (1..=MOST_DEGREE).contains(&p)
                && n > p
                && t.len() == n + p + 1
                && t.iter().all(|t| t.is_finite())
                && t.windows(2).all(|w| w[0] <= w[1])
                && t[p] < t[n]
                && (t[n] - t[p]).is_finite();
            if !sound {
                return None;
            }
        }
        let per = [0, 1].map(|k| {
            let t = &knots[k];
            let mut out = vec![0.0; degree[k] * t.len()];
            for deg in 1..=degree[k] {
                for i in 0..t.len() - deg {
                    if t[i + deg] > t[i] {
                        out[(deg - 1) * t.len() + i] = 1.0 / (t[i + deg] - t[i]);
                    }
                }
            }
            out
        });
        let rows = s.control_points.iter().zip(&s.weights);
        let points: Vec<[f64; 4]> = rows
            .flat_map(|(row, weights)| row.iter().zip(weights))
            .map(|(c, w)| [c[0] * w, c[1] * w, c[2] * w, *w])
            .collect();
        let sound = points
            .iter()
            .all(|c| c[3] > 0.0 && c.iter().all(|x| x.is_finite()));
        sound.then_some(Net {
            degree,
            count,
            knots,
            per,
            points,
            out,
        })
    }

    fn range(&self, k: usize) -> [f64; 2] {
        [self.knots[k][self.degree[k]], self.knots[k][self.count[k]]]
    }

    /// The knots within the range, each once, and whether the surface may bend
    /// sharply there: a closed direction's ends are one more place where it may.
    fn breaks(&self, k: usize, closed: bool) -> Vec<(f64, bool)> {
        let mut out: Vec<(f64, usize)> = Vec::new();
        for t in &self.knots[k][self.degree[k]..=self.count[k]] {
            match out.last_mut() {
                Some(last) if last.0 == *t => last.1 += 1,
                _ => out.push((*t, 1)),
            }
        }
        let n = out.len();
        let sharp = |i: usize, times: usize| {
            let end = i == 0 || i + 1 == n;
            end && closed || !end && times >= self.degree[k]
        };
        out.into_iter()
            .enumerate()
            .map(|(i, (t, times))| (t, sharp(i, times)))
            .collect()
    }

    /// The span that holds `t`: the last one of positive length starting there.
    fn span(&self, k: usize, t: f64) -> usize {
        let (p, n, knots) = (self.degree[k], self.count[k], &self.knots[k]);
        let at = p + knots[p..=n].partition_point(|x| *x <= t);
        let mut j = at.saturating_sub(1).clamp(p, n - 1);
        while j > p && knots[j + 1] <= knots[j] {
            j -= 1;
        }
        // Before the first span, or no number at all.
        while j + 1 < n && knots[j + 1] <= knots[j] {
            j += 1;
        }
        j
    }

    /// The basis functions of one span, and their first and, if `bent`, second
    /// derivatives; there is room for degree `N - 2`. This and `sums` take most of the
    /// time, so they are plain loops.
    fn basis<const N: usize>(&self, k: usize, j: usize, t: f64, bent: bool) -> [[f64; N]; 3] {
        let (p, knots) = (self.degree[k], &self.knots[k]);
        // One degree up: each value goes in parts to its two successors.
        let mut values = [0.0; N];
        values[0] = 1.0;
        let mut out = [[0.0; N]; 3];
        for deg in 1..=p {
            let first = j + 1 - deg;
            let per = &self.per[k][(deg - 1) * knots.len() + first..][..deg];
            let (lows, highs) = (&knots[first..][..deg], &knots[j + 1..][..deg]);
            // What a slope takes from one value it gives to the next.
            let slope = |from: &[f64; N]| {
                let mut to = [0.0; N];
                let mut last = 0.0;
                for i in 0..deg {
                    let f = from[i] * per[i] * deg as f64;
                    to[i] = last - f;
                    last = f;
                }
                to[deg] = last;
                to
            };
            if deg == p {
                out[1] = slope(&values);
                if bent && p > 1 {
                    out[2] = slope(&out[2]);
                }
            } else if bent && deg + 1 == p {
                out[2] = slope(&values);
            }
            let mut last = 0.0;
            for i in 0..deg {
                let f = values[i] * per[i];
                values[i] = last + f * (highs[i] - t);
                last = f * (t - lows[i]);
            }
            values[deg] = last;
        }
        out[0] = values;
        out
    }

    /// The point and the first derivatives.
    fn flat(&self, t: [f64; 2]) -> Jet {
        if self.out == 0.0 {
            return self.basis_at(t, false);
        }
        let mut at = self.basis_at(t, true);
        (at.p, at.d) = self.moved(t, &at);
        at
    }

    /// The same with the second ones.
    fn at(&self, t: [f64; 2]) -> Jet {
        let mut at = self.basis_at(t, true);
        if self.out != 0.0 {
            (at.p, at.d) = self.moved(t, &at);
            // The second derivatives would take the third ones of the basis.
            let by = |k: usize| {
                let [lo, hi] = self.range(k);
                // No less than the parameter's own last digits.
                let eps = (1e-5 * (hi - lo)).max(4.0 * f64::EPSILON * t[k].abs());
                let mut s = [t, t];
                s[0][k] = (t[k] - eps).max(lo);
                s[1][k] = (t[k] + eps).min(hi);
                let [from, to] = s.map(|s| self.moved(s, &self.basis_at(s, true)).1);
                [0, 1].map(|i| mul(sub(to[i], from[i]), 1.0 / (s[1][k] - s[0][k])))
            };
            let ([uu, uv], [_, vv]) = (by(0), by(1));
            at.dd = [uu, uv, vv];
        }
        at
    }

    /// The point `out` from the basis and the tangents there.
    fn moved(&self, t: [f64; 2], at: &Jet) -> (P3, [P3; 2]) {
        let mut n = super::cross(at.d[0], at.d[1]);
        let mut beside;
        let mut near = at;
        // Where the basis closes in a point it has no normal: beside it, it has. No
        // further off than needed, or the point would be another from each side; but far
        // from the origin tangents this short are nothing but rounding.
        let noise = [0, 1].map(|k| {
            let [lo, hi] = self.range(k);
            let spans = (self.count[k] - self.degree[k]) as f64;
            f64::EPSILON * norm(at.p) * self.degree[k] as f64 * spans / (hi - lo)
        });
        for by in [1e-6, 1e-5, 1e-4, 1e-3] {
            let long = near.d.map(norm);
            let clear = norm(n) > 1e-6 * long[0].max(long[1]).powi(2);
            if clear && (0..2).all(|k| long[k] > 1e3 * noise[k]) {
                break;
            }
            let mid = |k: usize| 0.5 * (self.range(k)[0] + self.range(k)[1]);
            beside = self.basis_at([0, 1].map(|k| t[k] + by * (mid(k) - t[k])), true);
            n = super::cross(beside.d[0], beside.d[1]);
            near = &beside;
        }
        let long = norm(n);
        if long.is_nan() || long <= 0.0 {
            return (at.p, at.d);
        }
        let unit = mul(n, 1.0 / long);
        let by = |s: P3, t: P3| {
            let d = add(super::cross(s, near.d[1]), super::cross(near.d[0], t));
            mul(sub(d, mul(unit, dot(unit, d))), self.out / long)
        };
        let [uu, uv, vv] = near.dd;
        (
            add(at.p, mul(unit, self.out)),
            [add(at.d[0], by(uu, uv)), add(at.d[1], by(uv, vv))],
        )
    }

    fn basis_at(&self, t: [f64; 2], bent: bool) -> Jet {
        // Nearly every surface has a low degree, which takes a fraction of the time.
        let sum = match self.degree[0].max(self.degree[1]) {
            0..=3 => self.sums::<5>(t, bent),
            4..=25 => self.sums::<27>(t, bent),
            _ => self.sums::<{ MOST_DEGREE + 2 }>(t, bent),
        };
        // The quotient rule.
        let w = 1.0 / sum[0][3];
        let xyz = |i: usize| [sum[i][0], sum[i][1], sum[i][2]];
        let less = |s: P3, v: P3, f: f64| [s[0] - v[0] * f, s[1] - v[1] * f, s[2] - v[2] * f];
        let p = mul(xyz(0), w);
        let u = mul(less(xyz(1), p, sum[1][3]), w);
        let v = mul(less(xyz(2), p, sum[2][3]), w);
        let mut dd = [[0.0; 3]; 3];
        if bent {
            let [uu, uv, vv] = [3, 4, 5].map(|i| less(xyz(i), p, sum[i][3]));
            dd = [
                mul(less(uu, u, 2.0 * sum[1][3]), w),
                mul(less(less(uv, v, sum[1][3]), u, sum[2][3]), w),
                mul(less(vv, v, 2.0 * sum[2][3]), w),
            ];
        }
        Jet { p, d: [u, v], dd }
    }

    /// The weighted sums of the control points: the point's, by u, by v, by uu, uv, vv.
    fn sums<const N: usize>(&self, t: [f64; 2], bent: bool) -> [[f64; 4]; 6] {
        let [p, q] = self.degree;
        let (i, j) = (self.span(0, t[0]), self.span(1, t[1]));
        let us = self.basis::<N>(0, i, t[0], bent);
        let vs = self.basis::<N>(1, j, t[1], bent);
        let mut sum = [[0.0f64; 4]; 6];
        let mut a = 0;
        while a <= p {
            let first = (i - p + a) * self.count[1] + j - q;
            let points = &self.points[first..=first + q];
            let mut row = [[0.0f64; 4]; 3];
            for (b, c) in points.iter().enumerate() {
                let (v, dv, ddv) = (vs[0][b], vs[1][b], vs[2][b]);
                let mut m = 0;
                while m < 4 {
                    row[0][m] += v * c[m];
                    row[1][m] += dv * c[m];
                    row[2][m] += ddv * c[m];
                    m += 1;
                }
            }
            let (u, du, ddu) = (us[0][a], us[1][a], us[2][a]);
            let mut m = 0;
            while m < 4 {
                sum[0][m] += u * row[0][m];
                sum[1][m] += du * row[0][m];
                sum[2][m] += u * row[1][m];
                if bent {
                    sum[3][m] += ddu * row[0][m];
                    sum[4][m] += du * row[1][m];
                    sum[5][m] += u * row[2][m];
                }
                m += 1;
            }
            a += 1;
        }
        sum
    }

    /// `t` back within the range: around a closed direction, to the end of an open one.
    fn within(&self, k: usize, t: f64, closed: bool) -> f64 {
        let [lo, hi] = self.range(k);
        if closed {
            lo + (t - lo).rem_euclid(hi - lo)
        } else {
            t.clamp(lo, hi)
        }
    }

    /// The surface's point nearest to `p` as seen from `t`, by Newton's method.
    fn nearest(&self, p: P3, mut t: [f64; 2], mut at: Jet, closed: [bool; 2]) -> Spot {
        let range = [self.range(0), self.range(1)];
        let wide = range.map(|r| r[1] - r[0]);
        let mut e = sub(at.p, p);
        for _ in 0..30 {
            let g = at.d.map(|d| dot(e, d));
            let (uu, uv, vv) = (
                dot(at.d[0], at.d[0]),
                dot(at.d[0], at.d[1]),
                dot(at.d[1], at.d[1]),
            );
            let bent = at.dd.map(|d| dot(e, d));
            // At the end of an open direction, and drawn past it.
            let held = [0, 1].map(|k| {
                !closed[k]
                    && (t[k] <= range[k][0] && g[k] > 0.0 || t[k] >= range[k][1] && g[k] < 0.0)
            });
            let solve = |a: f64, b: f64, c: f64| match held {
                [false, false] => {
                    let det = a * c - b * b;
                    let sound = a > 0.0 && c > 0.0 && det > 1e-12 * a * c;
                    sound.then(|| [(b * g[1] - c * g[0]) / det, (b * g[0] - a * g[1]) / det])
                }
                [false, true] => (a > 0.0).then(|| [-g[0] / a, 0.0]),
                [true, false] => (c > 0.0).then(|| [0.0, -g[1] / c]),
                [true, true] => None,
            };
            let Some(mut by) = solve(uu + bent[0], uv + bent[1], vv + bent[2])
                .or_else(|| solve(uu * (1.0 + 1e-9), uv, vv * (1.0 + 1e-9)))
            else {
                break;
            };
            let mut better = false;
            for _ in 0..12 {
                let next = [0, 1].map(|k| self.within(k, t[k] + by[k], closed[k]));
                let there = self.at(next);
                let off = sub(there.p, p);
                // Near the end rounding decides which of two is nearer.
                if dot(off, off) <= dot(e, e) * (1.0 + 1e-12) {
                    // Each step squares the error, so the one after this would be nothing.
                    better = [0, 1]
                        .iter()
                        .any(|&k| (next[k] - t[k]).abs() > 1e-6 * wide[k]);
                    (t, at, e) = (next, there, off);
                    break;
                }
                by = by.map(|s| 0.35 * s);
            }
            if !better {
                break;
            }
        }
        Spot { p, t, at, off: e }
    }

    /// Points all over the surface, none on its sides.
    fn seeds(&self) -> Vec<([f64; 2], P3)> {
        let [us, vs] = [0, 1].map(|k| {
            let breaks = self.breaks(k, false);
            // Many spans are each a simple piece.
            let m = if breaks.len() > 5 {
                2
            } else {
                self.degree[k].clamp(2, 6)
            };
            let mut out = Vec::with_capacity(breaks.len() * m);
            for w in breaks.windows(2) {
                let at = |i: usize| (i as f64 + 0.5) / m as f64;
                out.extend((0..m).map(|i| w[0].0 + (w[1].0 - w[0].0) * at(i)));
            }
            out
        });
        let all = us.iter().flat_map(|u| vs.iter().map(move |v| [*u, *v]));
        all.map(|t| (t, self.flat(t).p)).collect()
    }

    /// The same with the whole surface searched.
    fn search(&self, p: P3, seeds: &[([f64; 2], P3)], closed: [bool; 2]) -> Spot {
        let mut by: Vec<(f64, [f64; 2])> = seeds.iter().map(|s| (norm(sub(s.1, p)), s.0)).collect();
        let most = by.len().min(6);
        if most < by.len() {
            by.select_nth_unstable_by(most, |s, t| s.0.total_cmp(&t.0));
        }
        let found = by[..most]
            .iter()
            .map(|s| self.nearest(p, s.1, self.at(s.1), closed));
        let best = found.min_by(|s, t| norm(s.off).total_cmp(&norm(t.off)));
        best.unwrap_or(Spot {
            p,
            t: [0.0; 2],
            at: self.at([self.range(0)[0], self.range(1)[0]]),
            off: [f64::INFINITY; 3],
        })
    }

    /// The same from the seeds nearer to `p` than those beside them. A short span's
    /// seeds lie so close together that the nearest ones may be all its own.
    fn search_apart(&self, p: P3, seeds: &[([f64; 2], P3)], closed: [bool; 2]) -> Option<Spot> {
        let first = seeds.first()?.0[0];
        let row = seeds.iter().take_while(|s| s.0[0] == first).count();
        let far: Vec<f64> = seeds.iter().map(|s| norm(sub(s.1, p))).collect();
        let low = |i: usize| {
            let at = i % row;
            let nearer = |j: usize| far[j] < far[i];
            !(at > 0 && nearer(i - 1)
                || at + 1 < row && nearer(i + 1)
                || i >= row && nearer(i - row)
                || i + row < far.len() && nearer(i + row))
        };
        let mut from: Vec<usize> = (0..far.len()).filter(|&i| low(i)).collect();
        from.sort_by(|&i, &j| far[i].total_cmp(&far[j]));
        from.truncate(APART);
        let found = from.iter().map(|&i| {
            let t = seeds[i].0;
            self.nearest(p, t, self.at(t), closed)
        });
        found.min_by(|s, t| norm(s.off).total_cmp(&norm(t.off)))
    }

    /// Points along the side where parameter `k` starts or ends.
    fn side(&self, k: usize, end: usize) -> Vec<P3> {
        let [lo, hi] = self.range(1 - k);
        let mut t = [self.range(k)[end]; 2];
        let mut at = |i: u32| {
            t[1 - k] = lo + (hi - lo) * f64::from(i) / 24.0;
            self.flat(t).p
        };
        (0..=24).map(&mut at).collect()
    }
}

/// What lies past the end of the chart in `h`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum Beyond {
    /// Nothing of the face.
    Out,
    /// The surface closes in a point there, which the face may hold.
    Pole,
}

/// The surface with its chart: `a` and `h` follow one parameter each, scaled to be
/// lengths about; a closed `a` runs over a turn. Seen from the side the surface's
/// normal points to, `h` lies to the left of `a`.
pub(super) struct Patch {
    net: Net,
    /// The parameters `a` and `h` follow.
    dir: [usize; 2],
    /// Parameters at the chart's origin, and by a unit of the chart.
    from: [f64; 2],
    per: [f64; 2],
    /// Which of `a` and `h` are closed.
    pub closed: [bool; 2],
    /// The height of the closed `h`, and the length of a unit of `a`.
    pub rise: f64,
    pub unit: f64,
    pub ends: [Beyond; 2],
    /// Whether `h` runs from pole to pole: then a loop bounds two faces, and its
    /// direction tells which.
    poled: bool,
    /// The poles, by the ends of the parameter that `h` follows.
    tips: [Option<P3>; 2],
}

impl Patch {
    fn param(&self, a: f64, h: f64) -> [f64; 2] {
        let mut t = [0.0; 2];
        for (k, c) in [a, h].into_iter().enumerate() {
            let d = self.dir[k];
            t[d] = self
                .net
                .within(d, self.from[k] + c * self.per[k], self.closed[k]);
        }
        t
    }

    pub fn point(&self, a: f64, h: f64) -> P3 {
        let t = self.param(a, h);
        // A pole is the very same point from every side.
        let k = self.dir[1];
        let [lo, hi] = self.net.range(k);
        let end = [lo, hi]
            .iter()
            .position(|end| (t[k] - end).abs() <= 1e-12 * (hi - lo));
        end.and_then(|end| self.tips[end])
            .unwrap_or_else(|| self.net.flat(t).p)
    }

    /// The tangents along `a` and `h`.
    fn tangents(&self, a: f64, h: f64) -> [P3; 2] {
        let at = self.net.flat(self.param(a, h));
        [0, 1].map(|k| mul(at.d[self.dir[k]], self.per[k]))
    }

    /// The lengths of a unit of `a` and of `h`.
    pub fn stretch(&self, a: f64, h: f64) -> [f64; 2] {
        self.tangents(a, h).map(norm)
    }

    pub fn normal(&self, a: f64, h: f64) -> P3 {
        // Where the surface closes in a point it has none: beside it, it has.
        let mut t = self.param(a, h);
        let mid = [0, 1].map(|k| 0.5 * (self.net.range(k)[0] + self.net.range(k)[1]));
        for _ in 0..4 {
            let at = self.net.flat(t);
            let n = super::cross(at.d[0], at.d[1]);
            let long = norm(n);
            if long > 1e-6 * norm(at.d[0]).max(norm(at.d[1])).powi(2) {
                return mul(n, 1.0 / long);
            }
            t = [0, 1].map(|k| t[k] + 1e-3 * (mid[k] - t[k]));
        }
        [0.0, 0.0, 1.0]
    }

    /// The heights of the ends of `h`.
    pub fn poles(&self) -> [f64; 2] {
        let range = self.net.range(self.dir[1]);
        let mut at = range.map(|t| (t - self.from[1]) / self.per[1]);
        at.sort_by(f64::total_cmp);
        at
    }

    /// Start the chart `by` further on.
    pub fn shift(&mut self, by: [f64; 2]) {
        for k in 0..2 {
            self.from[k] += by[k] * self.per[k];
        }
    }
}

/// A boundary point: its parameters, or the end of `h` where it is the pole.
#[derive(Clone, Copy)]
enum Foot {
    On([f64; 2]),
    Pole(usize),
}

/// A point of the boundary, and the surface's nearest: its parameters, and how it
/// lies from the point.
#[derive(Clone, Copy)]
struct Spot {
    p: P3,
    t: [f64; 2],
    at: Jet,
    off: P3,
}

struct Finder<'a> {
    net: &'a Net,
    closed: [bool; 2],
    size: f64,
    /// How far the boundary may lie off the surface.
    off: f64,
    seeds: Vec<([f64; 2], P3)>,
    /// Parameters by point.
    known: HashMap<[u64; 3], [f64; 2]>,
    /// How many more points may be put between the boundary's own.
    left: usize,
}

impl Finder<'_> {
    /// From one parameter to another, the short way round.
    fn by(&self, from: [f64; 2], to: [f64; 2]) -> [f64; 2] {
        [0, 1].map(|k| {
            let [lo, hi] = self.net.range(k);
            let d = to[k] - from[k];
            if self.closed[k] {
                (d + 0.5 * (hi - lo)).rem_euclid(hi - lo) - 0.5 * (hi - lo)
            } else {
                d
            }
        })
    }

    /// Whether the way on the surface between two points is far longer than that
    /// between them in space: the surface touches itself, and they lie on two sheets.
    fn leaps(&self, s: Spot, t: Spot) -> bool {
        let by = self.by(s.t, t.t);
        let long = |d: [P3; 2]| norm(add(mul(d[0], by[0]), mul(d[1], by[1])));
        let far = 4.0 * norm(sub(t.p, s.p)) + LEAP * self.size;
        // Seldom so at the ends, so that the middle need not be looked at.
        if long(s.at.d).max(long(t.at.d)) <= 0.5 * far {
            return false;
        }
        let half = [0, 1].map(|k| self.net.within(k, s.t[k] + 0.5 * by[k], self.closed[k]));
        long(self.net.flat(half).d) > far
    }

    /// The parameters of a point of the boundary, which goes on from `last`.
    fn find(&mut self, p: P3, last: Option<Spot>) -> Result<Spot, Unfilled> {
        let key = p.map(f64::to_bits);
        // An edge used twice gets the very same parameters both times.
        if let Some(&t) = self.known.get(&key) {
            let at = self.net.at(t);
            let off = sub(at.p, p);
            let spot = Spot { p, t, at, off };
            // The loop that found it may have been allowed more.
            let near = norm(off) <= self.off;
            if near && last.is_none_or(|last| !self.leaps(last, spot)) {
                return Ok(spot);
            }
        }
        let mut best = last.map(|last| self.net.nearest(p, last.t, last.at, self.closed));
        if best.is_none_or(|b| norm(b.off) > NEAR * self.size) {
            if self.seeds.is_empty() {
                self.seeds = self.net.seeds();
            }
            let other = self.net.search(p, &self.seeds, self.closed);
            if best.is_none_or(|b| norm(other.off) < 0.5 * norm(b.off)) {
                best = Some(other);
            }
            if best.is_none_or(|b| norm(b.off) > self.off) {
                best = self.net.search_apart(p, &self.seeds, self.closed);
            }
        }
        match best {
            Some(spot) if norm(spot.off) <= self.off => {
                self.known.insert(key, spot.t);
                Ok(spot)
            }
            _ => Err(Unfilled::OffSurface),
        }
    }
}

/// The boundary laid out on the surface, and how the surface is to be cut.
pub(super) struct Laid {
    pub patch: Patch,
    pub raw: Vec<Raw>,
    /// Whether the loops' direction is needed to tell which side the face is on.
    pub by_flags: bool,
}

pub(super) fn lay_out(
    s: &NurbsSurface,
    out: f64,
    loops: &[Vec<P3>],
    size: f64,
    most: usize,
) -> Result<Laid, Unfilled> {
    let net = Net::new(s, out).ok_or(Unfilled::Surface)?;
    let sides = [0, 1].map(|k| [0, 1].map(|end| net.side(k, end)));
    let far = |pts: &[P3], from: &dyn Fn(usize) -> P3| {
        let d = pts.iter().enumerate().map(|(i, p)| norm(sub(*p, from(i))));
        d.fold(0.0, f64::max)
    };
    let whole = sides
        .iter()
        .flatten()
        .map(|s| far(s, &|_| sides[0][0][0]))
        .fold(0.0, f64::max);
    let near = JOINED * whole.min(size);
    let pole = [0, 1].map(|k| [0, 1].map(|e| far(&sides[k][e], &|_| sides[k][e][0]) <= near));
    let mut closed = [0, 1]
        .map(|k| !(pole[k][0] || pole[k][1]) && far(&sides[k][0], &|i| sides[k][1][i]) <= near);
    let straight = |k: usize| net.degree[k] == 1 && net.count[k] == 2;
    // `h` runs to the poles, or along straight lines; a lone closed direction is `a`.
    let turned = if closed[0] != closed[1] {
        closed[1]
    } else if pole[0] != [false; 2] {
        true
    } else {
        pole[1] == [false; 2] && straight(0) && !straight(1)
    };
    let dir = if turned { [1, 0] } else { [0, 1] };
    if pole[dir[0]] != [false; 2] {
        return Err(Unfilled::Apex);
    }
    let tips = [0, 1].map(|e| pole[dir[1]][e].then(|| sides[dir[1]][e][0]));

    let mut finder = Finder {
        net: &net,
        closed,
        size,
        off: 0.0,
        seeds: Vec::new(),
        known: HashMap::new(),
        left: most,
    };
    let mut walks = Vec::with_capacity(loops.len());
    for lp in loops {
        finder.off = slack(None, &[], extent([lp])?, OFF * size);
        walks.push(walk(&mut finder, lp, dir, tips)?);
    }
    // Lengths, measured where the face is.
    let mut box_ = [[f64::INFINITY, f64::NEG_INFINITY]; 2];
    for (foot, _) in walks.iter().flatten() {
        if let Foot::On(t) = foot {
            for k in 0..2 {
                box_[k] = [box_[k][0].min(t[k]), box_[k][1].max(t[k])];
            }
        }
    }
    for k in 0..2 {
        if closed[k] || box_[k][0] > box_[k][1] {
            box_[k] = net.range(k);
        }
    }
    let touched = |e: usize| {
        let on = |f: &(Foot, P3)| matches!(f.0, Foot::Pole(end) if end == e);
        walks.iter().any(|w| w.len() > 1 && w.iter().any(on))
    };
    let free = [0, 1].map(|e| tips[e].is_some() && !touched(e));
    // A loop through one pole and a point at the other: files that write it have the
    // loop the wrong way round, so its direction is not to be trusted.
    let point = |w: &Walk| w.len() == 1 && matches!(w[0].0, Foot::Pole(_));
    let marked = free[0] != free[1] && walks.iter().any(point);
    let mean = [0, 1].map(|k| {
        let mut sum = 0.0;
        for i in 0..5 {
            for j in 0..5 {
                let f = [i, j].map(|i| (f64::from(i) + 0.5) / 5.0);
                let t = [0, 1].map(|k| box_[k][0] + f[k] * (box_[k][1] - box_[k][0]));
                sum += norm(net.flat(t).d[k]) / 25.0;
            }
        }
        sum
    });
    if mean.iter().any(|m| !(m.is_finite() && *m > 0.0)) {
        return Err(Unfilled::Surface);
    }
    let wide = [0, 1].map(|k| net.range(k)[1] - net.range(k)[0]);
    let (da, dh) = (dir[0], dir[1]);
    let per_a = if closed[da] {
        wide[da] / TURN
    } else {
        1.0 / mean[da]
    };
    // Left of `a`, seen from where the normal points.
    let per_h = if turned { -1.0 } else { 1.0 } / mean[dh];
    closed = [closed[da], closed[dh]];
    let patch_ends = |e: usize| if free[e] { Beyond::Pole } else { Beyond::Out };
    let ends = if turned {
        [patch_ends(1), patch_ends(0)]
    } else {
        [patch_ends(0), patch_ends(1)]
    };
    let patch = Patch {
        dir,
        from: [net.range(da)[0], net.range(dh)[usize::from(turned)]],
        per: [per_a, per_h],
        closed,
        rise: wide[dh] * mean[dh],
        unit: if closed[0] {
            wide[da] * mean[da] / TURN
        } else {
            1.0
        },
        ends,
        poled: tips.iter().all(Option::is_some) && !marked,
        tips,
        net,
    };
    let mut raw = Vec::new();
    for (li, w) in walks.iter().enumerate() {
        if w.len() > 1 {
            chart_loop(&patch, w, li, &mut raw)?;
        }
    }
    let by_flags = closed == [true; 2] || patch.poled;
    if raw.is_empty() && !(by_flags && (closed[0] || closed[1])) {
        return Err(Unfilled::Apex);
    }
    Ok(Laid {
        patch,
        raw,
        by_flags,
    })
}

/// The parameters along a loop, with points put between those where the chart's
/// straight line would leave the boundary.
fn walk(
    finder: &mut Finder<'_>,
    lp: &[P3],
    dir: [usize; 2],
    tips: [Option<P3>; 2],
) -> Result<Vec<(Foot, P3)>, Unfilled> {
    let near = |e: usize, p: P3| tips[e].is_some_and(|t| norm(sub(t, p)) <= AT_APEX * finder.size);
    let at_tip = |p: P3| (0..2).find(|&e| near(e, p));
    // A surface whose two ends meet, like a tight bend's: the way there tells which.
    let both = tips[0].is_some_and(|t| near(1, t));
    let tip: Vec<Option<usize>> = lp.iter().map(|p| at_tip(*p)).collect();
    // From a point that is no pole.
    let n = lp.len();
    let Some(first) = tip.iter().position(Option::is_none) else {
        return if n == 1 {
            Ok(vec![(Foot::Pole(tip[0].unwrap_or(0)), lp[0])])
        } else {
            Err(Unfilled::Apex)
        };
    };
    let start = finder.find(lp[first], None)?;
    if n == 1 {
        return Ok(vec![(Foot::On(start.t), lp[first])]);
    }
    let mut from = (first, start);
    for _ in 0..4 {
        match walk_from(finder, lp, dir, (&tip, both), from)? {
            Ok(out) => return Ok(out),
            // The first point may have been found on the wrong sheet: start past the leap.
            Err(next) => from = next,
        }
        finder.known.clear();
    }
    Err(Unfilled::OffSurface)
}

type Walk = Vec<(Foot, P3)>;

/// The same from one point on, or the point behind a leap.
fn walk_from(
    finder: &mut Finder<'_>,
    lp: &[P3],
    dir: [usize; 2],
    (tip, both): (&[Option<usize>], bool),
    (first, start): (usize, Spot),
) -> Result<Result<Walk, (usize, Spot)>, Unfilled> {
    let n = lp.len();
    finder.known.insert(lp[first].map(f64::to_bits), start.t);
    let mut out = vec![(Foot::On(start.t), lp[first])];
    let mut last = start;
    for i in 1..=n {
        let k = (first + i) % n;
        if let Some(e) = tip[k] {
            // Points at the pole may repeat.
            if !matches!(out.last(), Some((Foot::Pole(_), _))) {
                let [lo, hi] = finder.net.range(dir[1]);
                let upper = usize::from(last.t[dir[1]] > 0.5 * (lo + hi));
                out.push((Foot::Pole(if both { upper } else { e }), lp[k]));
            }
            last.p = lp[k];
            continue;
        }
        let past = matches!(out.last(), Some((Foot::Pole(_), _)));
        let spot = finder.find(lp[k], Some(last))?;
        if !past {
            if finder.leaps(last, spot) {
                return Ok(Err((k, spot)));
            }
            between(finder, last, spot, 0, &mut out)?;
        }
        if i < n {
            out.push((Foot::On(spot.t), lp[k]));
        }
        last = spot;
    }
    Ok(Ok(out))
}

/// The points to put strictly between two of the boundary.
fn between(
    finder: &mut Finder<'_>,
    s: Spot,
    t: Spot,
    depth: u32,
    out: &mut Vec<(Foot, P3)>,
) -> Result<(), Unfilled> {
    let all = finder.by(s.t, t.t);
    let long = norm(sub(t.p, s.p));
    if depth >= 7 || long <= 1e-6 * finder.size {
        return Ok(());
    }
    let half = [0, 1].map(|k| {
        finder
            .net
            .within(k, s.t[k] + 0.5 * all[k], finder.closed[k])
    });
    let p = lerp(s.p, t.p, 0.5);
    // How far aside the chart's point is, within the surface, and by how much more than
    // the two ends: the boundary may run beside the surface.
    let at = finder.net.flat(half);
    let off = sub(sub(at.p, p), lerp(s.off, t.off, 0.5));
    let n = super::cross(at.d[0], at.d[1]);
    let aside = off_plane(off, n);
    // Far round a closed direction, where the way would soon be ambiguous.
    let leaps = [0, 1].iter().any(|&k| {
        let [lo, hi] = finder.net.range(k);
        finder.closed[k] && all[k].abs() > 0.2 * (hi - lo)
    });
    if !leaps && aside <= BENT * long {
        return Ok(());
    }
    finder.left = finder.left.checked_sub(1).ok_or(Unfilled::Vast)?;
    let start = Spot {
        p,
        t: half,
        at: finder.net.at(half),
        off,
    };
    let mid = finder.find(p, Some(start))?;
    between(finder, s, mid, depth + 1, out)?;
    out.push((Foot::On(mid.t), p));
    between(finder, mid, t, depth + 1, out)
}

/// The length of `v` without its part along `n`.
fn off_plane(v: P3, n: P3) -> f64 {
    let long = dot(n, n);
    if long > 0.0 {
        norm(sub(v, mul(n, dot(v, n) / long)))
    } else {
        norm(v)
    }
}

/// One loop's pieces in the chart, with closed directions followed continuously.
fn chart_loop(
    patch: &Patch,
    walk: &[(Foot, P3)],
    li: usize,
    raw: &mut Vec<Raw>,
) -> Result<(), Unfilled> {
    let wide = [0, 1].map(|k| {
        let [lo, hi] = patch.net.range(patch.dir[k]);
        ((hi - lo) / patch.per[k]).abs()
    });
    let chart = |t: [f64; 2]| [0, 1].map(|k| (t[patch.dir[k]] - patch.from[k]) / patch.per[k]);
    let follow = |k: usize, from: f64, to: f64| {
        if !patch.closed[k] {
            return Ok(to);
        }
        let d = (to - from + 0.5 * wide[k]).rem_euclid(wide[k]) - 0.5 * wide[k];
        if d.abs() > STEP * wide[k] {
            return Err(Unfilled::Winding);
        }
        Ok(from + d)
    };
    let Foot::On(t) = walk[0].0 else {
        return Err(Unfilled::Apex);
    };
    let head = chart(t);
    let mut last = (head[0], head[1], walk[0].1);
    // The pole just passed: its height, and its point.
    let mut tip: Option<(f64, P3)> = None;
    for i in 1..=walk.len() {
        let (foot, p) = walk[i % walk.len()];
        match foot {
            Foot::Pole(e) => {
                let h = (patch.net.range(patch.dir[1])[e] - patch.from[1]) / patch.per[1];
                raw.push(Raw::new(last, (last.0, h, p), li));
                last = (last.0, h, p);
                tip = Some((h, p));
            }
            Foot::On(t) => {
                let to = chart(t);
                let next = if let Some((h, tip)) = tip.take() {
                    let mut a = to[0];
                    if patch.closed[0] {
                        // Along the pole with the face on the left: back at the top, on
                        // at the bottom, and all the way round at a seam.
                        let up = h > to[1];
                        let d = if up { last.0 - a } else { a - last.0 };
                        let snap = 1e-6 * TURN;
                        let mut d = d.rem_euclid(TURN);
                        if d < snap {
                            d += TURN;
                        }
                        a = if up { last.0 - d } else { last.0 + d };
                    }
                    let along = (a, h, tip);
                    raw.push(Raw::new(last, along, li));
                    last = along;
                    (a, to[1], p)
                } else {
                    (follow(0, last.0, to[0])?, follow(1, last.1, to[1])?, p)
                };
                raw.push(Raw::new(last, next, li));
                last = next;
            }
        }
    }
    // Around both the axis and a pole at once: walked the wrong way, unless the face
    // reaches the other pole.
    let through = walk.iter().any(|w| matches!(w.0, Foot::Pole(_)));
    if through && !patch.poled && (last.0 - head[0]).abs() > 0.5 * wide[0] {
        return Err(Unfilled::Winding);
    }
    Ok(())
}

/// Places along one direction of the chart, close enough for the surface between
/// them to be flat.
pub(super) struct Cuts {
    /// Where the density changes, and the number of steps up to there.
    at: Vec<(f64, f64)>,
    /// Creases across the direction.
    creases: Vec<f64>,
}

impl Cuts {
    /// How many steps there are.
    fn steps(&self) -> f64 {
        self.at.last().map_or(0.0, |l| l.1)
    }

    pub fn beside_creases(&self, [lo, hi]: [f64; 2]) -> Vec<f64> {
        let eps = BESIDE * (hi - lo);
        self.creases.iter().map(|c| c - eps).collect()
    }

    /// The places strictly within `lo..hi`, evenly by steps, `finer` times as many.
    /// More than `MOST` of them are refused before they are made.
    pub fn places(&self, lo: f64, hi: f64, finer: f64, least: f64) -> Result<Vec<f64>, Unfilled> {
        let total = self.steps();
        let n = (total.max(1.0) * finer).ceil().max(least);
        if n + 2.0 * self.creases.len() as f64 > MOST as f64 {
            return Err(Unfilled::Vast);
        }
        let mut out = Vec::new();
        let mut i = 0;
        let mut k = 1.0;
        while k < n && total > 0.0 {
            let want = total * k / n;
            while i + 1 < self.at.len() && self.at[i + 1].1 < want {
                i += 1;
            }
            let (s, t) = (self.at[i], self.at[i + 1]);
            out.push(s.0 + (t.0 - s.0) * (want - s.1) / (t.1 - s.1));
            k += 1.0;
        }
        if total <= 0.0 {
            let mut k = 1.0;
            while k < n {
                out.push(lo + (hi - lo) * k / n);
                k += 1.0;
            }
        }
        let eps = BESIDE * (hi - lo);
        out.retain(|v| {
            let i = self.creases.partition_point(|c| c < v);
            let near = |c: Option<&f64>| c.is_some_and(|c| (v - c).abs() <= 3.0 * eps);
            !near(self.creases.get(i)) && !near(i.checked_sub(1).map(|i| &self.creases[i]))
        });
        out.extend(self.creases.iter().flat_map(|c| [c - eps, c + eps]));
        out.retain(|v| *v > lo && *v < hi);
        out.sort_by(f64::total_cmp);
        // Two creases side by side may share a place.
        out.dedup_by(|b, a| *b - *a <= 1e-3 * eps);
        Ok(out)
    }
}

/// How finely the part `area` (from, to in `a` and `h`) is to be cut: by `a`, by
/// `h`, and by how much more both for the twist between them.
pub(super) fn cuts(patch: &Patch, area: [[f64; 2]; 2], sag: f64) -> ([Cuts; 2], f64) {
    // Spans of the chart, and whether a crease may lie at their start.
    let spans = [0, 1].map(|k| {
        let mut at: Vec<(f64, bool)> = patch
            .net
            .breaks(patch.dir[k], patch.closed[k])
            .into_iter()
            .flat_map(|(t, sharp)| {
                let c = (t - patch.from[k]) / patch.per[k];
                // A closed direction starts anywhere.
                let turn = if k == 0 { TURN } else { patch.rise };
                let again = patch.closed[k].then_some((c + turn, sharp));
                [Some((c, sharp)), again].into_iter().flatten()
            })
            .filter(|c| c.0 > area[k][0] && c.0 < area[k][1])
            .collect();
        at.extend([(area[k][0], false), (area[k][1], false)]);
        at.sort_by(|s, t| s.0.total_cmp(&t.0));
        at.dedup_by(|s, t| s.0 - t.0 <= 1e-12 * (area[k][1] - area[k][0]));
        at
    });
    let many = (spans[0].len() - 1) * (spans[1].len() - 1);
    let m = if many < 400 {
        3
    } else if many < 2500 {
        2
    } else {
        1
    };
    let mut need = [0, 1].map(|k| vec![0.0f64; spans[k].len() - 1]);
    // Cells with both lengths `long` at most are flat enough for the twist.
    let mut twist: Vec<([usize; 2], [f64; 2], f64)> = Vec::new();
    for i in 0..(spans[0].len() - 1) * m {
        for j in 0..(spans[1].len() - 1) * m {
            let ij = [i, j];
            let c = [0, 1].map(|k| {
                let (s, f) = (ij[k] / m, (ij[k] % m) as f64);
                let (lo, hi) = (spans[k][s].0, spans[k][s + 1].0);
                lo + (hi - lo) * (f + 0.5) / m as f64
            });
            let at = patch.net.at(patch.param(c[0], c[1]));
            let n = super::cross(at.d[0], at.d[1]);
            let area = norm(n);
            let long = [0, 1].map(|k| norm(at.d[patch.dir[k]]) * patch.per[k].abs());
            let least = 1e-9 * norm(at.d[0]) * norm(at.d[1]);
            if area.is_nan() || area <= least {
                continue;
            }
            let n = mul(n, 1.0 / area);
            let bend = [0, 1].map(|k| {
                // Bending within the surface counts too: a wide cell of a flat ring would
                // cut across its hole.
                let d = patch.dir[k];
                norm(super::cross(at.d[d], at.dd[2 * d])) / norm(at.d[d]).powi(3)
            });
            let most = bend[0].max(bend[1]);
            for k in 0..2 {
                if bend[k] > 0.0 {
                    let angle = step(1.0 / bend[k], 1.0 / most, sag);
                    let s = ij[k] / m;
                    let wide = spans[k][s + 1].0 - spans[k][s].0;
                    // Where the surface narrows to nothing its curvature has no limit, but
                    // a piece of a curve turns no further than its degree lets it.
                    let turn = (long[k] * bend[k])
                        .min(super::TURN * patch.net.degree[patch.dir[k]] as f64 / wide);
                    need[k][s] = need[k][s].max(turn / angle);
                }
            }
            let turn = dot(at.dd[1], n).abs() / (norm(at.d[0]) * norm(at.d[1]));
            if turn > 0.0 {
                let mut off = INNER / turn;
                if sag > 0.0 {
                    off = off.min(INNER_SAG * sag);
                }
                let cell = (4.0 * off / turn).max((LINE_STEP / turn).powi(2));
                twist.push(([i / m, j / m], long, cell));
            }
        }
    }
    let cut = [0, 1].map(|k| {
        let mut at = vec![(area[k][0], 0.0)];
        for (s, n) in need[k].iter().enumerate() {
            let last = at[at.len() - 1];
            at.push((spans[k][s + 1].0, last.1 + n * (spans[k][s + 1].0 - last.0)));
        }
        let creases = spans[k]
            .iter()
            .filter(|s| s.1 && creased(patch, k, s.0, area))
            .map(|s| s.0)
            .collect();
        Cuts { at, creases }
    });
    // The longest cell, with the steps as they are.
    let mut finer = 1.0f64;
    let total = [0, 1].map(|k| cut[k].steps().ceil().max(1.0));
    let wide = [0, 1].map(|k| area[k][1] - area[k][0]);
    for (ij, long, cell) in twist {
        let side = [0, 1].map(|k| {
            let n = need[k][ij[k]].max(1.0 / wide[k]) * total[k] / cut[k].steps().max(1.0);
            long[k] / n
        });
        finer = finer.max((side[0] * side[1] / cell).sqrt());
    }
    (cut, finer)
}

/// Whether the surface bends sharply across the line where direction `k` is `c`.
fn creased(patch: &Patch, k: usize, c: f64, area: [[f64; 2]; 2]) -> bool {
    let eps = 1e-6 * (area[k][1] - area[k][0]);
    let [lo, hi] = area[1 - k];
    (0..9).any(|i| {
        let other = lo + (hi - lo) * (f64::from(i) + 0.5) / 9.0;
        let at = |c: f64| {
            if k == 0 {
                patch.normal(c, other)
            } else {
                patch.normal(other, c)
            }
        };
        dot(at(c - eps), at(c + eps)) < 0.999
    })
}
