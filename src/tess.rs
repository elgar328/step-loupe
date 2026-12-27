//! Fills a trimmed face with triangles.
//!
//! The face's boundary is laid out in a chart of its surface, `(a, h)`: `a` runs
//! across the surface (a plane's x, the angle around an axis) and `h` along the
//! straight lines lying in it (a plane's y, the rulings of a cylinder or cone).
//! The chart is swept in `a`: between two neighbouring boundary points, the
//! boundary segments crossing a line `a = const` pair up, bottom to top, into the
//! face's inside. Every strip so made lies between two pieces of the boundary as
//! drawn, so the triangles are never coarser than the edge lines and meet them
//! exactly.
//!
//! A face is filled only when its boundary makes sense; `Unfilled` says why not.

pub type P3 = [f64; 3];

/// The surface under a face, by its frame: origin `o`, axis `z` and reference
/// direction `x`, both of unit length and square to each other.
pub enum Carrier {
    Plane {
        o: P3,
        z: P3,
        x: P3,
    },
    Cylinder {
        o: P3,
        z: P3,
        x: P3,
        r: f64,
    },
    /// `r` is the radius at `o`, `half` the half angle in radians.
    Cone {
        o: P3,
        z: P3,
        x: P3,
        r: f64,
        half: f64,
    },
}

#[derive(Debug, Default)]
pub struct FaceMesh {
    pub pos: Vec<P3>,
    /// The surface's normal at each vertex; every triangle turns the same way.
    pub nor: Vec<P3>,
    pub tri: Vec<[u32; 3]>,
}

/// Why a face is left unfilled.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Unfilled {
    /// The surface's own numbers (radius, angle, axis) describe no surface.
    Surface,
    /// The boundary leaves the surface.
    OffSurface,
    /// The boundary turns around the axis in a way that bounds nothing.
    Winding,
    /// The boundary meets the apex other than once, or is a point elsewhere.
    Apex,
    /// The boundary crosses itself.
    Crossing,
    /// The boundary does not close.
    Parity,
    /// Nothing is left between the boundaries.
    Empty,
}

impl Unfilled {
    pub fn reason(self) -> &'static str {
        match self {
            Unfilled::Surface => "invalid surface",
            Unfilled::OffSurface => "boundary leaves the surface",
            Unfilled::Winding => "boundary does not go around the axis properly",
            Unfilled::Apex => "boundary meets the apex improperly",
            Unfilled::Crossing => "boundary crosses itself",
            Unfilled::Parity => "boundary does not close",
            Unfilled::Empty => "no area",
        }
    }
}

const TURN: f64 = std::f64::consts::TAU;
/// Chart coordinates this close are one: radians, or by the face's size.
const SNAP: f64 = 1e-9;
/// How far the boundary may lie off the surface, by the face's size.
const OFF: f64 = 1e-2;
/// How near the apex a point is the apex, by the face's size.
const AT_APEX: f64 = 1e-6;
/// The area that may lie on a loop's wrong side, by the square of the face's
/// size: the digits a file is written with can make a boundary overshoot a corner.
const CROSS: f64 = 1e-5;
/// The widest step between two boundary points, in turns: past half a turn the
/// way round is ambiguous.
const STEP: f64 = 0.45;

/// Fill the part of `carrier` that `loops` bound. A loop is a closed polyline whose
/// last point does not repeat the first, or a single point (a cone's apex). Which
/// loop is the outer one and which way each is walked do not matter.
pub fn fill(carrier: &Carrier, loops: &[Vec<P3>]) -> Result<FaceMesh, Unfilled> {
    let size = extent(loops)?;
    let surface = Surface::new(carrier, loops).ok_or(Unfilled::Surface)?;
    let mut raw = boundary(&surface, loops, size)?;
    if surface.turns() {
        raw = one_turn(raw);
    } else {
        raw = raw.into_iter().map(Raw::rightward).collect();
    }
    let mut chart = Chart::new(&surface, size, &raw);
    let segs = chart.segments(&raw);
    let strips = sweep(&chart, &segs, loops.len())?;
    chart.triangulate(&segs, &strips);
    if chart.mesh.tri.is_empty() {
        return Err(Unfilled::Empty);
    }
    Ok(chart.mesh)
}

/// The diagonal of the box around the loops.
fn extent(loops: &[Vec<P3>]) -> Result<f64, Unfilled> {
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for p in loops.iter().flatten() {
        if !finite(p) {
            return Err(Unfilled::OffSurface);
        }
        for k in 0..3 {
            lo[k] = lo[k].min(p[k]);
            hi[k] = hi[k].max(p[k]);
        }
    }
    let size = norm(sub(hi, lo));
    if size.is_finite() && size > 0.0 {
        Ok(size)
    } else {
        Err(Unfilled::Empty)
    }
}

// ---------- the surface and its chart coordinates ----------

enum Shape {
    Plane,
    Cylinder {
        r: f64,
    },
    /// Taken from its apex and opening along +z. `side` is -1 when the face is on
    /// the nappe below the apex.
    Cone {
        sin: f64,
        cos: f64,
        side: f64,
    },
}

struct Surface {
    o: P3,
    x: P3,
    y: P3,
    z: P3,
    shape: Shape,
}

enum At {
    Chart(f64, f64),
    Apex,
}

impl Surface {
    /// None when the numbers describe no surface.
    fn new(carrier: &Carrier, loops: &[Vec<P3>]) -> Option<Surface> {
        let (o, z, x, shape) = match *carrier {
            Carrier::Plane { o, z, x } => (o, z, x, Shape::Plane),
            Carrier::Cylinder { o, z, x, r } => {
                if !r.is_finite() || r <= 0.0 {
                    return None;
                }
                (o, z, x, Shape::Cylinder { r })
            }
            Carrier::Cone { o, z, x, r, half } => {
                let angles = 1e-6..TURN / 4.0 - 1e-6;
                // A radius that is no number leaves no apex, which is checked below.
                if r < 0.0 || !angles.contains(&half.abs()) {
                    return None;
                }
                let z = mul(z, half.signum());
                let half = half.abs();
                let o = sub(o, mul(z, r / half.tan()));
                let along: f64 = loops.iter().flatten().map(|p| dot(sub(*p, o), z)).sum();
                let (sin, cos) = half.sin_cos();
                let side = if along < 0.0 { -1.0 } else { 1.0 };
                (o, z, x, Shape::Cone { sin, cos, side })
            }
        };
        let y = cross(z, x);
        (finite(&o) && finite(&x) && finite(&z)).then_some(Surface { o, x, y, z, shape })
    }

    /// Whether `a` is an angle, so that a turn leads back to the start.
    fn turns(&self) -> bool {
        !matches!(self.shape, Shape::Plane)
    }

    /// The chart coordinates of a boundary point.
    fn place(&self, p: P3, size: f64) -> Result<At, Unfilled> {
        let d = sub(p, self.o);
        let (px, py, pz) = (dot(d, self.x), dot(d, self.y), dot(d, self.z));
        let rho = px.hypot(py);
        let (away, a, h) = match self.shape {
            Shape::Plane => (pz, px, py),
            Shape::Cylinder { r } => (rho - r, py.atan2(px), pz),
            Shape::Cone { sin, cos, side } => {
                if rho.hypot(pz) <= AT_APEX * size {
                    return Ok(At::Apex);
                }
                let w = pz * side;
                (
                    rho * cos - w * sin,
                    (py * side).atan2(px * side),
                    side * (w * cos + rho * sin),
                )
            }
        };
        if away.abs() <= OFF * size && a.is_finite() && h.is_finite() {
            Ok(At::Chart(a, h))
        } else {
            Err(Unfilled::OffSurface)
        }
    }

    fn normal(&self, a: f64) -> P3 {
        let (s, c) = a.sin_cos();
        let out = add(mul(self.x, c), mul(self.y, s));
        match self.shape {
            Shape::Plane => self.z,
            Shape::Cylinder { .. } => out,
            Shape::Cone { sin, cos, .. } => sub(mul(out, cos), mul(self.z, sin)),
        }
    }

    /// The length on the surface of a unit step in `a`, at height `h`.
    fn across(&self, h: f64) -> f64 {
        match self.shape {
            Shape::Plane => 1.0,
            Shape::Cylinder { r } => r,
            Shape::Cone { sin, .. } => h.abs() * sin,
        }
    }
}

// ---------- the boundary in the chart ----------

/// The loop number of a boundary piece that belongs to no loop.
const NO_LOOP: usize = usize::MAX;

/// A piece of the boundary between two points, `[left, right]` once `rightward`.
#[derive(Clone, Copy)]
struct Raw {
    a: [f64; 2],
    h: [f64; 2],
    p: [P3; 2],
    lp: usize,
    /// Whether the loop walks it left to right.
    fwd: bool,
}

impl Raw {
    fn new((a0, h0, p0): (f64, f64, P3), (a1, h1, p1): (f64, f64, P3), lp: usize) -> Raw {
        Raw {
            a: [a0, a1],
            h: [h0, h1],
            p: [p0, p1],
            lp,
            fwd: true,
        }
    }

    fn rightward(mut self) -> Raw {
        if self.a[0] > self.a[1] {
            self.a.reverse();
            self.h.reverse();
            self.p.reverse();
            self.fwd = false;
        }
        self
    }
}

/// The loops' pieces, with the angle followed continuously along each loop.
fn boundary(surface: &Surface, loops: &[Vec<P3>], size: f64) -> Result<Vec<Raw>, Unfilled> {
    // The angle nearest to `from` that points the way `a` does.
    let follow = |from: f64, a: f64| {
        if !surface.turns() {
            return Ok(a);
        }
        let d = (a - from + TURN / 2.0).rem_euclid(TURN) - TURN / 2.0;
        if d.abs() > STEP * TURN {
            return Err(Unfilled::Winding);
        }
        Ok(from + d)
    };
    let apex = surface.o;
    let mut raw = Vec::new();
    // Loops going once around the axis.
    let mut rims = 0;
    for (li, lp) in loops.iter().enumerate() {
        let n = lp.len();
        let mut at = Vec::with_capacity(n);
        for p in lp {
            at.push(surface.place(*p, size)?);
        }
        let is_apex = |i: usize| matches!(at[i % n], At::Apex);
        if n == 1 && is_apex(0) {
            continue;
        }
        if n < 2 {
            return Err(Unfilled::Apex);
        }
        // Start just past the apex, where the loop goes through it.
        let through = (0..n).find(|&i| is_apex(i) && !is_apex(i + 1));
        let (first, count) = through.map_or((0, n), |i| (i + 1, n - 1));
        let mut walk: Vec<(f64, f64, P3)> = Vec::with_capacity(count);
        for i in first..first + count {
            let At::Chart(a, h) = at[i % n] else {
                // Points at the apex may repeat, but only there.
                if (i..first + count).all(is_apex) {
                    break;
                }
                return Err(Unfilled::Apex);
            };
            let a = match walk.last() {
                Some(prev) => follow(prev.0, a)?,
                None => a,
            };
            walk.push((a, h, lp[i % n]));
        }
        let (Some(&head), Some(&tail)) = (walk.first(), walk.last()) else {
            return Err(Unfilled::Empty);
        };
        raw.extend(walk.windows(2).map(|w| Raw::new(w[0], w[1], li)));
        if through.is_some() {
            if (tail.0 - head.0).abs() > TURN + 1e-6 {
                return Err(Unfilled::Winding);
            }
            let (down, up) = ((tail.0, 0.0, apex), (head.0, 0.0, apex));
            raw.push(Raw::new(tail, down, li));
            raw.push(Raw::new(down, up, li));
            raw.push(Raw::new(up, head, li));
        } else {
            let end = follow(tail.0, head.0)?;
            match ((end - head.0) / TURN).round().abs() {
                _ if !surface.turns() => {}
                0.0 => {}
                1.0 => rims += 1,
                _ => return Err(Unfilled::Winding),
            }
            raw.push(Raw::new(tail, (end, head.1, head.2), li));
        }
    }
    if rims % 2 == 1 {
        // One rim around a cone: the face closes at the apex.
        if !matches!(surface.shape, Shape::Cone { .. }) {
            return Err(Unfilled::Winding);
        }
        raw.push(Raw::new((0.0, 0.0, apex), (TURN, 0.0, apex), NO_LOOP));
    }
    Ok(raw)
}

/// The pieces folded into the turn `0..=TURN`, cut where they pass its end.
fn one_turn(raw: Vec<Raw>) -> Vec<Raw> {
    let mut out = Vec::with_capacity(raw.len() + 8);
    for s in raw {
        let mut s = s.rightward();
        let k = (s.a[0] / TURN).floor() * TURN;
        s.a = s.a.map(|a| a - k);
        while s.a[1] > TURN {
            let t = (TURN - s.a[0]) / (s.a[1] - s.a[0]);
            let h = s.h[0] + (s.h[1] - s.h[0]) * t;
            let p = lerp(s.p[0], s.p[1], t);
            out.push(Raw {
                a: [s.a[0], TURN],
                h: [s.h[0], h],
                p: [s.p[0], p],
                ..s
            });
            s.a = [0.0, s.a[1] - TURN];
            s.h[0] = h;
            s.p[0] = p;
        }
        out.push(s);
    }
    out
}

// ---------- columns and shared vertices ----------

/// A boundary piece between two columns, left to right.
struct Seg {
    c: [usize; 2],
    a: [f64; 2],
    h: [f64; 2],
    v: [u32; 2],
    lp: usize,
    fwd: bool,
}

impl Seg {
    fn t(&self, a: f64) -> f64 {
        ((a - self.a[0]) / (self.a[1] - self.a[0])).clamp(0.0, 1.0)
    }

    fn height(&self, a: f64) -> f64 {
        self.h[0] + (self.h[1] - self.h[0]) * self.t(a)
    }
}

/// The part of the face between two boundary pieces, over a run of columns.
struct Strip {
    lower: usize,
    upper: usize,
    c: [usize; 2],
}

struct Chart<'a> {
    surface: &'a Surface,
    size: f64,
    /// The distinct `a` of the boundary's points.
    cols: Vec<f64>,
    /// Each column's vertices, bottom to top, as (height, index). Strips on both
    /// sides of a column use the same ones, which leaves no cracks.
    verts: Vec<Vec<(f64, u32)>>,
    mesh: FaceMesh,
}

impl<'a> Chart<'a> {
    fn new(surface: &'a Surface, size: f64, raw: &[Raw]) -> Self {
        let mut all: Vec<f64> = raw.iter().flat_map(|s| s.a).collect();
        let mut snap = SNAP * size;
        if surface.turns() {
            snap = SNAP;
            all.extend([0.0, TURN]);
        }
        all.sort_by(f64::total_cmp);
        let mut cols: Vec<f64> = Vec::new();
        for a in all {
            if cols.last().is_none_or(|last| a - last > snap) {
                cols.push(a);
            }
        }
        Chart {
            surface,
            size,
            verts: vec![Vec::new(); cols.len()],
            cols,
            mesh: FaceMesh::default(),
        }
    }

    /// Heights this close are one.
    fn snap(&self) -> f64 {
        SNAP * self.size
    }

    /// Where a column's vertices are kept: a turn's two ends are one column.
    fn home(&self, c: usize) -> usize {
        if self.surface.turns() && c + 1 == self.cols.len() {
            0
        } else {
            c
        }
    }

    fn vertex(&mut self, c: usize, h: f64, p: P3) -> u32 {
        let snap = self.snap();
        let home = self.home(c);
        let i = self.verts[home].partition_point(|v| v.0 < h - snap);
        if let Some(v) = self.verts[home].get(i) {
            if v.0 <= h + snap {
                return v.1;
            }
        }
        let id = self.mesh.pos.len() as u32;
        self.mesh.pos.push(p);
        self.mesh.nor.push(self.surface.normal(self.cols[c]));
        self.verts[home].insert(i, (h, id));
        id
    }

    /// The boundary pieces that span columns, by their first one.
    fn segments(&mut self, raw: &[Raw]) -> Vec<Seg> {
        let mut segs = Vec::with_capacity(raw.len());
        for s in raw {
            let c = s.a.map(|a| self.cols.partition_point(|c| *c <= a) - 1);
            let v = [0, 1].map(|k| self.vertex(c[k], s.h[k], s.p[k]));
            if c[0] != c[1] {
                segs.push(Seg {
                    c,
                    a: c.map(|c| self.cols[c]),
                    h: s.h,
                    v,
                    lp: s.lp,
                    fwd: s.fwd,
                });
            }
        }
        segs.sort_by_key(|s| s.c[0]);
        segs
    }

    /// A segment's vertex on column `c`, as (height, index).
    fn on_column(&mut self, s: &Seg, c: usize) -> (f64, u32) {
        for k in 0..2 {
            if c == s.c[k] {
                return (s.h[k], s.v[k]);
            }
        }
        let a = self.cols[c];
        let [p0, p1] = s.v.map(|v| self.mesh.pos[v as usize]);
        let h = s.height(a);
        (h, self.vertex(c, h, lerp(p0, p1, s.t(a))))
    }

    /// The vertices on column `c` from `lo` up to `hi`.
    fn side(&self, c: usize, lo: (f64, u32), hi: (f64, u32)) -> Vec<(f64, u32)> {
        let snap = self.snap();
        let list = &self.verts[self.home(c)];
        let from = list.partition_point(|v| v.0 <= lo.0 + snap);
        let mut out = vec![lo];
        out.extend(
            list[from..]
                .iter()
                .take_while(|v| v.0 < hi.0 - snap)
                .filter(|v| v.1 != lo.1 && v.1 != hi.1),
        );
        if hi.1 != lo.1 {
            out.push(hi);
        }
        out
    }

    fn triangulate(&mut self, segs: &[Seg], strips: &[Strip]) {
        // Every strip's corners first, so that a column is complete before any
        // strip reads its vertices.
        let corners: Vec<_> = strips
            .iter()
            .map(|s| {
                s.c.map(|c| {
                    let lo = self.on_column(&segs[s.lower], c);
                    let hi = self.on_column(&segs[s.upper], c);
                    (c, lo, hi)
                })
            })
            .collect();
        let flip = matches!(self.surface.shape, Shape::Cone { side, .. } if side < 0.0);
        for ends in corners {
            let [l, r] = ends.map(|(c, lo, hi)| self.side(c, lo, hi));
            // Climb both sides, always the one whose next vertex is lower.
            let (mut i, mut j) = (0, 0);
            while i + 1 < l.len() || j + 1 < r.len() {
                let right = match (l.get(i + 1), r.get(j + 1)) {
                    (Some(a), Some(b)) => b.0 - r[0].0 <= a.0 - l[0].0,
                    (None, _) => true,
                    (_, None) => false,
                };
                let mut t = if right {
                    j += 1;
                    [l[i].1, r[j - 1].1, r[j].1]
                } else {
                    i += 1;
                    [l[i - 1].1, r[j].1, l[i].1]
                };
                let [a, b, c] = t.map(|v| self.mesh.pos[v as usize]);
                // The apex is one point at many angles.
                if a == b || b == c || a == c {
                    continue;
                }
                if flip {
                    t.swap(1, 2);
                }
                self.mesh.tri.push(t);
            }
        }
    }
}

// ---------- the sweep ----------

/// Pair the boundary pieces over each slab between two columns into strips.
///
/// The pairing alone would also fill a boundary that crosses itself. What tells it
/// apart: walking along a loop, the material stays on one side, and where the
/// boundary crosses, it changes sides. So the material on each loop's lesser side
/// is summed up, and refused when it amounts to anything.
fn sweep(chart: &Chart<'_>, segs: &[Seg], loops: usize) -> Result<Vec<Strip>, Unfilled> {
    let cols = &chart.cols;
    let snap = chart.snap();
    let mut strips = Vec::new();
    // The segments over the current slab, bottom to top.
    let mut active: Vec<usize> = Vec::new();
    // The strip open above each segment: (its upper segment, its first column).
    let mut open: Vec<Option<(usize, usize)>> = vec![None; segs.len()];
    // The segments with an open strip.
    let mut live: Vec<usize> = Vec::new();
    let mut next = 0;
    // The material on either side of each loop, as area.
    let mut sides = vec![[0.0f64; 2]; loops];
    let mut wrong = 0.0;
    for c in 0..cols.len() - 1 {
        let (left, right) = (cols[c], cols[c + 1]);
        let mid = 0.5 * (left + right);
        let width = |h: f64| (right - left) * chart.surface.across(h);
        active.retain(|&s| segs[s].c[1] > c);
        while next < segs.len() && segs[next].c[0] == c {
            active.push(next);
            next += 1;
        }
        active.sort_by(|&s, &t| segs[s].height(mid).total_cmp(&segs[t].height(mid)));
        // Closed loops cross a slab evenly; rounding can part two ends that meet.
        if active.len() % 2 == 1 {
            return Err(Unfilled::Parity);
        }
        for w in active.windows(2) {
            // Out of order at an end of the slab: they cross inside it.
            for a in [left, right] {
                let h = segs[w[0]].height(a);
                let over = h - segs[w[1]].height(a);
                if over > 0.0 {
                    wrong += 0.25 * over * width(h);
                }
            }
        }
        let bound = without_slits(segs, &active, [left, mid, right], snap);
        let mut now = Vec::with_capacity(bound.len() / 2);
        for &[lo, up] in bound.as_chunks::<2>().0 {
            let (lower, upper) = (&segs[lo], &segs[up]);
            let (hl, hu) = (lower.height(mid), upper.height(mid));
            let area = (hu - hl) * width(0.5 * (hl + hu));
            for (s, on_left) in [(lower, lower.fwd), (upper, !upper.fwd)] {
                if let Some(side) = sides.get_mut(s.lp) {
                    side[usize::from(on_left)] += area;
                }
            }
            now.push(lo);
            if open[lo].is_some_and(|(u, _)| u == up) {
                continue;
            }
            if let Some((u, from)) = open[lo].replace((up, c)) {
                strips.push(Strip {
                    lower: lo,
                    upper: u,
                    c: [from, c],
                });
            }
        }
        for s in std::mem::replace(&mut live, now) {
            // Pairs come bottom to top, so a strip still open is found there.
            if live.contains(&s) {
                continue;
            }
            if let Some((u, from)) = open[s].take() {
                strips.push(Strip {
                    lower: s,
                    upper: u,
                    c: [from, c],
                });
            }
        }
    }
    for s in live {
        if let Some((u, from)) = open[s].take() {
            strips.push(Strip {
                lower: s,
                upper: u,
                c: [from, cols.len() - 1],
            });
        }
    }
    wrong += sides.iter().map(|s| s[0].min(s[1])).sum::<f64>();
    if wrong > CROSS * chart.size * chart.size {
        return Err(Unfilled::Crossing);
    }
    Ok(strips)
}

/// `active` without the pairs that bound nothing: a slit, a seam or a bridge to a
/// hole, which one loop walks both ways along the same line.
fn without_slits(segs: &[Seg], active: &[usize], at: [f64; 3], snap: f64) -> Vec<usize> {
    let gap = |s: usize, t: usize, a: f64| (segs[s].height(a) - segs[t].height(a)).abs();
    let mut out: Vec<usize> = Vec::with_capacity(active.len());
    for &t in active {
        // Its other walk is among the segments at this height, not always the last.
        let twin = (0..out.len())
            .rev()
            .take_while(|&i| gap(out[i], t, at[1]) <= snap)
            .find(|&i| {
                let s = out[i];
                segs[s].lp == segs[t].lp
                    && segs[s].fwd != segs[t].fwd
                    && at.iter().all(|&a| gap(s, t, a) <= snap)
            });
        match twin {
            Some(i) => {
                out.remove(i);
            }
            None => out.push(t),
        }
    }
    out
}

// ---------- vectors ----------

fn finite(p: &P3) -> bool {
    p.iter().all(|c| c.is_finite())
}

pub fn sub(a: P3, b: P3) -> P3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn add(a: P3, b: P3) -> P3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

pub fn mul(a: P3, s: f64) -> P3 {
    a.map(|c| c * s)
}

pub fn dot(a: P3, b: P3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross(a: P3, b: P3) -> P3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

pub fn norm(a: P3) -> f64 {
    dot(a, a).sqrt()
}

fn lerp(a: P3, b: P3, t: f64) -> P3 {
    add(mul(a, 1.0 - t), mul(b, t))
}

#[cfg(test)]
mod tests;
