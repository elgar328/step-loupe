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
//! A sphere or torus holds no straight lines, so `h` runs along its meridians and
//! the chart is cut along rows of constant `h`, low enough that the curve between
//! two of them shows no more than it does on an edge line. Each band is swept as
//! above, with the rows' parts inside the face as boundary; the bands on both sides
//! of a row share its vertices.
//!
//! A face is filled only when its boundary makes sense; `Unfilled` says why not.

mod net;

use net::{Beyond, Cuts, Laid, Patch};
use std::cmp::Ordering;
use std::collections::{BTreeMap, HashSet, VecDeque};
use step_io::scene::NurbsSurface;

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
    /// A torus of radii `major` and `minor`; a sphere when `major` is 0, and the
    /// outer lobe when `major < minor`. Where its tube crosses the axis the boundary
    /// tells which part the face is on, and without one `inner` does.
    Round {
        o: P3,
        z: P3,
        x: P3,
        major: f64,
        minor: f64,
        inner: bool,
    },
    /// Any other surface: the one `out` along the normal of a rational B-spline.
    Net {
        basis: Box<NurbsSurface>,
        out: f64,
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
    /// The boundary meets the apex, or a pole, where its angle there cannot be told, or is
    /// a point elsewhere.
    Apex,
    /// The boundary crosses itself.
    Crossing,
    /// The boundary does not close.
    Parity,
    /// The seam lies on the far side of the boundary. `fill` then turns the loops
    /// round, which settles it.
    Side,
    /// The face would take far more triangles, or steps, than any real one.
    Vast,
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
            Unfilled::Side => "boundary's direction contradicts its seam",
            Unfilled::Vast => "limit of this viewer: too large or too complex to fill",
            Unfilled::Empty => "no area",
        }
    }
}

const TURN: f64 = std::f64::consts::TAU;
/// Chart coordinates this close are one: radians, or by the face's size.
const SNAP: f64 = 1e-9;
/// Parameters found for points beside a B-spline surface are off by up to this, by the
/// face's size.
const SHAKE: f64 = 1e-7;
/// But no more than this by the face's width: a tall narrow face may have a hole that is
/// next to nothing by its height.
const SLIVER: f64 = 1e-3;
/// How far the boundary may lie off the surface, by the face's size.
const OFF: f64 = 1e-2;
/// How far a loop may miss the surface or its own next edge, by its size: files are
/// written to an accuracy that is much to a small loop.
pub const LOOSE: f64 = 5e-2;
/// The highest degree of a curve or a surface: step-io's `to_nurbs` gives no higher.
pub const MOST_DEGREE: usize = 60;
/// But no more than this by the radius the surface turns with: a long loop on a thin
/// rod would otherwise miss the rod altogether.
const BEND: f64 = 0.2;
/// How near the apex a point is the apex, by the face's size.
const AT_APEX: f64 = 1e-6;
/// The same on a round surface, for a corner of a loop: the angle of a point this near
/// tells nothing but how the file was rounded.
const AT_POLE: f64 = 1e-4;
/// The half angle below which a cone is a cylinder: over a face its radius changes by less
/// than this by the face's size, and its apex is too far away to measure from.
pub const NARROW: f64 = 1e-6;
/// The area that may lie on a loop's wrong side, by the square of the face's
/// size: the digits a file is written with can make a boundary overshoot a corner.
const CROSS: f64 = 1e-5;
/// The same for each loop by its own size, as with `LOOSE`.
const LOOP_CROSS: f64 = 1e-3;
/// But no more than this by the area it goes round, which is next to nothing in a
/// long thin loop.
const CROSSED: f64 = 0.1;
/// The widest step between two boundary points, in turns: past half a turn the
/// way round is ambiguous.
const STEP: f64 = 0.45;

/// Fill the part of `carrier` that `loops` bound. A loop is a closed polyline whose
/// last point does not repeat the first, or a single point (a cone's apex). Which
/// loop is the outer one does not matter, nor which way each is walked, save on a
/// `Round`: there each keeps the face on its left, seen from outside the surface,
/// and no loops at all mean the whole surface. `sag` is how far the edge lines
/// stray from their curves at most, 0 for no such bound.
pub fn fill(carrier: &Carrier, loops: &[Vec<P3>], sag: f64) -> Result<FaceMesh, Unfilled> {
    let mut size = extent(loops)?;
    if let Carrier::Round { major, minor, .. } = carrier {
        // Nothing but points: the whole surface.
        if loops.iter().all(|l| l.len() == 1) {
            size = 2.0 * (major.abs() + minor);
        }
    }
    if let Carrier::Net { basis, out } = carrier {
        return match fill_net((basis, *out), loops, size, sag) {
            // The flags may be wrong, as on a round surface.
            Err(Unfilled::Side | Unfilled::Winding) => {
                let back = |l: &Vec<P3>| l.iter().rev().copied().collect();
                fill_net(
                    (basis, *out),
                    &loops.iter().map(back).collect::<Vec<_>>(),
                    size,
                    sag,
                )
            }
            done => done,
        };
    }
    let mut surface = Surface::new(carrier, loops).ok_or(Unfilled::Surface)?;
    // Points alone bound nothing on the other surfaces.
    let points = !loops.is_empty() && loops.iter().all(|l| l.len() == 1);
    if points && !matches!(carrier, Carrier::Round { .. }) {
        return Err(Unfilled::Apex);
    }
    measurable(size)?;
    // Past the axis a torus's own normal turns round, and left with it.
    let turned = match (carrier, &surface.shape) {
        (Carrier::Round { major, .. }, Shape::Round { major: used, .. }) => major != used,
        _ => false,
    };
    let mut raw = boundary(&surface, carrier, loops, size, turned)?;
    let bands = if matches!(surface.shape, Shape::Round { .. }) {
        match round_bands(&mut surface, raw, size, sag, turned) {
            // A seam lies inside its face, whatever the file's flags say.
            Err(Unfilled::Side) => {
                surface = Surface::new(carrier, loops).ok_or(Unfilled::Surface)?;
                let raw = boundary(&surface, carrier, loops, size, !turned)?;
                round_bands(&mut surface, raw, size, sag, !turned)?
            }
            bands => bands?,
        }
    } else {
        if surface.turns() {
            raw = one_turn(raw);
        } else {
            raw = raw.into_iter().map(Raw::rightward).collect();
        }
        vec![Band {
            raw,
            rows: [None; 2],
        }]
    };
    let round = matches!(surface.shape, Shape::Round { .. });
    mesh_of(&surface, &bands, loops, size, round)
}

/// The triangles of the bands. `left` says that every loop has the face on its left.
fn mesh_of(
    surface: &Surface,
    bands: &[Band],
    loops: &[Vec<P3>],
    size: f64,
    left: bool,
) -> Result<FaceMesh, Unfilled> {
    let mut out = Out::default();
    let rows = bands.iter().flat_map(|b| b.rows).flatten().map(|r| r.0 + 1);
    out.rows.resize(rows.max().unwrap_or(0), Vec::new());
    let mut sides = Sides {
        area: vec![[0.0; 2]; loops.len()],
        crossed: 0.0,
        by_loop: vec![0.0; loops.len()],
        level: Vec::new(),
    };
    let mut done = Vec::with_capacity(bands.len());
    for band in bands {
        let mut chart = Chart::new(surface, size, band);
        let segs = chart.segments(&mut out, &band.raw);
        let strips = sweep(&chart, &segs, &mut sides)?;
        let corners = chart.corners(&mut out, &segs, &strips);
        done.push((chart, corners));
    }
    sides.check(loops, size, left)?;
    // Every band's vertices first, so that a row is complete before either side of
    // it reads its vertices.
    for (chart, corners) in done {
        chart.triangulate(&mut out, corners);
    }
    if out.mesh.tri.is_empty() {
        return Err(Unfilled::Empty);
    }
    Ok(out.mesh)
}

/// `fill` on a B-spline surface.
fn fill_net(
    (net, out): (&NurbsSurface, f64),
    loops: &[Vec<P3>],
    mut size: f64,
    sag: f64,
) -> Result<FaceMesh, Unfilled> {
    if loops.iter().all(|l| l.len() == 1) {
        size = extent(&net.control_points)? + 2.0 * out.abs();
    }
    measurable(size)?;
    let laid = net::lay_out(net, out, loops, size, MOST)?;
    let left = laid.by_flags;
    let (surface, bands) = net_bands(laid, size, sag)?;
    mesh_of(&surface, &bands, loops, size, left)
}

/// Whether a face has a size that can be reckoned with.
fn measurable(size: f64) -> Result<(), Unfilled> {
    if !size.is_finite() {
        return Err(Unfilled::Surface);
    }
    (size > 0.0).then_some(()).ok_or(Unfilled::Empty)
}

/// How far a loop of this size may miss what it should meet `at` some points, and never
/// less than `least`.
pub fn slack(carrier: Option<&Carrier>, at: &[P3], size: f64, least: f64) -> f64 {
    let radius = match carrier {
        Some(Carrier::Cylinder { r, .. }) => r.abs(),
        // The part of a tube within the axis it crosses is thinner than the tube.
        Some(Carrier::Round { major, minor, .. }) if major.abs() < *minor => minor - major.abs(),
        Some(Carrier::Round { minor, .. }) => minor.abs(),
        Some(Carrier::Cone { o, z, .. }) => {
            let from = |p: &P3| norm(cross(sub(*p, *o), *z));
            at.iter().map(from).fold(f64::INFINITY, f64::min)
        }
        // The triangles of the others follow the surface between the boundary's points.
        _ => f64::INFINITY,
    };
    (LOOSE * size).min(BEND * radius).max(least)
}

/// The area a loop goes round, seen from where that is most.
fn goes_round(lp: &[P3]) -> f64 {
    let around = lp
        .windows(2)
        .map(|w| cross(sub(w[0], lp[0]), sub(w[1], lp[0])));
    0.5 * norm(around.fold([0.0; 3], add))
}

/// The diagonal of the box around the loops, 0 without any.
fn extent<L: AsRef<[P3]>>(loops: impl AsRef<[L]>) -> Result<f64, Unfilled> {
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for p in loops.as_ref().iter().flat_map(AsRef::as_ref) {
        if !finite(p) {
            return Err(Unfilled::OffSurface);
        }
        for k in 0..3 {
            lo[k] = lo[k].min(p[k]);
            hi[k] = hi[k].max(p[k]);
        }
    }
    if lo[0] > hi[0] {
        return Ok(0.0);
    }
    let size = norm(sub(hi, lo));
    size.is_finite().then_some(size).ok_or(Unfilled::OffSurface)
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
    /// `h` runs around the tube, from `base`: closed when the tube clears the axis,
    /// else between the two points where it meets it.
    Round {
        major: f64,
        minor: f64,
        base: f64,
    },
    Net(Box<Patch>),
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
            // It has no frame, and a layout of its own.
            Carrier::Net { .. } => return None,
            Carrier::Plane { o, z, x } => (o, z, x, Shape::Plane),
            Carrier::Cylinder { o, z, x, r } => {
                if !r.is_finite() || r <= 0.0 {
                    return None;
                }
                (o, z, x, Shape::Cylinder { r })
            }
            Carrier::Cone { o, z, x, r, half } => {
                if half.abs() < NARROW {
                    let along = loops.iter().flatten().map(|p| dot(sub(*p, o), z));
                    let points = loops.iter().map(Vec::len).sum::<usize>().max(1);
                    let r = r + along.sum::<f64>() / points as f64 * half.tan();
                    return Surface::new(&Carrier::Cylinder { o, z, x, r }, loops);
                }
                // A radius that is no number leaves no apex, which is checked below.
                if r < 0.0 || half.is_nan() || half.abs() > TURN / 4.0 + SNAP {
                    return None;
                }
                let z = mul(z, half.signum());
                // Past a right angle by its last digit it would open the other way.
                let half = half.abs().min(TURN / 4.0);
                let o = sub(o, mul(z, r / half.tan()));
                let along: f64 = loops.iter().flatten().map(|p| dot(sub(*p, o), z)).sum();
                let (sin, cos) = half.sin_cos();
                let side = if along < 0.0 { -1.0 } else { 1.0 };
                (o, z, x, Shape::Cone { sin, cos, side })
            }
            Carrier::Round {
                o,
                z,
                x,
                major,
                minor,
                inner,
            } => {
                let r = major + minor;
                if !(r.is_finite() && r > 0.0 && minor > 0.0) {
                    return None;
                }
                // A tube wider than its ring crosses the axis: the part within is the
                // same surface with the ring's radius negative.
                let off = |major: f64| -> f64 {
                    loops
                        .iter()
                        .flatten()
                        .map(|p| {
                            let d = sub(*p, o);
                            let up = dot(d, z);
                            (length(norm(sub(d, mul(z, up))) - major, up) - minor).abs()
                        })
                        .sum()
                };
                let crosses = major != 0.0 && major.abs() < minor;
                let other = crosses
                    && if loops.iter().all(|l| l.len() == 1) {
                        inner && major > 0.0
                    } else {
                        off(-major) < off(major)
                    };
                let major = if other { -major } else { major };
                // A sphere has no axis of its own: any clear of the boundary will do.
                let (z, x) = if major == 0.0 {
                    clear_axis(o, z, x, loops)
                } else {
                    (z, x)
                };
                (
                    o,
                    z,
                    x,
                    Shape::Round {
                        major,
                        minor,
                        base: 0.0,
                    },
                )
            }
        };
        let y = cross(z, x);
        (finite(&o) && finite(&x) && finite(&z)).then_some(Surface { o, x, y, z, shape })
    }

    /// Whether `a` is an angle, so that a turn leads back to the start.
    fn turns(&self) -> bool {
        match &self.shape {
            Shape::Plane => false,
            Shape::Net(patch) => patch.closed[0],
            _ => true,
        }
    }

    /// The height of a turn, where `h` leads back to its start.
    fn rise(&self) -> Option<f64> {
        match &self.shape {
            Shape::Round { major, minor, .. } if *major > minor * (1.0 + 1e-9) => {
                Some(TURN * minor)
            }
            Shape::Net(patch) if patch.closed[1] => Some(patch.rise),
            _ => None,
        }
    }

    /// The heights of a tube's two poles, where it crosses or touches the axis.
    fn ends(&self) -> Option<[f64; 2]> {
        match self.shape {
            Shape::Round { major, minor, .. } if self.rise().is_none() => {
                let end = minor * (-major / minor).max(-1.0).acos();
                Some([-end, end])
            }
            _ => None,
        }
    }

    /// Take the points of a loop next to a pole for the pole, where the loop comes from
    /// farther away and leaves again.
    fn poles(&self, lp: &[P3], at: &mut [At], size: f64) {
        let Some(ends) = self.ends() else {
            return;
        };
        // Not from the axis: a tube that only touches it stays close to it for long.
        let ends = ends.map(|h| self.point(0.0, h));
        let near = |p: &P3| ends.iter().any(|e| norm(sub(*p, *e)) <= AT_POLE * size);
        if !lp.iter().all(near) {
            for (at, _) in at.iter_mut().zip(lp).filter(|(_, p)| near(p)) {
                *at = At::Apex;
            }
        }
    }

    /// Which of the poles a loop is at in `points`, 0 below and 1 above, between points at
    /// the heights `beside`.
    fn pole(&self, points: &[P3], beside: [f64; 2], size: f64) -> Option<usize> {
        let ends = self.ends()?.map(|h| self.point(0.0, h));
        // A tube that only touches the axis has both at one point, seen from two sides.
        let up = if norm(sub(ends[0], ends[1])) <= 2.0 * AT_POLE * size {
            beside.map(|h| (h != 0.0).then_some(h > 0.0)).to_vec()
        } else {
            let up = |p: &P3| Some(norm(sub(*p, ends[1])) < norm(sub(*p, ends[0])));
            points.iter().map(up).collect()
        };
        let first = (*up.first()?)?;
        up.iter()
            .all(|u| *u == Some(first))
            .then_some(usize::from(first))
    }

    /// The surface's point at chart coordinates; only one with rows is asked.
    fn point(&self, a: f64, h: f64) -> P3 {
        if let Shape::Net(patch) = &self.shape {
            return patch.point(a, h);
        }
        let Shape::Round { major, minor, base } = self.shape else {
            return self.o;
        };
        let (s, c) = a.sin_cos();
        let (st, ct) = ((h + base) / minor).sin_cos();
        let out = add(mul(self.x, c), mul(self.y, s));
        add(
            self.o,
            add(mul(out, major + minor * ct), mul(self.z, minor * st)),
        )
    }

    /// The chart coordinates of a boundary point.
    fn place(&self, p: P3, size: f64, off: f64) -> Result<At, Unfilled> {
        let d = sub(p, self.o);
        let (px, py, pz) = (dot(d, self.x), dot(d, self.y), dot(d, self.z));
        let rho = length(px, py);
        let (away, a, h) = match self.shape {
            Shape::Net(_) => return Err(Unfilled::Surface),
            Shape::Plane => (pz, px, py),
            Shape::Cylinder { r } => (rho - r, py.atan2(px), pz),
            Shape::Cone { sin, cos, side } => {
                if norm(d) <= AT_APEX * size {
                    return Ok(At::Apex);
                }
                let w = pz * side;
                (
                    rho * cos - w * sin,
                    (py * side).atan2(px * side),
                    side * (w * cos + rho * sin),
                )
            }
            Shape::Round { major, minor, .. } => {
                let u = rho - major;
                let away = length(u, pz) - minor;
                if rho <= AT_APEX * size && away.abs() <= off {
                    return Ok(At::Apex);
                }
                (away, py.atan2(px), pz.atan2(u) * minor)
            }
        };
        if away.abs() <= off && a.is_finite() && h.is_finite() {
            Ok(At::Chart(a, h))
        } else {
            Err(Unfilled::OffSurface)
        }
    }

    fn normal(&self, a: f64, h: f64) -> P3 {
        if let Shape::Net(patch) = &self.shape {
            return patch.normal(a, h);
        }
        let (s, c) = a.sin_cos();
        let out = add(mul(self.x, c), mul(self.y, s));
        match self.shape {
            Shape::Plane | Shape::Net(_) => self.z,
            Shape::Cylinder { .. } => out,
            Shape::Cone { sin, cos, .. } => sub(mul(out, cos), mul(self.z, sin)),
            Shape::Round { minor, base, .. } => {
                let (st, ct) = ((h + base) / minor).sin_cos();
                add(mul(out, ct), mul(self.z, st))
            }
        }
    }

    /// The length on the surface of a unit step in `a`, by that of one in `h`.
    fn slope(&self, a: f64, h: f64) -> f64 {
        match &self.shape {
            Shape::Net(patch) => {
                let [along, up] = patch.stretch(a, h);
                along / up.max(1e-6)
            }
            _ => self.across(a, h),
        }
    }

    /// The area on the surface of a unit step in `a` and one in `h`.
    fn across(&self, a: f64, h: f64) -> f64 {
        match &self.shape {
            Shape::Net(patch) => {
                let [along, up] = patch.stretch(a, h);
                along * up
            }
            Shape::Plane => 1.0,
            Shape::Cylinder { r } => *r,
            Shape::Cone { sin, .. } => h.abs() * sin,
            Shape::Round { major, minor, base } => {
                (major + minor * ((h + base) / minor).cos()).abs()
            }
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
    /// Whether the loop walks the very same piece back: an edge used twice.
    twice: bool,
}

impl Raw {
    fn new((a0, h0, p0): (f64, f64, P3), (a1, h1, p1): (f64, f64, P3), lp: usize) -> Raw {
        Raw {
            a: [a0, a1],
            h: [h0, h1],
            p: [p0, p1],
            lp,
            fwd: true,
            twice: false,
        }
    }

    fn rightward(mut self) -> Raw {
        if self.a[0] > self.a[1] {
            self.a.reverse();
            self.h.reverse();
            self.p.reverse();
            self.fwd = !self.fwd;
        }
        self
    }
}

/// The loops' pieces, with the angle followed continuously along each loop. `flip` says
/// that the face is on their right.
fn boundary(
    surface: &Surface,
    carrier: &Carrier,
    loops: &[Vec<P3>],
    size: f64,
    flip: bool,
) -> Result<Vec<Raw>, Unfilled> {
    // The angle nearest to `from` that points the way `a` does.
    let follow = |turn: Option<f64>, from: f64, a: f64| {
        let Some(turn) = turn else {
            return Ok(a);
        };
        let d = (a - from + turn / 2.0).rem_euclid(turn) - turn / 2.0;
        if d.abs() > STEP * turn {
            return Err(Unfilled::Winding);
        }
        Ok(from + d)
    };
    let apex = surface.o;
    let around = surface.turns().then_some(TURN);
    let rise = surface.rise();
    let round = matches!(surface.shape, Shape::Round { .. });
    // How often the loops go around, signed, in `a` and `h`.
    let mut net = [0.0f64; 2];
    let mut raw = Vec::new();
    // Loops going once around the axis.
    let mut rims = 0;
    let mut visits = Vec::new();
    for (li, lp) in loops.iter().enumerate() {
        let n = lp.len();
        let mut at = Vec::with_capacity(n);
        let long = extent([lp])?;
        for p in lp {
            let off = slack(Some(carrier), &[*p], long, OFF * size);
            at.push(surface.place(*p, size, off)?);
        }
        surface.poles(lp, &mut at, size);
        let is_apex = |i: usize| matches!(at[i % n], At::Apex);
        if n == 1 && (round || is_apex(0)) {
            continue;
        }
        if round && (0..n).any(is_apex) {
            let go = |from, a| follow(around, from, a);
            raw.extend(past_poles(surface, lp, &at, li, size, &mut visits, go)?);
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
            let (a, h) = match walk.last() {
                Some(prev) => (follow(around, prev.0, a)?, follow(rise, prev.1, h)?),
                None => (a, h),
            };
            walk.push((a, h, lp[i % n]));
        }
        let (Some(&head), Some(&tail)) = (walk.first(), walk.last()) else {
            return Err(Unfilled::Apex);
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
            let end = follow(around, tail.0, head.0)?;
            let top = follow(rise, tail.1, head.1)?;
            if round {
                let turns = [
                    (end - head.0) / TURN,
                    rise.map_or(0.0, |r| (top - head.1) / r),
                ];
                for k in 0..2 {
                    net[k] += turns[k].round();
                }
            }
            match ((end - head.0) / TURN).round().abs() {
                _ if !surface.turns() => {}
                0.0 => {}
                1.0 => rims += 1,
                _ => return Err(Unfilled::Winding),
            }
            raw.push(Raw::new(tail, (end, top, head.2), li));
        }
    }
    if round {
        // Before the pieces along a pole: those of one loop may join the same two points
        // both ways, and are no seam.
        mark_seams(&mut raw);
    }
    if let Some(ends) = surface.ends() {
        raw.extend(along_poles(&visits, ends, flip));
    }
    if round {
        // Rims facing the same way bound nothing; a rim's far side is a pole.
        if net[0].abs() > if rise.is_some() { 0.0 } else { 1.0 } || net[1] != 0.0 {
            return Err(Unfilled::Winding);
        }
    } else if rims % 2 == 1 {
        // One rim around a cone: the face closes at the apex.
        if !matches!(surface.shape, Shape::Cone { .. }) {
            return Err(Unfilled::Winding);
        }
        raw.push(Raw::new((0.0, 0.0, apex), (TURN, 0.0, apex), NO_LOOP));
    }
    Ok(raw)
}

/// A loop at a pole of a round surface: where it comes in and where it leaves.
struct Visit {
    /// 0 for the lower pole, 1 for the upper.
    pole: usize,
    a: [f64; 2],
    points: Vec<P3>,
    lp: usize,
}

/// The pieces of a loop with corners at the poles of a round surface, up to them and
/// down again. What lies between is left to `along_poles`.
fn past_poles(
    surface: &Surface,
    lp: &[P3],
    at: &[At],
    li: usize,
    size: f64,
    visits: &mut Vec<Visit>,
    follow: impl Fn(f64, f64) -> Result<f64, Unfilled>,
) -> Result<Vec<Raw>, Unfilled> {
    let n = lp.len();
    let ends = surface.ends().ok_or(Unfilled::Apex)?;
    let leaves = |i: usize| match (&at[i], &at[(i + 1) % n]) {
        (At::Apex, At::Chart(a, h)) => Some((i + 1, *a, *h)),
        _ => None,
    };
    let (first, a, h) = (0..n).find_map(leaves).ok_or(Unfilled::Apex)?;
    let mut out: Vec<Raw> = Vec::with_capacity(n + 4);
    let mut last = (a, h, lp[first % n]);
    // The pole's points passed since `last`.
    let mut points: Vec<P3> = Vec::new();
    for k in 1..=n {
        let i = (first + k) % n;
        let mut next = match at[i] {
            At::Apex => {
                points.push(lp[i]);
                continue;
            }
            At::Chart(a, h) => (a, h, lp[i]),
        };
        if let (Some(&p), Some(&q)) = (points.first(), points.last()) {
            let pole = surface.pole(&points, [last.1, next.1], size);
            let pole = pole.ok_or(Unfilled::Apex)?;
            let end = ends[pole];
            out.push(Raw::new(last, (last.0, end, p), li));
            out.push(Raw::new((next.0, end, q), next, li));
            visits.push(Visit {
                pole,
                a: [last.0, next.0],
                points: std::mem::take(&mut points),
                lp: li,
            });
        } else {
            next.0 = follow(last.0, next.0)?;
            out.push(Raw::new(last, next, li));
        }
        last = next;
    }
    Ok(out)
}

/// The pieces along the poles, whose heights are `ends`: a pole is one point at every
/// angle, and the boundary runs along it wherever the face reaches it. So each side that
/// comes in goes on to the next that leaves on the face's side, be it of another loop.
fn along_poles(visits: &[Visit], ends: [f64; 2], flip: bool) -> Vec<Raw> {
    let mut out = Vec::new();
    for (pole, h) in ends.into_iter().enumerate() {
        // With the face on its left a loop turns right at the lower pole, left at the upper.
        let sign = if (pole == 0) != flip { 1.0 } else { -1.0 };
        let at = |a: f64| (sign * a).rem_euclid(TURN);
        let here = visits.iter().filter(|v| v.pole == pole);
        let mut sides: Vec<(f64, bool, &Visit)> = here
            .flat_map(|v| [(at(v.a[0]), true, v), (at(v.a[1]), false, v)])
            .collect();
        sides.sort_by(|s, t| s.0.total_cmp(&t.0));
        // How many sides more have come in than left past each, and how far that holds.
        let mut open = 0i64;
        let mut wide: BTreeMap<i64, (f64, usize)> = BTreeMap::new();
        for (i, s) in sides.iter().enumerate() {
            open += if s.1 { 1 } else { -1 };
            let next = (i + 1) % sides.len();
            wide.entry(open).or_insert((0.0, next)).0 += (sides[next].0 - s.0).rem_euclid(TURN);
        }
        // The face is there or not, one and none, but where sides that should meet overlap.
        let both = |k: i64| wide[&k].0 + wide.get(&(k + 1)).map_or(0.0, |w| w.0);
        let none = wide.keys().max_by(|k, l| both(**k).total_cmp(&both(**l)));
        sides.rotate_left(none.map_or(0, |k| wide[k].1));
        // Sides that wait for one to leave, and for one to come in: these are gone back to.
        let (mut came, mut left) = (VecDeque::new(), VecDeque::new());
        for (a, comes, v) in sides {
            let (mine, other) = if comes {
                (&mut came, &mut left)
            } else {
                (&mut left, &mut came)
            };
            let Some((b, w)) = other.pop_front() else {
                mine.push_back((a, v));
                continue;
            };
            let past = (a - b).rem_euclid(TURN);
            let (from, on, to, wide) = if comes {
                (a, v, w, -past)
            } else {
                (b, w, v, past)
            };
            // The points passed at the pole evenly, and the one the other side leaves from.
            let points = on.points.iter().chain(to.points.last());
            let steps = on.points.len().max(2) - 1;
            let mut last: Option<(f64, f64, P3)> = None;
            for (j, p) in points.enumerate() {
                let part = (j as f64 / steps as f64).min(1.0);
                let next = (sign * (from + wide * part), h, *p);
                out.extend(last.map(|last| Raw::new(last, next, on.lp)));
                last = Some(next);
            }
        }
    }
    out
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

/// The pieces cut where the coordinate `of` is one of `at`, which rise.
fn split(
    raw: Vec<Raw>,
    at: &[f64],
    of: fn(&mut Raw) -> &mut [f64; 2],
) -> Result<Vec<Raw>, Unfilled> {
    let mut out = Vec::with_capacity(raw.len() + 8);
    for mut s in raw {
        let [from, to] = *of(&mut s);
        let first = at.partition_point(|c| *c <= from.min(to));
        for &c in at[first..].iter().take_while(|c| **c < from.max(to)) {
            let [from, to] = *of(&mut s);
            let t = (c - from) / (to - from);
            let mut rest = s;
            let mid = |v: [f64; 2]| v[0] + (v[1] - v[0]) * t;
            (s.a[1], s.h[1], s.p[1]) = (mid(s.a), mid(s.h), lerp(s.p[0], s.p[1], t));
            of(&mut s)[1] = c;
            (rest.a[0], rest.h[0], rest.p[0]) = (s.a[1], s.h[1], s.p[1]);
            // On with the part that holds the places still to come.
            if from < to {
                (s, rest) = (rest, s);
            }
            out.push(rest);
            if out.len() > 2 * MOST {
                return Err(Unfilled::Vast);
            }
        }
        out.push(s);
    }
    Ok(out)
}

// ---------- a round surface: rows and bands ----------

/// Angles this close are one: on a large surface, by its radius.
fn turn_snap(surface: &Surface, size: f64) -> f64 {
    match &surface.shape {
        Shape::Round { major, minor, .. } => SNAP.min(SNAP * size / (major + minor)),
        Shape::Net(patch) if patch.closed[0] => SNAP.min(SNAP * size / patch.unit),
        // There `a` is a length.
        Shape::Net(_) => SNAP * size,
        _ => SNAP,
    }
}

/// Heights this close are one: around a tube, by no more than the tube.
fn rise_snap(surface: &Surface, size: f64) -> f64 {
    match surface.shape {
        Shape::Round { minor, .. } => SNAP * size.min(minor),
        _ => SNAP * size,
    }
}

/// More points in a boundary, more rows, or more pieces of either than this and the
/// face is not real. Nothing that a face makes may grow past it: a file of a few
/// kilobytes can ask for any number of them.
pub const MOST: usize = 1_000_000;

/// The most the edge lines turn from one point to the next, about.
const LINE_STEP: f64 = 0.08;
/// How far a triangle inside the face may stray from the surface, by the edge
/// lines' own bound: finer costs triangles and brings the area no closer.
const INNER_SAG: f64 = 4.0;
/// The same by the smaller of the two radii: a coarser narrow fillet crinkles
/// between its two edges.
const INNER: f64 = 5e-3;

/// The angle between two points inside the face, on a circle of radius `r` lying in
/// a surface whose smaller radius is `least`. `sag` bounds how far the edge lines
/// stray from their curves; 0 for no bound.
fn step(r: f64, least: f64, sag: f64) -> f64 {
    // The angle whose chord strays that far from the circle.
    let chord = |off: f64| (8.0 * off / r).sqrt();
    let (mut edge, mut off) = (LINE_STEP, INNER * least);
    if sag > 0.0 {
        edge = edge.min(chord(sag));
        off = off.min(INNER_SAG * sag);
    }
    edge.max(chord(off))
}

/// The axis, and a direction square to it, whose two poles lie farthest from the
/// boundary: the file's own if that will do.
fn clear_axis(o: P3, z: P3, x: P3, loops: &[Vec<P3>]) -> (P3, P3) {
    let y = cross(z, x);
    let clear = |d: P3| {
        let worst = loops.iter().filter(|l| l.len() > 1).flatten().map(|p| {
            let v = sub(*p, o);
            dot(v, d).abs() / norm(v)
        });
        worst.fold(0.0, f64::max)
    };
    let mut best = (clear(z), z, x);
    if best.0 > 0.9 {
        for i in -2..=2 {
            for j in -2..=2 {
                for k in 0..=2 {
                    let v = add(
                        add(mul(x, f64::from(i)), mul(y, f64::from(j))),
                        mul(z, f64::from(k)),
                    );
                    if norm(v) == 0.0 {
                        continue;
                    }
                    let d = mul(v, 1.0 / norm(v));
                    let c = clear(d);
                    if c < best.0 {
                        let side = if d[0].abs() < 0.6 {
                            [1.0, 0.0, 0.0]
                        } else {
                            [0.0, 1.0, 0.0]
                        };
                        let e = sub(side, mul(d, dot(side, d)));
                        best = (c, d, mul(e, 1.0 / norm(e)));
                    }
                }
            }
        }
    }
    (best.1, best.2)
}

/// The middle of the widest gap between `at`, which run around `turn`.
fn widest_gap(mut at: Vec<f64>, turn: f64) -> f64 {
    for v in &mut at {
        *v = v.rem_euclid(turn);
    }
    at.sort_by(f64::total_cmp);
    let (Some(&first), Some(&last)) = (at.first(), at.last()) else {
        return 0.0;
    };
    let mut best = (first + turn - last, last);
    for w in at.windows(2) {
        if w[1] - w[0] > best.0 {
            best = (w[1] - w[0], w[0]);
        }
    }
    best.1 + 0.5 * best.0
}

/// Where the boundary passes a row: at `a`, going up or down.
#[derive(Clone, Copy)]
struct Pass {
    a: f64,
    up: bool,
    p: P3,
    lp: usize,
}

/// Mark the pieces that one loop walks both ways. A tip past a corner comes close
/// to that, but only an edge used twice has the very same points.
fn mark_seams(raw: &mut [Raw]) {
    let key = |s: &Raw, i: usize, j: usize| (s.lp, [s.p[i], s.p[j]].map(|p| p.map(f64::to_bits)));
    let all: HashSet<_> = raw.iter().map(|s| key(s, 0, 1)).collect();
    for s in raw {
        s.twice = s.p[0] != s.p[1] && all.contains(&key(s, 1, 0));
    }
}

/// The middle of the widest gap that the sorted `hs` leave between `lo` and `hi`, or
/// `h` if there is none.
fn clear_of(hs: &[f64], h: f64, [lo, hi]: [f64; 2]) -> f64 {
    let i = hs.partition_point(|v| *v < lo);
    let mut best = (0.0, h);
    let mut from = lo;
    for v in hs[i..].iter().copied().take_while(|v| *v < hi).chain([hi]) {
        if v - from > best.0 {
            best = (v - from, 0.5 * (from + v));
        }
        from = v;
    }
    best.1
}

/// The heights that cut a face lying from `bottom` to `top` into about `n` even
/// steps, each moved between the boundary's points. Where the face does not reach
/// there are none.
fn place_rows(
    raw: &[Raw],
    face: &Upright,
    [bottom, top]: [f64; 2],
    n: f64,
    closed: bool,
) -> Result<Vec<f64>, Unfilled> {
    let mut hs: Vec<f64> = raw
        .iter()
        .flat_map(|s| s.h)
        .map(|h| if closed && h > top { h - top } else { h })
        .collect();
    hs.sort_by(f64::total_cmp);
    let high = (top - bottom) / n;
    let mut rows = vec![bottom];
    let (first, last) = (
        hs.first().copied().unwrap_or(top),
        hs.last().copied().unwrap_or(top),
    );
    let mut k = 1.0;
    while k < n {
        let h = bottom + k * high;
        // Past the boundary's ends the face is all there or not at all.
        if h < first - high && !face.inside(h, closed) {
            k = ((first - bottom) / high - 1.0).floor().max(k + 1.0);
            continue;
        }
        if h > last + high && !face.inside(h, closed) {
            break;
        }
        rows.push(clear_of(&hs, h, [h - 0.3 * high, h + 0.3 * high]));
        if rows.len() > MOST {
            return Err(Unfilled::Vast);
        }
        k += 1.0;
    }
    rows.push(top);
    Ok(rows)
}

/// A band's pieces of the boundary, for every band.
type Pieces = Vec<Vec<Raw>>;

/// The boundary's pieces cut at the rows they pass, by band, and those passes, by
/// row.
fn cut_at_rows(
    raw: &[Raw],
    rows: &[f64],
    closed: bool,
) -> Result<(Pieces, Vec<Vec<Pass>>), Unfilled> {
    let count = rows.len() - 1;
    let mut bands: Vec<Vec<Raw>> = vec![Vec::new(); count];
    let mut passes: Vec<Vec<Pass>> = vec![Vec::new(); count + 1];
    let mut cuts = 0;
    for s in raw {
        let up = s.h[1] >= s.h[0];
        let (lo, hi) = (s.h[0].min(s.h[1]), s.h[0].max(s.h[1]));
        // From the lower end upwards; past a closed tube's cut it goes on from 0.
        let ends = if up { [0, 1] } else { [1, 0] };
        let at = |h: f64| {
            let t = if hi > lo { (h - lo) / (hi - lo) } else { 0.0 };
            let [i, j] = ends;
            (s.a[i] + (s.a[j] - s.a[i]) * t, lerp(s.p[i], s.p[j], t))
        };
        let mut lift = 0.0;
        let mut i = rows.partition_point(|r| *r < lo).max(1) - 1;
        if i + 1 < rows.len() && rows[i + 1] <= lo {
            i += 1;
        }
        let mut from = (s.a[ends[0]], lo, s.p[ends[0]]);
        loop {
            if i >= count {
                if !closed {
                    return Err(Unfilled::OffSurface);
                }
                i = 0;
                lift += rows[count];
            }
            let above = rows[i + 1] + lift;
            let (to, last) = if hi < above {
                ((s.a[ends[1]], hi, s.p[ends[1]]), true)
            } else {
                let (a, p) = at(above);
                ((a, above, p), false)
            };
            let ab = [(from.0, from.1 - lift, from.2), (to.0, to.1 - lift, to.2)];
            let [l, r] = if up { ab } else { [ab[1], ab[0]] };
            bands[i].push(Raw {
                a: [l.0, r.0],
                h: [l.1, r.1],
                p: [l.2, r.2],
                lp: s.lp,
                fwd: s.fwd,
                twice: s.twice,
            });
            if last {
                break;
            }
            cuts += 1;
            if cuts > MOST {
                return Err(Unfilled::Vast);
            }
            passes[i + 1].push(Pass {
                a: to.0,
                up: up == s.fwd,
                p: to.2,
                lp: s.lp,
            });
            from = to;
            i += 1;
        }
    }
    if closed {
        passes[0] = passes[count].clone();
    }
    Ok((bands, passes))
}

/// A round face cut along rows of constant `h` into bands no higher than a chord
/// may be, each with the pieces of its two rows inside the face as its boundary.
/// Loops keep the face on their left, seen from outside the surface.
fn round_bands(
    surface: &mut Surface,
    mut raw: Vec<Raw>,
    size: f64,
    sag: f64,
    flip: bool,
) -> Result<Vec<Band>, Unfilled> {
    let Shape::Round { major, minor, .. } = surface.shape else {
        return Err(Unfilled::Surface);
    };
    // Past this the face's points are no longer told apart.
    if major.abs() + minor > 1e12 * size {
        return Err(Unfilled::Vast);
    }
    let rise = surface.rise();
    // Angles start, and a closed tube is cut, where the boundary has no points.
    let a0 = widest_gap(raw.iter().map(|s| s.a[0]).collect(), TURN);
    let (s0, c0) = a0.sin_cos();
    let x = add(mul(surface.x, c0), mul(surface.y, s0));
    surface.y = sub(mul(surface.y, c0), mul(surface.x, s0));
    surface.x = x;
    let mut low = 0.0;
    if let Some(turn) = rise {
        low = widest_gap(raw.iter().map(|s| s.h[0]).collect(), turn);
        surface.shape = Shape::Round {
            major,
            minor,
            base: low,
        };
    }
    for s in &mut raw {
        s.fwd ^= flip;
        s.a = s.a.map(|a| a - a0);
        s.h = s.h.map(|h| h - low);
    }
    let mut raw = one_turn(raw);
    // One angle reckoned twice, a turn apart or along a pole, is off by its rounding. On a
    // surface vast against the face that is more than `turn_snap` allows for.
    let off = 4.0 * f64::EPSILON * TURN;
    if turn_snap(surface, size) < off {
        level(&mut raw, off, Some(TURN), |s| &mut s.a);
    }
    let (bottom, top) = match rise {
        Some(turn) => (0.0, turn),
        None => {
            let [bottom, top] = surface.ends().ok_or(Unfilled::Surface)?;
            (bottom, top)
        }
    };
    for s in &mut raw {
        if let Some(turn) = rise {
            let k = (s.h[0].min(s.h[1]) / turn).floor() * turn;
            s.h = s.h.map(|h| (h - k).max(0.0));
        } else {
            // Close to the axis a point a little off the surface may lie past its end.
            // Less than the face is long, but not lost in the heights' own rounding.
            let past = (1e-6 * (top - bottom).min(size)).max(1e-14 * (top - bottom));
            s.h = s.h.map(|h| h.clamp(bottom + past, top - past));
        }
    }
    let face = Upright::find(&raw, rise_snap(surface, size), rise);
    // Of the tube, or of a needle within the axis' crossing where it is widest.
    let least = minor.min(major + minor);
    let steps = (top - bottom) / (minor * step(minor, least, sag));
    let closed = rise.is_some();
    let rows = place_rows(&raw, &face, [bottom, top], steps.ceil().max(3.0), closed)?;
    let wide = TURN / (TURN / step(major + minor, least, sag)).ceil();
    let known = |h: f64| (face.a, face.inside(h, closed));
    bands_between(surface, &raw, &rows, size, &Ticks::Even(wide), known, true)
}

/// Where a row's part inside the face is cut.
enum Ticks {
    /// Every so far.
    Even(f64),
    At(Vec<f64>),
}

impl Ticks {
    /// About how many there are between two places.
    fn count(&self, from: f64, to: f64) -> f64 {
        match self {
            Ticks::Even(wide) => (to - from) / wide,
            Ticks::At(all) => {
                let before = |to: f64| all.partition_point(|t| *t < to);
                before(to).saturating_sub(before(from)) as f64
            }
        }
    }

    /// Those between two places, none close to either.
    fn between(&self, from: f64, to: f64) -> Vec<f64> {
        match self {
            Ticks::Even(wide) => {
                let mut out = Vec::new();
                let mut k = (from / wide + 0.3).ceil();
                while k * wide < to - 0.3 * wide {
                    out.push(k * wide);
                    k += 1.0;
                }
                out
            }
            Ticks::At(all) => {
                let i = all.partition_point(|t| *t <= from);
                let j = all.partition_point(|t| *t < to);
                let mut some = &all[i.min(j)..j];
                // The first and last give way to the ends when these are nearer to them
                // than a third of the step beyond.
                while let [first, rest @ ..] = some {
                    let next = rest.first().copied().unwrap_or(to);
                    if first - from >= 0.3 * (next - first) {
                        break;
                    }
                    some = rest;
                }
                while let [rest @ .., last] = some {
                    let next = rest.last().copied().unwrap_or(from);
                    if to - last >= 0.3 * (last - next) {
                        break;
                    }
                    some = rest;
                }
                some.to_vec()
            }
        }
    }
}

/// The face between the rows, each band with the pieces of its two rows inside the
/// face. `known` tells a place on a row and whether it is inside. With `vote` the
/// seams must lie in the face.
fn bands_between(
    surface: &Surface,
    raw: &[Raw],
    rows: &[f64],
    size: f64,
    ticks: &Ticks,
    known: impl Fn(f64) -> (Option<f64>, bool),
    vote: bool,
) -> Result<Vec<Band>, Unfilled> {
    let closed = surface.rise().is_some();
    let count = rows.len() - 1;
    let (bands, mut passes) = cut_at_rows(raw, rows, closed)?;
    let snap = turn_snap(surface, size);
    let mut cells = 0;
    let mut lines = Vec::with_capacity(count + 1);
    // Rows whose passes go against what `known` says, and with it.
    let mut ways = [0; 2];
    for (i, list) in passes.iter_mut().enumerate() {
        let h = rows[i];
        without_seams(list, 2.0 * snap);
        let inside = starts_inside(list, known(h));
        // Whether the boundary's own direction says so too.
        let agree = list.iter().enumerate();
        let agree = agree.filter(|(i, p)| p.up == (inside == (i % 2 == 0)));
        match (2 * agree.count()).cmp(&list.len()) {
            Ordering::Less => ways[0] += 1,
            Ordering::Equal => {}
            Ordering::Greater => ways[1] += 1,
        }
        let pieces = row_pieces(surface, h, list, inside, ticks, MOST - cells)?;
        cells += pieces.len();
        lines.push(pieces);
    }
    // The place `known` looked at may lie between the two sides of a seam, drawn by
    // points of their own: then it tells the wrong side of all the rest.
    if vote && ways[0] > ways[1] {
        return Err(Unfilled::Crossing);
    }
    // Seams found outside and inside the face.
    let mut votes = [0; 2];
    for (band, line) in bands.iter().zip(&lines) {
        for s in band.iter().filter(|s| s.twice) {
            votes[usize::from(seam_inside(s, band, line, 4.0 * snap))] += 1;
        }
    }
    if vote && votes[0] > votes[1] {
        return Err(Unfilled::Side);
    }
    Ok(bands
        .into_iter()
        .enumerate()
        .map(|(i, mut raw)| {
            raw.extend_from_slice(&lines[i]);
            raw.extend_from_slice(&lines[i + 1]);
            let above = if closed && i + 1 == count { 0 } else { i + 1 };
            Band {
                raw,
                rows: [Some((i, rows[i])), Some((above, rows[i + 1]))],
            }
        })
        .filter(|b| !b.raw.is_empty())
        .collect())
}

/// A B-spline face cut into bands, or whole if straight lines cross it one way.
fn net_bands(laid: Laid, size: f64, sag: f64) -> Result<(Surface, Vec<Band>), Unfilled> {
    let Laid {
        mut patch,
        mut raw,
        by_flags,
    } = laid;
    mark_seams(&mut raw);
    // Closed directions start where the boundary has no points.
    let mut start = [0.0; 2];
    if patch.closed[0] {
        start[0] = widest_gap(raw.iter().map(|s| s.a[0]).collect(), TURN).rem_euclid(TURN);
    }
    let rise = patch.closed[1].then_some(patch.rise);
    if let Some(turn) = rise {
        start[1] = widest_gap(raw.iter().map(|s| s.h[0]).collect(), turn).rem_euclid(turn);
    }
    patch.shift(start);
    for s in &mut raw {
        s.a = s.a.map(|a| a - start[0]);
        s.h = s.h.map(|h| h - start[1]);
    }
    let surface = |patch: Patch| Surface {
        o: [0.0; 3],
        x: [1.0, 0.0, 0.0],
        y: [0.0, 1.0, 0.0],
        z: [0.0, 0.0, 1.0],
        shape: Shape::Net(Box::new(patch)),
    };
    let mut raw = if patch.closed[0] {
        one_turn(raw)
    } else {
        raw.into_iter().map(Raw::rightward).collect()
    };
    if let Some(turn) = rise {
        for s in &mut raw {
            let k = (s.h[0].min(s.h[1]) / turn).floor() * turn;
            s.h = s.h.map(|h| (h - k).max(0.0));
        }
    }
    let turn = patch.closed[0].then_some(TURN);
    level(&mut raw, SHAKE * size / patch.unit, turn, |s| &mut s.a);
    if rise.is_some() {
        // Which side of a seam the face lies on is told by its two ways alone.
        level(&mut raw, SHAKE * size, rise, |s| &mut s.h);
    }
    let ends = |of: fn(&Raw) -> [f64; 2]| {
        let all = raw.iter().flat_map(of);
        all.fold([f64::INFINITY, f64::NEG_INFINITY], |e, v| {
            [e[0].min(v), e[1].max(v)]
        })
    };
    let mut a = ends(|s| s.a);
    if patch.closed[0] {
        a = [0.0, TURN];
    }
    let mut h = ends(|s| s.h);
    let poles = patch.poles();
    if let Some(turn) = rise {
        h = [0.0, turn];
    } else {
        for e in 0..2 {
            if patch.ends[e] == Beyond::Pole {
                h[e] = poles[e];
            }
        }
    }
    if !(a[1] > a[0] && h[1] > h[0]) {
        return Err(Unfilled::Empty);
    }
    let (cuts, finer) = net::cuts(&patch, [a, h], sag);
    let least = if patch.closed[1] { 3.0 } else { 1.0 };
    let [by_a, by_h]: [Cuts; 2] = cuts;
    // A crease keeps its two normals apart: the boundary gets a point just before it.
    raw = split(raw, &by_a.beside_creases(a), |s| &mut s.a)?;
    raw = split(raw, &by_h.beside_creases(h), |s| &mut s.h)?;
    let inner = by_h.places(h[0], h[1], finer, least)?;
    if patch.ends == [Beyond::Out; 2] && rise.is_none() && inner.is_empty() {
        let band = Band {
            raw,
            rows: [None; 2],
        };
        return Ok((surface(patch), vec![band]));
    }
    // Rows between the boundary's points, and past them where nothing follows.
    let mut hs: Vec<f64> = raw
        .iter()
        .flat_map(|s| s.h)
        .map(|v| {
            if rise.is_some() && v > h[1] {
                v - h[1]
            } else {
                v
            }
        })
        .collect();
    hs.sort_by(f64::total_cmp);
    let past = 1e-3 * (h[1] - h[0]);
    let mut rows = vec![h[0]];
    for (i, v) in inner.iter().enumerate() {
        let below = if i == 0 { h[0] } else { inner[i - 1] };
        let above = inner.get(i + 1).copied().unwrap_or(h[1]);
        rows.push(clear_of(
            &hs,
            *v,
            [v - 0.3 * (v - below), v + 0.3 * (above - v)],
        ));
    }
    rows.push(h[1]);
    if rise.is_none() {
        let last = rows.len() - 1;
        for (e, i) in [(0, 0), (1, last)] {
            let out = if e == 0 { -past } else { past };
            if patch.ends[e] == Beyond::Out {
                rows[i] += out;
            } else {
                // Rounding may put a point past the pole.
                for s in &mut raw {
                    s.h = s.h.map(|v| {
                        if e == 0 {
                            v.max(h[0] + 1e-3 * past)
                        } else {
                            v.min(h[1] - 1e-3 * past)
                        }
                    });
                }
            }
        }
    }
    let ends = patch.ends;
    let open = !patch.closed[0];
    let surface = surface(patch);
    let mut face = Upright::find(&raw, rise_snap(&surface, size), rise);
    if !by_flags {
        // The face is a change of side away from where nothing of it can be.
        let n = face.at.len();
        if !open && ends == [Beyond::Out; 2] && n % 2 == 1 {
            return Err(Unfilled::Winding);
        }
        for (i, s) in face.at.iter_mut().enumerate() {
            s.1 = if ends[0] == Beyond::Out {
                i % 2 == 0
            } else {
                (n - 1 - i) % 2 == 1
            };
        }
    }
    let known = |h: f64| {
        if open {
            (Some(f64::NEG_INFINITY), false)
        } else {
            (face.a, face.inside(h, rise.is_some()))
        }
    };
    let ticks = Ticks::At(by_a.places(a[0], a[1], finer, if open { 1.0 } else { 3.0 })?);
    let bands = bands_between(&surface, &raw, &rows, size, &ticks, known, by_flags)?;
    Ok((surface, bands))
}

/// Make coordinates equal that differ by `off` at most: a straight side of a face stays
/// one, though each of its points was found on its own. Around a closed direction, a
/// `turn` long, none of them is moved onto its start or away from it.
fn level(raw: &mut [Raw], off: f64, turn: Option<f64>, of: fn(&mut Raw) -> &mut [f64; 2]) {
    let place = |v: f64| turn.map_or(v, |turn| v.rem_euclid(turn));
    let mut all: Vec<f64> = raw.iter_mut().flat_map(|s| *of(s)).map(place).collect();
    all.sort_by(f64::total_cmp);
    let (Some(&lo), Some(&hi)) = (all.first(), all.last()) else {
        return;
    };
    let off = off.min(SLIVER * (hi - lo));
    let off = turn.map_or(off, |turn| {
        let near = all.iter().map(|v| v.min(turn - v));
        off.min(0.5 * near.filter(|d| *d > 0.0).fold(turn, f64::min))
    });
    all.dedup_by(|b, a| *b - *a <= off);
    for v in raw.iter_mut().flat_map(of) {
        let at = place(*v);
        *v += all[all.partition_point(|a| *a <= at).max(1) - 1] - at;
    }
}

/// Whether a seam's piece lies in the face: `line` is the face's part of the row
/// below its band, and every piece of the boundary between the two changes sides.
/// It is looked at `beside` the seam: at an upright one two pieces of a rim meet,
/// and rounding may leave a gap between them or let them overlap.
fn seam_inside(seam: &Raw, band: &[Raw], line: &[Raw], beside: f64) -> bool {
    let a = 0.5 * (seam.a[0] + seam.a[1]) + beside;
    let h = 0.5 * (seam.h[0] + seam.h[1]);
    let below = band.iter().filter(|t| {
        !t.twice
            && t.a[0] <= a
            && a < t.a[1]
            && t.h[0] + (t.h[1] - t.h[0]) * (a - t.a[0]) / (t.a[1] - t.a[0]) < h
    });
    line.iter().any(|s| s.a[0] <= a && a <= s.a[1]) != (below.count() % 2 == 1)
}

/// Drop the passes of a slit or a seam, which one loop walks both ways.
fn without_seams(list: &mut Vec<Pass>, snap: f64) {
    list.sort_by(|s, t| s.a.total_cmp(&t.a));
    let mut out: Vec<Pass> = Vec::with_capacity(list.len());
    for t in list.drain(..) {
        let twin = (0..out.len())
            .rev()
            .take_while(|&i| t.a - out[i].a <= snap)
            .find(|&i| out[i].lp == t.lp && out[i].up != t.up);
        match twin {
            Some(i) => {
                out.remove(i);
            }
            None => out.push(t),
        }
    }
    *list = out;
}

/// Whether a row begins inside the face. `known` is a place on it and whether that is
/// inside, if some piece of the boundary tells. Without one all pieces are upright: the
/// face lies left of the boundary, before it going up and after it going down.
fn starts_inside(passes: &[Pass], known: (Option<f64>, bool)) -> bool {
    match known {
        (Some(a), inside) => inside != (passes.iter().filter(|p| p.a <= a).count() % 2 == 1),
        (None, inside) => passes.first().map_or(inside, |p| p.up),
    }
}

/// The parts of a row inside the face, cut at the `ticks`: every pass is a change of
/// side. More than `most` of them are refused before they are made.
fn row_pieces(
    surface: &Surface,
    h: f64,
    passes: &[Pass],
    mut inside: bool,
    ticks: &Ticks,
    most: usize,
) -> Result<Vec<Raw>, Unfilled> {
    let mut out = Vec::new();
    let end = |a: f64| (a, h, surface.point(a, h));
    let mut run = |from: (f64, f64, P3), to: (f64, f64, P3)| {
        if ticks.count(from.0, to.0) + 2.0 > (most - out.len()) as f64 {
            return Err(Unfilled::Vast);
        }
        let mut last = from;
        for a in ticks.between(from.0, to.0) {
            if a > last.0 {
                let next = end(a);
                out.push(Raw::new(last, next, NO_LOOP));
                last = next;
            }
        }
        out.push(Raw::new(last, to, NO_LOOP));
        Ok(())
    };
    if passes.len() % 2 == 1 {
        return Err(Unfilled::Parity);
    }
    let mut from = end(0.0);
    for p in passes {
        let to = (p.a, h, p.p);
        if inside {
            run(from, to)?;
        }
        inside = !inside;
        from = to;
    }
    if inside {
        run(from, end(TURN))?;
    }
    Ok(out)
}

/// The boundary along one line `a = const`: where a row that meets no boundary
/// lies in the face.
struct Upright {
    /// Where the line is, unless nothing but seams and upright pieces bounds the face.
    a: Option<f64>,
    /// Heights, and whether the face lies above.
    at: Vec<(f64, bool)>,
}

impl Upright {
    fn find(raw: &[Raw], snap: f64, rise: Option<f64>) -> Upright {
        // The widest piece first: its middle is the farthest from any upright one.
        let ends = raw.iter().flat_map(|s| s.a);
        let (lo, hi) = ends.fold((TURN, 0.0f64), |e, a| (e.0.min(a), e.1.max(a)));
        // Rounding gives an upright piece a width too.
        let least = 1e-6 * (hi - lo);
        let mut wide: Vec<&Raw> = raw.iter().filter(|s| s.a[1] - s.a[0] > least).collect();
        wide.sort_by(|s, t| (t.a[1] - t.a[0]).total_cmp(&(s.a[1] - s.a[0])));
        for s in wide {
            // Off its middle, where a row half way between two points may pass.
            let a = s.a[0] + 0.38 * (s.a[1] - s.a[0]);
            let mut at: Vec<(f64, &Raw)> = raw
                .iter()
                // Two pieces that meet there count once.
                .filter(|t| t.a[0] <= a && a < t.a[1])
                .map(|t| {
                    let h = t.h[0] + (t.h[1] - t.h[0]) * (a - t.a[0]) / (t.a[1] - t.a[0]);
                    // A closed tube goes on from 0 past its cut.
                    (rise.map_or(h, |turn| h.rem_euclid(turn)), t)
                })
                .collect();
            at.sort_by(|s, t| s.0.total_cmp(&t.0));
            let mut left: Vec<(f64, &Raw)> = Vec::new();
            for t in at {
                let twin = (0..left.len())
                    .rev()
                    .take_while(|&i| t.0 - left[i].0 <= snap)
                    .find(|&i| left[i].1.lp == t.1.lp && left[i].1.fwd != t.1.fwd);
                match twin {
                    Some(i) => {
                        left.remove(i);
                    }
                    None => left.push(t),
                }
            }
            if !left.is_empty() {
                return Upright {
                    a: Some(a),
                    at: left.into_iter().map(|t| (t.0, t.1.fwd)).collect(),
                };
            }
        }
        Upright {
            a: None,
            at: Vec::new(),
        }
    }

    fn inside(&self, h: f64, closed: bool) -> bool {
        let below = self.at.iter().rev().find(|s| s.0 <= h);
        match (below, self.at.first(), self.at.last()) {
            (Some(s), ..) => s.1,
            (None, _, Some(s)) if closed => s.1,
            (None, Some(s), _) => !s.1,
            _ => true,
        }
    }
}

/// Fill a convex ring, walked counter-clockwise, that may have points along its
/// sides: always cut off the corner with the shortest diagonal. Points on one side
/// share a coordinate exactly, so corners need no tolerance.
fn ears(mesh: &mut FaceMesh, mut ring: Vec<((f64, f64), u32)>, across: f64) {
    let turn = |[a, b, c]: [(f64, f64); 3]| (b.0 - a.0) * (c.1 - a.1) - (b.1 - a.1) * (c.0 - a.0);
    while ring.len() >= 3 {
        let n = ring.len();
        let at = |i: usize| ring[i % n].0;
        let mut best: Option<(usize, f64)> = None;
        for i in 0..n {
            let (a, c) = (at(i + n - 1), at(i + 1));
            let long = length((a.0 - c.0) * across, a.1 - c.1);
            if best.is_some_and(|b| b.1 <= long) || turn([a, at(i), c]) <= 0.0 {
                continue;
            }
            // What is left must not lie on one line.
            let rest =
                |same: fn((f64, f64), (f64, f64)) -> bool| (2..n).any(|k| !same(at(i + k), c));
            if n == 3 || rest(|p, q| p.0 == q.0) && rest(|p, q| p.1 == q.1) {
                best = Some((i, long));
            }
        }
        let Some((i, _)) = best else { return };
        let t = [i + n - 1, i, i + 1].map(|k| ring[k % n].1);
        let [a, b, c] = t.map(|v| mesh.pos[v as usize]);
        if a != b && b != c && a != c {
            mesh.tri.push(t);
        }
        ring.remove(i);
    }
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

/// The part of a face between two rows, or all of a face without rows.
struct Band {
    raw: Vec<Raw>,
    /// The rows below and above: which one, and at what height.
    rows: [Option<(usize, f64)>; 2],
}

/// The triangles so far, and each row's vertices by `a`.
#[derive(Default)]
struct Out {
    mesh: FaceMesh,
    rows: Vec<Vec<(f64, u32)>>,
}

/// A strip's end: the column, the lower and the upper corner.
type End = (usize, (f64, u32), (f64, u32));

struct Chart<'a> {
    surface: &'a Surface,
    size: f64,
    rows: [Option<(usize, f64)>; 2],
    /// The distinct `a` of the boundary's points.
    cols: Vec<f64>,
    /// Each column's vertices, bottom to top, as (height, index). Strips on both
    /// sides of a column use the same ones, which leaves no cracks.
    verts: Vec<Vec<(f64, u32)>>,
}

impl<'a> Chart<'a> {
    fn new(surface: &'a Surface, size: f64, band: &Band) -> Self {
        let mut all: Vec<f64> = band.raw.iter().flat_map(|s| s.a).collect();
        let mut snap = SNAP * size;
        if surface.turns() {
            snap = turn_snap(surface, size);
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
            rows: band.rows,
            verts: vec![Vec::new(); cols.len()],
            cols,
        }
    }

    /// Heights this close are one.
    fn snap(&self) -> f64 {
        rise_snap(self.surface, self.size)
    }

    /// Where a column's vertices are kept: a turn's two ends are one column.
    fn home(&self, c: usize) -> usize {
        if self.surface.turns() && c + 1 == self.cols.len() {
            0
        } else {
            c
        }
    }

    fn vertex(&mut self, out: &mut Out, c: usize, h: f64, p: P3) -> u32 {
        let snap = self.snap();
        let home = self.home(c);
        let i = self.verts[home].partition_point(|v| v.0 < h - snap);
        if let Some(v) = self.verts[home].get(i) {
            if v.0 <= h + snap {
                return v.1;
            }
        }
        let a = self.cols[home];
        // On a row, the band beyond it may have made the vertex already.
        let off = |r: &&(usize, f64)| (r.1 - h).abs();
        let row = self.rows.iter().flatten().filter(|r| off(r) <= snap);
        let row = row.min_by(|r, s| off(r).total_cmp(&off(s)));
        let mut at = None;
        if let Some(&(row, _)) = row {
            let near = 2.0 * turn_snap(self.surface, self.size);
            let k = out.rows[row].partition_point(|v| v.0 < a - near);
            match out.rows[row].get(k) {
                Some(v) if v.0 <= a + near => {
                    self.verts[home].insert(i, (h, v.1));
                    return v.1;
                }
                _ => at = Some((row, k)),
            }
        }
        let id = out.mesh.pos.len() as u32;
        out.mesh.pos.push(p);
        out.mesh.nor.push(self.surface.normal(self.cols[c], h));
        self.verts[home].insert(i, (h, id));
        if let Some((row, k)) = at {
            out.rows[row].insert(k, (a, id));
        }
        id
    }

    /// The boundary pieces that span columns, by their first one.
    fn segments(&mut self, out: &mut Out, raw: &[Raw]) -> Vec<Seg> {
        let mut segs = Vec::with_capacity(raw.len());
        for s in raw {
            let c = s.a.map(|a| self.cols.partition_point(|c| *c <= a) - 1);
            let v = [0, 1].map(|k| self.vertex(out, c[k], s.h[k], s.p[k]));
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
    fn on_column(&mut self, out: &mut Out, s: &Seg, c: usize) -> (f64, u32) {
        for k in 0..2 {
            if c == s.c[k] {
                return (s.h[k], s.v[k]);
            }
        }
        let a = self.cols[c];
        let h = s.height(a);
        let p = if self.on_row(s) {
            self.surface.point(a, h)
        } else {
            let [p0, p1] = s.v.map(|v| out.mesh.pos[v as usize]);
            lerp(p0, p1, s.t(a))
        };
        (h, self.vertex(out, c, h, p))
    }

    /// Whether a piece is a row's and not the boundary's.
    fn on_row(&self, s: &Seg) -> bool {
        s.lp == NO_LOOP && self.rows[0].is_some()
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
        if hi.1 != lo.1 || hi.0 > lo.0 + snap {
            out.push(hi);
        }
        out
    }

    /// Every strip's corners, and whether its lower and upper piece is a row's.
    fn corners(
        &mut self,
        out: &mut Out,
        segs: &[Seg],
        strips: &[Strip],
    ) -> Vec<([End; 2], [bool; 2])> {
        strips
            .iter()
            .map(|s| {
                let ends = s.c.map(|c| {
                    let lo = self.on_column(out, &segs[s.lower], c);
                    let hi = self.on_column(out, &segs[s.upper], c);
                    (c, lo, hi)
                });
                (ends, [s.lower, s.upper].map(|i| self.on_row(&segs[i])))
            })
            .collect()
    }

    /// A row's vertices strictly between two columns.
    fn along(&self, out: &Out, row: usize, [l, r]: [usize; 2]) -> Vec<(f64, u32)> {
        let near = 2.0 * turn_snap(self.surface, self.size);
        let list = &out.rows[row];
        let from = list.partition_point(|v| v.0 <= self.cols[l] + near);
        list[from..]
            .iter()
            .take_while(|v| v.0 < self.cols[r] - near)
            .copied()
            .collect()
    }

    fn triangulate(self, out: &mut Out, corners: Vec<([End; 2], [bool; 2])>) {
        let flip = matches!(self.surface.shape, Shape::Cone { side, .. } if side < 0.0);
        for (ends, on_row) in corners {
            let cols = [ends[0].0, ends[1].0];
            let extra = [0, 1].map(|k| match self.rows[k] {
                Some((row, h)) if on_row[k] => self
                    .along(out, row, cols)
                    .into_iter()
                    .map(|(a, v)| ((a, h), v))
                    .collect(),
                _ => Vec::new(),
            });
            let [l, r] = ends.map(|(c, lo, hi)| self.side(c, lo, hi));
            if !(extra[0].is_empty() && extra[1].is_empty()) {
                let [al, ar] = cols.map(|c| self.cols[c]);
                let [bottom, top] = extra;
                let mut ring: Vec<((f64, f64), u32)> = bottom;
                ring.extend(r.iter().map(|v| ((ar, v.0), v.1)));
                ring.extend(top.into_iter().rev());
                ring.extend(l.iter().rev().map(|v| ((al, v.0), v.1)));
                ears(
                    &mut out.mesh,
                    ring,
                    self.surface.slope(0.5 * (al + ar), 0.5 * (l[0].0 + r[0].0)),
                );
                continue;
            }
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
                let [a, b, c] = t.map(|v| out.mesh.pos[v as usize]);
                // The apex is one point at many angles.
                if a == b || b == c || a == c {
                    continue;
                }
                if flip {
                    t.swap(1, 2);
                }
                out.mesh.tri.push(t);
            }
        }
    }
}

// ---------- the sweep ----------

/// Pieces of the boundary this close, by the face's size, may be meant as one.
const LEVEL: f64 = 1e-4;
/// The length, by the face's size, over which such pieces may contradict each other.
const DOUBLED: f64 = 1e-2;

/// Where the material lies along the loops, summed up over the sweep.
struct Sides {
    /// The area on either side of each loop, right and left.
    area: Vec<[f64; 2]>,
    /// The area between pieces that change places, and for each loop that of its own.
    crossed: f64,
    by_loop: Vec<f64>,
    /// Pieces paired at about one height: their loops, whether both are walked the
    /// same way, and how long they run.
    level: Vec<([usize; 2], bool, f64)>,
}

impl Sides {
    /// Whether each loop keeps to one side: the left one if `left`.
    fn check(&self, loops: &[Vec<P3>], size: f64, left: bool) -> Result<(), Unfilled> {
        let lesser = |s: &[f64; 2]| if left { s[0] } else { s[0].min(s[1]) };
        let wrong = self.crossed + self.area.iter().map(lesser).sum::<f64>();
        let mut crossing = false;
        if wrong > CROSS * size * size {
            for (lp, (area, crossed)) in loops.iter().zip(self.area.iter().zip(&self.by_loop)) {
                let most = LOOP_CROSS * extent([lp])?.powi(2);
                let most = most.min(CROSSED * goes_round(lp));
                crossing |= lesser(area) + crossed > most;
            }
        }
        // Two outlines on one line with the material on the same side of both lie one
        // over the other, though next to no area lies between them.
        let turned = |l: usize| !left && self.area[l][0] > self.area[l][1];
        let doubled = self
            .level
            .iter()
            .filter(|(l, one_way, _)| *one_way == (turned(l[0]) == turned(l[1])));
        let long: f64 = doubled.map(|d| d.2).sum();
        if crossing || long > DOUBLED * size {
            return Err(Unfilled::Crossing);
        }
        Ok(())
    }
}

/// Pair the boundary pieces over each slab between two columns into strips.
///
/// The pairing alone would also fill a boundary that crosses itself. What tells it
/// apart: walking along a loop, the material stays on one side, and where the
/// boundary crosses, it changes sides. So the material on each loop's lesser side
/// is summed up, and refused when it amounts to anything.
fn sweep(chart: &Chart<'_>, segs: &[Seg], sides: &mut Sides) -> Result<Vec<Strip>, Unfilled> {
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
    for c in 0..cols.len() - 1 {
        let (left, right) = (cols[c], cols[c + 1]);
        let mid = 0.5 * (left + right);
        let width = |h: f64| (right - left) * chart.surface.across(mid, h);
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
                    let area = 0.25 * over * width(h);
                    sides.crossed += area;
                    let [l, m] = [segs[w[0]].lp, segs[w[1]].lp];
                    for lp in [Some(l), (m != l).then_some(m)].into_iter().flatten() {
                        if let Some(crossed) = sides.by_loop.get_mut(lp) {
                            *crossed += area;
                        }
                    }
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
                if let Some(side) = sides.area.get_mut(s.lp) {
                    side[usize::from(on_left)] += area;
                }
            }
            if hu - hl <= LEVEL * chart.size && lower.lp != NO_LOOP && upper.lp != NO_LOOP {
                let one_way = lower.fwd == upper.fwd;
                let long = width(0.5 * (hl + hu));
                sides.level.push(([lower.lp, upper.lp], one_way, long));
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

#[inline(always)]
pub fn sub(a: P3, b: P3) -> P3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

#[inline(always)]
pub fn add(a: P3, b: P3) -> P3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

#[inline(always)]
pub fn mul(a: P3, s: f64) -> P3 {
    [a[0] * s, a[1] * s, a[2] * s]
}

#[inline(always)]
pub fn dot(a: P3, b: P3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

#[inline(always)]
pub fn cross(a: P3, b: P3) -> P3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

#[inline(always)]
pub fn norm(a: P3) -> f64 {
    dot(a, a).sqrt()
}

/// `norm` in the plane, in place of `f64::hypot`: wasm has no fused multiply-add, and
/// `hypot` would take several, each worked out in software.
#[inline(always)]
pub fn length(x: f64, y: f64) -> f64 {
    (x * x + y * y).sqrt()
}

#[inline(always)]
fn lerp(a: P3, b: P3, t: f64) -> P3 {
    add(mul(a, 1.0 - t), mul(b, t))
}

#[cfg(test)]
#[allow(clippy::disallowed_methods)] // they do not run in wasm
mod tests;
