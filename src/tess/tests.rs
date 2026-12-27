use super::*;
use std::f64::consts::{PI, TAU};

const O: P3 = [0.0; 3];
const X: P3 = [1.0, 0.0, 0.0];
const Z: P3 = [0.0, 0.0, 1.0];
/// Segments of a full circle.
const N: usize = 256;
/// The half angle of the cones below, whose apex is the origin.
const HALF: f64 = PI / 6.0;

// ---------- surfaces and loops ----------

fn plane() -> Carrier {
    Carrier::Plane { o: O, z: Z, x: X }
}

fn cylinder(r: f64) -> Carrier {
    Carrier::Cylinder {
        o: O,
        z: Z,
        x: X,
        r,
    }
}

fn cone_of(r: f64, half: f64) -> Carrier {
    let (o, z, x) = (O, Z, X);
    Carrier::Cone { o, z, x, r, half }
}

fn cone() -> Carrier {
    cone_of(0.0, HALF)
}

/// A loop in the plane z = 0.
fn flat(points: &[(f64, f64)]) -> Vec<P3> {
    points.iter().map(|p| [p.0, p.1, 0.0]).collect()
}

fn square(x: f64, y: f64, side: f64) -> Vec<P3> {
    flat(&[(x, y), (x + side, y), (x + side, y + side), (x, y + side)])
}

/// A loop on the cylinder of radius 2, by angle and height.
fn round(points: &[(f64, f64)]) -> Vec<P3> {
    let on = |p: &(f64, f64)| [2.0 * p.0.cos(), 2.0 * p.0.sin(), p.1];
    points.iter().map(on).collect()
}

fn arc(r: f64, z: f64, from: f64, to: f64) -> Vec<P3> {
    let n = (N as f64 * (to - from).abs() / TAU).ceil() as usize;
    (0..=n)
        .map(|i| {
            let a = from + (to - from) * i as f64 / n as f64;
            [r * a.cos(), r * a.sin(), z]
        })
        .collect()
}

fn ring(r: f64, z: f64, from: f64) -> Vec<P3> {
    let mut v = arc(r, z, from, from + TAU);
    v.pop();
    v
}

/// The boundary of a cylinder patch between two arcs, `lower` and `upper` given as
/// angles.
fn patch(r: f64, height: f64, lower: [f64; 2], upper: [f64; 2]) -> Vec<P3> {
    let mut l = arc(r, 0.0, lower[0], lower[1]);
    l.extend(arc(r, height, upper[1], upper[0]));
    l
}

/// An arc on the cone at height 2, closed through the apex.
fn sector(from: f64, to: f64) -> Vec<P3> {
    let mut l = arc(2.0 * HALF.tan(), 2.0, from, to);
    l.push(O);
    l
}

/// The side of the cone from the apex to height `h`.
fn cone_side(h: f64) -> f64 {
    PI * (h * HALF.tan()).powi(2) / HALF.sin()
}

// ---------- checks ----------

fn corners(m: &FaceMesh, t: [u32; 3]) -> [P3; 3] {
    t.map(|i| m.pos[i as usize])
}

/// Twice the triangle's area, along its normal.
fn turn([a, b, c]: [P3; 3]) -> P3 {
    cross(sub(b, a), sub(c, a))
}

fn area(m: &FaceMesh) -> f64 {
    let one = |t: &[u32; 3]| 0.5 * norm(turn(corners(m, *t)));
    m.tri.iter().map(one).sum()
}

/// Normals have unit length and every triangle turns with them.
fn check_normals(name: &str, m: &FaceMesh) {
    assert_eq!(m.pos.len(), m.nor.len());
    for n in &m.nor {
        assert!((norm(*n) - 1.0).abs() < 1e-12, "{name}: normal {n:?}");
    }
    for t in &m.tri {
        let n = turn(corners(m, *t));
        for i in t {
            let with = dot(n, m.nor[*i as usize]);
            // A sliver of rounding width has no direction of its own.
            assert!(with > 0.0 || norm(n) < 1e-9, "{name}: {t:?} turned {with}");
        }
    }
}

/// The triangle sides used once are the boundary: each lies on a piece of it, and
/// together they cover every piece exactly once.
fn check_rim(name: &str, m: &FaceMesh, loops: &[Vec<P3>]) {
    // An apex is many vertices at one point, each with the normal of its ruling.
    let place = |i: u32| m.pos.iter().position(|p| *p == m.pos[i as usize]);
    let place: Vec<usize> = (0..m.pos.len() as u32).filter_map(place).collect();
    let mut used = std::collections::HashMap::new();
    for t in &m.tri {
        for k in 0..3 {
            let (a, b) = (place[t[k] as usize], place[t[(k + 1) % 3] as usize]);
            *used.entry((a.min(b), a.max(b))).or_insert(0) += 1;
        }
    }
    let mut pieces: Vec<([P3; 2], f64)> = Vec::new();
    for l in loops.iter().filter(|l| l.len() > 1) {
        for i in 0..l.len() {
            let (a, b) = (l[i], l[(i + 1) % l.len()]);
            // A piece walked back is a slit, inside the face.
            let back = |p: &([P3; 2], f64)| norm(sub(p.0[0], b)) + norm(sub(p.0[1], a)) < 1e-9;
            if let Some(k) = pieces.iter().position(back) {
                pieces.remove(k);
            } else if norm(sub(a, b)) > 1e-9 {
                pieces.push(([a, b], 0.0));
            }
        }
    }
    let off = |p: P3, [a, b]: [P3; 2]| {
        let ab = sub(b, a);
        let t = (dot(sub(p, a), ab) / dot(ab, ab)).clamp(0.0, 1.0);
        norm(sub(p, lerp(a, b, t)))
    };
    for ((a, b), n) in used {
        assert!(n <= 2, "{name}: a side in {n} triangles");
        let (a, b) = (m.pos[a], m.pos[b]);
        let long = norm(sub(a, b));
        if n == 2 || long < 1e-8 {
            continue;
        }
        let on = pieces
            .iter_mut()
            .find(|p| off(a, p.0) < 1e-8 && off(b, p.0) < 1e-8);
        match on {
            Some(p) => p.1 += long,
            None => panic!("{name}: a crack at {a:?} {b:?}"),
        }
    }
    for ([a, b], covered) in pieces {
        let long = norm(sub(a, b));
        assert!(
            (covered - long).abs() < 1e-7,
            "{name}: {covered} of {long} covered at {a:?} {b:?}"
        );
    }
}

/// `fill` gives `want` square units (a circle drawn with `N` chords is a bit
/// smaller than itself), facing one way, without cracks.
#[track_caller]
fn fills(name: &str, carrier: Carrier, loops: &[Vec<P3>], want: f64) {
    let m = fill(&carrier, loops).unwrap_or_else(|e| panic!("{name}: {e:?}"));
    let got = area(&m);
    assert!((got - want).abs() < 1e-3 * want, "{name}: {got} not {want}");
    check_normals(name, &m);
    check_rim(name, &m, loops);
}

#[track_caller]
fn refuses(name: &str, carrier: Carrier, loops: &[Vec<P3>], why: Unfilled) {
    match fill(&carrier, loops) {
        Ok(m) => panic!("{name}: filled {}", area(&m)),
        Err(e) => assert_eq!(e, why, "{name}"),
    }
}

// ---------- faces that fill ----------

#[test]
fn plates() {
    let plate = square(-2.0, -2.0, 4.0);
    let hole = ring(1.0, 0.0, 0.3);
    let want = 16.0 - PI;
    fills("hole", plane(), &[plate.clone(), hole.clone()], want);
    let mut back = plate.clone();
    back.reverse();
    fills("clockwise", plane(), &[back, hole.clone()], want);
    fills("hole first", plane(), &[hole, plate], want);
    let l = flat(&[
        (0.0, 0.0),
        (3.0, 0.0),
        (3.0, 1.0),
        (1.0, 1.0),
        (1.0, 3.0),
        (0.0, 3.0),
    ]);
    fills("L", plane(), &[l], 5.0);
    let two = [
        flat(&[(0.0, 0.0), (6.0, 0.0), (6.0, 9.0), (0.0, 9.0)]),
        square(2.0, 1.0, 2.0),
        square(2.0, 5.0, 2.0),
    ];
    fills("two holes in line", plane(), &two, 46.0);
    let touching = flat(&[(0.0, 2.0), (1.0, 1.0), (2.0, 2.0), (1.0, 3.0)]);
    let loops = [square(0.0, 0.0, 4.0), touching];
    fills("hole touching the rim", plane(), &loops, 14.0);
}

#[test]
fn slits_and_bridges() {
    let slit = flat(&[
        (0.0, 0.0),
        (4.0, 0.0),
        (4.0, 4.0),
        (2.0, 4.0),
        (2.0, 2.0),
        (2.0, 4.0),
        (0.0, 4.0),
    ]);
    fills("upright slit", plane(), &[slit], 16.0);
    let bridged = flat(&[
        (0.0, 0.0),
        (9.0, 0.0),
        (9.0, 9.0),
        (0.0, 9.0),
        (0.0, 4.0),
        (3.0, 5.0),
        (6.0, 5.0),
        (6.0, 3.0),
        (3.0, 3.0),
        (3.0, 5.0),
        (0.0, 4.0),
    ]);
    fills("bridge to a hole", plane(), &[bridged], 75.0);
}

/// A second hole resting on the bridge to the first one: its side and the bridge's
/// two walks are three pieces at one height.
#[test]
fn hole_on_a_bridge() {
    let outer = flat(&[
        (0.0, 0.0),
        (10.0, 0.0),
        (10.0, 10.0),
        (0.0, 10.0),
        (0.0, 5.0),
        (4.0, 5.0),
        (4.0, 6.0),
        (6.0, 6.0),
        (6.0, 4.0),
        (4.0, 4.0),
        (4.0, 5.0),
        (2.0, 5.0),
        (0.0, 5.0),
    ]);
    let hole = square(2.0, 5.0, 2.0);
    // The bridge's walks are cut differently, so only the area is compared.
    for loops in [[outer.clone(), hole.clone()], [hole, outer]] {
        let m = fill(&plane(), &loops).expect("fills");
        assert!((area(&m) - 92.0).abs() < 1e-9);
        check_normals("bridge", &m);
    }
}

#[test]
fn cylinders() {
    let whole = 12.0 * PI;
    for from in [0.0, 1.0, -1e-13, PI] {
        let turn = [from, from + TAU];
        let l = patch(2.0, 3.0, turn, turn);
        fills(&format!("seam at {from}"), cylinder(2.0), &[l], whole);
    }
    let rims = [ring(2.0, 0.0, 0.0), ring(2.0, 3.0, 1.234)];
    fills("no seam", cylinder(2.0), &rims, whole);
    let part = patch(2.0, 3.0, [-0.5, 1.0], [-0.5, 1.0]);
    fills("part over angle 0", cylinder(2.0), &[part], 9.0);
    let around = |i: usize| {
        let t = i as f64 / 64.0 * TAU;
        (0.4 * t.cos(), 1.5 + 0.8 * t.sin())
    };
    let hole: Vec<_> = (0..64).map(around).collect();
    let loops = [ring(2.0, 0.0, 0.0), ring(2.0, 3.0, 1.2), round(&hole)];
    let want = whole - PI * 0.64;
    fills("hole over angle 0", cylinder(2.0), &loops, want);
}

/// Rounding puts the ends of a seam on either side of angle 0.
#[test]
fn slanted_seams() {
    let tiny = [
        (0.0, -1e-15),
        (-1e-15, 0.0),
        (-1e-16, 1e-15),
        (1e-15, -1e-16),
        (0.0, -1e-17),
        (-1e-17, 0.0),
        (-1e-12, 1e-12),
        (-1e-6, 1e-6),
        (1e-6, -1e-6),
    ];
    for (low, high) in tiny {
        let l = patch(2.0, 3.0, [low, low + TAU], [high, high + TAU]);
        let m = fill(&cylinder(2.0), &[l]).unwrap_or_else(|e| panic!("{low} {high}: {e:?}"));
        assert!((area(&m) - 12.0 * PI).abs() < 0.01, "{low} {high}");
        check_normals("seam", &m);
    }
    // One end just within `SNAP` of angle 0, the other just past it.
    let e = 0.8e-9;
    let l = patch(2.0, 3.0, [0.0, TAU - e], [0.0, TAU + e]);
    let m = fill(&cylinder(2.0), &[l]).expect("fills");
    assert!((area(&m) - 12.0 * PI).abs() < 0.01);
}

/// Uneven steps around axes off the origin, so that the steps' sum lands on either
/// side of a full turn.
#[test]
fn seams_off_the_origin() {
    for n in 8..200 {
        for k in 0..12 {
            let k = f64::from(k);
            let o = [-17.898113691910 * k, -0.826297072243 * k, 0.0];
            let rim = |z: f64, bend: f64| {
                let point = move |i: usize| {
                    let u = i as f64 / n as f64;
                    let a = TAU * (u + bend * u * (1.0 - u)) * f64::from(i != n);
                    [o[0] + 5.0 * a.cos(), o[1] + 5.0 * a.sin(), z]
                };
                (0..=n).map(point)
            };
            let mut l: Vec<P3> = rim(0.0, 0.1 * k / 12.0).collect();
            l.extend(rim(3.0, -0.07 * k / 12.0).rev());
            let carrier = Carrier::Cylinder {
                o,
                z: Z,
                x: X,
                r: 5.0,
            };
            let m = fill(&carrier, &[l]).unwrap_or_else(|e| panic!("{n} {k}: {e:?}"));
            let part = area(&m) / (30.0 * PI);
            assert!((0.85..1.01).contains(&part), "{n} {k}: {part}");
        }
    }
}

#[test]
fn cones() {
    let r = HALF.tan();
    let (whole, half_way) = (cone_side(2.0), cone_side(1.0));
    let base = |from: f64| ring(2.0 * r, 2.0, from);
    let rims = [ring(r, 1.0, 0.0), base(0.7)];
    fills("frustum", cone(), &rims, whole - half_way);
    fills("vertex loop", cone(), &[base(0.0), vec![O]], whole);
    fills("rim only", cone(), &[base(0.4)], whole);
    fills("seam", cone(), &[sector(0.6, 0.6 + TAU)], whole);
    fills("half", cone(), &[sector(5.0, 5.0 + PI)], whole / 2.0);
    let wide = sector(5.0, 5.0 + 1.5 * PI);
    fills("three quarters", cone(), &[wide], whole * 0.75);
    let below = ring(2.0 * r, -2.0, 0.4);
    fills("other nappe", cone(), &[below], whole);
    let narrowing = Carrier::Cone {
        o: [0.0, 0.0, 2.0],
        z: Z,
        x: X,
        r: 2.0 * r,
        half: -HALF,
    };
    // The radius shrinks along the axis: the apex is above the rim.
    fills("narrowing", narrowing, &[base(0.4)], whole);
}

/// The digits a file is written with overshoot a corner against an upright side.
#[test]
fn overshot_corners() {
    for e in [1e-7, 1e-6, 1e-5, -1e-6] {
        let l = flat(&[
            (0.0, 0.0),
            (4.0 + e, 0.0),
            (4.0, 1e-6),
            (4.0 - e, 4.0),
            (4.0, 4.0),
            (0.0, 4.0),
        ]);
        let m = fill(&plane(), &[l]).unwrap_or_else(|why| panic!("plate {e}: {why:?}"));
        assert!((area(&m) - 16.0).abs() < 1e-3);
        let mut l = arc(2.0, 0.0, 0.0, 2.0 + e);
        l.extend(round(&[(2.0, 1e-6), (2.0, 3.0)]));
        l.extend(arc(2.0, 3.0, 2.0 - e, 0.0));
        let m = fill(&cylinder(2.0), &[l]).unwrap_or_else(|why| panic!("round {e}: {why:?}"));
        assert!((area(&m) - 12.0).abs() < 1e-3);
    }
}

/// The boundary crosses itself, but only by the digits it is written with.
#[test]
fn overshot_crossing() {
    let l = flat(&[
        (0.0, 0.0),
        (4.0 + 1e-5, 0.0),
        (4.0 + 1e-5, -1e-2),
        (4.0, -1e-2),
        (4.0, 4.0),
        (0.0, 4.0),
    ]);
    let m = fill(&plane(), &[l]).expect("fills");
    assert!((area(&m) - 16.0).abs() < 1e-3);
}

// ---------- faces that do not ----------

#[test]
fn refuses_crossing_boundaries() {
    let bow = |name: &str, points: &[(f64, f64)]| {
        refuses(name, plane(), &[flat(points)], Unfilled::Crossing);
    };
    bow("bow tie", &[(0.0, 0.0), (2.0, 2.0), (2.0, 0.0), (0.0, 2.0)]);
    bow(
        "a point below the crossing",
        &[(0.0, 0.0), (2.0, 2.0), (2.0, 0.0), (1.0, 0.0), (0.0, 2.0)],
    );
    bow(
        "a column at the crossing",
        &[(0.0, 0.0), (2.0, 2.0), (2.0, -1.0), (1.0, -1.0), (0.0, 2.0)],
    );
    bow(
        "square crossing",
        &[
            (0.0, 0.0),
            (10.0, 0.0),
            (10.0, 10.0),
            (5.0, 10.0),
            (5.0, -2.0),
            (15.0, -2.0),
            (15.0, 5.0),
            (0.0, 5.0),
        ],
    );
    bow(
        "square crossing with points on it",
        &[
            (0.0, 0.0),
            (5.0, 0.0),
            (10.0, 0.0),
            (10.0, 10.0),
            (5.0, 10.0),
            (5.0, -2.0),
            (15.0, -2.0),
            (15.0, 5.0),
            (5.0, 5.0),
            (0.0, 5.0),
        ],
    );
    let tie = flat(&[(0.0, 0.0), (2.0, 2.0), (2.0, 0.0), (0.0, 2.0)]);
    let above = flat(&[(1.0, 5.0), (1.5, 6.0), (0.5, 6.0)]);
    let loops = [tie, above];
    refuses("a loop above it", plane(), &loops, Unfilled::Crossing);
    for at in [0.0, 2.0] {
        let tie = [(-0.5, 0.0), (0.5, 2.0), (0.5, 0.0), (-0.5, 2.0)];
        let loops = [round(&tie.map(|(a, h)| (a + at, h)))];
        let name = format!("on a cylinder at {at}");
        refuses(&name, cylinder(2.0), &loops, Unfilled::Crossing);
    }
}

#[test]
fn refuses_loops_across_each_other() {
    let plate = square(0.0, 0.0, 9.0);
    let with = |name: &str, holes: &[Vec<P3>]| {
        let mut loops = vec![plate.clone()];
        loops.extend_from_slice(holes);
        refuses(name, plane(), &loops, Unfilled::Crossing);
    };
    with("holes", &[square(2.0, 2.0, 3.0), square(4.0, 4.0, 3.0)]);
    with("hole over the rim", &[square(8.0, 2.0, 3.0)]);
    with("small hole over the rim", &[square(8.9, 4.0, 0.2)]);
    let hole = square(4.0, 4.0, 1.0);
    with("the same hole twice", &[hole.clone(), hole]);
    let over = round(&[(-0.5, 2.0), (0.5, 2.0), (0.5, 4.0), (-0.5, 4.0)]);
    let loops = [ring(2.0, 0.0, 0.0), ring(2.0, 3.0, 0.1), over];
    refuses("over a rim", cylinder(2.0), &loops, Unfilled::Crossing);
}

#[test]
fn refuses_boundaries_off_the_surface() {
    let bent = vec![O, X, [1.0, 1.0, 0.5], [0.0, 1.0, 0.0]];
    refuses("plane", plane(), &[bent], Unfilled::OffSurface);
    let rims = [ring(2.0, 0.0, 0.0), ring(2.0, 3.0, 0.0)];
    refuses("cylinder", cylinder(3.0), &rims, Unfilled::OffSurface);
    let r = HALF.tan();
    let steep = [ring(r, 1.0, 0.0), ring(3.0 * r, 2.0, 0.0)];
    refuses("cone", cone(), &steep, Unfilled::OffSurface);
}

#[test]
fn refuses_bad_turns() {
    let one = [ring(2.0, 0.0, 0.0)];
    refuses("lone rim", cylinder(2.0), &one, Unfilled::Winding);
    let twice = [sector(0.0, 2.0 * TAU)];
    refuses("twice", cone(), &twice, Unfilled::Winding);
    let mut rim = arc(2.0, 0.0, 0.0, 2.0 * TAU);
    rim.pop();
    refuses("twice", cylinder(2.0), &[rim], Unfilled::Winding);
    let wide = |step: f64| {
        round(&[
            (0.0, 0.0),
            (step.to_radians(), 1.0),
            (2.0 * step.to_radians(), 0.0),
        ])
    };
    // The first step alone is too wide; then only the closing one.
    refuses("170°", cylinder(2.0), &[wide(170.0)], Unfilled::Winding);
    refuses("closing", cylinder(2.0), &[wide(85.0)], Unfilled::Winding);
}

#[test]
fn refuses_points_and_repeated_apexes() {
    let plate = square(0.0, 0.0, 9.0);
    let point = vec![[4.0, 4.0, 0.0]];
    refuses("point", plane(), &[plate, point], Unfilled::Apex);
    let r = 2.0 * HALF.tan();
    let mut l = arc(r, 2.0, 0.0, 1.0);
    l.push(O);
    l.extend(arc(r, 2.0, 2.0, 3.0));
    l.push(O);
    refuses("two sectors", cone(), &[l], Unfilled::Apex);
}

/// Loops lie on the surface where there is one, so that only the numbers' own
/// check can refuse them.
#[test]
fn refuses_surfaces_that_are_none() {
    let bad = |name: &str, carrier: Carrier, loops: &[Vec<P3>]| {
        refuses(name, carrier, loops, Unfilled::Surface);
    };
    let tube = [ring(1.0, 0.0, 0.0), ring(1.0, 1.0, 0.0)];
    let disk = [ring(1.0, 0.0, 0.0), ring(2.0, 0.0, 0.0)];
    bad("half angle 0", cone_of(1.0, 0.0), &tube);
    bad("half angle 1e-7", cone_of(1.0, 1e-7), &tube);
    bad("half angle 90°", cone_of(1.0, PI / 2.0), &disk);
    bad("half angle NaN", cone_of(1.0, f64::NAN), &tube);
    let at = |z: f64| ring(z * 0.5f64.tan() - 1.0, z, 0.0);
    bad(
        "negative cone radius",
        cone_of(-1.0, 0.5),
        &[at(3.0), at(4.0)],
    );
    bad("cone radius NaN", cone_of(f64::NAN, 0.5), &tube);
    bad("radius 0", cylinder(0.0), &tube);
    bad("negative radius", cylinder(-1.0), &tube);
    bad("radius NaN", cylinder(f64::NAN), &tube);
    let z = [f64::NAN; 3];
    bad("axis NaN", Carrier::Plane { o: O, z, x: X }, &disk);
}

#[test]
fn refuses_points_that_are_none() {
    for v in [f64::NAN, f64::INFINITY] {
        let l = flat(&[(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (v, 1.0)]);
        refuses("plane", plane(), &[l], Unfilled::OffSurface);
        let l = round(&[(0.0, 0.0), (1.0, 0.0), (1.0, v)]);
        refuses("cylinder", cylinder(2.0), &[l], Unfilled::OffSurface);
    }
}

#[test]
fn refuses_faces_without_area() {
    refuses("no loops", plane(), &[], Unfilled::Empty);
    let line = flat(&[(0.0, 0.0), (1.0, 1.0)]);
    refuses("a line", plane(), &[line], Unfilled::Empty);
    let dot = vec![O, O];
    refuses("a point", plane(), &[dot], Unfilled::Empty);
}
