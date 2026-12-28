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
    let m = fill(&carrier, loops, 0.0).unwrap_or_else(|e| panic!("{name}: {e:?}"));
    let got = area(&m);
    assert!((got - want).abs() < 1e-3 * want, "{name}: {got} not {want}");
    check_normals(name, &m);
    check_rim(name, &m, loops);
}

#[track_caller]
fn refuses(name: &str, carrier: Carrier, loops: &[Vec<P3>], why: Unfilled) {
    match fill(&carrier, loops, 0.0) {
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
        let m = fill(&plane(), &loops, 0.0).expect("fills");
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
        let m = fill(&cylinder(2.0), &[l], 0.0).unwrap_or_else(|e| panic!("{low} {high}: {e:?}"));
        assert!((area(&m) - 12.0 * PI).abs() < 0.01, "{low} {high}");
        check_normals("seam", &m);
    }
    // One end just within `SNAP` of angle 0, the other just past it.
    let e = 0.8e-9;
    let l = patch(2.0, 3.0, [0.0, TAU - e], [0.0, TAU + e]);
    let m = fill(&cylinder(2.0), &[l], 0.0).expect("fills");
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
            let m = fill(&carrier, &[l], 0.0).unwrap_or_else(|e| panic!("{n} {k}: {e:?}"));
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
        let m = fill(&plane(), &[l], 0.0).unwrap_or_else(|why| panic!("plate {e}: {why:?}"));
        assert!((area(&m) - 16.0).abs() < 1e-3);
        let mut l = arc(2.0, 0.0, 0.0, 2.0 + e);
        l.extend(round(&[(2.0, 1e-6), (2.0, 3.0)]));
        l.extend(arc(2.0, 3.0, 2.0 - e, 0.0));
        let m = fill(&cylinder(2.0), &[l], 0.0).unwrap_or_else(|why| panic!("round {e}: {why:?}"));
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
    let m = fill(&plane(), &[l], 0.0).expect("fills");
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

// ---------- round surfaces ----------

/// A torus of radii `major` and `minor` (a sphere when `major` is 0) at the origin.
fn round_of(major: f64, minor: f64) -> Carrier {
    Carrier::Round {
        o: O,
        z: Z,
        x: X,
        major,
        minor,
        inner: false,
    }
}

fn ball() -> Carrier {
    round_of(0.0, 2.0)
}
fn ring_of() -> Carrier {
    round_of(5.0, 2.0)
}

/// The torus's point at the angles around its axis and its tube.
fn on(major: f64, minor: f64, a: f64, t: f64) -> P3 {
    let rho = major + minor * t.cos();
    [rho * a.cos(), rho * a.sin(), minor * t.sin()]
}

/// A path through corners given as angles, stepped along each side; it leaves out
/// its last corner.
fn path(major: f64, minor: f64, corners: &[(f64, f64)]) -> Vec<P3> {
    let mut out = Vec::new();
    for w in corners.windows(2) {
        let ((a, t), (b, u)) = (w[0], w[1]);
        let n = ((b - a).abs().max((u - t).abs()) * N as f64 / TAU).ceil() as usize;
        for i in 0..n {
            let k = i as f64 / n as f64;
            out.push(on(major, minor, a + (b - a) * k, t + (u - t) * k));
        }
    }
    out
}

/// A closed one.
fn walk(major: f64, minor: f64, corners: &[(f64, f64)]) -> Vec<P3> {
    let mut c = corners.to_vec();
    c.push(corners[0]);
    path(major, minor, &c)
}

fn back(mut l: Vec<P3>) -> Vec<P3> {
    l.reverse();
    l
}

/// The torus's area between angles `a` around the axis and `t` around the tube.
fn part(major: f64, minor: f64, a: f64, t: [f64; 2]) -> f64 {
    a * minor * (major * (t[1] - t[0]) + minor * (t[1].sin() - t[0].sin()))
}

/// Like `fills`, for a surface bent both ways: its triangles lie inside it.
#[track_caller]
fn fills_round(name: &str, carrier: &Carrier, loops: &[Vec<P3>], want: f64) {
    let m = fill(carrier, loops, 0.0).unwrap_or_else(|e| panic!("{name}: {e:?}"));
    let got = area(&m);
    assert!((got / want - 1.0).abs() < 0.012, "{name}: {got} not {want}");
    check_normals(name, &m);
    check_rim(name, &m, loops);
}

#[test]
fn spheres() {
    let whole = 16.0 * PI;
    let b = |c: &[(f64, f64)]| walk(0.0, 2.0, c);
    fills_round("no boundary", &ball(), &[], whole);
    fills_round("vertex loop", &ball(), &[vec![[0.0, 0.0, 2.0]]], whole);
    // Half a turn from pole to pole and back.
    let mut seam = path(0.0, 2.0, &[(0.0, -PI / 2.0), (0.0, PI / 2.0)]);
    seam.push([0.0, 0.0, 2.0]);
    let mut there = seam.clone();
    there.extend(seam.iter().rev().skip(1).take(seam.len() - 2));
    fills_round("seam alone", &ball(), &[there], whole);
    for lat in [0.0, 0.5, -1.2] {
        let rim = path(0.0, 2.0, &[(0.3, lat), (0.3 + TAU, lat)]);
        let above = part(0.0, 2.0, TAU, [lat, PI / 2.0]);
        fills_round(
            &format!("cap over {lat}"),
            &ball(),
            std::slice::from_ref(&rim),
            above,
        );
        fills_round(
            &format!("under {lat}"),
            &ball(),
            &[back(rim)],
            whole - above,
        );
    }
    let zone = [
        path(0.0, 2.0, &[(0.0, -0.4), (TAU, -0.4)]),
        back(path(0.0, 2.0, &[(1.0, 0.9), (1.0 + TAU, 0.9)])),
    ];
    fills_round("zone", &ball(), &zone, part(0.0, 2.0, TAU, [-0.4, 0.9]));
    let patch = b(&[(-0.4, -0.3), (0.7, -0.3), (0.7, 0.6), (-0.4, 0.6)]);
    let small = part(0.0, 2.0, 1.1, [-0.3, 0.6]);
    fills_round("patch", &ball(), std::slice::from_ref(&patch), small);
    fills_round("all but a patch", &ball(), &[back(patch)], whole - small);
    // An eighth, whose corner is a pole of the file's axis.
    let mut eighth = path(
        0.0,
        2.0,
        &[(0.0, 0.0), (PI / 2.0, 0.0), (PI / 2.0, PI / 2.0)],
    );
    eighth.push([0.0, 0.0, 2.0]);
    eighth.extend(
        path(0.0, 2.0, &[(0.0, PI / 2.0), (0.0, 0.0)])
            .into_iter()
            .skip(1),
    );
    fills_round(
        "eighth",
        &ball(),
        std::slice::from_ref(&eighth),
        whole / 8.0,
    );
    let hole = back(b(&[(0.6, 0.4), (0.9, 0.4), (0.9, 0.7), (0.6, 0.7)]));
    let less = part(0.0, 2.0, 0.3, [0.4, 0.7]);
    fills_round(
        "eighth with a hole",
        &ball(),
        &[eighth, hole],
        whole / 8.0 - less,
    );
}

#[test]
fn tori() {
    let whole = 4.0 * PI * PI * 10.0;
    let rim = |t: f64, from: f64| path(5.0, 2.0, &[(from, t), (from + TAU, t)]);
    let hoop = |a: f64, from: f64| path(5.0, 2.0, &[(a, from), (a, from + TAU)]);
    fills_round("no boundary", &ring_of(), &[], whole);
    fills_round("vertex loop", &ring_of(), &[vec![[7.0, 0.0, 0.0]]], whole);
    let seams = path(
        5.0,
        2.0,
        &[(0.0, 0.0), (TAU, 0.0), (TAU, TAU), (0.0, TAU), (0.0, 0.0)],
    );
    fills_round("seams alone", &ring_of(), &[seams], whole);
    let outer = part(5.0, 2.0, TAU, [-PI / 2.0, PI / 2.0]);
    let rims = [rim(-PI / 2.0, 0.0), back(rim(PI / 2.0, 0.7))];
    fills_round("outer half", &ring_of(), &rims, outer);
    fills_round("inner half", &ring_of(), &rims.map(back), whole - outer);
    // The same with a seam, one loop.
    let q = PI / 2.0;
    // The seam is one edge walked both ways, so its points are the very same.
    let seam = path(5.0, 2.0, &[(0.0, 0.0), (0.0, q)]);
    let mut round = path(5.0, 2.0, &[(0.0, 0.0), (TAU, 0.0)]);
    round.extend(&seam);
    round.extend(path(5.0, 2.0, &[(TAU, q), (0.0, q)]));
    round.push(on(5.0, 2.0, 0.0, q));
    round.extend(seam[1..].iter().rev());
    let quarter = part(5.0, 2.0, TAU, [0.0, q]);
    fills_round(
        "fillet with a seam",
        &ring_of(),
        std::slice::from_ref(&round),
        quarter,
    );
    fills_round("its flags reversed", &ring_of(), &[back(round)], quarter);
    let elbow = [hoop(1.0 + q, 0.0), back(hoop(1.0, 0.4))];
    fills_round("elbow", &ring_of(), &elbow, whole / 4.0);
    fills_round("the rest of it", &ring_of(), &elbow.map(back), whole * 0.75);
    let bent = path(
        5.0,
        2.0,
        &[(0.0, 0.0), (q, 0.0), (q, TAU), (0.0, TAU), (0.0, 0.0)],
    );
    fills_round("elbow with a seam", &ring_of(), &[bent], whole / 4.0);
    // Two spirals around both ways.
    let spiral = |a: f64| path(5.0, 2.0, &[(a, 0.0), (a + TAU, TAU)]);
    fills_round(
        "between spirals",
        &ring_of(),
        &[spiral(0.0), back(spiral(-1.0))],
        whole / TAU,
    );
    for at in [0.0, 1.0, PI, 4.0] {
        let l = walk(
            5.0,
            2.0,
            &[
                (at - 0.3, at - 0.5),
                (at + 0.8, at - 0.5),
                (at + 0.8, at + 0.9),
                (at - 0.3, at + 0.9),
            ],
        );
        let want = part(5.0, 2.0, 1.1, [at - 0.5, at + 0.9]);
        fills_round(
            &format!("patch at {at}"),
            &ring_of(),
            std::slice::from_ref(&l),
            want,
        );
        fills_round(
            &format!("hole at {at}"),
            &ring_of(),
            &[back(l)],
            whole - want,
        );
    }
}

/// A tube wider than its ring meets the axis: the part outside, and the part within.
#[test]
fn tori_across_the_axis() {
    let (major, minor) = (1.0f64, 2.0);
    let end = (-major / minor).acos();
    let rim = path(major, minor, &[(0.0, 0.3), (TAU, 0.3)]);
    fills_round(
        "outer cap",
        &round_of(major, minor),
        std::slice::from_ref(&rim),
        part(major, minor, TAU, [0.3, end]),
    );
    fills_round(
        "outside",
        &round_of(major, minor),
        &[],
        part(major, minor, TAU, [-end, end]),
    );
    let inner = walk(
        -major,
        minor,
        &[(0.0, -0.2), (1.0, -0.2), (1.0, 0.4), (0.0, 0.4)],
    );
    let want = part(-major, minor, 1.0, [-0.2, 0.4]);
    // Its own normal turns round there, and left with it.
    fills_round(
        "within",
        &round_of(major, minor),
        &[back(inner.clone())],
        want,
    );
    fills_round("negative ring", &round_of(-major, minor), &[inner], want);
}

/// A shallow dome of a sphere far larger than the face.
#[test]
fn domes() {
    let r = 1e5;
    let carrier = Carrier::Round {
        o: [0.0, 0.0, -r],
        z: Z,
        x: X,
        major: 0.0,
        minor: r,
        inner: false,
    };
    let rim: Vec<P3> = ring(1.0, 0.0, 0.0);
    let m = fill(&carrier, std::slice::from_ref(&rim), 1e-4).expect("fills");
    assert!((area(&m) - PI).abs() < 1e-3);
    check_normals("dome", &m);
    let far = fill(&carrier, &[back(rim)], 1e-4);
    assert_eq!(far.err(), Some(Unfilled::Vast));
}

#[test]
fn refuses_bad_round_boundaries() {
    let w = |c: &[(f64, f64)]| walk(5.0, 2.0, c);
    let tie = w(&[(0.0, 0.0), (1.0, 1.0), (1.0, 0.0), (0.0, 1.0)]);
    refuses("bow tie", ring_of(), &[tie], Unfilled::Crossing);
    let tie = walk(0.0, 2.0, &[(0.0, 0.0), (1.0, 1.0), (1.0, 0.0), (0.0, 1.0)]);
    refuses("on a sphere", ball(), &[tie], Unfilled::Crossing);
    let patch = |a: f64, t: f64, side: f64| {
        w(&[(a, t), (a + side, t), (a + side, t + side), (a, t + side)])
    };
    let loops = [
        patch(0.0, 0.0, 2.0),
        back(patch(0.3, 0.3, 0.8)),
        back(patch(0.7, 0.7, 0.8)),
    ];
    refuses("holes", ring_of(), &loops, Unfilled::Crossing);
    let loops = [patch(0.0, 0.0, 2.0), back(patch(1.5, 0.3, 0.8))];
    refuses("hole over the rim", ring_of(), &loops, Unfilled::Crossing);
    let one = path(5.0, 2.0, &[(0.0, 1.0), (TAU, 1.0)]);
    refuses(
        "lone rim",
        ring_of(),
        std::slice::from_ref(&one),
        Unfilled::Winding,
    );
    refuses(
        "rims facing one way",
        ring_of(),
        &[one, path(5.0, 2.0, &[(0.0, 2.0), (TAU, 2.0)])],
        Unfilled::Winding,
    );
    let hoop = path(5.0, 2.0, &[(1.0, 0.0), (1.0, TAU)]);
    refuses("lone hoop", ring_of(), &[hoop], Unfilled::Winding);
    let twice = path(5.0, 2.0, &[(0.0, 1.0), (2.0 * TAU, 1.0)]);
    refuses(
        "twice",
        ring_of(),
        &[twice.clone(), back(twice)],
        Unfilled::Winding,
    );
    refuses(
        "off",
        round_of(5.0, 1.9),
        &[patch(0.0, 0.0, 1.0)],
        Unfilled::OffSurface,
    );
    let through = [
        on(1.0, 2.0, 0.0, 1.0),
        on(1.0, 2.0, 0.0, (-0.5f64).acos()),
        on(1.0, 2.0, 1.0, 1.0),
    ];
    refuses(
        "through the axis",
        round_of(1.0, 2.0),
        &[through.to_vec()],
        Unfilled::Apex,
    );
    for (major, minor) in [
        (5.0, 0.0),
        (5.0, -1.0),
        (5.0, f64::NAN),
        (f64::NAN, 1.0),
        (f64::INFINITY, 1.0),
        (-2.0, 1.0),
    ] {
        refuses(
            "numbers",
            round_of(major, minor),
            &[patch(0.0, 0.0, 1.0)],
            Unfilled::Surface,
        );
        refuses(
            "numbers alone",
            round_of(major, minor),
            &[],
            Unfilled::Surface,
        );
    }
}

/// The digits a file is written with leave tips past the corners: on a row through
/// them the passes alone do not tell the inside from the outside.
#[test]
fn round_tips_past_corners() {
    for k in 0..600 {
        // Where the face starts decides where the rows fall.
        let (low, tip) = (
            -0.01 * f64::from(k % 20),
            1.0 + 0.01 * f64::from(1 + k / 20),
        );
        let want = part(5.0, 2.0, 1.0, [low, 1.0]);
        let e = 1e-4;
        let at = |a: f64, t: f64| on(5.0, 2.0, a, t);
        let mut l = path(5.0, 2.0, &[(0.0, low), (1.0, low), (1.0, 1.0)]);
        l.extend([at(1.0, 1.0), at(1.0, tip), at(1.0 + e, tip)]);
        l.extend(path(5.0, 2.0, &[(1.0 - e, 1.0), (e, 1.0)]));
        l.extend([at(e, 1.0), at(-e, tip), at(0.0, tip)]);
        l.extend(path(5.0, 2.0, &[(0.0, 1.0), (0.0, low)]));
        let m = fill(&ring_of(), &[l], 0.0).unwrap_or_else(|why| panic!("{low} {tip}: {why:?}"));
        assert!(
            (area(&m) / want - 1.0).abs() < 0.012,
            "{low} {tip}: {}",
            area(&m)
        );
    }
}

/// Rows lie half way between two points, and so does the middle of a slanted side.
#[test]
fn round_slanted_patches() {
    for k in 0..60 {
        let (high, d) = (0.4 + 0.01 * f64::from(k), 0.05);
        let l = walk(
            5.0,
            2.0,
            &[(0.0, 0.0), (0.2, d), (0.2, high + d), (0.0, high)],
        );
        // The slant's own area, cut in strips along the axis' angle.
        let strip = |i: i32| {
            let t = d * (f64::from(i) + 0.5) / 100.0;
            part(5.0, 2.0, 0.2 / 100.0, [t, high + t])
        };
        let want = (0..100).map(strip).sum();
        fills_round(&format!("{high}"), &ring_of(), &[l], want);
    }
}

/// Where a tube is cut square nothing tells the face's angles but the cuts, which
/// rounding makes a little less than upright.
#[test]
fn round_square_cuts() {
    let want = part(5.0, 2.0, 1.0, [0.0, TAU]);
    for k in 0..40 {
        let from = 0.157 * f64::from(k);
        for off in [0.0, 1e-13, 1e-10] {
            let cut = |a: f64| -> Vec<P3> {
                let l = path(5.0, 2.0, &[(a, 0.1), (a, 0.1 + TAU)]);
                let jog = |i: usize, c: f64| c + off * (((i * 7919) % 13) as f64 - 6.0);
                l.iter()
                    .enumerate()
                    .map(|(i, p)| [jog(i, p[0]), jog(i + 5, p[1]), p[2]])
                    .collect()
            };
            let l = [cut(from + 1.0), back(cut(from))];
            fills_round(&format!("{from} {off}"), &ring_of(), &l, want);
        }
    }
}

/// Only the rim's size sets how much there is to do, however large the sphere.
#[test]
fn domes_on_ever_larger_spheres() {
    for k in 12..160 {
        let r = 10f64.powf(0.25 * f64::from(k));
        let carrier = Carrier::Round {
            o: [0.0, 0.0, -r],
            z: Z,
            x: X,
            major: 0.0,
            minor: r,
            inner: false,
        };
        let rim: Vec<P3> = ring(1.0, 0.0, 0.0);
        match fill(&carrier, std::slice::from_ref(&rim), 1e-4) {
            Ok(m) => {
                assert!((area(&m) - PI).abs() < 1e-2, "{r}: {}", area(&m));
                assert!(m.tri.len() < 10_000, "{r}: {}", m.tri.len());
            }
            // Its digits no longer tell the rim's points apart.
            Err(why) => assert!(k > 32, "{r}: {why:?}"),
        }
        let far = fill(&carrier, &[back(rim)], 1e-4);
        if k > 19 {
            assert_eq!(far.err(), Some(Unfilled::Vast), "{r}");
        }
    }
}

/// The widest piece of the boundary passes where the closed tube is cut.
#[test]
fn round_cut_through_the_widest_piece() {
    for k in 0..24 {
        let wide = 0.262 * f64::from(k);
        // Turns once around both ways, evenly but for one long step.
        let line = |from: f64| -> Vec<P3> {
            let mut at: Vec<f64> = (0..300).map(|i| f64::from(i) * TAU / 300.0).collect();
            at.retain(|t| (t - wide).abs() > 0.03);
            at.iter().map(|t| on(5.0, 2.0, from - t, *t)).collect()
        };
        let whole = 4.0 * PI * PI * 10.0;
        let l = [back(line(0.0)), line(1.0)];
        let fills = |l: &[Vec<P3>], want: f64| {
            let m = fill(&ring_of(), l, 0.0).unwrap_or_else(|why| panic!("{wide}: {why:?}"));
            assert!((area(&m) / want - 1.0).abs() < 0.01, "{wide}: {}", area(&m));
        };
        fills(&l, whole / TAU);
        fills(&l.map(back), whole - whole / TAU);
    }
}

/// A ring almost as wide as its tube leaves a needle within.
#[test]
fn thin_lemons() {
    for major in [-0.5, -0.9, -0.99, -0.999, -0.99999] {
        let end = f64::acos(-major);
        let want = part(major, 1.0, TAU, [-end, end]);
        let m = fill(&round_of(major, 1.0), &[], 0.0).unwrap_or_else(|e| panic!("{major}: {e:?}"));
        // As coarse along the needle as its seam would be drawn.
        assert!(
            (area(&m) / want - 1.0).abs() < 0.15,
            "{major}: {} {want}",
            area(&m)
        );
        check_normals("lemon", &m);
    }
}

#[test]
fn refuses_points_off_the_round_surface() {
    refuses("centre", ring_of(), &[vec![O]], Unfilled::OffSurface);
    let rim = path(0.0, 2.0, &[(0.0, 0.0), (TAU, 0.0)]);
    refuses(
        "above the pole",
        ball(),
        &[rim, vec![[0.0, 0.0, 9.0]]],
        Unfilled::OffSurface,
    );
}

/// Without a boundary the file's word decides, with one its place.
#[test]
fn lobes_without_a_boundary() {
    let (major, minor) = (1.0f64, 2.0);
    let end = (-major / minor).acos();
    let lobe = |inner: bool| Carrier::Round {
        o: O,
        z: Z,
        x: X,
        major,
        minor,
        inner,
    };
    let outside = part(major, minor, TAU, [-end, end]);
    let within = part(-major, minor, TAU, [end - PI, PI - end]);
    let pole = vec![[0.0, 0.0, 3f64.sqrt()]];
    for l in [vec![], vec![pole]] {
        fills_round("outside", &lobe(false), &l, outside);
        fills_round("within", &lobe(true), &l, within);
    }
    let rim = path(major, minor, &[(0.0, 0.3), (TAU, 0.3)]);
    let cap = part(major, minor, TAU, [0.3, end]);
    fills_round("by its place", &lobe(true), &[rim], cap);
}

/// A patch of a huge ring whose loop runs the wrong way is refused before the rest
/// of the ring takes all the memory.
#[test]
fn vast_rings() {
    for k in [6, 9, 12, 14] {
        let r = 10f64.powi(k);
        let carrier = Carrier::Round {
            o: [-r - 1.0, 0.0, 0.0],
            z: Z,
            x: X,
            major: r,
            minor: 1.0,
            inner: false,
        };
        let at = |y: f64, t: f64| [t.cos() - 1.0, y, t.sin()];
        let side = |y: f64| (0..10).map(move |i| at(y, 0.1 * f64::from(i)));
        let mut l: Vec<P3> = side(1.0).collect();
        l.extend([at(1.0, 1.0), at(0.0, 1.0)]);
        l.extend(side(0.0).rev().collect::<Vec<_>>());
        if k < 12 {
            let m = fill(&carrier, std::slice::from_ref(&l), 1e-4).expect("fills");
            assert!((area(&m) - 1.0).abs() < 1e-2, "{r}: {}", area(&m));
        }
        let far = fill(&carrier, &[back(l)], 1e-4);
        if k > 8 {
            assert_eq!(far.err(), Some(Unfilled::Vast), "{r}");
        }
    }
}

/// Two outlines one over the other, level with each other: along the shared sides
/// no area tells that both have the face on the same side.
#[test]
fn refuses_level_overlaps() {
    let shift = |mut l: Vec<P3>, d: f64| {
        l.iter_mut().for_each(|p| p[1] += d);
        l
    };
    for d in [0.0, 1e-12, 1e-7] {
        for turned in [false, true] {
            let mut other = shift(square(2.0, 0.0, 4.0), d);
            if turned {
                other.reverse();
            }
            let l = [square(0.0, 0.0, 4.0), other];
            refuses("two squares", plane(), &l, Unfilled::Crossing);
        }
        let p = [
            (0.0, 0.0),
            (4.0, 0.0),
            (4.0, 4.0),
            (2.0, 4.0),
            (2.0, d),
            (6.0, d),
            (6.0, 4.0),
            (0.0, 4.0),
        ];
        refuses("one loop", plane(), &[flat(&p)], Unfilled::Crossing);
        // A hole level with the plate's side, whichever way it is walked.
        for turned in [false, true] {
            let mut hole = shift(square(1.0, 0.0, 2.0), d);
            if turned {
                hole.reverse();
            }
            let m = fill(&plane(), &[square(0.0, 0.0, 4.0), hole], 0.0).expect("fills");
            assert!((area(&m) - 12.0).abs() < 1e-5, "{d}: {}", area(&m));
        }
    }
}

/// A long steep step that passes the tube's cut, then a row, then the turn's end.
#[test]
fn round_step_past_both_cuts() {
    for k in 0..12 {
        let long = 0.3 + 0.04 * f64::from(k);
        // Two lines once around both ways. No other point lies near the two cuts.
        let mut one = vec![(-0.1, -0.05), (0.1, long)];
        let mut two = Vec::new();
        for i in 1..140 {
            let f = f64::from(i) / 140.0;
            one.push((0.1 + f * (TAU - 0.2), long + f * (TAU - 0.05 - long)));
        }
        for i in 0..=140 {
            let f = f64::from(i) / 140.0;
            // Past the turn's end in one step, at a height of its own.
            two.push((-TAU + 0.1 + f * (TAU - 0.2), -5.2 + f * (TAU - 0.1)));
        }
        two.retain(|p: &(f64, f64)| (p.1 / TAU - (p.1 / TAU).round()).abs() * TAU > 0.06);
        let points =
            |l: &[(f64, f64)]| l.iter().map(|p| on(5.0, 2.0, p.0, p.1)).collect::<Vec<_>>();
        let l = [points(&one), back(points(&two))];
        let m = fill(&ring_of(), &l, 0.0).unwrap_or_else(|why| panic!("{long}: {why:?}"));
        let n = fill(&ring_of(), &l.map(back), 0.0).unwrap_or_else(|why| panic!("{long}: {why:?}"));
        let whole = 4.0 * PI * PI * 10.0;
        assert!(
            ((area(&m) + area(&n)) / whole - 1.0).abs() < 0.01,
            "{long}: {} {}",
            area(&m),
            area(&n)
        );
    }
}

/// A ring far thinner than it is wide: heights around the tube are told apart by
/// the tube, not by the ring.
#[test]
fn thin_rings() {
    for major in [1e3, 1e6, 1e9] {
        let m = fill(&round_of(major, 1.0), &[], 0.0).unwrap_or_else(|e| panic!("{major}: {e:?}"));
        let want = 4.0 * PI * PI * major;
        assert!(
            (area(&m) / want - 1.0).abs() < 0.02,
            "{major}: {}",
            area(&m) / want
        );
    }
    let l = [
        path(1e6, 1.0, &[(0.0, 0.0), (TAU, 0.0)]),
        back(path(1e6, 1.0, &[(0.0, 1e-3), (TAU, 1e-3)])),
    ];
    let m = fill(&round_of(1e6, 1.0), &l, 0.0).expect("fills");
    let want = TAU * 1e6 * 1e-3;
    assert!((area(&m) / want - 1.0).abs() < 0.05, "{}", area(&m) / want);
    // A needle whose rows are as close as rounding.
    let _ = fill(&round_of(-(1.0 - 1.11e-16), 1.0), &[], 1e-18);
}

/// The line that tells inside from outside may pass through a corner.
#[test]
fn round_corner_on_the_reference_line() {
    for k in 0..100 {
        let at = f64::from(k) / 100.0;
        let mut p = vec![(0.0, 0.0), (0.4, 0.0), (0.4, 0.4)];
        if k > 0 {
            p.push((0.4 * at, 0.4));
        }
        p.push((0.0, 0.4));
        let l: Vec<P3> = p.iter().map(|p| on(5.0, 2.0, p.0, p.1)).collect();
        let m = fill(&ring_of(), &[l], 0.0).unwrap_or_else(|why| panic!("{at}: {why:?}"));
        let want = part(5.0, 2.0, 0.4, [0.0, 0.4]);
        assert!((area(&m) / want - 1.0).abs() < 0.2, "{at}: {}", area(&m));
    }
}

/// Nothing but slanted seams, in even steps: a turn begun, or a tube cut, at the
/// middle of a step would put a row's passes on both ends of the turn.
#[test]
fn round_slanted_seams() {
    let whole = 4.0 * PI * PI * 10.0;
    for n in 16..80 {
        let line = |from: (f64, f64), d: (f64, f64)| {
            (0..n).map(move |i| {
                let f = f64::from(i) / f64::from(n);
                on(5.0, 2.0, from.0 + f * d.0, from.1 + f * d.1)
            })
        };
        let mut l: Vec<P3> = line((0.0, 0.0), (TAU, TAU)).collect();
        l.extend(line((TAU, TAU), (0.0, TAU)));
        l.extend(line((TAU, 2.0 * TAU), (-TAU, -TAU)));
        l.extend(line((0.0, TAU), (0.0, -TAU)));
        let m = fill(&ring_of(), &[l], 0.0).unwrap_or_else(|why| panic!("{n}: {why:?}"));
        assert!(
            (area(&m) / whole - 1.0).abs() < 0.02,
            "{n}: {}",
            area(&m) / whole
        );
    }
}

/// On a sphere or torus a hole's way round, off the face, contradicts the face.
#[test]
fn refuses_lone_round_holes() {
    for major in [0.0, 5.0] {
        let patch = |a: f64| {
            walk(
                major,
                2.0,
                &[(a, -0.2), (a + 0.5, -0.2), (a + 0.5, 0.2), (a, 0.2)],
            )
        };
        let l = [patch(0.0), back(patch(2.0))];
        refuses("lone hole", round_of(major, 2.0), &l, Unfilled::Crossing);
    }
}

/// Close to the axis a boundary may lie a little past the tube's end.
#[test]
fn round_boundary_past_the_tip() {
    let (major, minor) = (1.0f64, 2.0);
    let end = (-major / minor).acos();
    let mut l = path(major, minor, &[(0.0, 1.0), (0.0, end - 0.01)]);
    l.push([0.001, 0.0, 1.729]);
    l.push([0.0, 0.001, 1.729]);
    l.extend(back(path(
        major,
        minor,
        &[(PI / 2.0, 1.0), (PI / 2.0, end - 0.01)],
    )));
    l.extend(back(path(major, minor, &[(0.0, 1.0), (PI / 2.0, 1.0)])));
    let m = fill(&round_of(major, minor), &[back(l)], 0.0).expect("fills");
    let want = part(major, minor, PI / 2.0, [1.0, end]);
    assert!((area(&m) / want - 1.0).abs() < 0.02, "{} {want}", area(&m));
}

/// A tube cut out of a torus with its seam along the tube, which no row passes.
#[test]
fn elbows_with_a_seam() {
    let whole = 4.0 * PI * PI * 10.0;
    for k in 0..24 {
        let (from, bend) = (0.262 * f64::from(k), 0.3 + 0.1 * f64::from(k));
        let seam = path(5.0, 2.0, &[(from, from), (from + bend, from)]);
        let hoop = |a: f64| path(5.0, 2.0, &[(a, from), (a, from + TAU)]);
        let mut l = seam.clone();
        l.extend(hoop(from + bend));
        l.push(on(5.0, 2.0, from + bend, from));
        l.extend(seam[1..].iter().rev());
        l.extend(back(hoop(from)));
        let want = whole * bend / TAU;
        fills_round(&format!("elbow {k}"), &ring_of(), &[l.clone()], want);
        fills_round(&format!("flags reversed {k}"), &ring_of(), &[back(l)], want);
    }
}

/// An upright side may stand on the line that tells inside from outside.
#[test]
fn round_step_on_the_reference_line() {
    for k in 1..50 {
        let at = 0.02 * f64::from(k);
        let sides = [
            (0.0, 0.0),
            (0.4, 0.0),
            (0.4, 0.4),
            (0.4 * at, 0.4),
            (0.4 * at, 0.2),
            (0.0, 0.2),
        ];
        let l: Vec<P3> = sides
            .iter()
            .map(|p| on(5.0, 2.0, 0.25 * p.0, 0.25 * p.1))
            .collect();
        let all = part(5.0, 2.0, 0.1, [0.0, 0.1]);
        let want = all - part(5.0, 2.0, 0.1 * at, [0.05, 0.1]);
        for l in [
            l.clone(),
            l.iter().map(|p| [p[0], -p[1], p[2]]).rev().collect(),
        ] {
            let m = fill(&ring_of(), &[l], 0.0).unwrap_or_else(|why| panic!("{at}: {why:?}"));
            assert!(
                (area(&m) / want - 1.0).abs() < 0.03,
                "{at}: {} {want}",
                area(&m)
            );
        }
    }
}

/// A strip lower than the rows are apart: its seam lies between two of them, and
/// may stand at any angle.
#[test]
fn low_strips_with_a_seam() {
    for (major, k) in [0.0, 5.0]
        .into_iter()
        .flat_map(|m| (0..150).map(move |k| (m, k)))
    {
        let from = 0.0417 * f64::from(k);
        let low = if major == 0.0 { 0.2 } else { from };
        let rim = |t: f64| path(major, 2.0, &[(from, t), (from + TAU, t)]);
        // The seam's ends are the very points where the rims begin and end.
        let closed = |t: f64| {
            let mut l = rim(t);
            l.pop();
            l.push(l[0]);
            l
        };
        let mut l = closed(low);
        l.extend(back(closed(low + 0.03)));
        let want = part(major, 2.0, TAU, [low, low + 0.03]);
        for l in [l.clone(), back(l)] {
            let m = fill(&round_of(major, 2.0), &[l], 0.0)
                .unwrap_or_else(|why| panic!("{major} {from}: {why:?}"));
            assert!(
                (area(&m) / want - 1.0).abs() < 0.02,
                "{major} {from}: {} {want}",
                area(&m)
            );
        }
    }
}

/// A patch of a huge ring spans next to no angle, and a bridge to its hole tells
/// the inside no less.
#[test]
fn bridges_on_vast_rings() {
    for k in [6, 9, 11] {
        let r = 10f64.powi(k);
        let carrier = Carrier::Round {
            o: [-r - 1.0, 0.0, 0.0],
            z: Z,
            x: X,
            major: r,
            minor: 1.0,
            inner: false,
        };
        // Up a bridge from the lower side, around the hole and back.
        let corners = [
            (0.3, 0.0),
            (1.0, 0.0),
            (1.0, 1.0),
            (0.0, 1.0),
            (0.0, 0.0),
            (0.3, 0.0),
            (0.3, 0.3),
            (0.3, 0.6),
            (0.6, 0.6),
            (0.6, 0.3),
            (0.3, 0.3),
            (0.3, 0.0),
        ];
        let mut l: Vec<P3> = Vec::new();
        for w in corners.windows(2) {
            // Both ways along the bridge pass the very same points.
            let turned = w[0].1 > w[1].1 && w[1] == corners[0];
            let (a, b) = if turned { (w[1], w[0]) } else { (w[0], w[1]) };
            let mut side: Vec<P3> = (0..=10)
                .map(|i| {
                    let f = f64::from(i) / 10.0;
                    let (y, t) = (a.0 + f * (b.0 - a.0), a.1 + f * (b.1 - a.1));
                    [t.cos() - 1.0, y, t.sin()]
                })
                .collect();
            if turned {
                side.reverse();
            }
            l.extend(&side[..10]);
        }
        let m = fill(&carrier, &[l], 1e-4).unwrap_or_else(|why| panic!("{r}: {why:?}"));
        assert!((area(&m) - 0.91).abs() < 1e-2, "{r}: {}", area(&m));
    }
}

/// Everything a face makes is bounded where it is made: nothing later would tell, since
/// a face too large is refused in the end anyway.
#[test]
fn refuses_what_multiplies() {
    // A comb of `n` points, its teeth reaching from 0.1 to 0.9.
    let raw = |n: u32| -> Vec<Raw> {
        let tooth = |i: u32| {
            let (a, h) = (
                f64::from(i) / f64::from(n),
                if i.is_multiple_of(2) { 0.1 } else { 0.9 },
            );
            (a, h, [a, h, 0.0])
        };
        (1..n)
            .map(|i| Raw::new(tooth(i - 1), tooth(i), 0))
            .collect()
    };
    let places: Vec<f64> = (0..=100).map(|i| f64::from(i) / 100.0).collect();
    // Every tooth passes eighty rows.
    let many = cut_at_rows(&raw(100_000), &places, false);
    assert_eq!(many.err(), Some(Unfilled::Vast));
    assert!(cut_at_rows(&raw(1000), &places, false).is_ok());
}
