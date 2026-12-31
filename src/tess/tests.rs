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
        let (a, b) = (m.pos[a], m.pos[b]);
        let long = norm(sub(a, b));
        assert!(n <= 2, "{name}: a side in {n} triangles at {a:?} {b:?}");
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

/// Files hold cones as good as a cylinder or a plane, down to the angle's last digit.
#[test]
fn cones_near_their_limits() {
    for half in [0.0f64, 1e-300, 1e-12, 3.3e-7, 9.9e-7, 1.1e-6, 1e-5] {
        for half in [half, -half] {
            // Placed on the face, and where the radius is half as much or half as much again.
            let far = -(0.5 / half.tan().abs()).min(1e6);
            for (at, r) in [(0.0, 1.0), (far, 1.0 + far * half.tan())] {
                let (o, z, x) = ([0.0, 0.0, at], Z, X);
                let carrier = Carrier::Cone { o, z, x, r, half };
                let on = |a: f64, h: f64| {
                    let r = 1.0 + h * half.tan();
                    [r * a.cos(), r * a.sin(), h]
                };
                let turn = |h: f64| (0..N).map(|i| on(TAU * i as f64 / N as f64, h)).collect();
                let name = format!("{half:e} from {at}");
                fills(&name, carrier, &[turn(0.0), turn(3.0)], 6.0 * PI);
                let carrier = Carrier::Cone { o, z, x, r, half };
                let mut part: Vec<P3> = (0..=20).map(|i| on(f64::from(i) * 0.1, 0.0)).collect();
                part.extend((0..=20).rev().map(|i| on(f64::from(i) * 0.1, 3.0)));
                fills(&name, carrier, &[part], 6.0);
                // It is no cylinder of any radius.
                let carrier = Carrier::Cone { o, z, x, r, half };
                let wide = [ring(1.2, 0.0, 0.0), ring(1.2, 3.0, 0.0)];
                refuses(&name, carrier, &wide, Unfilled::OffSurface);
            }
        }
    }
    // Placed where its radius would be below 0, as an offset inwards may be.
    let (o, z, x, half) = ([0.0, 0.0, -4e6], Z, X, 5e-7f64);
    let r = 1.0 - 4e6 * half.tan();
    let carrier = Carrier::Cone { o, z, x, r, half };
    let tube = [ring(1.0, 0.0, 0.0), ring(1.0, 3.0, 0.3)];
    fills("placed past its apex", carrier, &tube, 6.0 * PI);
    // A small face far out on a cone as good as a plane.
    for off in [-5e-10, 0.0, 5e-10] {
        let (o, z, x, half) = (O, Z, X, PI / 2.0 - off);
        let carrier = Carrier::Cone {
            o,
            z,
            x,
            r: 1e8,
            half,
        };
        let plate = square(1e8, 0.0, 1.0);
        fills(&format!("far out, {off:e}"), carrier, &[plate], 1.0);
    }
    for off in [-5e-10, 0.0, 1e-300, 1e-12, 3.3e-7, 9.9e-7, 1.1e-6, 1e-5] {
        let half = PI / 2.0 - off;
        for sign in [1.0, -1.0] {
            let cone = || cone_of(1.0, sign * half);
            let at = |r: f64| (r - 1.0) / (sign * half).tan();
            let rims = [ring(1.0, 0.0, 0.0), ring(2.0, at(2.0), 0.3)];
            let name = format!("90° less {off:e}, {sign}");
            fills(&name, cone(), &rims, 3.0 * PI);
            let tip = || cone_of(0.0, sign * half);
            let whole = [ring(2.0, 2.0 / (sign * half).tan(), 0.3), vec![O]];
            fills(&name, tip(), &whole, 4.0 * PI);
            fills(&name, tip(), &whole[..1], 4.0 * PI);
            let high = [ring(1.0, 0.5, 0.0), ring(2.0, 0.5, 0.3)];
            refuses(&name, cone(), &high, Unfilled::OffSurface);
        }
    }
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

/// A small loop may miss as much as the file is accurate to; the same miss is measured by
/// the loop, however large its face.
#[test]
fn loose_small_loops() {
    // A piece hanging out below, by a part of the plate's side.
    let hung = |x: f64, side: f64, by: f64| {
        let at = |a: f64, b: f64| (x + a * side, x + b * side);
        flat(&[
            at(0.0, 0.0),
            at(1.01, 0.0),
            at(1.01, -by),
            at(1.0, -by),
            at(1.0, 1.0),
            at(0.0, 1.0),
        ])
    };
    let m = fill(&plane(), &[hung(0.0, 0.1, 0.05)], 0.0).expect("fills");
    assert!((area(&m) / 0.01 - 1.0).abs() < 2e-3);
    let most = Unfilled::Crossing;
    refuses("hung", plane(), &[hung(0.0, 0.1, 0.5)], most);
    let hole = hung(4.0, 0.1, 0.5);
    let loops = [square(0.0, 0.0, 9.0), hole];
    refuses("hung hole", plane(), &loops, most);

    // One corner of a square off its plane, by a part of the diagonal.
    let bent = |by: f64| {
        let mut l = square(4.0, 4.0, 1.0);
        l[2][2] = by * 2.0f64.sqrt();
        l
    };
    assert!(fill(&plane(), &[bent(0.04)], 0.0).is_ok());
    refuses("bent", plane(), &[bent(0.06)], Unfilled::OffSurface);
    // A hundredth of a large face still passes, a twentieth of it does not.
    let plate = square(0.0, 0.0, 90.0);
    assert!(fill(&plane(), &[plate.clone(), bent(0.5)], 0.0).is_ok());
    let loops = [plate, bent(2.0)];
    refuses("bent hole", plane(), &loops, Unfilled::OffSurface);
    // The same on a B-spline.
    let flat_net = || net(pipe(1.0), 0.0);
    let bump = |by: f64| {
        let mut l = patch(1.0, 1.0, [0.2, 0.7], [0.2, 0.7]);
        l[0] = [l[0][0] * (1.0 + by), l[0][1] * (1.0 + by), l[0][2]];
        l
    };
    assert!(fill(&flat_net(), &[bump(0.04)], 0.0).is_ok());
    refuses("bump", flat_net(), &[bump(0.08)], Unfilled::OffSurface);
    // Beside a large loop, before it or after it, that has a point of it too.
    let small = |by: f64| {
        let mut l = patch(1.0, 0.1, [0.4, 0.5], [0.4, 0.5]);
        l.iter_mut().for_each(|p| p[2] += 1.0);
        l[0] = [l[0][0] * (1.0 + by), l[0][1] * (1.0 + by), l[0][2]];
        l
    };
    for by in [0.02, 0.07] {
        let mut large = patch(1.0, 3.0, [0.2, 0.7], [0.2, 0.7]);
        large.push(small(by)[0]);
        for loops in [[large.clone(), small(by)], [small(by), large.clone()]] {
            let e = fill(&flat_net(), &loops, 0.0).err();
            assert_eq!(e == Some(Unfilled::OffSurface), by > 0.03, "{by} {e:?}");
        }
    }
}

/// What a loop may miss is bounded by more than its length.
#[test]
fn loose_thin_loops() {
    // Two triangles, as long as a loop may be to bound next to nothing.
    let bow = flat(&[(0.0, 0.0), (100.0, 0.15), (100.0, 0.0), (0.0, 0.15)]);
    refuses("bow", plane(), &[bow], Unfilled::Crossing);
    let hole = flat(&[(20.0, 50.0), (80.0, 50.2), (80.0, 50.0), (20.0, 50.2)]);
    let loops = [square(0.0, 0.0, 100.0), hole];
    refuses("bow hole", plane(), &loops, Unfilled::Crossing);
    // A strip with its end twisted over, by a part of its area and by more.
    let twisted = |by: f64| {
        let from = 100.0 - by;
        let ends = [(from, 0.0), (100.0, 0.15), (100.0, 0.0), (from, 0.15)];
        flat(&[&[(0.0, 0.0)][..], &ends, &[(0.0, 0.15)]].concat())
    };
    assert!(fill(&plane(), &[twisted(20.0)], 0.0).is_ok());
    refuses("twisted", plane(), &[twisted(40.0)], Unfilled::Crossing);
    // Small holes over the rim: each is little to the plate, all of them are not.
    let mut loops = vec![square(0.0, 0.0, 100.0)];
    loops.extend((0..20).map(|i| square(99.85, 2.0 + 4.0 * f64::from(i), 0.4)));
    refuses("holes", plane(), &loops, Unfilled::Crossing);
    assert!(fill(&plane(), &loops[..2], 0.0).is_ok());
    // A corner of a hole over the rim below or above it, too little to the plate alone.
    let plate = square(0.0, 0.0, 10.0);
    let below = flat(&[(5.0, -0.1), (7.0, 1.0), (5.0, 1.0)]);
    let above = below.iter().map(|p| [p[0], 10.0 - p[1], 0.0]).collect();
    for hole in [below, above] {
        refuses(
            "corner",
            plane(),
            &[plate.clone(), hole],
            Unfilled::Crossing,
        );
    }

    // A twentieth of a long rod's length is more than the rod is thick.
    let rod = |by: f64| [patch(1.0 + by, 40.0, [0.2, 1.2], [0.2, 1.2])];
    assert!(fill(&cylinder(1.0), &rod(0.45), 0.0).is_err());
    let rod = |by: f64| [patch(1.0 + by, 10.0, [0.2, 1.2], [0.2, 1.2])];
    assert!(fill(&cylinder(1.0), &rod(0.15), 0.0).is_ok());
    refuses("rod", cylinder(1.0), &rod(0.25), Unfilled::OffSurface);
    // On a thin ring, along its middle and well outside.
    for off in [0.0, 3.5] {
        let rim = arc(20.0 + off, 0.0, 0.0, 6.0);
        refuses("ring", round_of(20.0, 1.0), &[rim], Unfilled::OffSurface);
    }

    // At the narrow end of a cone its radius there counts, not that of the wide end.
    let narrow = |at: usize| {
        let on = |r: f64, a: f64| [r * a.cos(), r * a.sin(), r / HALF.tan()];
        let mut l = vec![on(1.0, 0.0), on(1.0, 1.0), on(6.0, 1.0), on(6.0, 0.0)];
        l[at][0] += 0.45;
        l
    };
    refuses("narrow", cone(), &[narrow(0)], Unfilled::OffSurface);
    assert!(fill(&cone(), &[narrow(3)], 0.0).is_ok());

    let long = [[1.0, 0.0, 0.0], [2.0, 0.0, 10.0]];
    let by = |c: &Carrier| slack(Some(c), &long, 10.0, 0.01);
    assert_eq!(by(&plane()), 0.5);
    assert_eq!(by(&cylinder(1.0)), 0.2);
    assert_eq!(by(&cone()), 0.2);
    assert_eq!(by(&round_of(20.0, 1.0)), 0.2);
    assert_eq!(by(&round_of(0.0, 1.0)), 0.2);
    // Either part of a tube that crosses its axis.
    assert_eq!(by(&round_of(0.75, 1.0)), 0.05);
    assert_eq!(by(&round_of(-0.75, 1.0)), 0.05);
    assert_eq!(slack(None, &long, 10.0, 0.01), 0.5);
    assert_eq!(slack(Some(&cylinder(1.0)), &long, 10.0, 0.3), 0.3);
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
    bad(
        "half angle 90.001°",
        cone_of(1.0, 1.00001 * PI / 2.0),
        &disk,
    );
    bad("narrow, of a negative radius", cone_of(-1.0, 1e-7), &tube);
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
    // No area is said of nothing else: these are faces that lack something.
    let dot = vec![[1.0, 0.0, 0.0]];
    refuses("a point alone", plane(), &[dot], Unfilled::Apex);
    refuses("the apex alone", cone(), &[vec![O]], Unfilled::Apex);
    let dot = vec![[1.0, 0.0, 1.0]];
    refuses(
        "a point on a net",
        net(pipe(1.0), 0.0),
        &[dot],
        Unfilled::Apex,
    );
    let rim = ring(2.0 * HALF.tan(), 2.0, 0.0);
    refuses(
        "two at the apex",
        cone(),
        &[rim, vec![O, O]],
        Unfilled::Apex,
    );
    let huge = flat(&[(-1e308, 0.0), (1e308, 0.0), (0.0, 1e308)]);
    refuses("huge", plane(), &[huge], Unfilled::OffSurface);
    refuses("huge ring", round_of(1e308, 1e307), &[], Unfilled::Surface);
    refuses("far out", net(pipe(1.0), 1e308), &[], Unfilled::Surface);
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
        round_of(5.0, 1.5),
        &[patch(0.0, 0.0, 1.0)],
        Unfilled::OffSurface,
    );
    // From one side of the point where a tube touches the axis to the other.
    let through = path(
        2.0,
        2.0,
        &[(0.0, 0.5 * PI), (0.0, 1.5 * PI), (1.0, 1.5 * PI)],
    );
    refuses(
        "through the point",
        round_of(2.0, 2.0),
        &[through],
        Unfilled::Apex,
    );
    let end = (-0.5f64).acos();
    let spiral = path(
        1.0,
        2.0,
        &[(0.0, end), (0.0, 0.5), (1.5 * TAU, 1.5), (1.5 * TAU, end)],
    );
    refuses(
        "straight from pole to pole",
        round_of(1.0, 2.0),
        &[[(0.0, end), (0.0, -end), (1.0, 0.0)]
            .map(|(a, h)| on(1.0, 2.0, a, h))
            .to_vec()],
        Unfilled::Apex,
    );
    refuses(
        "more than a turn from pole to pole",
        round_of(1.0, 2.0),
        &[spiral],
        Unfilled::Parity,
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

/// A comb of `n` points, its teeth reaching from 0.1 to 0.9.
fn comb(n: u32) -> Vec<[f64; 2]> {
    let tooth = |i: u32| {
        [
            0.05 + 0.9 * f64::from(i) / f64::from(n),
            if i.is_multiple_of(2) { 0.1 } else { 0.9 },
        ]
    };
    let mut out: Vec<_> = (0..n).map(tooth).collect();
    out.extend([[0.95, 0.05], [0.05, 0.05]]);
    out
}

/// Everything a face makes is bounded where it is made: nothing later would tell, since
/// a face too large is refused in the end anyway.
#[test]
fn refuses_what_multiplies() {
    let teeth = comb(100_000);
    let spot = |c: [f64; 2]| (c[0], c[1], [c[0], c[1], 0.0]);
    let raw = |teeth: &[[f64; 2]]| -> Vec<Raw> {
        let ends = teeth.windows(2);
        ends.map(|w| Raw::new(spot(w[0]), spot(w[1]), 0)).collect()
    };
    let places: Vec<f64> = (0..=100).map(|i| f64::from(i) / 100.0).collect();
    // Every tooth passes eighty rows, or eighty creases.
    let many = raw(&teeth);
    assert_eq!(
        cut_at_rows(&many, &places, false).err(),
        Some(Unfilled::Vast)
    );
    assert_eq!(
        split(many, &places, |s| &mut s.h).err(),
        Some(Unfilled::Vast)
    );
    let few = raw(&teeth[..1000]);
    assert!(cut_at_rows(&few, &places, false).is_ok());
    assert_eq!(
        split(few, &places, |s| &mut s.h).map(|r| r.len()),
        Ok(999 * 80)
    );
    // Every tooth is a straight line across a sheet of waved ones, and gets points of
    // its own.
    let count = 43;
    let row = |x: f64| -> Vec<P3> {
        let at = |j: i32| {
            let aside = if j % 2 == 0 { 0.04 } else { -0.04 };
            [x + aside, f64::from(j) / f64::from(count - 1), 0.0]
        };
        (0..count).map(at).collect()
    };
    let inner = (1..(count - 1) / 2).flat_map(|j| [f64::from(j); 2]);
    let end = f64::from((count - 1) / 2);
    let sheet = NurbsSurface {
        degree_u: 1,
        degree_v: 2,
        control_points: vec![row(0.0), row(1.0)],
        weights: vec![vec![1.0; 43]; 2],
        knots_u: vec![0.0, 0.0, 1.0, 1.0],
        knots_v: [0.0; 3].into_iter().chain(inner).chain([end; 3]).collect(),
    };
    let lp: Vec<P3> = comb(100).iter().map(|c| [c[0], c[1], 0.0]).collect();
    let laid = |most: usize| {
        let laid = net::lay_out(&sheet, 0.0, std::slice::from_ref(&lp), 1.3, most);
        laid.map(|l| l.raw.len())
    };
    assert!(laid(1000).is_ok_and(|n| n > 500), "{:?}", laid(1000));
    assert_eq!(laid(300), Err(Unfilled::Vast));
}

fn unclamped(n: usize, degree: usize) -> Vec<f64> {
    let inner = (1..n - degree).map(|i| i as f64);
    let end = (n - degree) as f64;
    let ends = |t: f64| std::iter::repeat_n(t, degree + 1);
    ends(0.0).chain(inner).chain(ends(end)).collect()
}

/// Knots whose length is no number, a repeated first knot, or an offset that is none.
#[test]
fn refuses_nets_without_a_range() {
    let sheet = |knots: Vec<f64>| {
        let row = |x: f64| (0..5).map(|j| [x, f64::from(j), 0.0]).collect();
        NurbsSurface {
            degree_u: 1,
            degree_v: 3,
            control_points: vec![row(0.0), row(1.0)],
            weights: vec![vec![1.0; 5]; 2],
            knots_u: vec![0.0, 0.0, 1.0, 1.0],
            knots_v: knots,
        }
    };
    let lp = vec![
        [0.1, 1.0, 0.0],
        [0.9, 1.0, 0.0],
        [0.9, 3.0, 0.0],
        [0.1, 3.0, 0.0],
    ];
    let go = |knots: &[f64], out: f64| {
        let basis = Box::new(sheet(knots.to_vec()));
        fill(&Carrier::Net { basis, out }, std::slice::from_ref(&lp), 0.0).map(|m| area(&m))
    };
    let far = [
        -1e308, -1e308, -1e308, -1e308, -1e308, 1e308, 1e308, 1e308, 1e308,
    ];
    assert_eq!(go(&far, 0.0).err(), Some(Unfilled::Surface));
    let even = unclamped(5, 3);
    for out in [f64::NAN, f64::INFINITY] {
        assert_eq!(go(&even, out).err(), Some(Unfilled::Surface));
    }
    assert!((go(&even, 0.0).unwrap() - 1.6).abs() < 1e-6);
    // One knot more than the start needs.
    let again = [0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0];
    assert!(go(&again, 0.0).is_ok_and(|a| a.is_finite()));
}

/// The highest degree there is, along either parameter, and one more.
#[test]
fn nets_of_a_high_degree() {
    let go = |degree: usize, turned: bool| {
        // A sheet bent to the parabola z = x^2, whose x is the parameter.
        let n = degree as f64;
        let row = |x: f64| {
            let bent = |i: f64| i * (i - 1.0) / (n * (n - 1.0));
            let at = |i: usize| [i as f64 / n, x, bent(i as f64)];
            (0..=degree).map(at).collect::<Vec<P3>>()
        };
        let sheet = NurbsSurface {
            degree_u: 1,
            degree_v: degree,
            control_points: vec![row(0.0), row(1.0)],
            weights: vec![vec![1.0; degree + 1]; 2],
            knots_u: vec![0.0, 0.0, 1.0, 1.0],
            knots_v: unclamped(degree + 1, degree),
        };
        let sheet = if turned { swapped(&sheet) } else { sheet };
        let side = |y: f64| {
            (0..=64)
                .map(move |i| f64::from(i) / 64.0)
                .map(move |x| [x, y, x * x])
        };
        let lp: Vec<P3> = side(0.0).chain(side(1.0).rev()).collect();
        fill(&net(sheet, 0.0), &[lp], 0.0).map(|m| area(&m))
    };
    // The length of the parabola.
    let want = 0.5 * 5f64.sqrt() + 0.25 * 2f64.asinh();
    for turned in [false, true] {
        for degree in [25, 26, 29, MOST_DEGREE] {
            let got = go(degree, turned).unwrap();
            assert!(
                (got / want - 1.0).abs() < 1e-3,
                "{degree}: {got}, not {want}"
            );
        }
        let more = go(MOST_DEGREE + 1, turned);
        assert_eq!(more.err(), Some(Unfilled::Surface));
    }
}

/// All the places nearest to the first point lie in a span that is next to nothing,
/// and the point at the other end of the surface.
#[test]
fn a_short_span_draws_no_point_away() {
    let start = [[0.02, -0.02], [0.013, -0.013], [0.007, -0.007]];
    let bend = [[0.0, 0.0], [-20.0, 20.0], [20.0, 20.0], [2.0, 0.0]];
    let sheet = NurbsSurface {
        degree_u: 3,
        degree_v: 1,
        control_points: start
            .iter()
            .chain(&bend)
            .map(|c| [0.0, 1.0].map(|z| [c[0], c[1], z]).to_vec())
            .collect(),
        weights: vec![vec![1.0; 2]; 7],
        knots_u: [[-0.006; 4].as_slice(), &[0.0; 3], &[1.0; 4]].concat(),
        knots_v: vec![0.0, 0.0, 1.0, 1.0],
    };
    let at = |t: f64| {
        let s = 1.0 - t;
        let by = [s * s * s, 3.0 * s * s * t, 3.0 * s * t * t, t * t * t];
        [0, 1].map(|k| bend.iter().zip(by).map(|(c, b)| c[k] * b).sum::<f64>())
    };
    let n = 400;
    let line: Vec<[f64; 2]> = (0..=n).map(|i| at(f64::from(i) / f64::from(n))).collect();
    let long = |w: &[[f64; 2]]| (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]);
    let want: f64 = line.windows(2).map(long).sum();
    let side = |z: f64| line.iter().map(move |c| [c[0], c[1], z]);
    let lp: Vec<P3> = side(0.0).rev().chain(side(1.0)).collect();
    let got = area(&fill(&net(sheet, 0.0), &[lp], 0.0).unwrap());
    assert!((got / want - 1.0).abs() < 1e-3, "{got}, not {want}");
}

/// A square tube keeps all four edges sharp, the one where its parameter starts too.
#[test]
fn creases_where_a_net_closes() {
    let ring = [
        [1.0, 1.0],
        [-1.0, 1.0],
        [-1.0, -1.0],
        [1.0, -1.0],
        [1.0, 1.0],
    ];
    let tube = NurbsSurface {
        degree_u: 1,
        degree_v: 1,
        control_points: ring
            .iter()
            .map(|c| [0.0, 4.0].map(|z| [c[0], c[1], z]).to_vec())
            .collect(),
        weights: vec![vec![1.0; 2]; 5],
        knots_u: vec![0.0, 0.0, 1.0, 2.0, 3.0, 4.0, 4.0],
        knots_v: vec![0.0, 0.0, 1.0, 1.0],
    };
    // Rims with their points off the edges but for the corners.
    let rim = |z: f64| -> Vec<P3> {
        let side = |w: &[[f64; 2]]| {
            [0.0, 0.3, 0.8].map(|t| {
                [
                    w[0][0] + (w[1][0] - w[0][0]) * t,
                    w[0][1] + (w[1][1] - w[0][1]) * t,
                    z,
                ]
            })
        };
        ring.windows(2).flat_map(side).collect()
    };
    let mesh = fill(
        &Carrier::Net {
            basis: Box::new(tube),
            out: 0.0,
        },
        &[rim(1.0), rim(3.0)],
        0.0,
    )
    .unwrap();
    assert!((area(&mesh) - 16.0).abs() < 1e-6, "{}", area(&mesh));
    // Away from the edges every normal is square to its side.
    let slanted = mesh.pos.iter().zip(&mesh.nor).filter(|(p, n)| {
        let edge = p[0].abs().min(p[1].abs()) > 1.0 - 1e-9;
        !edge && n[0].abs().max(n[1].abs()) < 0.999
    });
    assert_eq!(slanted.count(), 0);
    let corner = mesh
        .pos
        .iter()
        .zip(&mesh.nor)
        .filter(|(p, _)| p[0] > 1.0 - 1e-2 && p[1] > 1.0 - 1e-2);
    let ways: HashSet<_> = corner
        .map(|(_, n)| [n[0].round() as i32, n[1].round() as i32])
        .collect();
    assert!(ways.contains(&[1, 0]) && ways.contains(&[0, 1]), "{ways:?}");
}

/// A tube round `ring` (closed), 4 high, as a net that closes in u.
fn tube(ring: &[[f64; 2]], high: f64) -> NurbsSurface {
    let n = ring.len();
    NurbsSurface {
        degree_u: 1,
        degree_v: 1,
        control_points: ring
            .iter()
            .map(|c| [0.0, high].map(|z| [c[0], c[1], z]).to_vec())
            .collect(),
        weights: vec![vec![1.0; 2]; n],
        knots_u: unclamped(n, 1),
        knots_v: vec![0.0, 0.0, 1.0, 1.0],
    }
}

/// Whatever part of a closed net a face covers, its creases are found.
#[test]
fn creases_wherever_the_face_lies() {
    let ring = [
        [1.0, 1.0],
        [-1.0, 1.0],
        [-1.0, -1.0],
        [1.0, -1.0],
        [1.0, 1.0],
    ];
    let at = |u: f64, z: f64| {
        let i = (u.floor() as usize).min(3);
        let f = u - i as f64;
        let [x, y] = [0, 1].map(|k| ring[i][k] + (ring[i + 1][k] - ring[i][k]) * f);
        [x, y, z]
    };
    // A whole ring of the tube, whose rims have all their points on one side but one.
    for (from, to) in [(0.1, 0.4), (1.2, 1.5), (2.6, 2.9), (3.5, 3.8)] {
        let us: Vec<f64> = (0..=4)
            .map(|i| from + (to - from) * f64::from(i) / 4.0)
            .collect();
        let patch = tube(&ring, 4.0);
        let raw_patch = fill(
            &Carrier::Net {
                basis: Box::new(patch),
                out: 0.0,
            },
            &[us.iter()
                .map(|u| at(*u, 1.0))
                .chain(us.iter().rev().map(|u| at(*u, 3.0)))
                .collect()],
            0.0,
        );
        let got = area(&raw_patch.unwrap());
        assert!(
            (got - 2.0 * 2.0 * (to - from)).abs() < 1e-6,
            "{from}: {got}"
        );
    }
    // Nothing but a hole: the rest of the tube, both rims far from the hole.
    let hole = |a: f64, b: f64| vec![at(a, 1.0), at(b, 1.0), at(b, 3.0), at(a, 3.0)];
    let side = |z: f64| -> Vec<P3> { (0..12).map(|i| at(f64::from(i) / 3.0, z)).collect() };
    let mesh = fill(
        &Carrier::Net {
            basis: Box::new(tube(&ring, 4.0)),
            out: 0.0,
        },
        &[side(0.0), side(4.0), hole(3.5, 3.8)],
        0.0,
    )
    .unwrap();
    assert!((area(&mesh) - 32.0 + 1.2).abs() < 1e-6, "{}", area(&mesh));
}

/// A long tube with many points round its rims stays whole where its angle starts.
#[test]
fn long_tubes_close() {
    let n = 3200;
    let ring: Vec<_> = (0..=n)
        .map(|i| {
            let (s, c) = (TAU * f64::from(i % n) / f64::from(n)).sin_cos();
            [c, s]
        })
        .collect();
    let rim = |z: f64| {
        ring[..n as usize]
            .iter()
            .map(|c| [c[0], c[1], z])
            .collect::<Vec<P3>>()
    };
    let basis = Box::new(tube(&ring, 1e4));
    let mesh = fill(
        &Carrier::Net { basis, out: 0.0 },
        &[rim(0.0), rim(1e4)],
        0.0,
    );
    let got = area(&mesh.unwrap()) / (TAU * 1e4);
    assert!((got - 1.0).abs() < 1e-5, "{got}");
}

/// The long side of a tube within a ring is nearly half of its way round.
#[test]
fn long_sides_of_closed_nets() {
    let round = [[1.0, 0.0], [0.0, 1.0], [-1.0, 0.0], [0.0, -1.0], [1.0, 0.0]];
    let ring = [
        [200.0, 0.0],
        [201.0, 0.0],
        [201.0, 100.0],
        [200.0, 100.0],
        [200.0, 0.0],
    ];
    let net = NurbsSurface {
        degree_u: 1,
        degree_v: 1,
        control_points: round
            .iter()
            .map(|d| ring.map(|c| [d[0] * c[0], d[1] * c[0], c[1]]).to_vec())
            .collect(),
        weights: vec![vec![1.0; 5]; 5],
        knots_u: unclamped(5, 1),
        knots_v: vec![0.0, 0.0, 1.0, 101.0, 102.0, 202.0, 202.0],
    };
    // One corner cut out of the ring, by its corners alone.
    let side = |c: [f64; 2], t: f64| [c[0] * (1.0 - t), c[0] * t, c[1]];
    let lp = vec![
        side(ring[1], 0.2),
        side(ring[1], 0.4),
        side(ring[2], 0.4),
        side(ring[2], 0.2),
    ];
    for lp in [lp.clone(), back(lp)] {
        let got = fill(
            &Carrier::Net {
                basis: Box::new(net.clone()),
                out: 0.0,
            },
            &[lp],
            0.0,
        );
        assert!(got.is_ok(), "{:?}", got.err());
    }
}

/// Two creases so near that a row beside one is a row beside the other.
#[test]
fn creases_side_by_side() {
    let at = [0.0, 0.5, 0.5002, 1.0];
    let row = |x: f64| -> Vec<P3> {
        let up = 0.3 * (1.0 - (2.0 * x - 1.0).abs());
        at.iter()
            .zip([0.0, 0.3, 0.3, 0.0])
            .map(|(v, z)| [x, *v, z + up])
            .collect()
    };
    let net = NurbsSurface {
        degree_u: 1,
        degree_v: 1,
        control_points: [0.0, 0.5, 1.0].map(row).to_vec(),
        weights: vec![vec![1.0; 4]; 3],
        knots_u: vec![0.0, 0.0, 0.5, 1.0, 1.0],
        knots_v: vec![0.0, 0.0, 0.5, 0.5002, 1.0, 1.0],
    };
    let lp = vec![
        [0.0, 0.0, 0.0],
        [0.5, 0.0, 0.3],
        [1.0, 0.0, 0.0],
        [1.0, 0.5001, 0.3],
        [0.5, 0.5001, 0.6],
        [0.5, 1.0, 0.3],
        [0.0, 1.0, 0.0],
        [0.0, 0.5001, 0.3],
    ];
    let got = fill(
        &Carrier::Net {
            basis: Box::new(net),
            out: 0.0,
        },
        &[lp],
        0.0,
    );
    assert!(got.is_ok(), "{:?}", got.err());
}

/// A round surface of the two radii as a net, u around the axis and v around the tube:
/// from pole to pole for a sphere.
fn round_net(major: f64, minor: f64) -> NurbsSurface {
    // A full circle in quarters, or its right half: points and weights.
    let r = 0.5f64.sqrt();
    let circle = [
        (1.0, 0.0, 1.0),
        (1.0, 1.0, r),
        (0.0, 1.0, 1.0),
        (-1.0, 1.0, r),
        (-1.0, 0.0, 1.0),
        (-1.0, -1.0, r),
        (0.0, -1.0, 1.0),
        (1.0, -1.0, r),
        (1.0, 0.0, 1.0),
    ];
    let half = [circle[6], circle[7], circle[0], circle[1], circle[2]];
    let tube: Vec<_> = if major > 0.0 {
        circle.to_vec()
    } else {
        half.to_vec()
    };
    let knots = |quarters: usize| -> Vec<f64> {
        let inner = (1..quarters).flat_map(|i| [i as f64; 2]);
        let ends = |t: f64| std::iter::repeat_n(t, 3);
        ends(0.0)
            .chain(inner)
            .chain(ends(quarters as f64))
            .collect()
    };
    let point = |(c, s, _): (f64, f64, f64), (x, z, _): (f64, f64, f64)| {
        [(major + minor * x) * c, (major + minor * x) * s, minor * z]
    };
    NurbsSurface {
        degree_u: 2,
        degree_v: 2,
        control_points: circle
            .iter()
            .map(|c| tube.iter().map(|t| point(*c, *t)).collect())
            .collect(),
        weights: circle
            .iter()
            .map(|c| tube.iter().map(|t| c.2 * t.2).collect())
            .collect(),
        knots_u: knots(4),
        knots_v: knots((tube.len() - 1) / 2),
    }
}

/// On a ball a loop bounds two faces, through a pole or not: its direction tells.
#[test]
fn nets_from_pole_to_pole() {
    let whole = 16.0 * PI;
    let ball = |lp: Vec<P3>, want: f64, name: &str| {
        let basis = Box::new(round_net(0.0, 2.0));
        let mesh = fill(&Carrier::Net { basis, out: 0.0 }, &[lp], 0.0);
        let got = area(&mesh.unwrap_or_else(|e| panic!("{name}: {}", e.reason())));
        assert!((got / want - 1.0).abs() < 0.01, "{name}: {got}, not {want}");
    };
    let q = PI / 2.0;
    let north = walk(0.0, 2.0, &[(0.0, 0.0), (q, 0.0), (q, q), (0.0, q)]);
    let south = walk(0.0, 2.0, &[(0.0, -q), (q, -q), (q, 0.0), (0.0, 0.0)]);
    let round = walk(0.0, 2.0, &[(0.0, 0.0), (q, 0.0), (q, 1.0), (0.0, 1.0)]);
    let some = 4.0 * q * 1.0f64.sin();
    for (name, lp, part) in [
        ("north", north.clone(), whole / 8.0),
        ("south", south.clone(), whole / 8.0),
        ("clear", round, some),
    ] {
        ball(lp.clone(), part, name);
        ball(back(lp), whole - part, &format!("{name} back"));
    }
    // Seen in files: the other pole as a point of the boundary, and the loop reversed.
    for (lp, pole) in [(north, -2.0), (south, 2.0)] {
        for lp in [lp.clone(), back(lp)] {
            let basis = Box::new(round_net(0.0, 2.0));
            let loops = [lp, vec![[0.0, 0.0, pole]]];
            let got = area(&fill(&Carrier::Net { basis, out: 0.0 }, &loops, 0.0).unwrap());
            assert!((got / whole * 8.0 - 1.0).abs() < 0.01, "{pole}: {got}");
        }
    }
}

/// A thin ring with many points round its tube, one of them just past the cut.
#[test]
fn thin_rings_close() {
    for (major, n) in [(1e5, 40), (1e5, 400), (1e5, 1000), (5.0, 400)] {
        let basis = Box::new(round_net(major, 1.0));
        let round = |a: f64| -> Vec<P3> {
            (0..n)
                .map(|i| on(major, 1.0, a, TAU * f64::from(i) / f64::from(n)))
                .collect()
        };
        let mesh = fill(
            &Carrier::Net { basis, out: 0.0 },
            &[round(0.2), back(round(0.3))],
            0.0,
        );
        let got = area(&mesh.unwrap_or_else(|e| panic!("{major}: {}", e.reason())));
        let part = TAU * major * 0.1;
        let (small, large) = (got / part - 1.0, got / (TAU * TAU * major - part) - 1.0);
        assert!(
            small.abs().min(large.abs()) < 0.02,
            "{major} {n}: {got} {part}"
        );
    }
}

fn net(basis: NurbsSurface, out: f64) -> Carrier {
    let basis = Box::new(basis);
    Carrier::Net { basis, out }
}

/// The same surface with its parameters the other way round, facing the other way.
fn swapped(s: &NurbsSurface) -> NurbsSurface {
    let points = &s.control_points;
    let (n, m) = (points.len(), points[0].len());
    NurbsSurface {
        degree_u: s.degree_v,
        degree_v: s.degree_u,
        control_points: (0..m)
            .map(|j| (0..n).map(|i| points[i][j]).collect())
            .collect(),
        weights: (0..m)
            .map(|j| (0..n).map(|i| s.weights[i][j]).collect())
            .collect(),
        knots_u: s.knots_v.clone(),
        knots_v: s.knots_u.clone(),
    }
}

/// A net closed in v as `round_net` gives it, begun `quarters` further round its tube.
fn turned(mut s: NurbsSurface, quarters: usize) -> NurbsSurface {
    fn on<T: Copy>(row: &[T], by: usize) -> Vec<T> {
        (0..9).map(|j| row[(j + by) % 8]).collect()
    }
    for (p, w) in s.control_points.iter_mut().zip(&mut s.weights) {
        (*p, *w) = (on(p, 2 * quarters), on(w, 2 * quarters));
    }
    s
}

/// The cylinder of radius `r` from height -1 to 5, faced outwards.
fn pipe(r: f64) -> NurbsSurface {
    let ring = round_net(r, 0.0);
    let high = |rows: &[Vec<P3>]| {
        let up = |c: &Vec<P3>| [-1.0, 5.0].map(|z| [c[0][0], c[0][1], z]).to_vec();
        rows.iter().map(up).collect()
    };
    NurbsSurface {
        degree_v: 1,
        control_points: high(&ring.control_points),
        weights: ring.weights.iter().map(|w| vec![w[0]; 2]).collect(),
        knots_v: vec![0.0, 0.0, 1.0, 1.0],
        ..ring
    }
}

/// `net` fills like its `form` does, whichever of its parameters comes first.
#[track_caller]
fn fills_alike(name: &str, form: &Carrier, (s, out): (&NurbsSurface, f64), loops: &[Vec<P3>]) {
    let want = fill(form, loops, 0.0).unwrap_or_else(|e| panic!("{name}, form: {e:?}"));
    fills_round(name, &net(s.clone(), out), loops, area(&want));
    let loops: Vec<_> = loops.iter().cloned().map(back).collect();
    let name = format!("{name}, swapped");
    fills_round(&name, &net(swapped(s), -out), &loops, area(&want));
}

#[test]
fn nets_like_their_forms() {
    // A plane whose parameters run unevenly.
    let row = |x: f64| [-1.0, 0.0, 4.0].map(|y| [x, y, 0.0]).to_vec();
    let sheet = NurbsSurface {
        degree_u: 1,
        degree_v: 2,
        control_points: [-1.0, 1.0, 4.0].map(row).to_vec(),
        weights: vec![vec![1.0, 2.0, 1.0]; 3],
        knots_u: vec![0.0, 0.0, 0.7, 1.0, 1.0],
        knots_v: vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
    };
    let plate = [square(0.0, 0.0, 3.0), back(square(1.0, 1.0, 1.0))];
    fills_alike("a plate", &plane(), (&sheet, 0.0), &plate);

    let mut seam = arc(2.0, 0.0, 0.0, TAU);
    seam.extend(arc(2.0, 3.0, TAU, 0.0));
    let window = round(&[(-0.4, 1.0), (0.4, 1.0), (0.4, 2.0), (-0.4, 2.0)]);
    let rims = [ring(2.0, 0.0, 0.3), back(ring(2.0, 3.0, 1.7))];
    let faces = [
        ("a panel", vec![patch(2.0, 3.0, [0.5, 1.5], [0.8, 1.2])]),
        (
            "over the start",
            vec![patch(2.0, 3.0, [-1.5, 1.5], [-1.0, 1.0])],
        ),
        ("a tube with a seam", vec![seam]),
        ("a tube", rims.to_vec()),
    ];
    for (name, loops) in &faces {
        fills_alike(name, &cylinder(2.0), (&pipe(2.0), 0.0), loops);
        // The same cylinder as an offset of two others.
        fills_alike(name, &cylinder(2.0), (&pipe(1.5), 0.5), loops);
        fills_alike(name, &cylinder(2.0), (&pipe(3.0), -1.0), loops);
    }
    // Its sides are chords, so its area is not quite the cylinder's.
    let [low, high] = rims;
    let m = fill(&net(pipe(2.0), 0.0), &[low, high, window], 0.0).unwrap();
    assert!((area(&m) / (12.0 * PI - 1.6) - 1.0).abs() < 0.012);

    let (ball_net, less) = (round_net(0.0, 2.0), round_net(0.0, 1.2));
    let faces = [
        (
            "a patch",
            walk(0.0, 2.0, &[(0.2, -0.5), (1.5, -0.5), (1.0, 0.8)]),
        ),
        ("a cap", path(0.0, 2.0, &[(0.0, 0.5), (TAU, 0.5)])),
        (
            "all but a cap",
            back(path(0.0, 2.0, &[(0.0, 0.5), (TAU, 0.5)])),
        ),
    ];
    for (name, lp) in faces {
        fills_alike(name, &ball(), (&ball_net, 0.0), std::slice::from_ref(&lp));
        fills_alike(name, &ball(), (&less, 0.8), &[lp]);
    }

    let whole = [(0.0, 0.0), (TAU, 0.0), (TAU, TAU), (0.0, TAU)];
    let around = |t: f64| path(5.0, 2.0, &[(0.0, t), (TAU, t)]);
    let faces = [
        (
            "a ring's patch",
            vec![walk(
                5.0,
                2.0,
                &[(-0.5, -0.8), (1.0, -0.8), (1.0, 2.0), (-0.5, 2.0)],
            )],
        ),
        ("a belt", vec![around(0.5), back(around(2.0))]),
        ("the other belt", vec![back(around(0.5)), around(2.0)]),
        ("a whole ring", vec![walk(5.0, 2.0, &whole)]),
    ];
    for (name, loops) in &faces {
        fills_alike(name, &ring_of(), (&round_net(5.0, 2.0), 0.0), loops);
        fills_alike(name, &ring_of(), (&round_net(5.0, 1.0), 1.0), loops);
    }
}

/// A bend so tight that both ends of its tube are one point: the boundary comes there
/// from either.
#[test]
fn elbows_as_nets() {
    let horn = turned(round_net(2.0, 2.0), 2);
    let quarter = [(0.0, -PI), (0.0, PI), (PI / 2.0, PI), (PI / 2.0, -PI)];
    let mut lp = path(2.0, 2.0, &quarter[..2]);
    lp.extend(path(2.0, 2.0, &quarter[2..]));
    for p in &mut lp {
        if norm(*p) < 1e-9 {
            *p = O;
        }
    }
    // Between poles the direction tells which of the two parts it is.
    let want = |turn: f64| part(2.0, 2.0, turn, [-PI, PI]);
    for (lp, want) in [(back(lp.clone()), want(PI / 2.0)), (lp, want(1.5 * PI))] {
        let m = fill(&net(horn.clone(), 0.0), &[lp], 0.0).unwrap();
        assert!((area(&m) / want - 1.0).abs() < 0.012, "{} {want}", area(&m));
    }
}

/// The surface z = x y: its lines are straight both ways, and only the twist between
/// them bends it.
#[test]
fn twisted_nets() {
    let at = |x: f64, y: f64| [x, y, x * y];
    let sheet = NurbsSurface {
        degree_u: 1,
        degree_v: 1,
        control_points: [-3.0, 3.0]
            .map(|x| [-3.0, 3.0].map(|y| at(x, y)).to_vec())
            .to_vec(),
        weights: vec![vec![1.0; 2]; 2],
        knots_u: vec![0.0, 0.0, 1.0, 1.0],
        knots_v: vec![0.0, 0.0, 1.0, 1.0],
    };
    let n = 400;
    let mid = |i: i32| -2.0 + 4.0 * (f64::from(i) + 0.5) / f64::from(n);
    let cells = (0..n).flat_map(|i| (0..n).map(move |j| (mid(i), mid(j))));
    let cell = (4.0 / f64::from(n)).powi(2);
    let want: f64 = cells
        .map(|(x, y)| cell * (1.0 + x * x + y * y).sqrt())
        .sum();
    // Its sides are straight, so its corners say it all.
    let lp = [(-2.0, -2.0), (2.0, -2.0), (2.0, 2.0), (-2.0, 2.0)].map(|(x, y)| at(x, y));
    fills_round("a saddle", &net(sheet, 0.0), &[lp.to_vec()], want);
}

/// A coil whose turns touch, its seam along the line where they do: the points there
/// lie on two turns at once.
#[test]
fn coils_that_touch_themselves() {
    let (per, turns) = (100, 3);
    let ring = turned(round_net(1.0, 1.0), 3);
    // The tube around the helix at the angle `a`, from a ring's quarter in y = 0.
    let place = |p: P3, i: usize| {
        // The very same numbers where two turns touch.
        let a = TAU * (i % per as usize) as f64 / f64::from(per);
        let rho = 4.0 + p[0];
        let up = 2.0 * i as f64 / f64::from(per);
        [rho * a.cos(), rho * a.sin(), p[2] + up]
    };
    let count = (per * turns + 1) as usize;
    let coil = NurbsSurface {
        degree_u: 1,
        degree_v: 2,
        control_points: (0..count)
            .map(|i| {
                ring.control_points[0]
                    .iter()
                    .map(|p| place(*p, i))
                    .collect()
            })
            .collect(),
        weights: vec![ring.weights[0].clone(); count],
        knots_u: unclamped(count, 1),
        knots_v: ring.knots_v,
    };
    let rim = |i: usize| -> Vec<P3> {
        (0..=64)
            .map(|k| {
                let t = TAU * f64::from(k % 64) / 64.0 - PI / 2.0;
                place([1.0 + t.cos(), 0.0, t.sin()], i)
            })
            .collect()
    };
    let bottom = |i: usize| place([1.0, 0.0, -1.0], i);
    let last = count - 1;
    let mut lp = rim(0);
    lp.extend((1..last).map(bottom));
    lp.extend(back(rim(last)));
    lp.extend((1..last).rev().map(bottom));
    // By the tube's angle: the length along the helix's lines times the way round.
    let n = 2000;
    let want: f64 = (0..n)
        .map(|k| {
            let t = TAU * (f64::from(k) + 0.5) / f64::from(n);
            let (rho, up) = (5.0 + t.cos(), 1.0 / PI);
            (rho * rho + (up * t.sin()).powi(2)).sqrt() * TAU / f64::from(n)
        })
        .sum::<f64>()
        * TAU
        * f64::from(turns);
    for lp in [lp.clone(), back(lp)] {
        let m = fill(&net(coil.clone(), 0.0), &[lp], 0.0).unwrap();
        assert!((area(&m) / want - 1.0).abs() < 0.012, "{} {want}", area(&m));
        check_normals("a coil", &m);
    }
}

/// A quarter of a tube that narrows to nothing, and a sheet with a line across it where
/// its parameter all but stops: the curvature has no limit, but the cuts do.
#[test]
fn nets_bent_without_limit() {
    let r = 0.5f64.sqrt();
    let quarter = [([1.0, 0.0], 1.0), ([1.0, 1.0], r), ([0.0, 1.0], 1.0)];
    // Its radius is (1 - x)^2.
    let fillet = NurbsSurface {
        degree_u: 2,
        degree_v: 2,
        control_points: [(0.0, 1.0), (0.5, 0.0), (1.0, 0.0)]
            .map(|(x, rho)| {
                let at = quarter.map(|(c, _)| [x, rho * c[0], rho * c[1]]);
                at.to_vec()
            })
            .to_vec(),
        weights: vec![quarter.map(|q| q.1).to_vec(); 3],
        knots_u: vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
        knots_v: vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
    };
    let n = 40;
    let on = |x: f64, a: f64| {
        let rho = (1.0 - x).powi(2);
        [x, rho * a.cos(), rho * a.sin()]
    };
    let step = |i: i32| f64::from(i) / f64::from(n);
    let mut lp: Vec<P3> = (0..=n).map(|i| on(0.0, PI / 2.0 * step(i))).collect();
    lp.extend((1..n).map(|i| on(step(i), PI / 2.0)));
    lp.push(X);
    lp.extend((1..n).rev().map(|i| on(step(i), 0.0)));
    let m = 10_000;
    let want: f64 = (0..m)
        .map(|i| {
            let left = 1.0 - (f64::from(i) + 0.5) / f64::from(m);
            PI / 2.0 * left.powi(2) * (1.0 + 4.0 * left * left).sqrt() / f64::from(m)
        })
        .sum();
    let few = |s: NurbsSurface, lp: Vec<P3>| {
        let m = fill(&net(s, 0.0), &[lp], 0.0).unwrap();
        assert!(m.tri.len() < 5000, "{}", m.tri.len());
        area(&m)
    };
    let got = few(fillet, lp);
    assert!((got / want - 1.0).abs() < 0.012, "{got}, not {want}");

    // A curve whose speed is next to nothing halfway, moved along an arc.
    let curve = [[0.0, 0.0], [1.0, 1.0], [1e-9, 1.0], [1.0, 0.0]];
    let arc = [[0.0, 0.0], [0.3, 0.5], [0.0, 1.0]];
    let fold = NurbsSurface {
        degree_u: 3,
        degree_v: 2,
        control_points: curve
            .map(|c| arc.map(|d| [c[0] + d[0], c[1], d[1]]).to_vec())
            .to_vec(),
        weights: vec![vec![1.0; 3]; 4],
        knots_u: vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
        knots_v: vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
    };
    let at = |t: f64, z: f64| {
        let s = 1.0 - t;
        let by = [s * s * s, 3.0 * s * s * t, 3.0 * s * t * t, t * t * t];
        let sum = |k: usize| curve.iter().zip(by).map(|(c, b)| c[k] * b).sum::<f64>();
        [sum(0) + 0.6 * z * (1.0 - z), sum(1), z]
    };
    let mut lp: Vec<P3> = (0..n).map(|i| at(step(i), 0.0)).collect();
    lp.extend((0..n).map(|i| at(1.0, step(i))));
    lp.extend((0..n).map(|i| at(step(n - i), 1.0)));
    lp.extend((0..n).map(|i| at(0.0, step(n - i))));
    let n = 1000;
    let mid = |i: i32| (f64::from(i) + 0.5) / f64::from(n);
    let cell = |t: f64, z: f64| {
        let e = 0.5 / f64::from(n);
        let along = sub(at(t + e, z), at(t - e, z));
        norm(cross(along, sub(at(t, z + e), at(t, z - e))))
    };
    let want: f64 = (0..n * n).map(|k| cell(mid(k / n), mid(k % n))).sum();
    let got = few(fold, lp);
    assert!((got / want - 1.0).abs() < 0.012, "{got}, not {want}");
}

/// The points of a straight side are each found on their own, a little off its line.
#[test]
fn shaken_sides() {
    let ring = round_net(5.0, 2.0);
    for seed in 0..300 {
        let n = 10 + seed % 37;
        let size = [1e-9, 1e-8, 3e-8, 1e-7][seed as usize % 4];
        let shake = |i: i32| size * f64::from((i * 7919 + seed * 104_729) % 13 - 6) / 6.0;
        let step = |i: i32| f64::from(i) / f64::from(n);
        let (from, wide) = (0.013 * f64::from(seed), 0.3 + 0.01 * f64::from(seed));
        let at = |a: f64, t: f64| on(5.0, 2.0, from + wide * a, 0.3 + t);
        let mut lp: Vec<P3> = (0..n).map(|i| at(step(i), shake(i))).collect();
        lp.extend((0..n).map(|i| at(1.0 + shake(i + 50), step(i))));
        lp.extend((0..n).map(|i| at(step(n - i), 1.0 + shake(i + 100))));
        lp.extend((0..n).map(|i| at(shake(i + 150), step(n - i))));
        let m = fill(&net(ring.clone(), 0.0), std::slice::from_ref(&lp), 0.0).unwrap();
        check_rim(&format!("{seed}"), &m, &[lp]);
        let want = part(5.0, 2.0, wide, [0.3, 1.3]);
        assert!((area(&m) / want - 1.0).abs() < 0.05, "{seed}: {}", area(&m));
    }
}

/// A quarter of a ring whose seam runs around the axis, drawn by other points on the way
/// back: the two lines leave a gap, or cross. The face is the quarter, not the rest.
#[test]
fn seams_drawn_by_two_edges() {
    let q = PI / 2.0;
    let want = part(5.0, 2.0, q, [0.0, TAU]);
    let n = 24;
    let f = |i: i32| f64::from(i) / f64::from(n);
    let (mut filled, mut refused) = (0, 0);
    for seed in 0..300 {
        let size = [0.0, 1e-8, 1e-7][seed as usize % 3];
        let shake = |i: i32| size * f64::from((i * 7919 + seed * 104_729) % 13 - 6) / 6.0;
        let (from, low) = (0.0226 * f64::from(seed), 0.034 * f64::from(seed));
        let at = |a: f64, t: f64| on(5.0, 2.0, from + q * a, low + t);
        let mut lp = vec![at(0.0, 0.0)];
        lp.extend((1..n).map(|i| at(f(i), shake(i))));
        lp.extend((0..n).map(|i| at(1.0, TAU * f(i))));
        lp.push(at(1.0, 0.0));
        lp.extend((1..n).map(|i| at(f(n - i) - 0.3 * f(1), shake(i + 60))));
        lp.push(at(0.0, 0.0));
        lp.extend((1..n).map(|i| at(0.0, TAU * f(n - i))));
        for carrier in [ring_of(), net(round_net(5.0, 2.0), 0.0)] {
            match fill(&carrier, std::slice::from_ref(&lp), 0.0) {
                Ok(m) => {
                    let got = area(&m) / want;
                    assert!((got - 1.0).abs() < 0.012, "{seed}: {got} of it");
                    filled += 1;
                }
                Err(why) => {
                    assert_eq!(why, Unfilled::Crossing, "{seed}");
                    refused += 1;
                }
            }
        }
    }
    assert!(
        filled > 300 && refused > 0,
        "{filled} filled, {refused} refused"
    );
}

/// A hole that is next to nothing by the face's height, but not by its width.
#[test]
fn tall_faces_keep_their_holes() {
    let tall = 1e6;
    let line = |x: f64| [-tall, 2.0 * tall].map(|y| [x, y, 0.0]).to_vec();
    let sheet = NurbsSurface {
        degree_u: 1,
        degree_v: 1,
        control_points: [-1.0, 1.0].map(line).to_vec(),
        weights: vec![vec![1.0; 2]; 2],
        knots_u: vec![0.0, 0.0, 1.0, 1.0],
        knots_v: vec![0.0, 0.0, 1.0, 1.0],
    };
    let side = |x: [f64; 2], y: [f64; 2]| {
        let [low, high] = y.map(|y| y * tall);
        flat(&[(x[0], low), (x[1], low), (x[1], high), (x[0], high)])
    };
    let hole = back(side([0.04, 0.09], [0.1, 0.9]));
    let loops = [side([0.0, 0.15], [0.0, 1.0]), hole];
    let m = fill(&net(sheet, 0.0), &loops, 0.0).unwrap();
    assert!(
        (area(&m) / (0.11 * tall) - 1.0).abs() < 1e-6,
        "{}",
        area(&m)
    );
}

/// Far from the origin, an offset of a sheet whose tangents vanish along two sides.
#[test]
fn offsets_of_far_nets() {
    let far = 1e5;
    let at = [0.0, 0.0, 0.0, 1.0];
    let sheet = NurbsSurface {
        degree_u: 3,
        degree_v: 3,
        control_points: at
            .map(|x| at.map(|y| [far + x, far + y, far]).to_vec())
            .to_vec(),
        weights: vec![vec![1.0; 4]; 4],
        knots_u: vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
        knots_v: vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
    };
    let lp = square(far, far, 1.0);
    let lp: Vec<P3> = lp.iter().map(|p| [p[0], p[1], far + 1.0]).collect();
    // The corner where both vanish.
    let laid = net::lay_out(&sheet, 1.0, &[lp], 1.5, MOST).unwrap();
    let off = norm(sub(laid.patch.point(0.0, 0.0), [far, far, far + 1.0]));
    assert!(off < 1e-3, "{off}");
}

#[test]
fn refuses_bad_nets() {
    let panel = patch(2.0, 3.0, [0.5, 1.5], [0.5, 1.5]);
    let mut short = pipe(2.0);
    short.knots_u.pop();
    refuses(
        "a knot short",
        net(short, 0.0),
        std::slice::from_ref(&panel),
        Unfilled::Surface,
    );
    let off = panel
        .iter()
        .map(|p| [1.1 * p[0], 1.1 * p[1], p[2]])
        .collect();
    refuses(
        "off the surface",
        net(pipe(2.0), 0.0),
        &[off],
        Unfilled::OffSurface,
    );
    let eight = round(&[(0.5, 0.0), (1.0, 2.0), (1.0, 0.0), (0.5, 2.0)]);
    refuses(
        "an eight",
        net(pipe(2.0), 0.0),
        &[eight],
        Unfilled::Crossing,
    );
}

/// A boundary with a corner at a pole, where the tube crosses the axis or touches it.
#[test]
fn round_corners_at_a_pole() {
    for (major, minor) in [(1.0f64, 2.0), (-1.0, 2.0), (2.0, 2.0), (0.2, 3.0)] {
        let end = (-major / minor).acos();
        let low = 0.3 * end;
        let all = part(major, minor, TAU, [-end, end]);
        let carrier = round_of(major, minor);
        // A pole is one point, however it was reckoned.
        let snap = |p: &mut P3| {
            if p[0].hypot(p[1]) < 1e-9 {
                *p = [0.0, 0.0, minor * end.sin() * p[2].signum()];
            }
        };
        let fills_one = |name: &str, carrier: &Carrier, loops: &[Vec<P3>], want: f64| {
            let name = &format!("{major} {minor}: {name}");
            let mut m = fill(carrier, loops, 0.0).unwrap_or_else(|e| panic!("{name}: {e:?}"));
            let got = area(&m);
            assert!((got / want - 1.0).abs() < 0.012, "{name}: {got} not {want}");
            let mut loops = loops.to_vec();
            m.pos.iter_mut().for_each(snap);
            loops.iter_mut().flatten().for_each(snap);
            // As is a corner a little off it, but for rounding.
            let close = |p: P3| p[0].hypot(p[1]) < 1e-2;
            let near: Vec<P3> = loops
                .iter()
                .flatten()
                .copied()
                .filter(|p| close(*p))
                .collect();
            for p in m.pos.iter_mut().filter(|p| close(**p)) {
                if let Some(q) = near.iter().find(|q| norm(sub(**q, *p)) < 1e-12) {
                    *p = *q;
                }
            }
            let pos = &m.pos;
            m.tri.retain(|t| {
                [0, 1, 2]
                    .iter()
                    .all(|k| pos[t[*k] as usize] != pos[t[(k + 1) % 3] as usize])
            });
            // Two loops with a side in common have the very same slivers beside it, and
            // the line between two corners at a pole is cut elsewhere on its other walk.
            if !name.contains("shared") && !name.contains("two corners") {
                check_rim(name, &m, &loops);
            }
            // Slivers between a side and its chords stand edge on, as beside any side
            // along a meridian; they hold next to no area.
            let turned = |t: &&[u32; 3]| {
                let n = turn(corners(&m, **t));
                t.iter().any(|i| dot(n, m.nor[*i as usize]) < 0.0)
            };
            let one = |t: &[u32; 3]| 0.5 * norm(turn(corners(&m, *t)));
            let edge_on: f64 = m.tri.iter().filter(turned).map(one).sum();
            let most = if name.contains("two corners") {
                2e-3
            } else {
                1e-3
            };
            assert!(edge_on < most * got, "{name}: {edge_on} of {got} turned");
            assert!(
                m.nor.iter().all(|n| (norm(*n) - 1.0).abs() < 1e-12),
                "{name}"
            );
        };
        let fills_round = |name: &str, carrier: &Carrier, loops: &[Vec<P3>], want: f64| {
            fills_one(name, carrier, loops, want);
            // The lobe within the axis' crossing, whose normal is turned round.
            if major < 0.0 {
                let lobe = Carrier::Round {
                    o: O,
                    z: Z,
                    x: X,
                    major: -major,
                    minor,
                    inner: true,
                };
                let loops: Vec<_> = loops.iter().cloned().map(back).collect();
                fills_one(&format!("lobe, {name}"), &lobe, &loops, want);
            }
        };
        let wedge = |a: f64, b: f64, [t, u]: [f64; 2]| {
            let mut l = walk(major, minor, &[(a, t), (b, t), (b, u), (a, u)]);
            l.dedup_by(|p, q| norm(sub(*p, *q)) < 1e-12);
            l
        };
        for wide in [0.01, 1.0, 0.5 * TAU, 4.5, 6.2] {
            for from in [0.0, 2.9] {
                for (what, t) in [
                    ("top", [low, end]),
                    ("bottom", [-end, low]),
                    ("both", [-end, end]),
                ] {
                    let name = format!("{what} {wide} {from}");
                    let l = wedge(from, from + wide, t);
                    let want = part(major, minor, wide, t);
                    fills_round(&name, &carrier, std::slice::from_ref(&l), want);
                    if all - want > 0.05 * all {
                        fills_round(&format!("{name} rest"), &carrier, &[back(l)], all - want);
                    }
                }
            }
        }
        let t = [low, end];
        // The seam of a cap ends at the pole. It is one edge, so its points are the very same.
        let whole_rim = |a: f64| path(major, minor, &[(a, low), (a + TAU, low)]);
        let cap = |a: f64| {
            let mut l = whole_rim(a);
            let seam = path(major, minor, &[(a, low), (a, end)]);
            *l.last_mut().unwrap() = seam[0];
            l.extend(&seam[1..]);
            l.push(on(major, minor, a, end));
            l.extend(seam[1..].iter().rev());
            l
        };
        let seamed = cap(0.4);
        let want = part(major, minor, TAU, t);
        fills_round("cap", &carrier, std::slice::from_ref(&seamed), want);
        fills_round("cap back", &carrier, &[back(seamed.clone())], want);
        let cut = back(wedge(1.0, 2.5, [0.6 * end, end]));
        let want = want - part(major, minor, 1.5, [0.6 * end, end]);
        let both = [seamed, cut];
        fills_round("a cut in a seamed cap", &carrier, &both, want);
        let both = both.map(back);
        fills_round("a cut in a seamed cap, back", &carrier, &both, want);
        let mut all = vec![back(both[0].clone())];
        all.extend([(1.0, 4.5), (5.0, 6.0)].map(|(a, b)| back(wedge(a, b, [0.6 * end, end]))));
        let want = part(major, minor, TAU, t) - part(major, minor, 4.5, [0.6 * end, end]);
        fills_round("cuts in a seamed cap", &carrier, &all, want);
        let all: Vec<_> = all.into_iter().map(back).collect();
        fills_round("cuts in a seamed cap, back", &carrier, &all, want);
        // The corner of both a little off the pole.
        let size = extent([&both[0][..]]).unwrap();
        let mut off = both;
        let corners = off.iter_mut().flatten();
        for p in corners.filter(|p| p[0].hypot(p[1]) < 1e-9) {
            p[0] += 5e-5 * size;
        }
        let want = part(major, minor, TAU, t) - part(major, minor, 1.5, [0.6 * end, end]);
        fills_round("a cut off the pole, back", &carrier, &off, want);
        let rim = path(major, minor, &[(0.0, low), (TAU, low)]);
        let cut = back(wedge(1.0, 2.5, [0.6 * end, end]));
        let want = part(major, minor, TAU, t) - part(major, minor, 1.5, [0.6 * end, end]);
        fills_round("a cut in a cap", &carrier, &[rim, cut], want);
        let (u, v) = (0.5 * end, 0.7 * end);
        let hole = back(walk(
            major,
            minor,
            &[(0.3, u), (0.7, u), (0.7, v), (0.3, v)],
        ));
        let want = part(major, minor, 1.0, t) - part(major, minor, 0.4, [u, v]);
        fills_round("a hole", &carrier, &[wedge(0.0, 1.0, t), hole], want);
        // Several loops at one pole, narrow and wide, side by side and with one side in common.
        for t in [t, [-end, low]] {
            for sides in [
                vec![(0.0, 1.0), (2.0, 3.0)],
                vec![(0.0, 4.0), (4.2, 6.0)],
                vec![(0.0, 0.5 * TAU), (4.0, 4.5)],
                vec![(0.0, 1.0), (1.0, 2.5)],
                vec![(5.0, 7.0), (1.0, 1.5), (2.0, 4.9)],
            ] {
                let close = |s: &(f64, f64)| (s.1 - sides[1].0).abs() < 1e-9;
                let what = if close(&sides[0]) { "shared" } else { "apart" };
                let wide: f64 = sides.iter().map(|s| s.1 - s.0).sum();
                let mut all: Vec<_> = sides.iter().map(|s| wedge(s.0, s.1, t)).collect();
                let want = part(major, minor, wide, t);
                for _ in 0..2 {
                    all.rotate_left(1);
                    fills_round(
                        &format!("wedges {what} {sides:?} {t:?}"),
                        &carrier,
                        &all,
                        want,
                    );
                }
                // The same as cuts in a cap, whose rim or seam bounds the rest.
                let edge = if t[0] == low { t[0] } else { t[1] };
                let rim = path(major, minor, &[(0.0, edge), (TAU, edge)]);
                let rim = if t[0] == low { rim } else { back(rim) };
                let near = if t[0] == low {
                    [0.6 * end, end]
                } else {
                    [-end, -0.6 * end]
                };
                let mut all: Vec<_> = sides.iter().map(|s| back(wedge(s.0, s.1, near))).collect();
                all.push(rim);
                let want = part(major, minor, TAU, t) - part(major, minor, wide, near);
                for _ in 0..2 {
                    all.rotate_left(1);
                    fills_round(
                        &format!("cuts {what} {sides:?} {t:?}"),
                        &carrier,
                        &all,
                        want,
                    );
                }
            }
        }
        // Cuts with one side in common by two reckonings, where angles start too.
        for off in [0.0, 1e-12, 0.9e-9, 3e-9, 1e-7, 1e-6] {
            for off in [off, -off] {
                for a in [0.0, 1.0] {
                    let sides = [(a - 1.0, a + off), (a, a + 1.5)];
                    let near = [0.6 * end, end];
                    let mut all = vec![whole_rim(0.0)];
                    all.extend(sides.map(|s| back(wedge(s.0, s.1, near))));
                    let want = part(major, minor, TAU, t) - part(major, minor, 2.5, near);
                    let name = format!("shared {a} {off}");
                    fills_round(&name, &carrier, &all, want);
                    let want = part(major, minor, 2.5, t);
                    fills_round(&name, &carrier, &sides.map(|s| wedge(s.0, s.1, t)), want);
                }
            }
        }
        let mut one = path(major, minor, &[(0.0, low), (1.0, low), (1.0, end)]);
        one.extend(path(
            major,
            minor,
            &[(2.0, end), (2.0, low), (3.0, low), (3.0, end)],
        ));
        one.extend(path(major, minor, &[(0.0, end), (0.0, low)]));
        let want = 2.0 * part(major, minor, 1.0, t);
        fills_round("two wedges in one", &carrier, &[one.clone()], want);
        // Its two corners there are written a little apart: no edge used twice.
        let size = extent([&one[..]]).unwrap();
        let k = one.iter().position(|p| p[0].hypot(p[1]) < 1e-9).unwrap();
        one[k][0] += 1e-6 * size;
        let below = |l: &Vec<P3>| back(l.iter().map(|p| [p[0], p[1], -p[2]]).collect());
        let under = below(&one);
        fills_round("two wedges in one, two corners", &carrier, &[one], want);
        fills_round("the same below, two corners", &carrier, &[under], want);
        // A seam with a point right beside the pole, which counts as the pole.
        let mut seamed = cap(0.4);
        let k = seamed.iter().position(|p| p[0].hypot(p[1]) < 1e-9).unwrap();
        let beside = on(major, minor, 0.4, end - 3e-5);
        seamed.splice(k..=k, [beside, seamed[k], beside]);
        let cut = back(wedge(1.0, 2.5, [0.6 * end, end]));
        let want = part(major, minor, TAU, t) - part(major, minor, 1.5, [0.6 * end, end]);
        let both = [seamed, cut];
        fills_round("a seam past the pole, two corners", &carrier, &both, want);
        let both = both.each_ref().map(below);
        fills_round("a seam below, two corners", &carrier, &both, want);
        // The corner is written a little off the pole, in points that go round it.
        let size = extent([&wedge(0.0, 1.0, t)[..]]).unwrap();
        for off in [1e-7, 1e-5, 5e-5] {
            for turned in [false, true] {
                let mut l = wedge(0.0, 1.0, t);
                let k = l.iter().position(|p| p[0].hypot(p[1]) < 1e-9).unwrap();
                let p = l[k];
                let mut near = [[-1.0, 0.3], [0.2, -1.0], [0.5, 0.5]]
                    .map(|[x, y]| [p[0] + x * off * size, p[1] + y * off * size, p[2]]);
                if turned {
                    near.reverse();
                }
                l.splice(k..=k, near);
                let want = part(major, minor, 1.0, t);
                fills_round(&format!("off {off} {turned}"), &carrier, &[l], want);
            }
        }
        // A face far smaller than the tube, as good as flat.
        for high in [2e-6, 1e-8, 5e-11] {
            if major != minor {
                // At any angle, as one reckoned twice must meet itself: at the pole, and
                // where a rim comes round to its start.
                for a in (0..12).map(|i| 1.13 * f64::from(i) - 7.0) {
                    let rim = |h: f64| path(major, minor, &[(a, h), (a + TAU, h)]);
                    let (low, mid) = (end - high, end - 0.5 * high);
                    for (what, loops, wide) in [
                        ("wedge", vec![wedge(a, a + 1.0, [low, end])], 1.0),
                        ("cap", vec![rim(low)], TAU),
                        ("ring", vec![rim(low), back(rim(mid))], 0.75 * TAU),
                    ] {
                        let name = format!("{major} {what} {high} {a}");
                        let want = 0.5 * wide * (minor * high).powi(2) * end.sin();
                        let m = fill(&carrier, &loops, 0.0);
                        let got = area(&m.unwrap_or_else(|e| panic!("{name}: {e:?}")));
                        assert!((got / want - 1.0).abs() < 0.012, "{name}: {got}");
                    }
                }
            }
        }
        // Next to the pole the loop has points on the widest circle, or past it. Which pole
        // it is at tells the point there, not they.
        if major != minor {
            for h in [0.0, -0.2] {
                let l: Vec<P3> = [(0.0, h), (0.25, h), (0.5, h), (0.0, end)]
                    .map(|(a, h)| on(major, minor, a, h))
                    .to_vec();
                let least = l[0][2] - 1e-9;
                let m = fill(&carrier, &[l], 0.0).unwrap_or_else(|e| panic!("{h}: {e:?}"));
                assert!(m.pos.iter().all(|p| p[2] >= least), "{major} {h}");
            }
        }
        // All of a loop is near the pole, which it goes round. A tube that only touches the
        // axis is too thin there to tell angles.
        if major != minor {
            let rim = path(major, minor, &[(0.0, low), (TAU, low)]);
            let tiny = end - 5e-5 * size / minor;
            let ring = back(path(major, minor, &[(0.0, tiny), (TAU, tiny)]));
            let want = part(major, minor, TAU, t);
            fills_round("a tiny hole", &carrier, &[rim, ring], want);
        }
    }
}
