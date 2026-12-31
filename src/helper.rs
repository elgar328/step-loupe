//! Filling faces in a second Worker.
//!
//! The reader works in one call, which can send but not receive. So it sends some of the
//! faces to a helper as it comes to them, each as numbers, and leaves a row of kind `AWAY`
//! in the geometry where the face's own would be; the helper makes one row for every face it
//! gets, in the same order, and the page puts the two together. The reader fills faces too,
//! as many as keep it no faster than the helper: what it sends would lie waiting otherwise.
//!
//! What a face takes is known only once it is filled, so the reader cannot tell when the two
//! have used up the room together. The helper adds it up at the end. When it is too much, the
//! page reads the file again without a helper, which cuts the model where it always does.

use crate::tess::{fill, Carrier, FaceMesh, P3};
use crate::{apply, apply_dir, Geometry, Mat, Sink, AWAY, FACE, IDENTITY, ROOM};
use step_io::scene::NurbsSurface;
use wasm_bindgen::prelude::*;

/// Numbers gathered before they go to the helper.
const BATCH: usize = 1 << 15;
/// What a face costs besides its boundary's points, in points.
const FACE_COST: f64 = 5.0;
/// What the reader has to do for a face it fills, against the helper: it walks the model
/// besides.
const READER_COST: f64 = 1.5;

/// The most numbers sent for one file, a quarter of the room in bytes. They may all lie
/// waiting, and a small file can ask for any amount: a long edge goes along with every face
/// that has it. No real file of over a thousand takes half.
const MOST_SENT: usize = ROOM / 4 / size_of::<f64>();

/// The reader's side: which faces go to the helper, and those gathered for it.
#[derive(Default)]
pub struct Share {
    reader: f64,
    helper: f64,
    /// Numbers sent or gathered so far.
    sent: usize,
    pub batch: Vec<f64>,
}

impl Share {
    /// Whether the helper takes the next face. The one with less to do so far does, and
    /// the reader once enough is sent.
    pub fn takes(&mut self, loops: &[Vec<P3>]) -> bool {
        if self.sent >= MOST_SENT {
            return false;
        }
        let points: usize = loops.iter().map(Vec::len).sum();
        let cost = FACE_COST + points as f64;
        let away = self.helper + cost <= self.reader + cost * READER_COST;
        if away {
            self.helper += cost;
        } else {
            self.reader += cost * READER_COST;
        }
        away
    }

    pub fn send(&mut self, sink: &Sink, job: &Job<'_>) {
        let before = self.batch.len();
        job.write(&mut self.batch);
        self.sent += self.batch.len() - before;
        if self.batch.len() >= BATCH {
            self.flush(sink);
        }
    }

    pub fn flush(&mut self, sink: &Sink) {
        if !self.batch.is_empty() {
            sink.faces(&self.batch);
            self.batch.clear();
        }
    }
}

/// A face for the helper: its node, the repeated part it is in or 0, where it stands, and
/// what `fill` takes.
pub struct Job<'a> {
    pub id: u32,
    pub body: u32,
    pub world: &'a Mat,
    pub sag: f64,
    pub carrier: &'a Carrier,
    pub loops: &'a [Vec<P3>],
}

impl Job<'_> {
    fn write(&self, out: &mut Vec<f64>) {
        out.extend([f64::from(self.id), f64::from(self.body), self.sag]);
        out.extend(self.world[..3].iter().flatten());
        let mut frame = |kind: f64, axes: [&P3; 3], sizes: &[f64]| {
            out.push(kind);
            out.extend(axes.into_iter().flatten());
            out.extend(sizes);
        };
        match self.carrier {
            Carrier::Plane { o, z, x } => frame(0.0, [o, z, x], &[]),
            Carrier::Cylinder { o, z, x, r } => frame(1.0, [o, z, x], &[*r]),
            Carrier::Cone { o, z, x, r, half } => frame(2.0, [o, z, x], &[*r, *half]),
            Carrier::Round {
                o,
                z,
                x,
                major,
                minor,
                inner,
            } => {
                let inner = f64::from(u8::from(*inner));
                frame(3.0, [o, z, x], &[*major, *minor, inner]);
            }
            Carrier::Net { basis, out: far } => {
                out.extend([4.0, *far, basis.degree_u as f64, basis.degree_v as f64]);
                out.push(basis.control_points.len() as f64);
                for row in &basis.control_points {
                    out.push(row.len() as f64);
                    out.extend(row.iter().flatten());
                }
                out.push(basis.weights.len() as f64);
                for list in basis.weights.iter().chain([&basis.knots_u, &basis.knots_v]) {
                    out.push(list.len() as f64);
                    out.extend(list);
                }
            }
        }
        out.push(self.loops.len() as f64);
        for points in self.loops {
            out.push(points.len() as f64);
            out.extend(points.iter().flatten());
        }
    }
}

/// Reads what `Job::write` wrote. The numbers come from the reader alone, never from a file.
struct Numbers<'a>(std::slice::Iter<'a, f64>);

impl Numbers<'_> {
    fn one(&mut self) -> f64 {
        *self.0.next().expect("a whole face")
    }

    fn count(&mut self) -> usize {
        self.one() as usize
    }

    fn point(&mut self) -> P3 {
        [self.one(), self.one(), self.one()]
    }

    fn list<T>(&mut self, mut each: impl FnMut(&mut Self) -> T) -> Vec<T> {
        (0..self.count()).map(|_| each(self)).collect()
    }

    fn carrier(&mut self) -> Carrier {
        let kind = self.count();
        if kind == 4 {
            let out = self.one();
            let (degree_u, degree_v) = (self.count(), self.count());
            let basis = Box::new(NurbsSurface {
                degree_u,
                degree_v,
                control_points: self.list(|n| n.list(Self::point)),
                weights: self.list(|n| n.list(Self::one)),
                knots_u: self.list(Self::one),
                knots_v: self.list(Self::one),
            });
            return Carrier::Net { basis, out };
        }
        let (o, z, x) = (self.point(), self.point(), self.point());
        match kind {
            0 => Carrier::Plane { o, z, x },
            1 => Carrier::Cylinder {
                o,
                z,
                x,
                r: self.one(),
            },
            2 => Carrier::Cone {
                o,
                z,
                x,
                r: self.one(),
                half: self.one(),
            },
            _ => Carrier::Round {
                o,
                z,
                x,
                major: self.one(),
                minor: self.one(),
                inner: self.one() != 0.0,
            },
        }
    }
}

/// The vertices of a face at `world`, each with the surface's normal.
pub fn vertices<'a>(mesh: &'a FaceMesh, world: &'a Mat) -> impl Iterator<Item = f32> + 'a {
    mesh.pos.iter().zip(&mesh.nor).flat_map(|(p, n)| {
        let (p, n) = (apply(world, *p), apply_dir(world, *n));
        [p[0], p[1], p[2], n[0], n[1], n[2]].map(|c| c as f32)
    })
}

/// The helper's side.
#[wasm_bindgen]
#[derive(Default)]
pub struct Helper {
    /// Bytes its geometry took.
    spent: usize,
    /// Triangles in each repeated part, and in the first place those in none.
    triangles: Vec<usize>,
    /// The faces it could not fill: their node, their repeated part and why.
    refused: Vec<(u32, u32, &'static str)>,
}

/// The most the helper makes. The reader may take all the room besides, so a file made to
/// ask for too much gets half as much again before it is read anew.
const HELPER_ROOM: usize = ROOM / 2;

#[wasm_bindgen]
impl Helper {
    #[wasm_bindgen(constructor)]
    pub fn new() -> Helper {
        Helper::default()
    }

    /// Fill the faces of one batch and give their rows to `sink`.
    pub fn fill(&mut self, batch: &[f64], sink: &Sink) {
        let mut geom = Geometry::new(sink);
        self.fill_into(batch, &mut geom);
        geom.flush();
    }

    /// Once the last batch is filled: the reader has so many bytes and triangles left, and
    /// places each repeated part so many times. If all of it fits, `sink` gets the refused
    /// faces as JSON, `[[id, why, places], ...]`, else nothing.
    pub fn finish(&self, places: &[u32], room: u32, drawn: u32, sink: &Sink) {
        if let Some(refused) = self.settle(places, room as usize, drawn as usize) {
            sink.text(refused.as_bytes());
        }
    }
}

impl Helper {
    fn full(&self) -> bool {
        self.spent >= HELPER_ROOM
    }

    pub(crate) fn fill_into(&mut self, batch: &[f64], geom: &mut Geometry<'_>) {
        let mut numbers = Numbers(batch.iter());
        while !self.full() && !numbers.0.as_slice().is_empty() {
            let (id, body, sag) = (numbers.one() as u32, numbers.count(), numbers.one());
            let mut world = IDENTITY;
            for x in world[..3].iter_mut().flatten() {
                *x = numbers.one();
            }
            let carrier = numbers.carrier();
            let loops = numbers.list(|n| n.list(Numbers::point));
            match fill(&carrier, &loops, sag) {
                Ok(mesh) => {
                    let tri = mesh.tri.iter().flatten().copied();
                    let [d, tri] = geom.push(id, FACE, vertices(&mesh, &world), tri);
                    self.spent += (4 + d + tri) * 4;
                    if self.triangles.len() <= body {
                        self.triangles.resize(body + 1, 0);
                    }
                    self.triangles[body] += tri / 3;
                }
                Err(why) => {
                    geom.push(id, AWAY, [], []);
                    self.refused.push((id, body as u32, why.reason()));
                }
            }
        }
    }

    pub(crate) fn settle(&self, places: &[u32], room: usize, drawn: usize) -> Option<String> {
        let at = |body: usize| places.get(body).copied().unwrap_or(0);
        let more = self.triangles.iter().enumerate();
        let more = more.fold(0usize, |sum, (body, n)| {
            sum.saturating_add(n.saturating_mul(at(body) as usize))
        });
        // As in the reader, none left is too little.
        if self.full() || self.spent >= room || more >= drawn {
            return None;
        }
        let refused = self.refused.iter();
        let refused: Vec<_> = refused
            .map(|&(id, body, why)| (id, why, at(body as usize)))
            .collect();
        Some(serde_json::to_string(&refused).expect("the refused faces serialize"))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Every number of a face arrives as it was sent, whatever surface it lies on.
    #[test]
    fn a_face_as_numbers() {
        // No two alike, and none that text would carry over by chance.
        let next = std::cell::Cell::new(0.1f64);
        let n = || {
            next.set(next.get() * 1.1 + 1.0 / 3.0);
            next.get()
        };
        let p = || [n(), n(), n()];
        let (o, z, x) = (p(), p(), p());
        let round = |inner| Carrier::Round {
            o,
            z,
            x,
            major: n(),
            minor: n(),
            inner,
        };
        let list = |many: usize| (0..many).map(|_| n()).collect::<Vec<_>>();
        let basis = Box::new(NurbsSurface {
            degree_u: 1,
            degree_v: 2,
            control_points: (0..2).map(|_| (0..3).map(|_| p()).collect()).collect(),
            weights: (0..2).map(|_| list(3)).collect(),
            knots_u: list(4),
            knots_v: list(6),
        });
        let carriers = [
            Carrier::Plane { o, z, x },
            Carrier::Cylinder { o, z, x, r: n() },
            Carrier::Cone {
                o,
                z,
                x,
                r: n(),
                half: n(),
            },
            round(false),
            round(true),
            Carrier::Net { basis, out: -n() },
        ];
        let loops = [vec![p(), p(), p()], vec![], vec![p()]];
        let mut world = IDENTITY;
        world[..3].iter_mut().flatten().for_each(|x| *x = n());
        let sag = n();
        let write = |carrier: &Carrier, loops: &[Vec<P3>]| {
            let mut out = Vec::new();
            let job = Job {
                id: 7,
                body: 3,
                world: &world,
                sag,
                carrier,
                loops,
            };
            job.write(&mut out);
            out
        };
        for carrier in &carriers {
            let sent = write(carrier, &loops);
            assert_eq!(sent[..3], [7.0, 3.0, sag]);
            let mut numbers = Numbers(sent[15..].iter());
            let carrier = numbers.carrier();
            let loops = numbers.list(|n| n.list(Numbers::point));
            assert!(numbers.0.as_slice().is_empty());
            assert_eq!(write(&carrier, &loops), sent);
        }
    }

    /// The two get about as much to do, and the reader never far less than the helper.
    #[test]
    fn a_fair_share() {
        let mut share = Share::default();
        let face = |n: usize| vec![vec![[0.0; 3]; n]];
        for i in 0..1000 {
            share.takes(&face(if i % 97 == 0 { 5000 } else { 4 + i % 13 }));
            let apart = (share.reader - share.helper).abs();
            assert!(apart <= 5005.0 * READER_COST, "{i}: {apart}");
        }
        // Enough is enough, however little the helper has to do.
        share.reader = f64::MAX;
        share.sent = MOST_SENT - 1;
        assert!(share.takes(&face(4)));
        share.sent += 1;
        assert!(!share.takes(&face(4)));
    }
}
