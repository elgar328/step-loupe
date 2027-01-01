//! WASM glue for step-loupe (the step-io STEP viewer): `load_step(source, sink)` reads a
//! STEP file piece by piece from a JS source, walks the scene, and hands the result to a
//! JS sink as it is made: a JSON bundle (report, header, tree) in pieces, and the
//! rendered geometry in binary runs. The HTML/three.js front-end renders both.

use std::collections::{BTreeMap, HashMap, HashSet};
use std::rc::Rc;

use serde::Serialize;
use step_io::model;
use step_io::scene::{
    ApprovalDate, Edge, Face, Feature, FeatureGeometry, GeometricSet, NurbsCurve, NurbsSurface,
    Person, ProductDef, Rgb, Scene, SetElement, Solid, Surface, SurfaceKind, SurfaceModel,
    Transform, Vertex,
};
use step_io::{EntityKey, Orientation};
use wasm_bindgen::prelude::*;

mod helper;
mod tess;

use helper::{Job, Share};
use tess::{add, dot, fill, mul, norm, sub, Carrier, FaceMesh, P3};

// ---------- 4x4 transforms (row-major, p' = M·p, column vectors) ----------

type Mat = [[f64; 4]; 4];
const IDENTITY: Mat = [
    [1.0, 0.0, 0.0, 0.0],
    [0.0, 1.0, 0.0, 0.0],
    [0.0, 0.0, 1.0, 0.0],
    [0.0, 0.0, 0.0, 1.0],
];

fn mat_mul(a: &Mat, b: &Mat) -> Mat {
    let mut m = [[0.0f64; 4]; 4];
    for (i, row) in m.iter_mut().enumerate() {
        for (j, cell) in row.iter_mut().enumerate() {
            *cell = (0..4).map(|k| a[i][k] * b[k][j]).sum();
        }
    }
    m
}

/// Transform a point by a row-major 4x4 (implicit w = 1).
fn apply(m: &Mat, p: [f64; 3]) -> [f64; 3] {
    [
        m[0][0] * p[0] + m[0][1] * p[1] + m[0][2] * p[2] + m[0][3],
        m[1][0] * p[0] + m[1][1] * p[1] + m[1][2] * p[2] + m[1][3],
        m[2][0] * p[0] + m[2][1] * p[1] + m[2][2] * p[2] + m[2][3],
    ]
}

/// Turn a direction by a placement, without moving it. A placement only turns and
/// moves, so a unit normal stays one.
fn apply_dir(m: &Mat, d: [f64; 3]) -> [f64; 3] {
    [0, 1, 2].map(|i| m[i][0] * d[0] + m[i][1] * d[1] + m[i][2] * d[2])
}

// ---------- JSON shapes ----------

#[derive(Serialize)]
struct Header {
    file_name: String,
    time_stamp: String,
    author: Vec<String>,
    organization: Vec<String>,
    preprocessor: String,
    originating_system: String,
    authorisation: String,
    description: String,
    /// Identified schema, clean label (e.g. `AP242 ed2 (IS)`).
    schema: String,
    /// Raw `FILE_SCHEMA` token(s), verbatim.
    raw_schema: Vec<String>,
}

#[derive(Serialize)]
struct Report {
    n_in: usize,
    validated: usize,
    n_synth: usize,
    dropped: Vec<(u64, String)>,
    norm: Vec<(u64, String)>,
    /// Kept as read although it breaks the schema.
    nonstandard: Vec<(u64, String)>,
    parse_warnings: Vec<String>,
}

/// One tree node, written out as soon as it is made: children come before their
/// parent, and the page places each node by its `id`. `children` refer to nodes
/// by id (`>= 0`) and to groups by `-1 - index` into the bundle's `groups`, so a
/// node under several parents (an edge shared by two faces) is listed once.
#[derive(Serialize)]
struct Node {
    #[serde(skip_serializing_if = "Option::is_none")]
    id: Option<u32>,
    kind: &'static str,
    label: String,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    meta: Vec<[String; 2]>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    children: Vec<i64>,
}

// ---------- output ----------

#[wasm_bindgen]
extern "C" {
    /// Where the file comes from: `readInto(buf)` fills the front of `buf` with
    /// the next bytes and returns how many, 0 at the end. It throws a string
    /// when reading fails.
    pub type Source;
    #[wasm_bindgen(method, catch, js_name = readInto)]
    fn read_into(this: &Source, buf: &mut [u8]) -> Result<usize, JsValue>;

    /// Where the result goes, as it is made. `text(bytes)` takes the next piece
    /// of the JSON bundle, valid UTF-8 by itself; `geometry(rows, d, tri)` the
    /// next run of rendered geometry (see `Geometry`). Both get views into wasm
    /// memory, valid only during the call. `progress(step, percent)` tells how far
    /// the step `TRACING` or `BUILDING` has come.
    pub type Sink;
    #[wasm_bindgen(method)]
    fn text(this: &Sink, bytes: &[u8]);
    #[wasm_bindgen(method)]
    fn geometry(this: &Sink, rows: &[u32], d: &[f32], tri: &[u32]);
    #[wasm_bindgen(method)]
    fn progress(this: &Sink, step: u32, percent: u32);
    /// The next faces for the helper to fill, see `helper`.
    #[wasm_bindgen(method)]
    fn faces(this: &Sink, batch: &[f64]);
    /// The helper has all its faces. For `Helper::finish`: how often each repeated part
    /// is placed, and the bytes and triangles left.
    #[wasm_bindgen(method)]
    fn placed(this: &Sink, places: &[u32], room: u32, drawn: u32);
}

/// Sampling the edges' curves.
const TRACING: u32 = 1;
/// Filling the faces and placing the parts.
const BUILDING: u32 = 2;

/// How far one step has come, told at its start and at every percent.
struct Progress<'a> {
    tell: Box<dyn FnMut(u32) + 'a>,
    total: usize,
    done: usize,
    told: u32,
}

impl<'a> Progress<'a> {
    fn new(total: usize, mut tell: impl FnMut(u32) + 'a) -> Self {
        tell(0);
        Progress {
            tell: Box::new(tell),
            total,
            done: 0,
            told: 0,
        }
    }

    /// One more of the total is done.
    fn one(&mut self) {
        self.done += 1;
        self.reach(self.done, self.total);
    }

    /// `done` of `total` is done, by this count or another.
    fn reach(&mut self, done: usize, total: usize) {
        let percent = (done.min(total) as u64 * 100 / total.max(1) as u64) as u32;
        if percent > self.told {
            self.told = percent;
            (self.tell)(percent);
        }
    }
}

/// Bytes of JSON gathered before they go to the sink.
const TEXT_PIECE: usize = 64 << 10;

/// The JSON bundle, sent to the sink in pieces. A piece ends only after a whole
/// value, so no character is split between two pieces.
struct Json<'a> {
    sink: &'a Sink,
    buf: Vec<u8>,
}

impl<'a> Json<'a> {
    fn new(sink: &'a Sink) -> Self {
        Json {
            sink,
            buf: Vec::new(),
        }
    }

    fn raw(&mut self, s: &str) {
        self.buf.extend_from_slice(s.as_bytes());
    }

    /// Returns how many bytes it took.
    fn value<T: Serialize + ?Sized>(&mut self, v: &T) -> usize {
        let before = self.buf.len();
        serde_json::to_writer(&mut self.buf, v).expect("the bundle's values serialize");
        let bytes = self.buf.len() - before;
        if self.buf.len() >= TEXT_PIECE {
            self.flush();
        }
        bytes
    }

    fn flush(&mut self) {
        if !self.buf.is_empty() {
            self.sink.text(&self.buf);
            self.buf.clear();
        }
    }
}

// Kinds of rendered geometry, in `Geometry` rows.
const LINE: u32 = 0;
/// A straight segment between an edge's vertices, standing in for a curve that
/// could not be sampled.
const FALLBACK: u32 = 1;
const POINT: u32 = 2;
const MESH: u32 = 3;
/// A face's inside, on its surface. Its vertices are six numbers in `d`: x,y,z and
/// the surface's normal.
const FACE: u32 = 4;
/// What follows belongs to the repeated part whose number is the row's id, in the
/// part's own frame; after 0, to none, in the model's.
const BODY: u32 = 5;
/// The node, a component, holds the part whose number is in `tri`, at the place whose
/// matrix's upper three rows are in `d`.
const PLACE: u32 = 6;
/// A face the helper has: its next row goes here. From the helper, one it could not fill.
const AWAY: u32 = 7;

/// The most a model may take in the page, in bytes of geometry and tree, a repeated part
/// counted once. The largest of over a thousand real files takes a little over half. A
/// file of a few kilobytes can ask for any amount: parts that hold parts twice over double
/// with every level.
const ROOM: usize = 1 << 30;
/// The most levels of an assembly.
const DEEP: usize = 200;
/// What an id in a list to highlight takes there, as text and once read, about.
const ID: usize = 40;
/// What a byte of the tree's text takes in the page once it is read, about.
const READ: usize = 4;

/// The most triangles the view may draw, a repeated part's counted at every place: it is
/// sent once, so the room does not bound how often it is drawn. The largest real file
/// draws half of it.
const DRAWN: usize = 200_000_000;
/// Triangles a place counts as besides the part's own, about: a file can ask for a small
/// part at a great many.
const PLACING: usize = 1 << 10;

/// Floats and indices gathered before they go to the sink.
const GEOMETRY_RUN: usize = 1 << 18;

/// Rendered geometry, sent to the sink in runs, in the order it is made (a face
/// after its edges, though its node id is lower). Each item is four numbers in
/// `rows` (node id, kind, its floats in `d`, its indices in `tri`) and its values:
/// x,y,z points in `d` (a polyline, one point, or mesh vertices; a face's also
/// carry normals) and triangle indices in `tri`. An item is never split between
/// runs.
struct Geometry<'a> {
    sink: &'a Sink,
    rows: Vec<u32>,
    d: Vec<f32>,
    tri: Vec<u32>,
}

impl<'a> Geometry<'a> {
    fn new(sink: &'a Sink) -> Self {
        Geometry {
            sink,
            rows: Vec::new(),
            d: Vec::new(),
            tri: Vec::new(),
        }
    }

    fn push(
        &mut self,
        id: u32,
        kind: u32,
        d: impl IntoIterator<Item = f32>,
        tri: impl IntoIterator<Item = u32>,
    ) -> [usize; 2] {
        let (d0, tri0) = (self.d.len(), self.tri.len());
        // A non-finite coordinate goes in as 0, so it cannot spoil the view's bounds.
        self.d
            .extend(d.into_iter().map(|x| if x.is_finite() { x } else { 0.0 }));
        self.tri.extend(tri);
        let (d, tri) = (self.d.len() - d0, self.tri.len() - tri0);
        self.rows.extend([id, kind, d as u32, tri as u32]);
        if self.d.len() + self.tri.len() >= GEOMETRY_RUN {
            self.flush();
        }
        [d, tri]
    }

    fn flush(&mut self) {
        if !self.rows.is_empty() {
            self.sink.geometry(&self.rows, &self.d, &self.tri);
            self.rows.clear();
            self.d.clear();
            self.tri.clear();
        }
    }
}

// ---------- entry point ----------

struct SourceReader<'a>(&'a Source);

impl std::io::Read for SourceReader<'_> {
    fn read(&mut self, buf: &mut [u8]) -> std::io::Result<usize> {
        self.0
            .read_into(buf)
            .map_err(|e| std::io::Error::other(e.as_string().unwrap_or_else(|| format!("{e:?}"))))
    }
}

/// The most characters of a message. It may quote the file, where a word can be as long as
/// the file is: Safari hangs on one of some millions.
const MESSAGE: usize = 500;

/// What step-io says, cut where it gets too long to read.
fn message(text: &impl ToString) -> String {
    let mut text = text.to_string();
    if let Some((end, _)) = text.char_indices().nth(MESSAGE) {
        text.truncate(end);
        text.push('…');
    }
    text
}

/// Read the file from `source` into `sink`. When `helped`, some of its faces go to a
/// helper, and `placed` says when it has them all, unless the file cannot be read.
#[wasm_bindgen]
pub fn load_step(source: &Source, sink: &Sink, helped: bool) {
    let (model, rep) = match step_io::read(SourceReader(source)) {
        Ok(v) => v,
        Err(e) => {
            let error = match e {
                step_io::Error::Io(e) => format!("could not read the file: {e}"),
                e => format!("parse failed: {e}"),
            };
            let mut json = Json::new(sink);
            json.value(&serde_json::json!({ "ok": false, "error": message(&error) }));
            json.flush();
            return;
        }
    };

    let header = build_header(model.header());

    let report = Report {
        n_in: rep.entities_read,
        validated: rep.entities_kept,
        n_synth: rep.entities_added,
        dropped: rep
            .dropped
            .iter()
            .map(|(id, r)| (*id, message(r)))
            .collect(),
        norm: rep
            .normalized
            .iter()
            .map(|(id, note)| (*id, (*note).to_string()))
            .collect(),
        nonstandard: rep
            .kept_nonstandard
            .iter()
            .map(|(id, note)| (*id, (*note).to_string()))
            .collect(),
        parse_warnings: rep.parse_warnings.iter().map(message).collect(),
    };

    let scene = model.scene();
    let mut room = ROOM;
    // Every edge is read, then sampled.
    let edges = scene.all_edges().count();
    let mut tracing = Progress::new(2 * edges, |p| sink.progress(TRACING, p));
    let (curves, size) = edge_curves(&scene, &mut room, || tracing.one());
    let sag = CURVE_SAG * size;
    let lines = edge_lines(curves, sag, &mut room, || tracing.one());
    let faces = scene.all_faces().count();
    let building = Progress::new(faces, |p| sink.progress(BUILDING, p));
    let defs: Vec<_> = scene.root_definitions().collect();
    let repeated = repeated(defs.clone());
    let mut b = Builder::new(
        sink,
        sag,
        lines,
        FaceReader::new(&scene, sag),
        repeated,
        room,
        building,
    );
    b.share = helped.then(Share::default);
    b.json.raw(r#"{"ok":true,"header":"#);
    b.json.value(&header);
    b.json.raw(r#","report":"#);
    b.json.value(&report);
    // The nodes follow, each as it is made.
    b.json.raw(r#","nodes":["#);
    let mut roots = Vec::new();

    // Model tree: assembly hierarchy (root_definitions -> occurrences), with
    // each occurrence's placement transform baked into the emitted geometry.
    let mut visited = Vec::new();
    let mut emitted = HashSet::new();
    let mut model_nodes = Vec::new();
    for def in defs {
        model_nodes.push(i64::from(b.emit_def(
            &def,
            &IDENTITY,
            true,
            None,
            &mut visited,
            &mut emitted,
        )));
    }
    // Canonical top-level categories are always emitted (empty ones render
    // disabled), so "unsupported" reads differently from "absent in this file".
    roots.push(b.group("Model", model_nodes));

    // Fallback: any solid, surface model or geometric set not reached through
    // the product structure is shown at the origin, so geometry-only files
    // never lose their geometry.
    let mut orphans = Vec::new();
    for solid in scene.all_solids() {
        if !emitted.contains(&solid.key()) && !b.full() {
            let mut imap = HashMap::new();
            orphans.push(i64::from(b.solid_node(&solid, &IDENTITY, &mut imap)));
        }
    }
    for sm in scene.all_surface_models() {
        if !emitted.contains(&sm.key()) && !b.full() {
            let mut imap = HashMap::new();
            orphans.push(i64::from(b.surface_model_node(&sm, &IDENTITY, &mut imap)));
        }
    }
    for set in scene.all_geometric_sets() {
        if !emitted.contains(&set.key()) && !b.full() {
            let mut imap = HashMap::new();
            orphans.push(i64::from(b.set_node(&set, &IDENTITY, &mut imap)));
        }
    }
    roots.push(b.group("Unplaced geometry", orphans));
    // Every face is through: the helper need not wait for the rest.
    if let Some(share) = &mut b.share {
        share.flush(sink);
    }

    // Node id -> rendered geometry ids to highlight (features/PMI only), in id
    // order so the bundle is the same from run to run.
    let mut out_hl: BTreeMap<u32, Vec<u32>> = BTreeMap::new();

    // Features first: build the nodes and a key -> (node id, highlight ids) map
    // so PMI can cross-reference each by number and inherit its 3D highlight.
    // Description and referenced geometry go to the detail pane as meta rows.
    let mut feat_map: HashMap<EntityKey, (u32, Vec<u32>)> = HashMap::new();
    let mut features = Vec::new();
    for f in scene.all_features() {
        let node_id = b.next();
        let mut meta = Vec::new();
        if let Some(desc) = f.description() {
            if !desc.is_empty() {
                meta.push(kv("description", desc));
            }
        }
        let mut hl: Vec<u32> = Vec::new();
        for g in f.geometry() {
            meta.push(kv("ref", &fg_label(&g)));
            let key = fg_key(&g).filter(|k| b.hl_ids.contains_key(k));
            if let Some(key) = key {
                // Listed here, and kept for the PMI on it.
                if b.fits(b.hl_ids[&key].len(), ID + 4) {
                    hl.extend(&b.hl_ids[&key]);
                }
            }
        }
        if !hl.is_empty() {
            out_hl.insert(node_id, hl.clone());
        }
        feat_map.insert(f.key(), (node_id, hl));
        features.push(b.leaf(node_id, "Feature", feature_label(&f), meta));
    }

    // PMI. Datums are built first so tolerances can cross-reference them by
    // number; in the group they display after dimensions and tolerances.
    let mut datum_map: HashMap<EntityKey, u32> = HashMap::new();
    let mut datum_nodes = Vec::new();
    for dt in scene.all_datums() {
        let id = b.next();
        let mut meta = vec![kv("letter", dt.letter())];
        if !dt.name().is_empty() {
            meta.push(kv("name", dt.name()));
        }
        // Highlight the datum's physical feature (its face/edge) on selection, by
        // reusing the datum feature's own node id + highlight ids.
        if let Some(feat) = dt.datum_feature() {
            if let Some((feat_node_id, hl)) = feat_map.get(&feat.key()) {
                meta.push(kv("based on", &format!("Feature #{feat_node_id}")));
                if !hl.is_empty() && b.fits(hl.len(), ID) {
                    out_hl.insert(id, hl.clone());
                }
            }
        }
        datum_map.insert(dt.key(), id);
        datum_nodes.push(b.leaf(id, "Datum", format!("Datum {}", dt.letter()), meta));
    }

    let mut pmi = Vec::new();
    for d in scene.all_dimensions() {
        let id = b.next();
        let mut meta = Vec::new();
        let label = match d.value() {
            Some(v) => {
                meta.push(kv("value", &v.to_string()));
                format!("Dimension ({:?}): {v}", d.kind())
            }
            None => format!("Dimension ({:?})", d.kind()),
        };
        let mut hl: Vec<u32> = Vec::new();
        for f in d.features() {
            apply_feature_ref(&mut b, &mut meta, &mut hl, &feat_map, &f);
        }
        if !hl.is_empty() {
            out_hl.insert(id, hl);
        }
        pmi.push(b.leaf(id, "Dimension", label, meta));
    }
    for t in scene.all_tolerances() {
        let id = b.next();
        let mut meta = Vec::new();
        let mut tail = String::new();
        if let Some(m) = t.magnitude() {
            meta.push(kv("magnitude", &m.to_string()));
            tail.push_str(&format!(": {m}"));
        }
        let ds: Vec<_> = t.datums().collect();
        if !ds.is_empty() {
            let letters: Vec<String> = ds.iter().map(|d| d.letter().to_string()).collect();
            tail.push_str(&format!(" | {}", letters.join(",")));
            // cross-reference each datum to its PMI node number
            for d in &ds {
                match datum_map.get(&d.key()) {
                    Some(nid) => meta.push(kv("datum", &format!("Datum #{nid}: {}", d.letter()))),
                    None => meta.push(kv("datum", d.letter())),
                }
            }
        }
        let mut hl: Vec<u32> = Vec::new();
        if let Some(f) = t.feature() {
            apply_feature_ref(&mut b, &mut meta, &mut hl, &feat_map, &f);
        }
        if !hl.is_empty() {
            out_hl.insert(id, hl);
        }
        pmi.push(b.leaf(
            id,
            "Tolerance",
            format!("Tolerance ({:?}){tail}", t.kind()),
            meta,
        ));
    }
    pmi.extend(datum_nodes);
    roots.push(b.group("PMI", pmi));
    roots.push(b.group("Features", features));

    // Units (length/angle + modelling precision) — file-level info, shown in the
    // info panel next to the header, not as a selectable scene-tree group.
    let scene_units = scene.units();
    let mut units = Vec::new();
    if let Some(u) = &scene_units.length {
        units.push(kv("length", &format!("{} (×{} m)", u.name, u.to_si)));
    }
    if let Some(u) = &scene_units.angle {
        units.push(kv("angle", &format!("{} (×{} rad)", u.name, u.to_si)));
    }
    if let Some(p) = scene_units.precision {
        // Modelling uncertainty is tiny (e.g. 1e-7); scientific notation reads
        // better than a long decimal.
        units.push(kv("precision", &format!("{p:e}")));
    }

    // Display meshes.
    let mut meshes = Vec::new();
    for g in scene.all_mesh_groups() {
        for m in g.meshes() {
            if b.full() {
                break;
            }
            let id = b.next();
            let tris = m.triangles();
            b.draw(
                id,
                MESH,
                m.points().into_iter().flat_map(|p| p.map(|c| c as f32)),
                tris.iter().flat_map(|t| t.map(|i| i as u32)),
            );
            meshes.push(b.leaf(id, "Mesh", format!("Mesh ({} tris)", tris.len()), vec![]));
        }
    }
    roots.push(b.group("Meshes", meshes));

    b.geom.flush();
    if b.share.is_some() {
        // Cut short, the file is read again alone.
        let room = if b.short { 0 } else { b.room };
        sink.placed(&b.places, room as u32, b.drawn as u32);
    }
    let json = &mut b.json;
    json.raw(r#"],"tree":"#);
    json.value(&roots);
    json.raw(r#","groups":"#);
    json.value(&b.groups);
    if !units.is_empty() {
        json.raw(r#","units":"#);
        json.value(&units);
    }
    if !out_hl.is_empty() {
        // One list at a time: together they may be far more than a piece.
        json.raw(r#","hl":"#);
        for (i, (id, ids)) in out_hl.iter().enumerate() {
            json.raw(if i == 0 { "{" } else { "," });
            json.raw(&format!("\"{id}\":"));
            json.value(ids);
        }
        json.raw("}");
    }
    json.raw(r#","faces":"#);
    json.value(&b.faces);
    json.raw(r#","warnings":"#);
    let short = b
        .short
        .then(|| "the model is too large to show: part of it was left out".to_string());
    let warnings: Vec<String> = short
        .into_iter()
        .chain(scene.warnings().iter().map(message))
        .collect();
    json.value(&warnings);
    if b.short {
        json.raw(r#","short":true"#);
    }
    json.raw("}");
    json.flush();
}

// ---------- scene walk helpers ----------

/// The definitions placed more than once under `roots`, themselves or by what holds
/// them. Each is walked twice at most, however often it is placed.
fn repeated(roots: Vec<ProductDef<'_>>) -> HashSet<EntityKey> {
    let (mut once, mut again) = (HashSet::new(), HashSet::new());
    let mut todo = roots;
    while let Some(def) = todo.pop() {
        if once.insert(def.key()) || again.insert(def.key()) {
            todo.extend(def.children());
        }
    }
    again
}

/// What a repeated part holds itself, sent once.
struct Body {
    number: u32,
    nodes: Vec<i64>,
    /// Faces in it, and how many of them are filled or have nothing to fill.
    faces: [u64; 2],
    /// Triangles each place counts as.
    drawn: usize,
}

struct Builder<'a> {
    next: u32,
    json: Json<'a>,
    /// Whether a node has been written out, by id.
    listed: Vec<bool>,
    geom: Geometry<'a>,
    /// Geometry EntityKey -> rendered ids (faces, edge lines, vertex points) under
    /// it, accumulated across every placed instance. Lets features/PMI resolve
    /// the faces/edges they reference back to highlightable 3D objects.
    hl_ids: HashMap<EntityKey, Vec<u32>>,
    groups: Vec<Node>,
    /// How far a sampled curve may stray from its chord, in model units
    /// (`tessellate_nurbs`'s `sag`).
    sag: f64,
    /// Each edge's curve as a polyline, made once for every placed instance. The
    /// lines drawn and the faces' boundaries are the same points.
    lines: EdgeLines,
    reader: FaceReader<'a>,
    /// The definitions placed more than once.
    repeated: HashSet<EntityKey>,
    /// Those of them sent already.
    bodies: HashMap<EntityKey, Rc<Body>>,
    /// How many of those hold anything: they are numbered from 1.
    numbered: u32,
    /// The one being sent, or 0.
    body: u32,
    /// How often each stands somewhere, by number; what is in none, once.
    places: Vec<u32>,
    /// What goes to the helper, if there is one.
    share: Option<Share>,
    /// Faces placed, and how many of them are filled or have nothing to fill.
    faces: [u64; 2],
    /// Bytes that may still go to the page, or be kept for it.
    room: usize,
    /// Triangles that may still be drawn.
    drawn: usize,
    /// Whether something was left out for want of either.
    short: bool,
    /// Every face is filled about once, which takes most of the time.
    progress: Progress<'a>,
}

impl<'a> Builder<'a> {
    fn new(
        sink: &'a Sink,
        sag: f64,
        lines: EdgeLines,
        reader: FaceReader<'a>,
        repeated: HashSet<EntityKey>,
        room: usize,
        progress: Progress<'a>,
    ) -> Self {
        Builder {
            next: 0,
            json: Json::new(sink),
            listed: Vec::new(),
            geom: Geometry::new(sink),
            hl_ids: HashMap::new(),
            groups: Vec::new(),
            sag,
            lines,
            reader,
            repeated,
            bodies: HashMap::new(),
            numbered: 0,
            body: 0,
            places: vec![1],
            share: None,
            faces: [0; 2],
            room,
            drawn: DRAWN,
            short: false,
            progress,
        }
    }

    /// Whether there is no room for more. Whatever a file can ask for many times over
    /// asks here first: a part in an assembly, a body, a face, a boundary.
    fn full(&mut self) -> bool {
        let full = self.room == 0 || self.drawn == 0;
        self.short |= full;
        full
    }

    /// Whether `n` more things of so many bytes fit, which are then spent.
    fn fits(&mut self, n: usize, bytes: usize) -> bool {
        let bytes = bytes.saturating_mul(n);
        let fits = bytes <= self.room;
        self.short |= !fits;
        if fits {
            self.room -= bytes;
        }
        fits
    }

    fn spend(&mut self, n: usize, bytes: usize) {
        self.room = self.room.saturating_sub(bytes.saturating_mul(n));
    }

    /// Draw the item `id`.
    fn draw(
        &mut self,
        id: u32,
        kind: u32,
        d: impl IntoIterator<Item = f32>,
        tri: impl IntoIterator<Item = u32>,
    ) {
        let [d, tri] = self.geom.push(id, kind, d, tri);
        self.spend(4 + d + tri, 4);
        self.drawn = self.drawn.saturating_sub(match kind {
            // Two to a segment, and a dashed one's round ends.
            LINE => (d / 3).saturating_sub(1) * 2,
            FALLBACK => (d / 3).saturating_sub(1) * 6,
            POINT => 1,
            _ => tri / 3,
        });
    }

    /// Light `ids` up with `key`.
    fn light(&mut self, key: EntityKey, ids: &[u32]) {
        self.spend(ids.len(), 4);
        self.hl_ids.entry(key).or_default().extend(ids);
    }

    fn next(&mut self) -> u32 {
        let i = self.next;
        self.next += 1;
        i
    }

    /// Write the node `id` out and return it.
    fn put(
        &mut self,
        id: u32,
        kind: &'static str,
        label: String,
        meta: Vec<[String; 2]>,
        children: Vec<i64>,
    ) -> u32 {
        if !self.listed.is_empty() {
            self.json.raw(",");
        }
        let i = id as usize;
        if self.listed.len() <= i {
            self.listed.resize(i + 1, false);
        }
        self.listed[i] = true;
        let bytes = self.json.value(&Node {
            id: Some(id),
            kind,
            label,
            meta,
            children,
        });
        self.spend(bytes, READ);
        id
    }

    fn leaf(&mut self, id: u32, kind: &'static str, label: String, meta: Vec<[String; 2]>) -> i64 {
        i64::from(self.put(id, kind, label, meta, vec![]))
    }

    fn group(&mut self, label: &str, children: Vec<i64>) -> i64 {
        self.spend(children.len(), 8);
        self.groups.push(Node {
            id: None,
            kind: "Group",
            label: label.to_string(),
            meta: vec![],
            children,
        });
        -(self.groups.len() as i64)
    }

    fn built(&self, id: u32) -> bool {
        self.listed.get(id as usize).copied().unwrap_or(false)
    }

    /// Id deduped within one placed-instance map; distinct instances of a shared
    /// part get distinct ids (and distinct world-baked geometry).
    fn imap_id(&mut self, imap: &mut HashMap<EntityKey, u32>, key: EntityKey) -> u32 {
        if let Some(&i) = imap.get(&key) {
            return i;
        }
        let i = self.next();
        imap.insert(key, i);
        i
    }

    /// Walk one product-definition instance placed at `world`, recursing into its
    /// occurrences with accumulated transforms. `visited` guards against cycles
    /// on the current path (shared parts under different paths are fine).
    fn emit_def(
        &mut self,
        def: &ProductDef<'_>,
        world: &Mat,
        is_root: bool,
        placement: Option<Transform>,
        visited: &mut Vec<EntityKey>,
        emitted: &mut HashSet<EntityKey>,
    ) -> u32 {
        let key = def.key();
        let cyclic = visited.contains(&key);
        // Every level takes some of the stack, which is small.
        let deep = visited.len() >= DEEP;
        self.short |= deep;
        visited.push(key);

        let node_id = self.next();
        let mut children = Vec::new();
        if !cyclic && !deep {
            children = if self.repeated.contains(&key) {
                self.place(def, node_id, world, emitted)
            } else {
                self.own_nodes(def, world, emitted)
            };
            // placed children (occurrences carry the transform)
            for occ in def.occurrences() {
                if self.full() {
                    break;
                }
                if let Some(child) = occ.definition() {
                    let tf = occ.transform();
                    let local = tf.as_ref().and_then(|t| t.matrix()).unwrap_or(IDENTITY);
                    let child_world = mat_mul(world, &local);
                    children.push(i64::from(self.emit_def(
                        &child,
                        &child_world,
                        false,
                        tf,
                        visited,
                        emitted,
                    )));
                }
            }
        }
        visited.pop();

        let (label, mut meta) = def_label_meta(def);
        if let Some(d) = def.description() {
            if !d.is_empty() {
                meta.push(kv("description", d));
            }
        }
        // Placement frame this component sits at (the occurrence's target frame),
        // plus its absolute position in the scene.
        if let Some(tf) = &placement {
            meta.push(kv("origin", &fmt3(tf.to.origin)));
            meta.push(kv("axis", &fmt3(tf.to.axis)));
            meta.push(kv("ref dir", &fmt3(tf.to.ref_direction)));
            meta.push(kv(
                "world origin",
                &fmt3([world[0][3], world[1][3], world[2][3]]),
            ));
        }
        meta.extend(plm_meta(def));
        let kind = if is_root { "Part" } else { "Component" };
        self.put(node_id, kind, label, meta, children)
    }

    /// What the definition holds itself, not through its occurrences, drawn at `world`.
    fn own_nodes(
        &mut self,
        def: &ProductDef<'_>,
        world: &Mat,
        emitted: &mut HashSet<EntityKey>,
    ) -> Vec<i64> {
        let mut nodes = Vec::new();
        let mut imap = HashMap::new();
        for solid in def.solids() {
            if self.full() {
                break;
            }
            emitted.insert(solid.key());
            nodes.push(i64::from(self.solid_node(&solid, world, &mut imap)));
        }
        for sm in def.surface_models() {
            if self.full() {
                break;
            }
            emitted.insert(sm.key());
            nodes.push(i64::from(self.surface_model_node(&sm, world, &mut imap)));
        }
        for set in def.geometric_sets() {
            if self.full() {
                break;
            }
            emitted.insert(set.key());
            nodes.push(i64::from(self.set_node(&set, world, &mut imap)));
        }
        nodes
    }

    /// Place what a repeated definition holds itself under the node `id`, sending it
    /// first if this is its first place. Every place lists the same nodes. One cut short
    /// has used up the room, so no other place follows it.
    fn place(
        &mut self,
        def: &ProductDef<'_>,
        id: u32,
        world: &Mat,
        emitted: &mut HashSet<EntityKey>,
    ) -> Vec<i64> {
        let key = def.key();
        let body = if let Some(body) = self.bodies.get(&key) {
            let body = Rc::clone(body);
            // One that would not fit ends the drawing.
            if body.drawn > self.drawn {
                self.drawn = 0;
                self.short = true;
                return Vec::new();
            }
            for (all, more) in self.faces.iter_mut().zip(body.faces) {
                *all += more;
            }
            self.drawn -= body.drawn;
            body
        } else {
            let (faces, drawn) = (self.faces, self.drawn);
            let number = self.numbered + 1;
            self.geom.push(number, BODY, [], []);
            self.body = number;
            let nodes = self.own_nodes(def, &IDENTITY, emitted);
            self.body = 0;
            self.geom.push(0, BODY, [], []);
            if !nodes.is_empty() {
                self.numbered += 1;
                self.places.push(0);
                self.drawn = self.drawn.saturating_sub(PLACING);
            }
            let body = Rc::new(Body {
                number,
                nodes,
                faces: [0, 1].map(|i| self.faces[i] - faces[i]),
                drawn: drawn - self.drawn,
            });
            self.bodies.insert(key, Rc::clone(&body));
            body
        };
        if !body.nodes.is_empty() {
            let rows = world[..3].iter().flatten().map(|&x| x as f32);
            self.draw(id, PLACE, rows, [body.number]);
            self.places[body.number as usize] += 1;
        }
        self.spend(body.nodes.len(), 8);
        body.nodes.clone()
    }

    fn solid_node(
        &mut self,
        solid: &Solid<'_>,
        world: &Mat,
        imap: &mut HashMap<EntityKey, u32>,
    ) -> u32 {
        let sid = self.imap_id(imap, solid.key());
        let mut faces = Vec::new();
        let mut face_count = 0u32;
        let mut solid_edge_ids: Vec<u32> = Vec::new();
        for face in solid.faces() {
            if self.full() {
                break;
            }
            face_count += 1;
            let (fid, edge_ids) = self.face_node(&face, world, imap);
            solid_edge_ids.extend(&edge_ids);
            faces.push(i64::from(fid));
        }
        // Internal voids (BREP_WITH_VOIDS): one group per cavity shell, its
        // faces surfaced like the outer shell's so the cavity is fully read.
        let voids: Vec<_> = solid.voids().collect();
        let void_count = voids.len();
        for (i, (cavity, _)) in voids.into_iter().enumerate() {
            let mut cavity_faces = Vec::new();
            for face in cavity.faces() {
                if self.full() {
                    break;
                }
                face_count += 1;
                let (fid, edge_ids) = self.face_node(&face, world, imap);
                solid_edge_ids.extend(&edge_ids);
                cavity_faces.push(i64::from(fid));
            }
            faces.push(self.group(&format!("Void {}", i + 1), cavity_faces));
        }
        self.light(solid.key(), &solid_edge_ids);
        let mut meta = Vec::new();
        if !solid.name().is_empty() {
            meta.push(kv("name", solid.name()));
        }
        if let Some(c) = solid.color() {
            meta.push(kv("color", &rgb_hex(c)));
        }
        if let Some(t) = solid.transparency() {
            meta.push(kv("transparency", &t.to_string()));
        }
        if let Some(l) = solid.layer() {
            meta.push(kv("layer", l));
        }
        if !solid.is_visible() {
            meta.push(kv("visible", "false"));
        }
        meta.push(kv("faces", &face_count.to_string()));
        if void_count > 0 {
            meta.push(kv("voids", &void_count.to_string()));
        }
        self.put(sid, "Solid", "Solid".into(), meta, faces)
    }

    /// A surface model (sheet body): its faces, one group per shell when it
    /// has several.
    fn surface_model_node(
        &mut self,
        sm: &SurfaceModel<'_>,
        world: &Mat,
        imap: &mut HashMap<EntityKey, u32>,
    ) -> u32 {
        let sid = self.imap_id(imap, sm.key());
        let shells: Vec<_> = sm.shells().collect();
        let mut children = Vec::new();
        let mut face_count = 0u32;
        let mut open = 0u32;
        let mut edge_ids: Vec<u32> = Vec::new();
        for (i, (shell, _)) in shells.iter().enumerate() {
            if !shell.is_closed() {
                open += 1;
            }
            let mut faces = Vec::new();
            for face in shell.faces() {
                if self.full() {
                    break;
                }
                face_count += 1;
                let (fid, ids) = self.face_node(&face, world, imap);
                edge_ids.extend(&ids);
                faces.push(i64::from(fid));
            }
            if shells.len() == 1 {
                children = faces;
            } else {
                let kind = if shell.is_closed() { "closed" } else { "open" };
                children.push(self.group(&format!("Shell {} ({kind})", i + 1), faces));
            }
        }
        self.light(sm.key(), &edge_ids);
        let mut meta = Vec::new();
        if !sm.name().is_empty() {
            meta.push(kv("name", sm.name()));
        }
        if let Some(c) = sm.color() {
            meta.push(kv("color", &rgb_hex(c)));
        }
        if let Some(t) = sm.transparency() {
            meta.push(kv("transparency", &t.to_string()));
        }
        if let Some(l) = sm.layer() {
            meta.push(kv("layer", l));
        }
        if !sm.is_visible() {
            meta.push(kv("visible", "false"));
        }
        meta.push(kv("shells", &shells.len().to_string()));
        if open > 0 {
            meta.push(kv("open shells", &open.to_string()));
        }
        meta.push(kv("faces", &face_count.to_string()));
        self.put(sid, "Surface body", "Surface body".into(), meta, children)
    }

    /// A geometric set (wireframe or sketch): one leaf per element, curves
    /// drawn as lines and points as points.
    fn set_node(
        &mut self,
        set: &GeometricSet<'_>,
        world: &Mat,
        imap: &mut HashMap<EntityKey, u32>,
    ) -> u32 {
        let id = self.imap_id(imap, set.key());
        let mut children = Vec::new();
        let mut drawn: Vec<u32> = Vec::new();
        for element in set.elements() {
            if self.full() {
                break;
            }
            match element {
                SetElement::Curve(curve) => {
                    let cid = self.imap_id(imap, curve.key());
                    if !self.built(cid) {
                        let cname = kind_name(&format!("{:?}", curve.kind()));
                        let mut meta = vec![kv("curve", &cname)];
                        match curve.to_nurbs() {
                            Some(nc) => {
                                let pts = tessellate_nurbs(
                                    &nc.control_points,
                                    &nc.weights,
                                    &nc.knots,
                                    nc.degree,
                                    self.sag,
                                );
                                self.draw(cid, LINE, flatten_world(&pts, world), []);
                            }
                            None => meta.push(kv("drawn", "no (unbounded or unsupported)")),
                        }
                        if let Some(c) = curve.color() {
                            meta.push(kv("color", &rgb_hex(c)));
                        }
                        if let Some(l) = curve.layer() {
                            meta.push(kv("layer", l));
                        }
                        self.hl_ids.entry(curve.key()).or_default().push(cid);
                        self.put(cid, "Curve", format!("Curve ({cname})"), meta, vec![]);
                    }
                    drawn.push(cid);
                    children.push(i64::from(cid));
                }
                SetElement::Point(point) => {
                    let pid = self.imap_id(imap, point.key());
                    if !self.built(pid) {
                        self.draw(pid, POINT, apply(world, point.xyz()).map(|c| c as f32), []);
                        let [x, y, z] = point.xyz();
                        let mut meta = vec![kv("coords", &format!("{x}, {y}, {z}"))];
                        if let Some(c) = point.color() {
                            meta.push(kv("color", &rgb_hex(c)));
                        }
                        self.hl_ids.entry(point.key()).or_default().push(pid);
                        self.put(pid, "Point", "Point".into(), meta, vec![]);
                    }
                    drawn.push(pid);
                    children.push(i64::from(pid));
                }
                SetElement::Other(key) => {
                    let oid = self.next();
                    let name = key.keyword().unwrap_or("complex entity");
                    children.push(self.leaf(oid, "Item", name.to_string(), vec![]));
                }
                _ => {}
            }
        }
        self.light(set.key(), &drawn);
        let mut meta = Vec::new();
        if !set.name().is_empty() {
            meta.push(kv("name", set.name()));
        }
        if let Some(c) = set.color() {
            meta.push(kv("color", &rgb_hex(c)));
        }
        if let Some(l) = set.layer() {
            meta.push(kv("layer", l));
        }
        if !set.is_visible() {
            meta.push(kv("visible", "false"));
        }
        meta.push(kv("elements", &children.len().to_string()));
        self.put(id, "Wireframe", "Wireframe".into(), meta, children)
    }

    /// One face's tree node id plus the ids drawn for it, itself and its edges (for
    /// highlight aggregation). Shared by a solid's outer shell and its void
    /// cavities.
    fn face_node(
        &mut self,
        face: &Face<'_>,
        world: &Mat,
        imap: &mut HashMap<EntityKey, u32>,
    ) -> (u32, Vec<u32>) {
        let fid = self.imap_id(imap, face.key());
        if self.built(fid) {
            // already listed in this instance
            let mut ids = vec![fid];
            for bound in face.bounds() {
                if self.full() {
                    break;
                }
                let before = ids.len();
                ids.extend(
                    bound
                        .oriented_edges()
                        .filter_map(|(e, _)| imap.get(&e.key())),
                );
                self.spend(ids.len() - before, 4);
            }
            return (fid, ids);
        }
        let sk = kind_name(&format!("{:?}", face.surface().kind()));
        let mut fmeta = vec![kv("surface", &sk)];
        if let Some(c) = face.color() {
            fmeta.push(kv("color", &rgb_hex(c)));
        }
        if let Some(t) = face.transparency() {
            fmeta.push(kv("transparency", &t.to_string()));
        }
        if let Some(l) = face.layer() {
            fmeta.push(kv("layer", l));
        }
        if !face.is_visible() {
            fmeta.push(kv("visible", "false"));
        }
        fmeta.push(kv("orientation", &format!("{:?}", face.orientation())));
        let mut bounds = Vec::new();
        // An unfilled face's own id has nothing drawn under it.
        let mut drawn = vec![fid];
        for bound in face.bounds() {
            if self.full() {
                break;
            }
            let bid = self.imap_id(imap, bound.key());
            let mut edges = Vec::new();
            for (edge, _fwd) in bound.oriented_edges() {
                let eid = self.edge_node(&edge, world, imap);
                drawn.push(eid);
                edges.push(i64::from(eid));
            }
            bounds.push(i64::from(self.put(
                bid,
                "Bound",
                "Bound".into(),
                vec![],
                edges,
            )));
        }
        self.faces[0] += 1;
        let mesh = self.fill(face, fid, world);
        self.progress.one();
        match mesh {
            Ok(None) => self.faces[1] += 1,
            Ok(Some(m)) => {
                self.faces[1] += 1;
                let tri = m.tri.iter().flatten().copied();
                self.draw(fid, FACE, helper::vertices(&m, world), tri);
            }
            // The page lists these in the report, by reason.
            Err(Refusal { why, gap }) => {
                // Between two copies of one line nothing is missing.
                self.faces[1] += u64::from(why == tess::Unfilled::Empty.reason());
                fmeta.push(kv("filled", &format!("no ({why})")));
                fmeta.extend(gap.map(|g| kv("gap", &g)));
            }
        }
        // A model too large to show ends with the room, not with the faces.
        self.progress.reach(ROOM - self.room, ROOM);
        // a feature referencing this face highlights the face and its edges
        self.light(face.key(), &drawn);
        let node = self.put(fid, "Face", format!("Face ({sk})"), fmeta, bounds);
        (node, drawn)
    }

    /// The triangles of the face `id`, or why there are none. `None` when the helper has
    /// it; the page tells of it if that cannot fill it.
    fn fill(&mut self, face: &Face<'_>, id: u32, world: &Mat) -> Result<Option<FaceMesh>, Refusal> {
        let (carrier, loops) = self.reader.outline(face, &self.lines)?;
        let sag = self.reader.sag;
        if let Some(share) = &mut self.share {
            if share.takes(&loops) {
                let job = Job {
                    id,
                    body: self.body,
                    world,
                    sag,
                    carrier: &carrier,
                    loops: &loops,
                };
                share.send(self.geom.sink, &job);
                self.geom.push(id, AWAY, [], []);
                return Ok(None);
            }
        }
        Ok(Some(fill(&carrier, &loops, sag).map_err(|e| e.reason())?))
    }

    fn edge_node(
        &mut self,
        edge: &Edge<'_>,
        world: &Mat,
        imap: &mut HashMap<EntityKey, u32>,
    ) -> u32 {
        let eid = self.imap_id(imap, edge.key());
        if self.built(eid) {
            // already listed in this instance
            return eid;
        }
        self.hl_ids.entry(edge.key()).or_default().push(eid);
        let (d, fallback) = sample_edge(edge, self.lines.get(&edge.key()), world);
        self.draw(eid, if fallback { FALLBACK } else { LINE }, d, []);
        let curve = edge.curve();
        let cname = kind_name(&format!("{:?}", curve.kind()));
        let mut meta = vec![kv("curve", &cname)];
        // A line style on the edge itself, else on its curve.
        if let Some(c) = edge.color().or_else(|| curve.color()) {
            meta.push(kv("color", &rgb_hex(c)));
        }
        if let Some(w) = edge.width().or_else(|| curve.width()) {
            meta.push(kv("width", &w.to_string()));
        }
        if let Some(f) = edge.line_font().or_else(|| curve.line_font()) {
            meta.push(kv("line font", f));
        }
        meta.push(kv("same sense", &edge.same_sense().to_string()));
        let mut children = Vec::new();
        for v in [edge.start(), edge.end()].into_iter().flatten() {
            children.push(i64::from(self.vertex_node(&v, world, imap)));
        }
        self.put(eid, "Edge", format!("Edge ({cname})"), meta, children)
    }

    fn vertex_node(
        &mut self,
        v: &Vertex<'_>,
        world: &Mat,
        imap: &mut HashMap<EntityKey, u32>,
    ) -> u32 {
        let vid = self.imap_id(imap, v.key());
        if self.built(vid) {
            // already listed in this instance
            return vid;
        }
        self.hl_ids.entry(v.key()).or_default().push(vid);
        let mut meta = vec![];
        if let Some(p) = v.point() {
            // A feature may reference the cartesian point directly; map it to the
            // vertex's rendered point so such references still highlight.
            self.hl_ids.entry(p.key()).or_default().push(vid);
            self.draw(vid, POINT, apply(world, p.xyz()).map(|c| c as f32), []);
            let [x, y, z] = p.xyz();
            meta.push(kv("coords", &format!("{x}, {y}, {z}")));
        }
        self.put(vid, "Vertex", "Vertex".into(), meta, vec![])
    }
}

/// PLM metadata (approvals / documents / contributors / security) for an
/// assembly node, as detail-pane meta rows. Empty when the definition has none.
fn plm_meta(def: &ProductDef<'_>) -> Vec<[String; 2]> {
    let mut meta = Vec::new();
    for a in def.approvals() {
        let mut s = a.status().to_string();
        if !a.level().is_empty() {
            s.push_str(&format!(" / {}", a.level()));
        }
        meta.push(kv("approval", &s));
        if let Some(d) = a.date() {
            let ds = fmt_approval_date(&d);
            if !ds.is_empty() {
                meta.push(kv("approved", &ds));
            }
        }
        for ap in a.approvers() {
            let who = ap
                .person()
                .map(|p| person_name(&p))
                .or_else(|| ap.organization().map(str::to_string))
                .unwrap_or_default();
            if !who.is_empty() {
                let role = ap.role();
                let label = if role.is_empty() {
                    "approver".to_string()
                } else {
                    format!("approver ({role})")
                };
                meta.push(kv(&label, &who));
            }
        }
    }
    for d in def.documents() {
        let mut s = d.id().to_string();
        if !d.name().is_empty() {
            s.push_str(&format!(" — {}", d.name()));
        }
        if !d.kind().is_empty() {
            s.push_str(&format!(" [{}]", d.kind()));
        }
        meta.push(kv("document", &s));
    }
    for c in def.contributors() {
        let name = person_name(&c.person());
        let role = c.role();
        meta.push(kv(
            if role.is_empty() { "contributor" } else { role },
            &name,
        ));
    }
    for sc in def.security_classifications() {
        meta.push(kv("security", &format!("{} ({})", sc.name(), sc.level())));
        if !sc.purpose().is_empty() {
            meta.push(kv("purpose", sc.purpose()));
        }
    }
    // Full version list, only when the product carries more than the one already
    // shown as the node's `version`.
    if let Some(p) = def.product() {
        let vers: Vec<String> = p
            .versions()
            .map(|v| v.id().to_string())
            .filter(|s| !s.is_empty())
            .collect();
        if vers.len() > 1 {
            meta.push(kv("versions", &vers.join(", ")));
        }
    }
    meta
}

/// A 3-vector formatted compactly (4 decimals, trailing zeros trimmed).
fn fmt3(v: [f64; 3]) -> String {
    let f = |x: f64| {
        let s = format!("{x:.4}");
        let t = s.trim_end_matches('0').trim_end_matches('.');
        if t.is_empty() || t == "-" {
            "0".to_string()
        } else {
            t.to_string()
        }
    };
    format!("{}, {}, {}", f(v[0]), f(v[1]), f(v[2]))
}

/// An `ApprovalDate` as `YYYY-MM-DD` (dropping fields the file omits); empty when
/// even the year is absent.
fn fmt_approval_date(d: &ApprovalDate) -> String {
    match (d.year, d.month, d.day) {
        (Some(y), Some(m), Some(day)) => format!("{y:04}-{m:02}-{day:02}"),
        (Some(y), Some(m), None) => format!("{y:04}-{m:02}"),
        (Some(y), _, _) => y.to_string(),
        _ => String::new(),
    }
}

fn person_name(p: &Person<'_>) -> String {
    let n = format!(
        "{} {}",
        p.first_name().unwrap_or(""),
        p.last_name().unwrap_or("")
    )
    .trim()
    .to_string();
    if n.is_empty() {
        p.id().to_string()
    } else {
        n
    }
}

fn feature_label(f: &Feature<'_>) -> String {
    let name = f.name();
    if name.is_empty() {
        format!("{:?}", f.kind())
    } else {
        format!("{name} ({:?})", f.kind())
    }
}

/// The `EntityKey` of the geometry a `FeatureGeometry` designates, for looking
/// it up in `Builder::hl_ids`; `None` for a kind this viewer does not know.
fn fg_key(g: &FeatureGeometry<'_>) -> Option<EntityKey> {
    Some(match g {
        FeatureGeometry::Face(h) => h.key(),
        FeatureGeometry::Edge(h) => h.key(),
        FeatureGeometry::Point(h) => h.key(),
        FeatureGeometry::Solid(h) => h.key(),
        FeatureGeometry::Curve(h) => h.key(),
        FeatureGeometry::Mesh(h) => h.key(),
        FeatureGeometry::GeometricSet(h) => h.key(),
        FeatureGeometry::Other(k) => *k,
        _ => return None,
    })
}

/// Record a PMI item's "applies to" feature: cross-reference by node number when
/// the feature is one we listed, and inherit its highlight ids; otherwise just
/// name it.
fn apply_feature_ref(
    b: &mut Builder<'_>,
    meta: &mut Vec<[String; 2]>,
    hl: &mut Vec<u32>,
    feat_map: &HashMap<EntityKey, (u32, Vec<u32>)>,
    f: &Feature<'_>,
) {
    match feat_map.get(&f.key()) {
        Some((node_id, fhl)) => {
            meta.push(kv(
                "applies to",
                &format!("Feature #{node_id}: {}", feature_label(f)),
            ));
            if b.fits(fhl.len(), ID) {
                hl.extend(fhl);
            }
        }
        None => meta.push(kv("applies to", &feature_label(f))),
    }
}

fn fg_label(g: &FeatureGeometry<'_>) -> String {
    match g {
        FeatureGeometry::Face(h) => format!("Face {:?}", h.key()),
        FeatureGeometry::Edge(h) => format!("Edge {:?}", h.key()),
        FeatureGeometry::Point(h) => format!("Point {:?}", h.key()),
        FeatureGeometry::Solid(h) => format!("Solid {:?}", h.key()),
        FeatureGeometry::Curve(h) => format!("Curve {:?}", h.key()),
        FeatureGeometry::Mesh(h) => format!("Mesh {:?}", h.key()),
        FeatureGeometry::GeometricSet(h) => format!("Wireframe {:?}", h.key()),
        FeatureGeometry::Other(k) => format!("{} {k:?}", k.keyword().unwrap_or("complex entity")),
        other => format!("{other:?}"),
    }
}

/// Product label + id/name/version metadata for an assembly node.
fn def_label_meta(def: &ProductDef<'_>) -> (String, Vec<[String; 2]>) {
    let mut meta = Vec::new();
    let mut label = def.id().to_string();
    if let Some(p) = def.product() {
        if !p.id().is_empty() {
            meta.push(kv("id", p.id()));
        }
        if !p.name().is_empty() {
            meta.push(kv("name", p.name()));
            label = p.name().to_string();
        }
    }
    if let Some(v) = def.version() {
        if !v.id().is_empty() {
            meta.push(kv("version", v.id()));
        }
    }
    if label.is_empty() {
        label = "Part".into();
    }
    (label, meta)
}

/// An edge's polyline, flat (`[x,y,z, ...]`) and baked to `world`. Falls back to a
/// straight segment between the endpoints when the edge has none.
fn sample_edge(edge: &Edge<'_>, line: Option<&Vec<P3>>, world: &Mat) -> (Vec<f32>, bool) {
    if let Some(pts) = line {
        return (flatten_world(pts, world), false);
    }
    // fallback: straight line between the two vertices
    let mut out = Vec::new();
    for v in [edge.start(), edge.end()].into_iter().flatten() {
        if let Some(p) = v.point() {
            let c = apply(world, p.xyz());
            out.extend([c[0] as f32, c[1] as f32, c[2] as f32]);
        }
    }
    (out, true)
}

fn flatten_world(pts: &[[f64; 3]], world: &Mat) -> Vec<f32> {
    let mut d = Vec::with_capacity(pts.len() * 3);
    for p in pts {
        let c = apply(world, *p);
        d.extend([c[0] as f32, c[1] as f32, c[2] as f32]);
    }
    d
}

// ---------- faces ----------

/// Each edge's curve as a polyline in the model's own frame, by edge. An edge
/// without a usable curve is missing.
type EdgeLines = HashMap<EntityKey, Vec<P3>>;

/// Calls `each` at every curve.
fn edge_lines(
    curves: Vec<(EntityKey, NurbsCurve)>,
    sag: f64,
    room: &mut usize,
    mut each: impl FnMut(),
) -> EdgeLines {
    let mut lines = HashMap::new();
    for (key, c) in curves {
        each();
        let line = tessellate_nurbs(&c.control_points, &c.weights, &c.knots, c.degree, sag);
        *room = room.saturating_sub(size_of_val(&line[..]));
        if *room == 0 {
            break;
        }
        if line.len() >= 2 {
            lines.insert(key, line);
        }
    }
    lines
}

/// A gap in a boundary is never refused below this part of the boundary's size.
const LOOP_GAP: f64 = 1e-2;

/// The most offsets that may lie one over the other.
const LAYERS: u32 = 16;

/// step-io gives none for either.
const NO_SURFACE: &str = "surface type not supported, or its numbers do not agree";

/// Why a face is left unfilled.
#[derive(Debug, PartialEq)]
struct Refusal {
    why: &'static str,
    /// How wide the widest gap in its boundary is, beside what is allowed.
    gap: Option<String>,
}

impl From<&'static str> for Refusal {
    fn from(why: &'static str) -> Self {
        Refusal { why, gap: None }
    }
}

/// Reads faces out of the model for `tess`.
struct FaceReader<'a> {
    model: &'a model::StepModel,
    /// The model's angle unit in radians.
    angle: f64,
    /// How far the edge lines stray from their curves at most, in model units.
    sag: f64,
}

impl<'a> FaceReader<'a> {
    fn new(scene: &Scene<'a>, sag: f64) -> Self {
        FaceReader {
            model: scene.model(),
            angle: scene.units().angle.map_or(1.0, |u| u.to_si),
            sag,
        }
    }

    /// The face's surface and boundary, or why it cannot be filled.
    fn outline(
        &self,
        face: &Face<'_>,
        lines: &EdgeLines,
    ) -> Result<(Carrier, Vec<Vec<P3>>), Refusal> {
        let surface = face.surface();
        let carrier = self.carrier(&surface, LAYERS)?;
        let loops = face_loops(face, lines, carrier.as_ref())?;
        let carrier = if let Some(carrier) = carrier {
            carrier
        } else {
            let (basis, out) = match surface.kind() {
                SurfaceKind::Offset(_) => self.basis(&surface, &loops, LAYERS),
                _ => face.to_nurbs().map(|s| (s, 0.0)),
            }
            .ok_or(NO_SURFACE)?;
            let basis = Box::new(basis);
            Carrier::Net { basis, out }
        };
        Ok((carrier, loops))
    }

    /// The surface by its frame, if it has one. Under more than `layers` offsets there
    /// is none: a file can make an offset its own basis.
    fn carrier(&self, surface: &Surface<'_>, layers: u32) -> Result<Option<Carrier>, &'static str> {
        let frame = |r| self.frame(r).ok_or("surface without a placement");
        let round = |at, major, minor, inner| {
            frame(at).map(|(o, z, x)| Carrier::Round {
                o,
                z,
                x,
                major,
                minor,
                inner,
            })
        };
        Ok(Some(match surface.kind() {
            // An offset of such a surface is one of its kind.
            SurfaceKind::Offset(s) => {
                let Some(layers) = layers.checked_sub(1) else {
                    return Ok(None);
                };
                let basis = surface.basis_surface().map(|b| self.carrier(&b, layers));
                match basis.transpose()?.flatten() {
                    Some(basis) => offset(basis, s.distance),
                    None => return Ok(None),
                }
            }
            SurfaceKind::Plane(s) => {
                let (o, z, x) = frame(&s.position)?;
                Carrier::Plane { o, z, x }
            }
            SurfaceKind::Cylindrical(s) => {
                let (o, z, x) = frame(&s.position)?;
                let r = s.radius;
                Carrier::Cylinder { o, z, x, r }
            }
            SurfaceKind::Conical(s) => {
                let (o, z, x) = frame(&s.position)?;
                let (r, half) = (s.radius, s.semi_angle * self.angle);
                Carrier::Cone { o, z, x, r, half }
            }
            SurfaceKind::Spherical(s) => round(&s.position, 0.0, s.radius, false)?,
            SurfaceKind::Toroidal(s) => round(&s.position, s.major_radius, s.minor_radius, false)?,
            SurfaceKind::DegenerateToroidal(s) => {
                round(&s.position, s.major_radius, s.minor_radius, !s.select_outer)?
            }
            _ => return Ok(None),
        }))
    }

    /// The surface under an offset of a free-form one, and how far out that is.
    fn basis(
        &self,
        surface: &Surface<'_>,
        loops: &[Vec<P3>],
        layers: u32,
    ) -> Option<(NurbsSurface, f64)> {
        match surface.kind() {
            SurfaceKind::Offset(s) => {
                let (basis, out) =
                    self.basis(&surface.basis_surface()?, loops, layers.checked_sub(1)?)?;
                Some((basis, out + s.distance))
            }
            SurfaceKind::LinearExtrusion(s) => Some((self.extruded(s, loops)?, 0.0)),
            _ => Some((surface.to_nurbs()?, 0.0)),
        }
    }

    /// An extruded curve as far as the face goes: `Face::to_nurbs` gives only the
    /// face's own surface, not the one under its offset.
    fn extruded(
        &self,
        s: &model::SurfaceOfLinearExtrusion,
        loops: &[Vec<P3>],
    ) -> Option<NurbsSurface> {
        let model::CurveRef::BSplineCurveWithKnots(id) = &s.swept_curve else {
            return None;
        };
        let curve = &self.model[*id];
        let model::VectorRef::Vector(axis) = &s.extrusion_axis else {
            return None;
        };
        let axis = &self.model[*axis];
        // Backwards along its own direction the normal would turn round.
        if axis.magnitude < 0.0 {
            return None;
        }
        let model::DirectionRef::Direction(axis) = &axis.orientation else {
            return None;
        };
        let xyz = |v: &[f64]| [0, 1, 2].map(|i| v.get(i).copied().unwrap_or(0.0));
        let z = unit(xyz(&self.model[*axis].direction_ratios))?;
        let points = curve.control_points_list.iter().map(|p| match p {
            model::CartesianPointRef::CartesianPoint(p) => Some(xyz(&self.model[*p].coordinates)),
            _ => None,
        });
        let points: Vec<P3> = points.collect::<Option<_>>()?;
        let degree = usize::try_from(curve.degree).ok()?;
        if degree > tess::MOST_DEGREE {
            return None;
        }
        // As many knots as the points call for, whatever the file says.
        let count = curve
            .knot_multiplicities
            .iter()
            .try_fold(0usize, |sum, n| sum.checked_add(usize::try_from(*n).ok()?));
        if count != points.len().checked_add(degree)?.checked_add(1) {
            return None;
        }
        let knots: Vec<f64> = curve
            .knots
            .iter()
            .zip(&curve.knot_multiplicities)
            .flat_map(|(t, n)| std::iter::repeat_n(*t, usize::try_from(*n).unwrap_or(0)))
            .collect();
        let span = |points: &mut dyn Iterator<Item = &P3>| {
            points.fold([f64::MAX, f64::MIN], |[lo, hi], p| {
                let h = dot(*p, z);
                [lo.min(h), hi.max(h)]
            })
        };
        let (face, line) = (span(&mut loops.iter().flatten()), span(&mut points.iter()));
        let ends = [face[0] - line[1], face[1] - line[0]].map(|h| mul(z, h));
        Some(NurbsSurface {
            degree_u: degree,
            degree_v: 1,
            weights: vec![vec![1.0; 2]; points.len()],
            control_points: points
                .iter()
                .map(|p| ends.map(|e| add(*p, e)).to_vec())
                .collect(),
            knots_u: knots,
            knots_v: vec![0.0, 0.0, 1.0, 1.0],
        })
    }

    /// A placement's origin, axis and reference direction, the last two of unit
    /// length and square to each other.
    fn frame(&self, r: &model::Axis2Placement3dRef) -> Option<(P3, P3, P3)> {
        let model::Axis2Placement3dRef::Axis2Placement3d(id) = r else {
            return None;
        };
        let f = &self.model[*id];
        let model::CartesianPointRef::CartesianPoint(at) = &f.location else {
            return None;
        };
        let xyz = |v: &[f64]| [0, 1, 2].map(|i| v.get(i).copied().unwrap_or(0.0));
        let direction = |d: &Option<model::DirectionRef>| match d {
            Some(model::DirectionRef::Direction(i)) => unit(xyz(&self.model[*i].direction_ratios)),
            _ => None,
        };
        let z = match f.axis {
            Some(_) => direction(&f.axis)?,
            None => [0.0, 0.0, 1.0],
        };
        // A direction along the axis leaves only rounding behind.
        let square = |v: P3| {
            let across = sub(v, mul(z, dot(v, z)));
            unit(across).filter(|_| norm(across) > 1e-9)
        };
        // Any direction square to the axis will do: it only says where angles start.
        let x = direction(&f.ref_direction)
            .and_then(square)
            .or_else(|| square([1.0, 0.0, 0.0]))
            .or_else(|| square([0.0, 1.0, 0.0]))?;
        Some((xyz(&self.model[*at].coordinates), z, x))
    }
}

/// The surface `by` further out along its normal.
fn offset(mut basis: Carrier, by: f64) -> Carrier {
    match &mut basis {
        Carrier::Plane { o, z, .. } => *o = add(*o, mul(*z, by)),
        Carrier::Cylinder { r, .. } => *r += by,
        // One next to a cylinder would have to go too far along its axis.
        Carrier::Cone { r, half, .. } if half.abs() < tess::NARROW => *r += by / half.cos(),
        // Along the axis: its radius where it is placed may be 0.
        Carrier::Cone { o, z, half, .. } => *o = sub(*o, mul(*z, by / half.sin())),
        // Within the axis' crossing the normal points into the tube.
        Carrier::Round { minor, inner, .. } => *minor += if *inner { -by } else { by },
        Carrier::Net { out, .. } => *out += by,
    }
    basis
}

fn unit(v: P3) -> Option<P3> {
    let n = norm(v);
    (n.is_finite() && n > 0.0).then(|| mul(v, 1.0 / n))
}

/// The face's boundaries as closed polylines, each without its last point (which
/// repeats the first). A vertex loop is its one point.
///
/// On a `round` surface one loop bounds two parts, so each is walked with the face
/// on its left, seen from outside the surface, and a face without any is all of it.
fn face_loops(
    face: &Face<'_>,
    lines: &EdgeLines,
    carrier: Option<&Carrier>,
) -> Result<Vec<Vec<P3>>, Refusal> {
    let round = matches!(carrier, None | Some(Carrier::Round { .. }));
    let mut out = Vec::new();
    let mut many = 0;
    for bound in face.bounds() {
        if let Some(v) = bound.vertex() {
            out.push(vec![v
                .point()
                .ok_or("boundary vertex without a point")?
                .xyz()]);
            continue;
        }
        let edges: Vec<_> = bound.oriented_edges().collect();
        let mut lp: Vec<P3> = Vec::new();
        // How wide each gap is, and between which points.
        let mut gaps: Vec<(f64, [P3; 2])> = Vec::new();
        for (edge, way) in &edges {
            let line = lines.get(&edge.key()).ok_or("edge without a curve")?;
            // An edge listed over and over.
            many += line.len();
            if many > tess::MOST {
                return Err(tess::Unfilled::Vast.reason().into());
            }
            let mut line = line.clone();
            if edges.len() > 1 {
                if let Some(at) = closed_at(edge) {
                    let off;
                    (line, off) = start_at(line, at);
                    gaps.push((off, [at, at]));
                }
            }
            if *way == Orientation::Reversed {
                line.reverse();
            }
            if let Some(last) = lp.last() {
                gaps.push((dist3(*last, line[0]), [*last, line[0]]));
            }
            for p in line {
                if lp.last() != Some(&p) {
                    lp.push(p);
                }
            }
        }
        let (Some(&first), Some(&last)) = (lp.first(), lp.last()) else {
            return Err("empty boundary".into());
        };
        gaps.push((dist3(first, last), [first, last]));
        let size = lp.iter().map(|p| dist3(*p, first)).fold(0.0, f64::max);
        let most = |at: &[P3]| tess::slack(carrier, at, size, LOOP_GAP * size);
        let gaps = gaps.iter().map(|(gap, at)| (*gap, most(at)));
        let wide = gaps.filter(|(gap, most)| gap > most);
        if let Some((gap, most)) = wide.max_by(|a, b| a.0.total_cmp(&b.0)) {
            return Err(Refusal {
                why: "gap in the boundary",
                gap: Some(parts(gap, most, size)),
            });
        }
        if lp.len() > 1 && first == last {
            lp.pop();
        }
        if round && bound.orientation() != face.orientation() {
            lp.reverse();
        }
        out.push(lp);
    }
    if out.is_empty() && !round {
        return Err("no boundary".into());
    }
    Ok(out)
}

/// A gap beside what is allowed, as parts of the boundary's size: to three digits, or as
/// many as tell the two apart.
fn parts(gap: f64, most: f64, size: f64) -> String {
    // A vertex may be anywhere, and edges may all come down to one point.
    if gap >= 10.0 * size {
        return "over 1000% of the boundary's size".into();
    }
    let round = |part: f64, digits: usize| {
        let text = format!("{:.digits$e}", 100.0 * part / size);
        text.parse().unwrap_or(f64::NAN)
    };
    let apart = |digits: &usize| round(gap, *digits) != round(most, *digits);
    let digits = (2..16).find(apart).unwrap_or(16);
    let [gap, most] = [gap, most].map(|part| round(part, digits));
    format!("{gap}% of the boundary's size, {most}% allowed")
}

/// Where an edge that ends where it starts does so. Its curve starts at its own
/// origin instead (the same test as step-io's `Edge::to_nurbs`).
fn closed_at(edge: &Edge<'_>) -> Option<P3> {
    let (s, e) = (edge.start()?.point()?.xyz(), edge.end()?.point()?.xyz());
    let far = s.iter().chain(&e).fold(0.0f64, |m, c| m.max(c.abs()));
    (dist3(s, e) <= 1e-9 * (1.0 + far)).then_some(s)
}

/// A closed polyline, walked from the point `at` on it instead, and how far it is
/// from being closed or from having `at` on it.
fn start_at(line: Vec<P3>, at: P3) -> (Vec<P3>, f64) {
    let from = |i: usize| point_segment_dist(at, line[i], line[i + 1]);
    let n = line.len() - 1; // the last point repeats the first
    let near = (0..n).min_by(|&i, &j| from(i).total_cmp(&from(j)));
    let near = near.unwrap_or(0);
    let off = from(near).max(dist3(line[0], line[n]));
    let mut out = vec![at];
    let rest = (0..n).map(|k| line[(near + 1 + k) % n]);
    out.extend(rest.filter(|p| *p != at));
    out.push(at);
    (out, off)
}

// ---------- NURBS evaluation (rational B-spline) ----------

/// Curvature-adaptive tessellation of a rational B-spline curve. Each knot
/// span is subdivided on its own, only where the curve bends, so the curve
/// keeps every turn it makes at a knot while a straight span collapses to its
/// endpoints (a curve of one span is split at least once); a degree-1 curve
/// (a polyline) is its control points. A piece is flat enough once it strays
/// from its chord by at most `CURVE_FLATNESS` of the chord and by at most
/// `sag` (model units; 0 for no such bound), so a curve as large as the model
/// is sampled finer than a small one.
const CURVE_FLATNESS: f64 = 0.01; // chord deviation / chord (~4.6° of arc per segment)
const CURVE_SAG: f64 = 2.5e-5; // chord deviation / model size
const CURVE_MAX_DEPTH: u32 = 9; // ≤ 2^9 segments per span — a safety cap

/// Every edge's curve as a NURBS, by edge, and the diagonal of the box around
/// every curve's control points, which holds every curve drawn (0 when there
/// are none) but the lines of `short_edge`. Thousands of edges may lie on one long curve: when the curves alone
/// take all the `room`, none is left. Calls `each` at every edge.
fn edge_curves(
    scene: &Scene<'_>,
    room: &mut usize,
    mut each: impl FnMut(),
) -> (Vec<(EntityKey, NurbsCurve)>, f64) {
    let mut curves = Vec::new();
    let mut left = *room;
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    let mut add = |pts: &[[f64; 3]]| {
        for p in pts {
            if p.iter().all(|x| x.is_finite()) {
                for k in 0..3 {
                    lo[k] = lo[k].min(p[k]);
                    hi[k] = hi[k].max(p[k]);
                }
            }
        }
    };
    for edge in scene.all_edges() {
        each();
        let own = edge.to_nurbs();
        // A line in place of a curve is as fine at any size.
        if let Some(nc) = &own {
            add(&nc.control_points);
        }
        if let Some(nc) = own.or_else(|| short_edge(&edge)) {
            // Each point with its weight and knot, 40 bytes.
            left = left.saturating_sub(nc.control_points.len().saturating_mul(40));
            if left == 0 {
                *room = 0;
                break;
            }
            curves.push((edge.key(), nc));
        }
    }
    for set in scene.all_geometric_sets() {
        for element in set.elements() {
            if let SetElement::Curve(curve) = element {
                if let Some(nc) = curve.to_nurbs() {
                    add(&nc.control_points);
                }
            }
        }
    }
    let size = if lo[0] > hi[0] { 0.0 } else { dist3(lo, hi) };
    (curves, size)
}

/// The straight line between an edge's vertices, if its curve is no more than that.
/// Files hold curves far shorter than their vertices are apart, a thousandth of a
/// millimetre against a tenth; both vertices then lie nearest to one end.
fn short_edge(edge: &Edge<'_>) -> Option<NurbsCurve> {
    let (a, b) = (edge.start()?.point()?.xyz(), edge.end()?.point()?.xyz());
    let long = dist3(a, b);
    if !(long.is_finite() && long > 0.0) {
        return None;
    }
    let curve = edge.curve().to_nurbs()?;
    // With these it keeps within its control points.
    if !curve.weights.iter().all(|w| *w > 0.0) {
        return None;
    }
    let beside = |a: P3, b: P3, far: f64| {
        let mut points = curve.control_points.iter();
        points.all(|p| point_segment_dist(*p, a, b) <= far * long)
    };
    let short = beside(a, a, tess::LOOSE) || beside(b, b, tess::LOOSE);
    (short || beside(a, b, CURVE_FLATNESS)).then(|| NurbsCurve {
        degree: 1,
        control_points: vec![a, b],
        weights: vec![1.0; 2],
        knots: vec![0.0, 0.0, 1.0, 1.0],
    })
}

fn tessellate_nurbs(cp: &[[f64; 3]], w: &[f64], u: &[f64], p: usize, sag: f64) -> Vec<[f64; 3]> {
    let n = cp.len();
    if n == 0 || w.len() != n || u.len() < n + p + 1 || p > tess::MOST_DEGREE {
        return cp.to_vec();
    }
    // Bail unless the knot span is strictly positive (partial_cmp also bails on NaN).
    if u[n].partial_cmp(&u[p]) != Some(std::cmp::Ordering::Greater) {
        return cp.to_vec();
    }
    if p == 1 {
        return cp.to_vec();
    }
    let spans = (p..n)
        .filter(|&j| u[j + 1].partial_cmp(&u[j]) == Some(std::cmp::Ordering::Greater))
        .count();
    let mut out: Vec<[f64; 3]> = Vec::new();
    for j in p..n {
        let (a, b) = (u[j], u[j + 1]);
        // An empty span (or a NaN knot) holds no curve.
        if b.partial_cmp(&a) != Some(std::cmp::Ordering::Greater) {
            continue;
        }
        // Room for no more than the degree takes: this is done for every point.
        let eval = |t: f64| match p {
            0..=3 => eval_span::<4>(cp, w, u, p, j, t),
            4..=25 => eval_span::<26>(cp, w, u, p, j, t),
            _ => eval_span::<{ tess::MOST_DEGREE + 1 }>(cp, w, u, p, j, t),
        };
        let pa = match out.last() {
            Some(&q) => q,
            None => {
                let q = eval(a);
                out.push(q);
                q
            }
        };
        let pb = eval(b);
        if spans == 1 {
            // A lone span is split once regardless: a shallow arc can pass the
            // test at its three sample points yet bow further between them.
            let mid = 0.5 * (a + b);
            let pm = eval(mid);
            subdivide_curve(&eval, (a, pa), (mid, pm), 1, sag, &mut out);
            out.push(pm);
            subdivide_curve(&eval, (mid, pm), (b, pb), 1, sag, &mut out);
        } else {
            subdivide_curve(&eval, (a, pa), (b, pb), 0, sag, &mut out);
        }
        out.push(pb);
    }
    if out.len() < 2 {
        return cp.to_vec();
    }
    out
}

/// Subdivide the piece between `(a, pa)` and `(b, pb)` (parameter, point),
/// pushing the points strictly inside it.
fn subdivide_curve<F: Fn(f64) -> [f64; 3]>(
    eval: &F,
    (a, pa): (f64, [f64; 3]),
    (b, pb): (f64, [f64; 3]),
    depth: u32,
    sag: f64,
    out: &mut Vec<[f64; 3]>,
) {
    // Past that many points a curve goes on with one a span.
    if depth >= CURVE_MAX_DEPTH || out.len() > tess::MOST {
        return;
    }
    let m = 0.5 * (a + b);
    let pm = eval(m);
    // Flat enough: the midpoint and both quarter points barely leave the chord
    // (the quarter points catch an S whose middle sits on it).
    let mut tol = CURVE_FLATNESS * dist3(pa, pb);
    if sag > 0.0 {
        tol = tol.min(sag);
    }
    if point_segment_dist(pm, pa, pb) <= tol
        && point_segment_dist(eval(0.5 * (a + m)), pa, pb) <= tol
        && point_segment_dist(eval(0.5 * (m + b)), pa, pb) <= tol
    {
        return;
    }
    subdivide_curve(eval, (a, pa), (m, pm), depth + 1, sag, out);
    out.push(pm);
    subdivide_curve(eval, (m, pm), (b, pb), depth + 1, sag, out);
}

fn dist3(a: [f64; 3], b: [f64; 3]) -> f64 {
    let d = [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
    (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt()
}

/// Distance from `p` to the segment `a`-`b`, so a curve that doubles back
/// along its chord reads as off it; point distance when the chord is
/// degenerate (a≈b, e.g. a closed curve).
fn point_segment_dist(p: [f64; 3], a: [f64; 3], b: [f64; 3]) -> f64 {
    let ab = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
    let len2 = ab[0] * ab[0] + ab[1] * ab[1] + ab[2] * ab[2];
    if len2 < 1e-24 {
        return dist3(p, a);
    }
    let ap = [p[0] - a[0], p[1] - a[1], p[2] - a[2]];
    let t = ((ap[0] * ab[0] + ap[1] * ab[1] + ap[2] * ab[2]) / len2).clamp(0.0, 1.0);
    dist3(p, [a[0] + t * ab[0], a[1] + t * ab[1], a[2] + t * ab[2]])
}

/// The point at `t` of the curve's piece on knot span `j` (`u[j] <= t <=
/// u[j + 1]`), by de Boor's algorithm on the span's `p + 1` control points in
/// homogeneous coordinates; there is room for degree `N - 1`.
fn eval_span<const N: usize>(
    cp: &[[f64; 3]],
    w: &[f64],
    u: &[f64],
    p: usize,
    j: usize,
    t: f64,
) -> [f64; 3] {
    let mut d = [[0.0f64; 4]; N];
    for (i, di) in d.iter_mut().enumerate().take(p + 1) {
        let (c, wi) = (cp[j - p + i], w[j - p + i]);
        *di = [c[0] * wi, c[1] * wi, c[2] * wi, wi];
    }
    for r in 1..=p {
        for i in (r..=p).rev() {
            let lo = u[j - p + i];
            let alpha = (t - lo) / (u[j + 1 + i - r] - lo);
            let prev = d[i - 1];
            for (x, q) in d[i].iter_mut().zip(prev) {
                *x = (1.0 - alpha) * q + alpha * *x;
            }
        }
    }
    let [x, y, z, h] = d[p];
    if h.abs() < 1e-12 {
        return cp[j];
    }
    [x / h, y / h, z / h]
}

// ---------- header (from the model, step-io >= 0.2) ----------

fn build_header(h: &step_io::FileHeader) -> Header {
    // "AP242 ed2 (IS)"; an unrecognized schema prints its FILE_SCHEMA names.
    let schema = h.schema.to_string();
    Header {
        file_name: h.file_name.clone(),
        time_stamp: h.time_stamp.clone(),
        author: h.authors.clone(),
        organization: h.organizations.clone(),
        preprocessor: h.preprocessor_version.clone(),
        originating_system: h.originating_system.clone(),
        authorisation: h.authorisation.clone(),
        description: h.descriptions.join(", "),
        schema,
        raw_schema: h.schema.raw.clone(),
    }
}

// ---------- small helpers ----------

fn kind_name(debug: &str) -> String {
    debug
        .split(['(', ' ', '{'])
        .next()
        .unwrap_or(debug)
        .to_string()
}

fn kv(k: &str, v: &str) -> [String; 2] {
    [k.to_string(), v.to_string()]
}

/// `Rgb` (each channel 0..1) to a `#rrggbb` hex string; the front-end renders a
/// colour swatch for any meta value under the `color` key.
fn rgb_hex(c: Rgb) -> String {
    let q = |x: f64| (x.clamp(0.0, 1.0) * 255.0).round() as u8;
    format!("#{:02x}{:02x}{:02x}", q(c.red), q(c.green), q(c.blue))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample() -> model::StepModel {
        let path = concat!(env!("CARGO_MANIFEST_DIR"), "/sample/nist-ctc05.step");
        let file = std::fs::File::open(path).expect("the sample is in the repository");
        let (model, _) = step_io::read(std::io::BufReader::new(file)).expect("it reads");
        model
    }

    /// Every face of the model: its surface's name and its triangles.
    fn faces(model: &model::StepModel) -> Vec<(String, Result<FaceMesh, &'static str>)> {
        let why = |(kind, mesh): (_, Result<_, Refusal>)| (kind, mesh.map_err(|r| r.why));
        read_faces(model).into_iter().map(why).collect()
    }

    fn read_faces(model: &model::StepModel) -> Vec<(String, Result<FaceMesh, Refusal>)> {
        let scene = model.scene();
        let mut room = ROOM;
        let (curves, size) = edge_curves(&scene, &mut room, || ());
        let sag = CURVE_SAG * size;
        let lines = edge_lines(curves, sag, &mut room, || ());
        let reader = FaceReader::new(&scene, sag);
        let one = |f: Face<'_>| {
            let kind = kind_name(&format!("{:?}", f.surface().kind()));
            let mesh = reader.outline(&f, &lines).and_then(|(carrier, loops)| {
                fill(&carrier, &loops, sag).map_err(|e| e.reason().into())
            });
            (kind, mesh)
        };
        scene.all_faces().map(one).collect()
    }

    /// Twice the triangle's area, along its normal.
    fn turn(m: &FaceMesh, t: [u32; 3]) -> P3 {
        let [a, b, c] = t.map(|i| m.pos[i as usize]);
        let (u, v) = (sub(b, a), sub(c, a));
        [
            u[1] * v[2] - u[2] * v[1],
            u[2] * v[0] - u[0] * v[2],
            u[0] * v[1] - u[1] * v[0],
        ]
    }

    /// The areas are OpenCASCADE's, in square inches.
    #[test]
    fn fills_the_sample() {
        let mut filled: BTreeMap<String, (usize, f64)> = BTreeMap::new();
        for (kind, mesh) in faces(&sample()) {
            let m = mesh.unwrap_or_else(|why| panic!("{kind}: {why}"));
            let sum = filled.entry(kind).or_default();
            sum.0 += 1;
            let area = |t: &[u32; 3]| 0.5 * norm(turn(&m, *t));
            sum.1 += m.tri.iter().map(area).sum::<f64>();
        }
        let want = [
            ("Conical", 13, 34.172, 1e-3),
            ("Cylindrical", 67, 472.020, 1e-3),
            // B-splines.
            ("Other", 4, 2.52490, 1e-3),
            ("Plane", 62, 808.308, 1e-3),
            ("Spherical", 4, 0.26753, 1e-2),
            ("Toroidal", 6, 17.6370, 1e-2),
        ];
        assert_eq!(filled.len(), want.len());
        for (kind, n, area, off) in want {
            let (count, got) = filled[kind];
            assert_eq!(count, n, "{kind}");
            assert!((got - area).abs() < off * area, "{kind}: {got}");
        }
    }

    /// The side of a cone from radius 1 to 2, 30 degrees steep. The angle is
    /// written in degrees, and both circles start at the reference direction, a
    /// quarter turn before the seam.
    const CONE: &str = "\
ISO-10303-21;
HEADER;
FILE_DESCRIPTION((''),'2;1');
FILE_NAME('','',(''),(''),'','','');
FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));
ENDSEC;
DATA;
#1=CARTESIAN_POINT('',(0.,0.,0.));
#2=CARTESIAN_POINT('',(0.,0.,1.7320508075688772));
#3=DIRECTION('',(0.,0.,1.));
#4=DIRECTION('',(1.,0.,0.));
#5=AXIS2_PLACEMENT_3D('',#1,#3,#4);
#6=AXIS2_PLACEMENT_3D('',#2,#3,#4);
#7=CIRCLE('',#5,1.);
#8=CIRCLE('',#6,2.);
#9=CARTESIAN_POINT('',(0.,1.,0.));
#10=CARTESIAN_POINT('',(0.,2.,1.7320508075688772));
#11=VERTEX_POINT('',#9);
#12=VERTEX_POINT('',#10);
#13=DIRECTION('',(0.,0.5,0.8660254037844386));
#14=VECTOR('',#13,1.);
#15=LINE('',#9,#14);
#16=EDGE_CURVE('',#11,#11,#7,.T.);
#17=EDGE_CURVE('',#12,#12,#8,.T.);
#18=EDGE_CURVE('',#11,#12,#15,.T.);
#19=ORIENTED_EDGE('',*,*,#16,.T.);
#20=ORIENTED_EDGE('',*,*,#18,.T.);
#21=ORIENTED_EDGE('',*,*,#17,.F.);
#22=ORIENTED_EDGE('',*,*,#18,.F.);
#23=EDGE_LOOP('',(#19,#20,#21,#22));
#24=FACE_OUTER_BOUND('',#23,.T.);
#25=CONICAL_SURFACE('',#5,1.,30.);
#26=ADVANCED_FACE('',(#24),#25,.T.);
#27=OPEN_SHELL('',(#26));
#28=SHELL_BASED_SURFACE_MODEL('',(#27));
#29=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));
#30=(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.));
#31=(NAMED_UNIT(*)SI_UNIT($,.STERADIAN.)SOLID_ANGLE_UNIT());
#32=PLANE_ANGLE_MEASURE_WITH_UNIT(PLANE_ANGLE_MEASURE(0.017453292519943295),#30);
#33=DIMENSIONAL_EXPONENTS(0.,0.,0.,0.,0.,0.,0.);
#34=(CONVERSION_BASED_UNIT('DEGREE',#32)NAMED_UNIT(#33)PLANE_ANGLE_UNIT());
#35=(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNIT_ASSIGNED_CONTEXT((#29,#34,#31))REPRESENTATION_CONTEXT('',''));
#36=MANIFOLD_SURFACE_SHAPE_REPRESENTATION('',(#5,#28),#35);
ENDSEC;
END-ISO-10303-21;
";

    #[test]
    fn cone_in_degrees_with_a_seam() {
        let (model, _) = step_io::read(CONE.as_bytes()).expect("it reads");
        let faces = faces(&model);
        let [(_, mesh)] = faces.as_slice() else {
            panic!("{} faces", faces.len());
        };
        let m = mesh.as_ref().expect("fills");
        let area: f64 = m.tri.iter().map(|t| 0.5 * norm(turn(m, *t))).sum();
        // Pi (r1 + r2) times the slant, less the circles' chords.
        let want = 6.0 * std::f64::consts::PI;
        assert!((area - want).abs() < 1e-3 * want, "{area}");
    }

    /// A face whose boundary runs through the points, on the surface `#25`.
    fn face_on(surface: &str, points: &[P3]) -> Result<FaceMesh, &'static str> {
        let at = |p: &P3| format!("({:.12},{:.12},{:.12})", p[0], p[1], p[2]);
        let n = points.len();
        let mut lines = String::new();
        for (i, p) in points.iter().enumerate() {
            lines += &format!("#{}=CARTESIAN_POINT('',{});\n", 1000 + i, at(p));
        }
        let ids: Vec<_> = (0..=n).map(|i| format!("#{}", 1000 + i % n)).collect();
        let knots: Vec<_> = (0..=n).map(|i| format!("{i}.")).collect();
        lines += &format!(
            "#90=B_SPLINE_CURVE_WITH_KNOTS('',1,({}),.UNSPECIFIED.,.T.,.F.,(2,{}2),({}),.UNSPECIFIED.);\n\
             #91=VERTEX_POINT('',#1000);\n#92=EDGE_CURVE('',#91,#91,#90,.T.);\n\
             #93=ORIENTED_EDGE('',*,*,#92,.T.);\n{surface}\n",
            ids.join(","),
            "1,".repeat(n - 1),
            knots.join(","),
        );
        let text = CONE
            .replace("(#19,#20,#21,#22)", "(#93)")
            .replace("#25=CONICAL_SURFACE('',#5,1.,30.);\n", &lines);
        let (model, _) = step_io::read(text.as_bytes()).expect("it reads");
        let mut faces = faces(&model);
        assert_eq!(faces.len(), 1);
        faces.remove(0).1
    }

    /// The closed path round `0..=1` by `0..=1`, laid on a surface.
    fn patch_on(at: impl Fn(f64, f64) -> P3) -> Vec<P3> {
        let n = 50;
        let f = |i: i32| f64::from(i) / f64::from(n);
        let mut out: Vec<P3> = (0..n).map(|i| at(f(i), 0.0)).collect();
        out.extend((0..n).map(|i| at(1.0, f(i))));
        out.extend((0..n).map(|i| at(f(n - i), 1.0)));
        out.extend((0..n).map(|i| at(0.0, f(n - i))));
        out
    }

    #[test]
    fn offsets() {
        use std::f64::consts::PI;
        let around = |rho: f64, a: f64, z: f64| [rho * a.cos(), rho * a.sin(), z];
        let (sin, cos) = (30f64.to_radians().sin(), 30f64.to_radians().cos());
        // `CONE` stands its placement #5 on the origin.
        let cone = |a: f64, h: f64| {
            let rho = (2.0 + h) * sin / cos - 0.5 * cos;
            around(rho, a, 2.0 + h + 0.5 * sin)
        };
        let round =
            |major: f64| move |a: f64, t: f64| around(major + 2.0 * t.cos(), a, 2.0 * t.sin());
        // The part of a tube within its crossing with the axis faces into the tube.
        let lens = |a: f64, t: f64| around(1.0 + 1.5 * t.cos(), a, 1.5 * t.sin());
        // The curve y = x^2 with the point 0.5 outside of it at each x, extruded.
        let trough = |x: f64, z: f64| {
            let x = 2.0 * x - 1.0;
            let long = (1.0 + 4.0 * x * x).sqrt();
            [x + 0.5 * 2.0 * x / long, x * x - 0.5 / long, z]
        };
        let n = 10_000;
        let length: f64 = (0..n)
            .map(|i| {
                let at = |i: i32| trough(f64::from(i) / f64::from(n), 0.0);
                dist3(at(i), at(i + 1))
            })
            .sum();
        let ring = |major: f64| 2.0 * (major + 2.0 * 1f64.sin());
        let cases = [
            ("PLANE('',#5)", 1.0, patch_on(|x, y| [x, y, 1.0]), 1.0),
            (
                "CYLINDRICAL_SURFACE('',#5,1.)",
                1.0,
                patch_on(|a, z| around(2.0, a, z)),
                2.0,
            ),
            // Placed at its apex, and taken inwards.
            (
                "CONICAL_SURFACE('',#5,0.,30.)",
                -0.5,
                patch_on(cone),
                (2.5 * sin / cos - 0.5 * cos) / cos,
            ),
            // As good as a cylinder.
            (
                "CONICAL_SURFACE('',#5,1.,0.)",
                1.0,
                patch_on(|a, z| around(2.0, a, z)),
                2.0,
            ),
            (
                "SPHERICAL_SURFACE('',#5,1.)",
                1.0,
                patch_on(round(0.0)),
                ring(0.0),
            ),
            (
                "TOROIDAL_SURFACE('',#5,5.,1.)",
                1.0,
                patch_on(round(5.0)),
                ring(5.0),
            ),
            (
                "DEGENERATE_TOROIDAL_SURFACE('',#5,1.,2.,.F.)",
                0.5,
                patch_on(|a, t| lens(a, PI - 0.3 + 0.6 * t)),
                1.5 * (3.0 * 0.3f64.sin() - 0.6),
            ),
            (
                "SURFACE_OF_LINEAR_EXTRUSION('',#41,#42)",
                0.5,
                patch_on(trough),
                length,
            ),
        ];
        let curve = "#41=B_SPLINE_CURVE_WITH_KNOTS('',2,(#43,#44,#45),.UNSPECIFIED.,.F.,.F.,(3,3),(0.,1.),.UNSPECIFIED.);\n\
             #42=VECTOR('',#46,1.);\n#43=CARTESIAN_POINT('',(-1.,1.,0.));\n\
             #44=CARTESIAN_POINT('',(0.,-1.,0.));\n#45=CARTESIAN_POINT('',(1.,1.,0.));\n\
             #46=DIRECTION('',(0.,0.,1.));\n";
        for (basis, by, lp, want) in cases {
            let surface = format!("#25=OFFSET_SURFACE('',#40,{by:.1},.F.);\n#40={basis};\n{curve}");
            let m = face_on(&surface, &lp).unwrap_or_else(|e| panic!("{basis}: {e}"));
            let area: f64 = m.tri.iter().map(|t| 0.5 * norm(turn(&m, *t))).sum();
            assert!(
                (area / want - 1.0).abs() < 0.01,
                "{basis}: {area} not {want}"
            );
        }

        // A curve that says it is of a huge degree, or repeats a knot as often; an
        // extrusion backwards.
        let lp = patch_on(trough);
        let huge = curve.replace("'',2,", "'',2000000000,");
        for curve in [
            huge.replace("(3,3)", "(3,2000000001)"),
            curve.replace("(3,3)", "(3,2000000000)"),
            curve.replace("#46,1.", "#46,-1."),
        ] {
            let surface = format!(
                "#25=OFFSET_SURFACE('',#40,0.5,.F.);\n\
                 #40=SURFACE_OF_LINEAR_EXTRUSION('',#41,#42);\n{curve}"
            );
            assert_eq!(face_on(&surface, &lp).err(), Some(NO_SURFACE));
        }
        // An offset of itself.
        let surface = "#25=OFFSET_SURFACE('',#40,0.5,.F.);\n#40=OFFSET_SURFACE('',#25,0.5,.F.);\n";
        assert_eq!(face_on(surface, &lp).err(), Some(NO_SURFACE));
    }

    /// A loop may list one edge any number of times: a few bytes for all its points.
    #[test]
    fn edge_listed_over_and_over() {
        let text = CONE.replace(
            "(#19,#20,#21,#22)",
            &format!("({}#19)", "#19,".repeat(40_000)),
        );
        let (model, _) = step_io::read(text.as_bytes()).expect("it reads");
        let faces = faces(&model);
        let [(_, mesh)] = faces.as_slice() else {
            panic!("{} faces", faces.len());
        };
        assert_eq!(
            mesh.as_ref().err(),
            Some(&"limit of this viewer: too large or too complex to fill")
        );
    }

    /// One circle on a sphere bounds a cap and the rest: the flags tell which.
    #[test]
    fn sphere_side_by_its_flags() {
        let head = CONE.split_once("#1=").expect("data").0;
        let units = CONE.split_once("#29=").expect("units").1;
        for (bound, sense, zones) in [
            ("T", "T", 1.0),
            ("F", "T", 3.0),
            ("T", "F", 3.0),
            ("F", "F", 1.0),
        ] {
            // Radius 2, cut one above its centre.
            let text = format!(
                "{head}\
#1=CARTESIAN_POINT('',(0.,0.,0.));
#2=CARTESIAN_POINT('',(0.,0.,1.));
#3=DIRECTION('',(0.,0.,1.));
#4=DIRECTION('',(1.,0.,0.));
#5=AXIS2_PLACEMENT_3D('',#1,#3,#4);
#6=AXIS2_PLACEMENT_3D('',#2,#3,#4);
#7=CIRCLE('',#6,1.7320508075688772);
#8=CARTESIAN_POINT('',(1.7320508075688772,0.,1.));
#9=VERTEX_POINT('',#8);
#10=EDGE_CURVE('',#9,#9,#7,.T.);
#11=ORIENTED_EDGE('',*,*,#10,.T.);
#12=EDGE_LOOP('',(#11));
#13=FACE_BOUND('',#12,.{bound}.);
#14=SPHERICAL_SURFACE('',#5,2.);
#15=ADVANCED_FACE('',(#13),#14,.{sense}.);
#27=OPEN_SHELL('',(#15));
#28=SHELL_BASED_SURFACE_MODEL('',(#27));
#29={units}"
            );
            let (model, _) = step_io::read(text.as_bytes()).expect("it reads");
            let faces = faces(&model);
            let [(_, Ok(m))] = faces.as_slice() else {
                panic!("{bound} {sense}: {faces:?}");
            };
            let area: f64 = m.tri.iter().map(|t| 0.5 * norm(turn(m, *t))).sum();
            // A zone's area goes by its height.
            let want = zones * 4.0 * std::f64::consts::PI;
            assert!((area - want).abs() < 1e-2 * want, "{bound} {sense}: {area}");
        }
    }

    /// A tube wider than its ring, bounded by nothing but the point where it meets
    /// the axis: the file names the part.
    #[test]
    fn torus_lobe_by_its_flag() {
        let head = CONE.split_once("#1=").expect("data").0;
        let units = CONE.split_once("#29=").expect("units").1;
        // Radii 1 and 2: 2 pi r (R t + r sin t) over the tube's angles.
        let end = 2.0 * std::f64::consts::PI / 3.0;
        let area_of = |major: f64, t: f64| 8.0 * std::f64::consts::PI * (major * t + 2.0 * t.sin());
        let within = std::f64::consts::PI - end;
        for (outer, want) in [("T", area_of(1.0, end)), ("F", area_of(-1.0, within))] {
            let text = format!(
                "{head}\
#1=CARTESIAN_POINT('',(0.,0.,0.));
#3=DIRECTION('',(0.,0.,1.));
#4=DIRECTION('',(1.,0.,0.));
#5=AXIS2_PLACEMENT_3D('',#1,#3,#4);
#8=CARTESIAN_POINT('',(0.,0.,1.7320508075688772));
#9=VERTEX_POINT('',#8);
#12=VERTEX_LOOP('',#9);
#13=FACE_BOUND('',#12,.T.);
#14=DEGENERATE_TOROIDAL_SURFACE('',#5,1.,2.,.{outer}.);
#15=ADVANCED_FACE('',(#13),#14,.T.);
#27=OPEN_SHELL('',(#15));
#28=SHELL_BASED_SURFACE_MODEL('',(#27));
#29={units}"
            );
            let (model, _) = step_io::read(text.as_bytes()).expect("it reads");
            let faces = faces(&model);
            let [(_, Ok(m))] = faces.as_slice() else {
                panic!("{outer}: {faces:?}");
            };
            let area: f64 = m.tri.iter().map(|t| 0.5 * norm(turn(m, *t))).sum();
            assert!((area - want).abs() < 1e-2 * want, "{outer}: {area} {want}");
        }
    }

    /// A placed face's normals turn with it and do not move with it.
    #[test]
    fn placed_normals() {
        // A turn about x + y + z, then a move far off.
        let world = [
            [0.0, 0.0, 1.0, 1e4],
            [1.0, 0.0, 0.0, -2e4],
            [0.0, 1.0, 0.0, 3e4],
            [0.0, 0.0, 0.0, 1.0],
        ];
        let mut seen = 0;
        for (kind, mesh) in faces(&sample()) {
            let mut m = mesh.expect("fills");
            // Slivers between a row and an edge line's chord may lean on a round one.
            let least = match kind.as_str() {
                "Plane" | "Cylindrical" | "Conical" => 0.5,
                _ => 0.0,
            };
            m.pos = m.pos.iter().map(|p| apply(&world, *p)).collect();
            m.nor = m.nor.iter().map(|n| apply_dir(&world, *n)).collect();
            for t in &m.tri {
                let n = turn(&m, *t);
                if norm(n) < 1e-9 {
                    continue;
                }
                seen += 1;
                for i in t {
                    let at = m.nor[*i as usize];
                    assert!((norm(at) - 1.0).abs() < 1e-9);
                    assert!(dot(n, at) > least * norm(n));
                }
            }
        }
        assert!(seen > 1000);
    }

    /// A closed curve starts at its own origin, not at the edge's vertex.
    #[test]
    fn closed_line_from_its_vertex() {
        let (a, b, c) = ([0.0, 0.0, 0.0], [4.0, 0.0, 0.0], [4.0, 3.0, 0.0]);
        let line = vec![a, b, c, a];
        let between = [2.0, 0.0, 0.0];
        let on = |l: &[P3]| (l.to_vec(), 0.0);
        let all = on(&[between, b, c, a, between]);
        assert_eq!(start_at(line.clone(), between), all);
        assert_eq!(start_at(line.clone(), c), on(&[c, a, b, c]));
        assert_eq!(start_at(line.clone(), a), on(&[a, b, c, a]));
        // A point off the line, and a line that does not close.
        assert_eq!(start_at(line, [2.0, -1.0, 0.0]).1, 1.0);
        assert_eq!(start_at(vec![a, b, c], a).1, 5.0);
    }

    /// A vertex off its closed edge leaves a gap, though both edges end there.
    #[test]
    fn vertex_off_its_circle() {
        let at = "#9=CARTESIAN_POINT('',(0.,1.,0.));";
        assert!(CONE.contains(at));
        // Up the cone's side, so that it still lies on the surface.
        let text = CONE.replace(at, "#9=CARTESIAN_POINT('',(0.,1.2,0.3464101615137755));");
        let (model, _) = step_io::read(text.as_bytes()).expect("it reads");
        let faces = faces(&model);
        assert_eq!(faces.len(), 1);
        assert_eq!(faces[0].1.as_ref().err(), Some(&"gap in the boundary"));
        let text = assembly().replace(at, "#9=CARTESIAN_POINT('',(0.,1.2,0.3464101615137755));");
        build(&text, ROOM, DRAWN, |_, b| {
            let tree = std::str::from_utf8(&b.json.buf).expect("text");
            let gap = "11.5% of the boundary's size, 5% allowed";
            let says = format!(r#"["filled","no (gap in the boundary)"],["gap","{gap}"]"#);
            assert!(tree.contains(&says), "{tree}");
        });
    }

    /// `CONE` with one plane face in its place: a loop of straight edges through the
    /// points, by the polyline that is the curve of each edge if it is another.
    fn plate(points: &[P3], edges: &[(usize, usize, &[P3])]) -> String {
        let real = |p: &P3| format!("({:?},{:?},{:?})", p[0], p[1], p[2]);
        let mut more = String::new();
        for (i, p) in points.iter().enumerate() {
            more += &format!("#{}=CARTESIAN_POINT('',{});\n", 1000 + i, real(p));
            more += &format!("#{}=VERTEX_POINT('',#{});\n", 1100 + i, 1000 + i);
        }
        let mut list = Vec::new();
        for (i, (from, to, curve)) in edges.iter().enumerate() {
            let own = [points[*from], points[*to]];
            let curve = if curve.is_empty() { &own } else { *curve };
            let n = 1200 + 10 * i;
            let mut poles = Vec::new();
            for (k, p) in curve.iter().enumerate() {
                more += &format!("#{}=CARTESIAN_POINT('',{});\n", n + 3 + k, real(p));
                poles.push(format!("#{}", n + 3 + k));
            }
            let mut mults = vec!["1"; poles.len()];
            (mults[0], mults[poles.len() - 1]) = ("2", "2");
            let knots: Vec<_> = (0..poles.len()).map(|k| format!("{k}.")).collect();
            more += &format!(
                "#{n}=B_SPLINE_CURVE_WITH_KNOTS('',1,({}),.UNSPECIFIED.,.F.,.F.,({}),({}),\
                 .UNSPECIFIED.);\n\
                 #{}=EDGE_CURVE('',#{},#{},#{n},.T.);\n#{}=ORIENTED_EDGE('',*,*,#{},.T.);\n",
                poles.join(","),
                mults.join(","),
                knots.join(","),
                n + 1,
                1100 + from,
                1100 + to,
                n + 2,
                n + 1,
            );
            list.push(format!("#{}", n + 2));
        }
        more += &format!(
            "#90=EDGE_LOOP('',({}));\n#91=FACE_OUTER_BOUND('',#90,.T.);\n#92=PLANE('',#5);\n",
            list.join(",")
        );
        CONE.replace(
            "ADVANCED_FACE('',(#24),#25,.T.)",
            "ADVANCED_FACE('',(#91),#92,.T.)",
        )
        .replace("ENDSEC;\nEND-ISO", &format!("{more}ENDSEC;\nEND-ISO"))
    }

    fn only(text: &str) -> Result<FaceMesh, &'static str> {
        let (model, _) = step_io::read(text.as_bytes()).expect("it reads");
        let mut faces = faces(&model);
        assert_eq!(faces.len(), 1);
        faces.remove(0).1
    }

    /// The widest gap counts, wherever in the boundary it is.
    #[test]
    fn measured_gaps() {
        let points = [[0., 0., 0.], [3., 0., 0.], [3., 4., 0.], [0., 4., 0.]];
        let told = |text: &str| {
            let (model, _) = step_io::read(text.as_bytes()).expect("it reads");
            let refusal = read_faces(&model).remove(0).1.expect_err("a gap");
            refusal.gap.expect("measured")
        };
        // It is 5 across.
        for (by, wide) in [
            ([0.5, 0.], "10"),
            ([0.5, 0.75], "15"),
            ([0.4321, 0.3], "8.64"),
            ([0.2502, 0.], "5.004"),
        ] {
            let short = [[0., 0., 0.], [3. - by[0], 0., 0.]];
            let late = [[3., 4., 0.], [by[1], 4., 0.]];
            let edges = [(0, 1, &short[..]), (1, 2, &[]), (2, 3, &late), (3, 0, &[])];
            let want = format!("{wide}% of the boundary's size, 5% allowed");
            assert_eq!(told(&plate(&points, &edges)), want);
        }

        // On a rod the radius of 1 counts, not the 10.1 across.
        let points = [[1., 0., 0.], [0., 1., 0.], [0., 1., 10.], [1., 0., 10.]];
        let short = [points[0], [0.3, 1., 0.]];
        let edges = [(0, 1, &short[..]), (1, 2, &[]), (2, 3, &[]), (3, 0, &[])];
        let rod = plate(&points, &edges).replace("PLANE('',#5)", "CYLINDRICAL_SURFACE('',#5,1.)");
        assert_eq!(told(&rod), "2.97% of the boundary's size, 1.98% allowed");

        // Edges that come down to one point, and a gap wider than any number.
        let out = [[0., 0., 0.], [1., 0., 0.]];
        let point = plate(&out[..1], &[(0, 0, &out), (0, 0, &out)]);
        let far = [[0., 0., 0.], [1e154, 0., 0.], [-1e154, 0., 0.]];
        let far = plate(&far, &[(0, 1, &[]), (2, 0, &[])]).replace("1e154", "1.E154");
        for text in [point, far] {
            assert_eq!(told(&text), "over 1000% of the boundary's size");
        }
    }

    /// The curves' ends miss their vertices, by a part of the loop's size.
    #[test]
    fn loose_vertices() {
        let points = [[0., 0., 0.], [3., 0., 0.], [3., 4., 0.], [0., 4., 0.]];
        let ring = |by: f64| {
            let short = [[0., 0., 0.], [3. - by, 0., 0.]];
            let edges = [(0, 1, &short[..]), (1, 2, &[]), (2, 3, &[]), (3, 0, &[])];
            only(&plate(&points, &edges))
        };
        assert!(ring(5.0 * 0.04).is_ok());
        assert_eq!(ring(5.0 * 0.06).err(), Some("gap in the boundary"));

        // A quarter of a rod: here the rod's radius of 1 is what counts, not its length.
        let points = [[1., 0., 0.], [0., 1., 0.], [0., 1., 10.], [1., 0., 10.]];
        let quarter = |turn: f64| {
            let short = [points[0], [turn.sin(), turn.cos(), 0.]];
            let edges = [(0, 1, &short[..]), (1, 2, &[]), (2, 3, &[]), (3, 0, &[])];
            only(&plate(&points, &edges).replace("PLANE('',#5)", "CYLINDRICAL_SURFACE('',#5,1.)"))
        };
        assert!(quarter(0.15).is_ok());
        assert_eq!(quarter(0.25).err(), Some("gap in the boundary"));

        // Of a cone: at its narrow end and at its wide one.
        let wide = 1.0 + 8.0 * 30f64.to_radians().tan();
        let points = [[1., 0., 0.], [0., 1., 0.], [0., wide, 8.], [wide, 0., 8.]];
        let quarter = |low: f64, high: f64| {
            let low = [points[0], [low, 1., 0.]];
            let high = [points[2], [wide, high, 8.]];
            let edges = [(0, 1, &low[..]), (1, 2, &[]), (2, 3, &high), (3, 0, &[])];
            only(&plate(&points, &edges).replace("PLANE('',#5)", "CONICAL_SURFACE('',#5,1.,30.)"))
        };
        assert!(quarter(0.15, 0.).is_ok());
        assert_eq!(quarter(0.3, 0.).err(), Some("gap in the boundary"));
        assert!(quarter(0., 0.3).is_ok());
    }

    /// A curve of the highest degree there is, and its control points past that.
    #[test]
    fn curves_of_a_high_degree() {
        let go = |degree: usize| {
            let n = degree as f64;
            let bent = |i: f64| i * (i - 1.0) / (n * (n - 1.0));
            let points: Vec<P3> = (0..=degree)
                .map(|i| [i as f64 / n, bent(i as f64), 0.0])
                .collect();
            let knots = [vec![0.0; degree + 1], vec![1.0; degree + 1]].concat();
            let line = tessellate_nurbs(&points, &vec![1.0; degree + 1], &knots, degree, 1e-5);
            // Its points are on the parabola, the control points beside it.
            let off = |p: &P3| (p[1] - p[0] * p[0]).abs();
            line.iter().map(off).fold(0.0, f64::max)
        };
        for degree in [25, 26, 29, tess::MOST_DEGREE] {
            assert!(go(degree) < 1e-12, "{degree}: {}", go(degree));
        }
        assert!(go(tess::MOST_DEGREE + 1) > 1e-3);
    }

    /// A curve that is next to nothing gives way to a straight line, one that goes
    /// elsewhere does not.
    #[test]
    fn short_curves() {
        let points = [
            [0., 0., 0.],
            [3., 0., 0.],
            [3., 4., 0.],
            [0., 4., 0.],
            [0., 1., 0.],
        ];
        let ring = |curve: &[P3]| {
            let edges = [
                (0, 1, &[][..]),
                (1, 2, &[]),
                (2, 3, &[]),
                (3, 4, &[]),
                (4, 0, curve),
            ];
            plate(&points, &edges)
        };
        let line = |text: &str| {
            let m = only(text)?;
            let area: f64 = m.tri.iter().map(|t| 0.5 * norm(turn(&m, *t))).sum();
            assert!((area - 12.0).abs() < 1e-9, "{area}");
            Ok(())
        };
        let none = Err("edge without a curve");
        // All of it at one of the vertices.
        assert_eq!(line(&ring(&[[0., -0.001, 0.], [0., -0.04, 0.]])), Ok(()));
        assert_eq!(line(&ring(&[[0., 1.04, 0.], [0., 1.001, 0.]])), Ok(()));
        assert_eq!(line(&ring(&[[0., -0.001, 0.], [0., -0.06, 0.]])), none);
        // From one to the other, but walked the other way.
        let bent = |by: f64| ring(&[[0., 0., 0.], [by, 0.5, 0.], [0., 1., 0.]]);
        assert_eq!(line(&bent(0.005)), Ok(()));
        assert_eq!(line(&bent(0.02)), none);
        // A weight below zero takes the curve away from its control points.
        let heavy = |w: &str| {
            let text = bent(0.005);
            let from = text.find("#1240=").expect("the curve");
            let to = from + text[from..].find('\n').expect("its end");
            let curve = format!(
                "#1240=(BOUNDED_CURVE()B_SPLINE_CURVE(1,(#1243,#1244,#1245),.UNSPECIFIED.,.F.,\
                 .F.)B_SPLINE_CURVE_WITH_KNOTS((2,1,2),(0.,1.,2.),.UNSPECIFIED.)CURVE()\
                 GEOMETRIC_REPRESENTATION_ITEM()RATIONAL_B_SPLINE_CURVE((1.,{w},1.))\
                 REPRESENTATION_ITEM(''));"
            );
            text.replace(&text[from..to], &curve)
        };
        assert_eq!(line(&heavy("2.")), Ok(()));
        assert_eq!(line(&heavy("-0.9")), none);

        // Such a line leaves the fineness of the curves as it is.
        let points = [[0., 0., 0.], [3., 0., 0.], [900., 0., 0.]];
        let near = [[3.1, 0., 0.], [3., 0., 0.]];
        let measure = |edges: &[(usize, usize, &[P3])]| {
            let (model, _) = step_io::read(plate(&points, edges).as_bytes()).expect("it reads");
            let (curves, size) = edge_curves(&model.scene(), &mut ROOM.clone(), || ());
            (curves.len(), size)
        };
        let (count, size) = measure(&[(0, 1, &[])]);
        assert_eq!(measure(&[(0, 1, &[]), (1, 2, &near)]), (count + 1, size));
    }

    /// A face between two copies of one line lacks nothing.
    #[test]
    fn nothing_to_fill() {
        let text = plate(&[[0., 0., 0.], [3., 0., 0.]], &[(0, 1, &[]), (1, 0, &[])]);
        assert_eq!(only(&text).err(), Some("no area"));
        // One that is refused for another reason does count.
        let points = [[0., 0., 0.], [3., 0., 0.], [3., 4., 0.]];
        let open = plate(&points, &[(0, 1, &[]), (1, 2, &[])]);
        for (text, done, why) in [(text, 1, "no area"), (open, 0, "gap in the boundary")] {
            // The same part once, and twice.
            for uses in [1, 2] {
                let mut more = String::from(
                    "#80=APPLICATION_CONTEXT('');\n\
                     #81=PRODUCT_CONTEXT('',#80,'mechanical');\n\
                     #82=PRODUCT_DEFINITION_CONTEXT('part definition',#80,'design');\n\
                     #88=SHAPE_REPRESENTATION('',(#5),#35);\n",
                );
                for (n, rep) in [(60, 36), (70, 88)] {
                    more += &format!(
                        "#{n}=PRODUCT('{n}','{n}','',(#81));\n\
                         #{}=PRODUCT_DEFINITION_FORMATION('','',#{n});\n\
                         #{}=PRODUCT_DEFINITION('','',#{},#82);\n\
                         #{}=PRODUCT_DEFINITION_SHAPE('','',#{});\n\
                         #{}=SHAPE_DEFINITION_REPRESENTATION(#{},#{rep});\n",
                        n + 1,
                        n + 2,
                        n + 1,
                        n + 3,
                        n + 2,
                        n + 4,
                        n + 3,
                    );
                }
                for i in 0..uses {
                    let n = 300 + 10 * i;
                    more += &format!(
                        "#{n}=NEXT_ASSEMBLY_USAGE_OCCURRENCE('{i}','','',#72,#62,$);\n\
                         #{}=PRODUCT_DEFINITION_SHAPE('','',#{n});\n\
                         #{}=ITEM_DEFINED_TRANSFORMATION('','',#5,#5);\n\
                         #{}=(REPRESENTATION_RELATIONSHIP('','',#36,#88)\
                         REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#{})\
                         SHAPE_REPRESENTATION_RELATIONSHIP());\n\
                         #{}=CONTEXT_DEPENDENT_SHAPE_REPRESENTATION(#{},#{});\n",
                        n + 1,
                        n + 2,
                        n + 3,
                        n + 2,
                        n + 4,
                        n + 3,
                        n + 1,
                    );
                }
                let end = "ENDSEC;\nEND-ISO";
                let text = text.replace(end, &format!("{more}{end}"));
                build(&text, ROOM, DRAWN, |_, b| {
                    assert_eq!(b.faces, [uses, done * uses]);
                    assert!(rows(b).iter().all(|r| r.1 != FACE));
                    let tree = std::str::from_utf8(&b.json.buf).expect("text");
                    assert!(tree.contains(&format!("no ({why})")), "{tree}");
                });
            }
        }
    }

    /// An assembly: the part `#200` holds `#210` twice, the second time turned about
    /// z and moved, and `#230` once; `#210` holds `#220`, which has `CONE`'s body and a
    /// solid with a void. `#230` has a body of its own. Every face is alike.
    fn assembly() -> String {
        let mut more = String::from(
            "#100=APPLICATION_CONTEXT('');\n\
             #101=PRODUCT_CONTEXT('',#100,'mechanical');\n\
             #102=PRODUCT_DEFINITION_CONTEXT('part definition',#100,'design');\n\
             #103=DIRECTION('',(0.,1.,0.));\n\
             #104=CARTESIAN_POINT('',(10.,20.,30.));\n\
             #105=AXIS2_PLACEMENT_3D('',#104,#3,#103);\n\
             #106=SHAPE_REPRESENTATION('',(#5,#105),#35);\n\
             #107=SHAPE_REPRESENTATION('',(#5),#35);\n\
             #126=ADVANCED_FACE('',(#24),#25,.T.);\n\
             #127=OPEN_SHELL('',(#126));\n\
             #128=SHELL_BASED_SURFACE_MODEL('',(#127));\n\
             #136=MANIFOLD_SURFACE_SHAPE_REPRESENTATION('',(#5,#128),#35);\n\
             #140=ADVANCED_FACE('',(#24),#25,.T.);\n\
             #141=CLOSED_SHELL('',(#140));\n\
             #142=ADVANCED_FACE('',(#24),#25,.T.);\n\
             #143=CLOSED_SHELL('',(#142));\n\
             #144=ORIENTED_CLOSED_SHELL('',*,#143,.F.);\n\
             #145=BREP_WITH_VOIDS('',#141,(#144));\n",
        );
        for (def, rep) in [(200, 106), (210, 107), (220, 36), (230, 136)] {
            more += &format!(
                "#{}=PRODUCT('{def}','{def}','',(#101));\n\
                 #{}=PRODUCT_DEFINITION_FORMATION('','',#{});\n\
                 #{def}=PRODUCT_DEFINITION('','',#{},#102);\n\
                 #{}=PRODUCT_DEFINITION_SHAPE('','',#{def});\n\
                 #{}=SHAPE_DEFINITION_REPRESENTATION(#{},#{rep});\n",
                def + 1,
                def + 2,
                def + 1,
                def + 2,
                def + 3,
                def + 4,
                def + 3,
            );
        }
        // The repeated part first stands somewhere else than in its own frame, and last
        // of all.
        let uses = [(200, 230, 5), (200, 210, 105), (200, 210, 5), (210, 220, 5)];
        for (i, (of, part, at)) in uses.into_iter().enumerate() {
            let n = 300 + 10 * i;
            let rep = |def| match def {
                200 => 106,
                210 => 107,
                220 => 36,
                _ => 136,
            };
            more += &format!(
                "#{n}=NEXT_ASSEMBLY_USAGE_OCCURRENCE('{i}','','',#{of},#{part},$);\n\
                 #{}=PRODUCT_DEFINITION_SHAPE('','',#{n});\n\
                 #{}=ITEM_DEFINED_TRANSFORMATION('','',#5,#{at});\n\
                 #{}=(REPRESENTATION_RELATIONSHIP('','',#{},#{})\
                 REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#{})\
                 SHAPE_REPRESENTATION_RELATIONSHIP());\n\
                 #{}=CONTEXT_DEPENDENT_SHAPE_REPRESENTATION(#{},#{});\n",
                n + 1,
                n + 2,
                n + 3,
                rep(part),
                rep(of),
                n + 2,
                n + 4,
                n + 3,
                n + 1,
            );
        }
        CONE.replace("(#5,#28)", "(#5,#28,#145)")
            .replace("ENDSEC;\nEND-ISO", &format!("{more}ENDSEC;\nEND-ISO"))
    }

    /// What the assembly's model takes, read with so much room and so much to draw.
    fn build<T>(
        text: &str,
        room: usize,
        drawn: usize,
        look: impl FnOnce(&Scene<'_>, &mut Builder<'_>) -> T,
    ) -> T {
        build_shared(text, room, drawn, None, look)
    }

    /// The same with a helper.
    fn build_shared<T>(
        text: &str,
        room: usize,
        drawn: usize,
        share: Option<Share>,
        look: impl FnOnce(&Scene<'_>, &mut Builder<'_>) -> T,
    ) -> T {
        let (model, _) = step_io::read(text.as_bytes()).expect("it reads");
        let scene = model.scene();
        let (curves, size) = edge_curves(&scene, &mut ROOM.clone(), || ());
        let sag = CURVE_SAG * size;
        let lines = edge_lines(curves, sag, &mut ROOM.clone(), || ());
        // Too little is drawn for anything to reach the sink.
        let sink: Sink = JsValue::NULL.unchecked_into();
        let roots: Vec<_> = scene.root_definitions().collect();
        assert_eq!(roots.len(), 1);
        let repeated = repeated(roots.clone());
        let reader = FaceReader::new(&scene, sag);
        let progress = Progress::new(scene.all_faces().count(), |_| ());
        let mut b = Builder::new(&sink, sag, lines, reader, repeated, room, progress);
        b.drawn = drawn;
        b.share = share;
        let (visited, emitted) = (&mut Vec::new(), &mut HashSet::new());
        b.emit_def(&roots[0], &IDENTITY, true, None, visited, emitted);
        look(&scene, &mut b)
    }

    /// The rows of geometry gathered: each with its numbers, its indices and the repeated
    /// part it belongs to.
    type Row<'a> = (u32, u32, &'a [f32], &'a [u32], u32);
    fn rows<'a>(b: &'a Builder<'_>) -> Vec<Row<'a>> {
        let (mut at, mut ti, mut body) = (0, 0, 0);
        let mut out = Vec::new();
        for row in b.geom.rows.chunks(4) {
            let (d, tri) = (row[2] as usize, row[3] as usize);
            if row[1] == BODY {
                body = row[0];
            } else {
                let (d, tri) = (&b.geom.d[at..at + d], &b.geom.tri[ti..ti + tri]);
                out.push((row[0], row[1], d, tri, body));
            }
            at += d;
            ti += tri;
        }
        out
    }

    /// The nodes written out, by id.
    fn nodes(b: &Builder<'_>) -> HashMap<u64, serde_json::Value> {
        let text = format!("[{}]", std::str::from_utf8(&b.json.buf).expect("text"));
        let list: Vec<serde_json::Value> = serde_json::from_str(&text).expect("nodes");
        list.into_iter()
            .map(|n| (n["id"].as_u64().expect("an id"), n))
            .collect()
    }

    /// A repeated part is sent once, in its own frame, and placed wherever it stands, by
    /// components that list the same nodes. What stands once is sent where it stands.
    #[test]
    fn repeated_part() {
        build(&assembly(), ROOM, DRAWN, |scene, b| {
            assert!(!b.short);
            assert_eq!((b.faces, b.progress.done), ([7, 7], 4));
            let rows = rows(b);
            // The other part's face, then the part's three.
            let faces: Vec<_> = rows.iter().filter(|r| r.1 == FACE).collect();
            let bodies: Vec<_> = faces.iter().map(|r| r.4).collect();
            let part = bodies[1];
            assert_eq!((part, bodies), (1, vec![0, 1, 1, 1]));
            // All of it, not its faces alone, and nowhere near its places.
            let own: Vec<_> = rows.iter().filter(|r| r.4 == part).collect();
            assert!([LINE, POINT].iter().all(|k| own.iter().any(|r| r.1 == *k)));
            assert!(own.iter().all(|r| r.2.iter().all(|x| x.abs() < 9.0)));
            assert_eq!(faces[0].2, faces[1].2);
            assert!(rows.iter().all(|r| r.1 != PLACE || r.4 == 0));

            let placed: Vec<_> = rows.iter().filter(|r| r.1 == PLACE).collect();
            let still = [1., 0., 0., 0., 0., 1., 0., 0., 0., 0., 1., 0.];
            let moved = [0., -1., 0., 10., 1., 0., 0., 20., 0., 0., 1., 30.];
            for (row, want) in placed.iter().zip([moved, still]) {
                assert_eq!((row.3, row.2.len()), (&[part][..], 12));
                for (got, want) in row.2.iter().zip(want) {
                    assert!((got - want).abs() < 1e-6, "{:?}", row.2);
                }
            }
            // The part, not the empty assembly that holds it, which repeats as well.
            assert_eq!((placed.len(), b.bodies.len()), (2, 2));

            let nodes = nodes(b);
            let own = |i: usize| nodes[&u64::from(placed[i].0)]["children"].clone();
            assert_eq!(own(0), own(1));
            assert!(own(0).as_array().is_some_and(|l| !l.is_empty()));
            // What a feature on a face lights up is listed once for every place.
            for face in scene.all_faces() {
                let ids = &b.hl_ids[&face.key()];
                let lit = |r: &&&Row<'_>| ids.iter().filter(|i| **i == r.0).count();
                assert_eq!(faces.iter().map(|r| lit(&r)).sum::<usize>(), 1);
            }
        });
    }

    /// A message that quotes a word without end is cut, between two characters; others stay.
    #[test]
    fn long_messages() {
        let fits = "é".repeat(MESSAGE);
        assert_eq!(message(&fits), fits);
        assert_eq!(message(&format!("{fits}x")), format!("{fits}…"));
        let Err(e) = step_io::read("x".repeat(100_000).as_bytes()) else {
            panic!("no STEP file");
        };
        assert!(e.to_string().len() > 100_000);
        let told = message(&e);
        assert!(told.contains("line 1, column 1") && told.chars().count() == MESSAGE + 1);
    }

    /// With a helper the model comes out the same, once its rows stand where the reader
    /// left room for them, and what both spend is what the reader spends alone.
    #[test]
    fn helped() {
        type Kept = (u32, u32, Vec<f32>, Vec<u32>, u32);
        let keep = |r: Row<'_>| -> Kept { (r.0, r.1, r.2.to_vec(), r.3.to_vec(), r.4) };
        // Two faces of the part that stands twice, on a cone that is none: the helper gets
        // one of them.
        let mut faulty = assembly();
        for id in [140, 142] {
            let face = format!("#{id}=ADVANCED_FACE('',(#24),#25,.T.)");
            faulty = faulty.replace(&face, &face.replace("#25", "#146"));
        }
        let cone = "#146=CONICAL_SURFACE('',#5,1.,120.);\n#141=CLOSED";
        faulty = faulty.replacen("#141=CLOSED", cone, 1);
        for (text, lose) in [(assembly(), 0), (faulty, 2)] {
            let (alone, faces, room, drawn) = build(&text, ROOM, DRAWN, |_, b| {
                let rows: Vec<_> = rows(b).into_iter().map(keep).collect();
                (rows, b.faces, ROOM - b.room, DRAWN - b.drawn)
            });
            let share = Some(Share::default());
            build_shared(&text, ROOM, DRAWN, share, |_, b| {
                let own: Vec<_> = rows(b).into_iter().map(keep).collect();
                let (mut helper, mut geom) = (helper::Helper::new(), Geometry::new(b.geom.sink));
                let batch = std::mem::take(&mut b.share.as_mut().expect("a share").batch);
                helper.fill_into(&batch, &mut geom);
                b.geom = geom;
                let mut sent = rows(b).into_iter().map(keep);
                let mut both = Vec::new();
                for mut row in own {
                    if row.1 == AWAY {
                        let body = row.4;
                        row = sent.next().expect("a row for each face");
                        row.4 = body;
                    }
                    both.extend((row.1 != AWAY).then_some(row));
                }
                assert_eq!((sent.next(), both), (None, alone));

                let settle = |room, drawn| helper.settle(&b.places, room, drawn);
                let refused = settle(b.room, b.drawn).expect("it fits");
                let refused: Vec<(u32, String, u64)> =
                    serde_json::from_str(&refused).expect("a list");
                let lost: u64 = refused.iter().map(|r| r.2).sum();
                assert_eq!((lost, [b.faces[0], b.faces[1] - lost]), (lose, faces));
                if lose > 0 {
                    return; // telling of them takes a little room too
                }
                // Just enough for what the helper made, and too little.
                let [r, d] = [room - (ROOM - b.room), drawn - (DRAWN - b.drawn)];
                assert!(r > 0 && d > 0, "{r} {d}");
                assert!(settle(r + 1, d + 1).is_some());
                assert!(settle(r, d + 1).is_none() && settle(r + 1, d).is_none());
            });
        }
    }

    /// A model that takes more than the room, or more drawing than the view may do, is
    /// shown in part, which is told.
    #[test]
    fn cut_short() {
        let run = |room, drawn| {
            build(&assembly(), room, drawn, |_, b| {
                let rows = rows(b);
                let places = rows.iter().filter(|r| r.1 == PLACE).count();
                if !b.short {
                    // Two triangles to a line's segment, and the part's own at both places.
                    let triangles = |r: &Row<'_>| match r.1 {
                        LINE => 2 * (r.2.len() / 3 - 1),
                        FACE => r.3.len() / 3,
                        POINT => 1,
                        _ => 0,
                    };
                    let own = rows
                        .iter()
                        .map(|r| triangles(r) * if r.4 > 0 { 2 } else { 1 });
                    assert_eq!(drawn - b.drawn, own.sum::<usize>() + 2 * PLACING);
                }
                (b.faces[0], places, b.short, room - b.room, drawn - b.drawn)
            })
        };
        let (faces, places, short, room, drawn) = run(ROOM, DRAWN);
        assert_eq!((faces, places, short), (7, 2, false));
        let (some, _, short, ..) = run(room / 2, DRAWN);
        assert!(short && 0 < some && some < faces, "{some}");
        // Enough to draw all but the part at its last place, though nothing is sent for
        // that but where it is.
        let (some, places, short, spent, _) = run(ROOM, drawn * 2 / 3);
        assert_eq!((some, places, short), (4, 1, true));
        assert!(spent < room);
        // Exactly enough, and one short of it.
        assert_eq!(run(ROOM, drawn).1, 2);
        assert_eq!(run(ROOM, drawn - 1).1, 1);
        let (none, places, short, ..) = run(ROOM, 0);
        assert_eq!((none, places, short), (0, 0, true));
        // A dashed line's segment keeps its round ends: six triangles.
        build(&assembly(), ROOM, DRAWN, |_, b| {
            let before = b.drawn;
            b.draw(1, FALLBACK, [0.0; 9], []);
            assert_eq!(before - b.drawn, 12);
        });
    }

    /// Told at the start, then only as the percent rises, to 100 and no further.
    #[test]
    fn progress() {
        let told = |total: usize, go: &dyn Fn(&mut Progress<'_>)| {
            let mut told = Vec::new();
            go(&mut Progress::new(total, |p| told.push(p)));
            told
        };
        let count = |n: usize| {
            move |p: &mut Progress<'_>| {
                for _ in 0..n {
                    p.one();
                }
            }
        };
        assert_eq!(told(3, &count(3)), [0, 33, 66, 100]);
        // More than the total: a face that two parts hold is filled for each.
        assert_eq!(told(2, &count(5)), [0, 50, 100]);
        assert_eq!(told(100_000, &count(100_000)), Vec::from_iter(0..=100));
        // Nothing to do, and the most there can be.
        assert_eq!(told(0, &count(1)), [0]);
        let most = |p: &mut Progress<'_>| p.reach(usize::MAX >> 8, usize::MAX >> 7);
        assert_eq!(told(1, &most), [0, 49]);
        // The room spent counts where it is ahead of the faces, and never takes back.
        let ahead = |p: &mut Progress<'_>| {
            p.reach(1, 2);
            p.one();
            p.reach(1, 4);
            p.reach(4, 4);
        };
        assert_eq!(told(10, &ahead), [0, 50, 100]);
    }

    /// How many of `n` parts come more than once, where `uses` says which holds which.
    fn repeats(n: usize, uses: impl IntoIterator<Item = (usize, usize)>) -> usize {
        let mut more = String::from(
            "#100=APPLICATION_CONTEXT('');\n#101=PRODUCT_CONTEXT('',#100,'mechanical');\n\
             #102=PRODUCT_DEFINITION_CONTEXT('part definition',#100,'design');\n\
             #103=PRODUCT('','','',(#101));\n#104=PRODUCT_DEFINITION_FORMATION('','',#103);\n",
        );
        for i in 0..n {
            more += &format!("#{}=PRODUCT_DEFINITION('','',#104,#102);\n", 1000 + i);
        }
        for (i, (of, part)) in uses.into_iter().enumerate() {
            more += &format!(
                "#{}=NEXT_ASSEMBLY_USAGE_OCCURRENCE('{i}','','',#{},#{},$);\n",
                1000 + n + i,
                1000 + of,
                1000 + part,
            );
        }
        let text = CONE.replace("ENDSEC;\nEND-ISO", &format!("{more}ENDSEC;\nEND-ISO"));
        let (model, _) = step_io::read(text.as_bytes()).expect("it reads");
        let scene = model.scene();
        let roots: Vec<_> = scene.root_definitions().collect();
        assert!(!roots.is_empty());
        repeated(roots).len()
    }

    #[test]
    fn repeated_parts() {
        // Held by two parts of one, and by two roots.
        assert_eq!(repeats(4, [(0, 1), (0, 2), (1, 3), (2, 3)]), 1);
        assert_eq!(repeats(3, [(0, 2), (1, 2)]), 1);
        assert_eq!(repeats(3, [(0, 1), (0, 2)]), 0);
        // Parts that hold each other: only an end is asked for.
        repeats(3, [(0, 1), (1, 2), (2, 1)]);
        // Neither the stack nor a walk of every place.
        let n = 30_000;
        assert_eq!(repeats(n + 1, (0..n).map(|i| (i, i + 1))), 0);
        let twice = (0..200).flat_map(|i| [(i, i + 1); 2]);
        assert_eq!(repeats(201, twice), 200);
    }
}
