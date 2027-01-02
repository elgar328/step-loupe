# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added

- Faces are filled and shaded, so a model reads as a solid shape instead of
  lines alone. Surfaces of every kind are filled. A face whose boundary or
  surface is faulty or far too large, or lies on a rare kind of offset, keeps
  its lines. The report lists the faces left unfilled by reason, save those that
  have no area, with how wide a gap in a boundary is and how wide it may be; a
  click there selects the face.
- While a file opens, the view lists the steps it goes through and how far the
  one at hand has come.
- **Transparency** in the view menu: a slider from solid faces through three
  see-through steps to lines alone. The choice is remembered.
- Solid faces show the colours the file gives its parts and faces, with edges
  lighter or darker than the face they bound, under light with highlights.
  See-through faces stay grey.
- Wireframe curves, such as those of dimensions, have a thin dark rim over solid
  faces, so they stay legible on parts of any colour.
- The report lists what was kept although it breaks the STEP schema.
- **Up axis** in the view menu offers X as well, and **Reverse** turns the axis
  round, for a file that opens upside down or on its side. `?up=` takes all six:
  `x`, `y`, `z`, `-x`, `-y`, `-z`.
- The sidebar's edge can be dragged to make it wider or narrower. The width is
  remembered.
- A name the tree cuts short shows whole on hover, and always in the details.
- Parts, solids and other bodies can be hidden and shown again by the eye at the
  right edge of their row in the tree, each place of a repeated part on its own.
  A parent marks that some of what it holds is hidden. Hidden things are left out
  of **Fit to view**. Opening a file shows everything.
- A right click on a row of the tree, or a finger held on it, offers **Show only
  this** and **Show all**.
- A click in the view selects the vertex, edge or face there, and its row in the
  tree. Another click on the same one takes the solid it belongs to, then the
  parts that hold the solid. A click beside the model selects nothing. This
  needs WebGL 2.
- What the mouse is over in the view lights up, so a click takes no guessing; in a
  very large model once the mouse rests.
- A right click in the view, or a finger held on it, offers **Hide**, **Show only
  this** and **Show all** for the solid there, or for the selected part that holds
  it.

### Changed

- A part placed many times is kept and drawn from one copy, so large assemblies
  open faster and in less memory. Its contents carry the same numbers in the
  tree wherever it is placed. This needs WebGL 2.
- A file of 4 MB or more opens in about a quarter less time: its faces are filled on
  two processor cores. Not on phones and tablets, which are short of memory.
- A large model turns, zooms and follows the sidebar's edge smoothly: while the
  view moves it is drawn in a coarser form, off by a pixel or two, and as it is
  once the view rests. The coarse form is made aside from the page, so the view
  turns smoothly from the moment a file opens. What other parts hide is left out
  once the view rests, so the next move starts at once. Before each picture only
  what changed since the last is worked out and sent to the graphics card. This
  needs WebGL 2.
- The downloaded file holds the licences of three.js and meshoptimizer, which are
  built in.
- Selecting a large assembly, or passing over its rows in the tree, no longer
  slows the view: what is selected takes the coarser form too while things move.
- Selecting a face, or a dimension or tolerance on one, colours the face as
  well as its edges. Selected edges behind a face show through it, darker.

### Fixed

- The view is drawn only when something in it changes. A large model left alone no
  longer keeps the graphics processor busy.
- An edge whose curve is next to nothing beside the way between its ends is drawn
  as the line it is, not as a dashed red one.
- Curves and surfaces of a degree up to 60 are read; the limit was 25.
- The view menu scrolls on a small screen instead of being cut off.
- A damaged or hostile file can no longer use up the browser's memory. A model
  too large to show opens in part, and the view and the warnings say so.
- A file that is no STEP file, or holds an endless word, no longer hangs Safari: the
  messages that quote it are cut.
- A file opened while another was still downloading (`?file=`) is no longer
  replaced by it.

## [0.1.6] - 2026-11-26

### Changed

- Built on step-io 0.4. Tolerance magnitudes and dimension values that NIST's
  AP242 files write as complex measures now show, with most of the warnings
  those files used to raise gone; a composite or datum feature lists and
  highlights the faces of its components; and colours an AP203 file puts on
  PMI wireframes are listed.

## [0.1.5] - 2026-10-22

### Added

- A view menu under a settings button in the view's corner replaces the
  **Y↑** button: the up axis, perspective or orthographic projection (the
  choice is remembered), **Fit to view**, and the version with a link to the
  repository. On touch screens its controls are finger-sized.

### Changed

- A new dark look: grey edges, amber PMI and wireframes, and vertices only
  when selected.
- A file opens framed to the points it draws, so the model fills the view.
- The tree opens at the model's top level, shows each row's kind as an icon,
  and gives every section the same heading.
- Clicking a tree row selects it, and clicking it again clears the selection;
  only its arrow opens or closes it.
- While something is highlighted, the rest of the model fades.
- Report counts group their digits (13,394), and the detail pane no longer
  repeats a kind its label already shows.
- An assembly that places the same part many times opens faster.
- The downloaded file works offline and is smaller: three.js is built in,
  so nothing is fetched from a CDN.

### Fixed

- Large curves, such as a part's outer rim, are no longer slightly faceted.
- Lines are no longer half as thick on high-density (Retina) screens.

## [0.1.4] - 2026-10-21

### Added

- Show surface bodies (`SHELL_BASED_SURFACE_MODEL`) and wireframes
  (`GEOMETRIC_SET`, `GEOMETRIC_CURVE_SET`). Geometry that no part holds is
  listed under **Unplaced geometry** (was **Unplaced solids**).
- The report lists the parser's warnings, and each normalization note names
  its entity.
- An edge shows its own line style, falling back to its curve's.

### Changed

- Bump `step-io` to 0.3.0.
- Large files open faster, use much less memory and turn smoothly: the file
  is read piece by piece in a background thread, and edges and vertices are
  drawn as a few shared objects. The page no longer freezes while a file
  opens, and opening another file cancels the read in progress.
- Faces on degenerate tori and offset surfaces, and hyperbola and parabola
  curves, show their own kind instead of `Other`.
- Text written with Part 21 escapes (`\X2\…\X0\` and the like) shows the
  characters they stand for.
- A face shows its `orientation` instead of `same sense`.
- The header shows the schema only as precisely as the file gives it, such
  as `AP214` instead of `AP214 ed? (?)`.
- The report shows each warning once.
- The build uses `wasm-pack build --target no-modules` (was `--target web`).

### Fixed

- Curves no longer cut corners: a polyline or B-spline could skip a stretch
  between two samples.
- Edges and faces built on a parabola now show, and edges on parabolas and
  hyperbolas follow the curve instead of a dashed straight line.
- Components of SolidWorks assemblies, and of others that order placements
  the same way, are placed correctly.
- A part defined by a `PRODUCT_DEFINITION_WITH_ASSOCIATED_DOCUMENTS` no
  longer shows twice in the tree.
- A file with broken B-spline values, or a circle trimmed by a huge angle,
  opens instead of crashing or hanging.
- A read that fails, even by a crash in the reader, shows its error instead
  of nothing.
- A UTF-8 file with one broken character no longer has all its text read as
  ISO 8859-1.

## [0.1.3] - 2026-10-06

### Added

- Switch the view's up axis between Y and Z from the **Y↑** button in the
  view's corner, or open with `?up=z`; nacre-playground opens its parts Z-up.

## [0.1.2] - 2026-10-05

### Added

- Open a STEP file handed over by
  [nacre-playground](https://github.com/elgar328/nacre-playground): its
  **Open in step-loupe** button shows the part here without a download.

### Changed

- Bump `step-io` to 0.2.5.

## [0.1.1] - 2026-07-09

### Added

- Read solids with internal voids (`BREP_WITH_VOIDS`): a void solid now appears
  in the tree with its outer shell, and each internal cavity is shown as a
  `Void` group of its faces (requires step-io 0.2.3).

### Changed

- Bump `step-io` to 0.2.3.

## [0.1.0] - 2026-07-07

### Added

- Single-file, in-browser STEP (ISO 10303) viewer built on
  [step-io](https://github.com/elgar328/step-io): b-rep geometry, the assembly tree,
  PMI (features, dimensions, tolerances, datums), and a provenance report,
  rendered with three.js.
- Load a model via the `?file=<url>` query parameter, the **Open STEP file**
  button, or drag-and-drop; responsive layout for narrow (mobile) screens.

[Unreleased]: https://github.com/elgar328/step-loupe/compare/v0.1.6...HEAD
[0.1.6]: https://github.com/elgar328/step-loupe/compare/v0.1.5...v0.1.6
[0.1.5]: https://github.com/elgar328/step-loupe/compare/v0.1.4...v0.1.5
[0.1.4]: https://github.com/elgar328/step-loupe/compare/v0.1.3...v0.1.4
[0.1.3]: https://github.com/elgar328/step-loupe/compare/v0.1.2...v0.1.3
[0.1.2]: https://github.com/elgar328/step-loupe/compare/v0.1.1...v0.1.2
[0.1.1]: https://github.com/elgar328/step-loupe/compare/v0.1.0...v0.1.1
[0.1.0]: https://github.com/elgar328/step-loupe/releases/tag/v0.1.0
