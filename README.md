# step-loupe

**A STEP (ISO 10303) viewer in a single HTML file.**

Open it [on the web](https://elgar328.github.io/step-loupe/), or download
`step-loupe.html` from the [latest release](https://github.com/elgar328/step-loupe/releases/latest)
and open it wherever you keep it, even offline. Then drop a STEP file onto
the page. Nothing to install, no server to run, and your files never leave
your device.

step-loupe shows the geometry, the assembly tree, PMI (dimensions, tolerances,
datums) and product data, plus a report of what reading the file kept,
repaired or dropped, and of the faces that could not be filled.

Built on [step-io](https://github.com/elgar328/step-io).

[![step-loupe showing NIST CTC 05 on desktop and mobile](https://github.com/elgar328/step-loupe/releases/download/assets/screenshot.webp)](https://elgar328.github.io/step-loupe/?file=nist-ctc05.step)

## Usage

Try it on a sample file (NIST CTC 05, public domain):
**<https://elgar328.github.io/step-loupe/?file=nist-ctc05.step>**

- **Open a file:** drop it onto the page, or use the **Open STEP file** button.
- **Open from a URL:** add `?file=<url>` to the address (the file's host must
  allow CORS).
- **Select:** click a vertex, an edge or a face in the view, or any row of the
  tree. Click the same spot again for its solid, then for the parts that hold it;
  click beside the model for nothing. What the mouse is over lights up first.
- **Hide and show:** the eye at the right of a row in the tree hides that part,
  or shows it again. A right click on the row (on a touch screen, a long press)
  shows it alone, or everything. A right click or a long press on a part in the
  view does the same, and hides it too.
- **View menu:** the settings button at the view's top right picks the axis
  that is up, either way round (or add `&up=z`, `&up=-y` and so on to a `?file=`
  address), switches to an orthographic view, sets
  how transparent the faces are, from solid to lines alone, or fits the model back
  into the view. Solid faces take the colours the file gives them; see-through
  ones are grey. A face shows its edges only where its boundary or surface is faulty or
  far too large, or its surface is an offset of a rare kind; the report lists
  these with the reason, and a click there selects one.

## Build

Requires Rust with [wasm-pack](https://rustwasm.github.io/wasm-pack/) and
Python 3.11 or later.

```sh
wasm-pack build --target no-modules --release
python3 scripts/build_single.py   # → step-loupe.html
```

The result is a single `step-loupe.html` with the reader and the libraries built
in, so it works offline.

## Analytics

The web version uses [Umami](https://umami.is), cookieless analytics that
leaves out the `?file=` address, so the files you open are never recorded.
The downloaded `step-loupe.html` carries no analytics.

## License

Licensed under either of [MIT](LICENSE-MIT) or [Apache-2.0](LICENSE-APACHE)
at your option.

`step-loupe.html` includes [three.js](https://threejs.org) and
[meshoptimizer](https://github.com/zeux/meshoptimizer) (both MIT), whose files
are in [`vendor/`](vendor). Their licences are in a comment at its top.
