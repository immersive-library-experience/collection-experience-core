# The collection bundle format (schema 1.1)

A bundle is a **directory of JSON files + media**, the interchange artifact between the
processing plane (which writes it) and every renderer/runtime (which read it). Bundles are
immutable derived artifacts: fix data at the source or importer, then rebuild.

```
bundle/
  manifest.json      { schemaVersion, name, description, source, dataLicense, itemCount, itemsHash, created }
  items.json         CollectionItem[]  ← array order is the CANONICAL item order
  vectors.bin        [int32 count][int32 dim][count × dim float32]   optional; row i belongs to items[i]
  vectors-image.bin  same layout; optional IMAGE vector per item (see "The image layer")
  vectors-image.json { model, dim, count, logitScale, logitBias, textMaxLength, itemsHash, missingImages }
  vectors-image-bias.bin  [int32 count][count float32]  optional; the hub correction per item
  layouts/
    <name>.json      float[][]         one row per item; 2 or 3 columns (x,y[,z])
  neighbors.json     int[][]           optional; top-k similar item indices per item, best first; a row can be
                                       shorter or empty (MusicNews: not the own movement; albums and movements of
                                       the same or a related genre, source/verwante-genres.json; news not beyond a
                                       distance)
  curated.json       string[]          optional; item IDS, most iconic first (indices in memory)
  media/             images referenced by items[i].mediaFile (relative names)
  td/items.tsv       flat export for TouchDesigner (see below)
```

**Everything is aligned arrays over the item order of items.json.** That single convention makes
the format equally trivial to consume from .NET, TouchDesigner (Table/JSON DATs) and JavaScript,
and makes misalignment detectable: `CollectionBundle.Validate()` refuses bundles whose row counts
disagree.

**Identity before position (schema 1.1, September 2026).** Equal row counts do not prove that two
files come from the same build (the TU Delft lesson: a rebuild that adds one item shifts every
index after it, and nothing counts differently). So:

- `manifest.itemsHash` is SHA-256 (first 32 hex) over the ordered item ids, joined with `\n`.
  `Save` sets it, `Load`/`Validate` recompute it and refuse an items.json that does not match.
- `curated.json` holds item **ids**, not indices; `Load` translates them and refuses an id that is
  not in items.json. A 1.0 file of indices still loads.
- `td/items.tsv` repeats the hash in a `bundle` column on every row, so the TD side can tell that
  its table belongs to the manifest next to it.
- Item ids are permanent keys of the outside world (`album:mb:<MusicBrainz release-group>`,
  `krant:kb:<KB urn>`, an object number, a DOI), never positions or running numbers; see
  `docs/stabiele-ids.md`. `bg-tools check-bundle-ids <bundle>` (tools/BeeldEnGeluid.Tools) checks all of this.

## The image layer (October 2026)

`vectors.bin` says what an item's text says; `vectors-image.bin` says what its picture shows. The
rows are SigLIP 2 image embeddings (L2-normalised, a zero row for an item without an image), in the
same binary layout and the same item order. Two things use them:

- **Search by description** (search provider `siglip`): a query goes through the text tower of the
  same model and every item scores `sigmoid(logitScale × cosine + logitBias)`, SigLIP's probability
  that text and picture belong together. Both constants, the model name and the text padding
  (`textMaxLength`) are in `vectors-image.json`; a text vector from another model or variant is
  refused, because it would have the right length and mean nothing. From 0.2 up an item is a hit.
  A profile tunes this in `"search": { … }` (see "Tuning the search by description" below).
- **A layout by picture** (`beeld2d`): UMAP over these rows, so works lie next to works that look
  alike. An item without an image vector sits at its nearest text neighbour that has one.

Rules that differ from `vectors.bin`:

- `vectors-image.json` carries the `itemsHash` of the items the rows were lined up with. `Load`
  checks it and the row count and refuses a layer from another build.
- `Load` does **not** read the rows (hundreds of megabytes that only a search needs);
  `CollectionBundle.ReadImageVectors` reads them on request.
- `Save` writes the layer when the importer set it, keeps the one the bundle was loaded with as long
  as the items are the same, and removes it otherwise.

### Tuning the search by description

The model ranks well and calibrates badly: what belongs to a query sits near the top, but often
under any fixed probability, and some images are **hubs** that score against every text (a photo
with a caption, a page of print). Three profile settings, each off or at its default unless named:

| `"search"` key | What it does | Measured (October 2026) |
|---|---|---|
| `siglipMinScore` (default `0.2`) | the probability from which an item is a hit | lowering it to 0.05 on Tijdbeeld found the ships and let one hub photo into every query, also "an astronaut on the moon" |
| `siglipHubCorrection` (`"true"`) | subtracts `vectors-image-bias.bin` from the cosine: per image its median cosine against 30 unrelated texts, above the collection's median | Rijksmuseum, "een hond": 26 hits that are dogs instead of 78 with captions in between; "een bijbels tafereel": 11 instead of 100 pages of print. Price: a work that is itself a hub can drop out (Van Leeuwenhoek's portrait on Tijdbeeld) |
| `siglipMargin` (a cosine, e.g. `0.03`) | when the best item passes the threshold, everything within this cosine of it is a hit too | Tijdbeeld with the correction: "een schip op zee" 6 hits, all ships and sea, instead of 1; nothing for absent subjects. On the Rijksmuseum it floods (100 hits behind a weak best item), so it is off there |

`vectors-image-bias.bin` is `[int32 count][count × float32]`, one number per item, zero for an
ordinary image and for an item without one. The importer bakes it from `<store>.neutral.bin` (the
text vectors of a fixed list of unrelated texts, written by the vector script); it is read on
request, with the rows. Tijdbeeld runs with the correction and a margin of 0.03, the Rijksmuseum
with the correction only.

Where the rows come from: `ck-siglip image-vectors` (tools/CollectionKit.Siglip) fills a store in the profile's source
folder (`source/embeddings-siglip.ids/.bin/.json`, the format of the e5 store, keyed by item id and
the hash of the image file), embedding only what is new or changed. The importer lines the store up
with `items.json` at every bake (`CollectionKit.Processing.ImageLayer`; the Rijksmuseum importer with
the layout, the Tijdbeeld importer without), so a sync round that adds items cannot shift the rows. The query
side is `ck-siglip text-server`. Both run the two towers of SigLIP 2 as ONNX graphs in .NET (ONNX
Runtime with DirectML on the video card, else on the CPU), without Python; `tools/siglip_export_onnx.py`
makes the graphs once from the Hugging Face model, in a Python environment with torch. The Python
versions (`tools/siglip_image_vectors.py`, `tools/siglip_text_server.py`, with torch and transformers)
stay for now (see `docs/handover-ai-beeldvectoren-2026-10.md`).

## td/items.tsv

One row per item in items.json order, tab-separated, header row first, UTF-8:

`index, id, kind, title, creator, year, genre, media, <layout>_x, <layout>_y` (per layout, layouts
in alphabetical order), `bundle`. `media` is relative to the bundle directory; decimals always use
a point (invariant culture), three decimals. Tabs and newlines inside values are replaced by
spaces. Readers address columns by name and ignore columns they do not know.

## CollectionItem

| Field | Notes |
|---|---|
| `id` | stable unique id (importers derive from source ids; must be unique — duplicates are rejected) |
| `title`, `subtitle`, `creator` | display-ready strings |
| `date` | ISO date or null; year-only sources use Jan 1 |
| `kind` | `"book"`, `"album"`, `"artwork"`, `"news"`, … — renderers may style per kind (e.g. news render as text cards) |
| `summary` | abstract / AI summary / snippet |
| `url` | canonical source page (catalogue, museum, Muziekweb…) |
| `mediaFile` | image file name inside `media/`; empty = placeholder |
| `fields` | free-form string map (publisher, genre, materials…) — search providers index these, all but the renderer's own `tijdas` and the press fields (below) |
| `links` | `[{ targetId, relation }]` typed relations inside the bundle, e.g. news → album `"context-of"` (Tijdbeeld); in the Fonos bundle news → album says its ground: `"about"`, `"about-artist"` or `"same-moment"` (source/koppelingen.json, `bg-tools koppelingen`), album → movement `"part-of"` |

### Renderer hints in `fields` (optional)

Baked layouts can tell a renderer how to hang each item; the Skia explorer honours these,
TouchDesigner gets them through the TSV like any other field:

| Field | Meaning |
|---|---|
| `w`, `h` | The item's own size in layout units (either or both). It then scales 1:1 with the positions, so a hanging designed with gaps keeps them at every zoom; items without one follow the spacing-derived base size |
| `x_jaar` | The x of the item's true year when the hanging slid it aside — the renderer draws a thread back to the axis and frames the opening period on true years. Without `tijdas` it is also what the time axis is read from (below) |
| `tijdas` | The time axis itself, on every item, when it runs in pieces: `X0\|from:px\|from:px…`, e.g. `120\|950:5\|1500:14` (Woord & beeld) — the x of the first piece's first year, then per piece the year it begins and its units per year. Written by `CollectionKit.Import.Tijdbeeld` for a theme with `AS`; a theme on one straight axis (Tijdbeeld) has none. For the renderer alone (`RendererHints` in CollectionKit.Core): never shown in an item's panel, and no search finds an item through it, since the same value on every item would make a year like "1500" find the whole wall |
| `laag` | Present on lane-based walls (Tijdbeeld): the renderer draws the time axis at y = 0 with decade ticks and puts the year labels there instead of at the screen bottom |
| `van`, `tot`, `x_van` | On `kind: "period"` items: the years and start x of a period band; without `tijdas` a band's `van` and `x_van` are a point of the time axis too |
| `beeld` | URL of a full-resolution rendition (Tijdbeeld: a Commons bucket thumbnail, up to 1920 px; Rijksmuseum: IIIF). The explorer streams it into `media-hires/` when the item is shown large — on the wall it draws the ≤180 px thumb, then the bundle's media file, then this |
| `portal`, `portal_label` | The item is a bridge to another wall: `portal` is a profile path relative to this bundle's profile, `portal_label` the button text. The explorer stacks walls and offers a way back |
| `thema`, `toon`, `toon_door`, `landelijk`, `agenda`, `agenda_data` | The press on a theme (Fonos, gothic): on news `thema`, `toon` "-2".."2" (absent = no tone), `toon_door` "model" or "hand", `landelijk` "ja"/"nee", `agenda` "ja" for a listing (a tip: no `toon`); on albums `thema` and `agenda_data` "jjjj-mm-dd;…"; on a stroming `thema` alone. The dwaal draws them as its band of the papers under the swarm: the centre's own pieces and agenda days bright over the theme's, a stroming of the theme the whole band. For the renderer alone, like `tijdas`: a panel that listed "toon: -1" would show a model's reading as a fact |

Kinds the explorer styles beyond images and the `news`/`movement` cards: `artwork` (framed, with a
museum label), `book` and `print` (title page with a thin border, or a designed vellum/cloth band
when no rights-free image exists), `event` (year in gold plus two lines of text at the axis),
`article` (a modern cover looking back — "1995 kijkt naar ± 1650"), `music` (a record sleeve),
`period` (a faint band from its label down to the axis).

### The time axis of a timeline layout

On a layout whose name contains `timeline` the explorer draws decade markers (tick, grid line, year label) and
reads the year under a visitor off one axis, x as a function of the year. It takes the first of these it finds:

1. The stream model's warped axis, when the theme turns the streams on (Fonos).
2. `tijdas`, from the first item that has it. X(year) = X0 plus, piece by piece, (min(year, next start) − start) × px
   for every piece the year has reached; before the first start the first piece runs on, after the last start the
   last one. That is X() of `demos/tijdbeeld/template.html` (without the page's screen scale) and of the importer,
   so a decade marker stands where the works of that year hang. Parsed strictly: whole years, numbers in invariant
   culture with a point (the importer writes `0.###`), starts rising, more than 0 units per year. A value that is
   not exactly that is ignored, with one line on stderr, and the explorer goes on to 3.
3. Read back from `x_jaar`, together with the bands' `van` and `x_van`, when EVERY dated item has `x_jaar` (one
   without it and the wall takes 4). The runs of years that lie on one line within one unit (`x_jaar` is written
   in whole units) are the pieces, and a piece bends where its line crosses the next one, also where nothing hangs.
   A piece shows its line by two years of its own (item years or band starts); with one or none nothing says where
   it begins, and the axis runs straight from year to year there. Years that all lie on one line are 4.
4. One straight line by least squares: for the markers through the items' `x_jaar` (their position where they
   have none), for the year under a visitor through their positions.

The markers run from the decade before the first dated item to the one after the last, on a wall with period
bands on to the ends of the bands. A label every 10 years where a decade is 64 px wide on screen, every 50 from
13 px, else every 100, decided per decade with the scale of its piece. Where two pieces meet, that rhythm can bring
two years close together (a bend at 1510: the thin piece labels 1500, the wide one 1510), so a year that would stand
within 48 px of the one before it is left out, with its grid line. That is decided along the whole axis, so a year
does not come and go as the wall pans. The stream wall's years are sized to their decade and keep the plain rhythm.

## Layout naming conventions

Names are free, but the demos use: `umap2d`/`umap3d` (embedding UMAP), `force2d` (force-directed),
`timeline` (x = date, y = similarity), `sammon2d` (Sammon mapping, proprietary provider),
`beeld2d` (UMAP over the image vectors).
A profile's `defaultLayout` must exist in the bundle.

## Provenance & licensing

`manifest.dataLicense` describes the DATA (not the software): open-access sources, demo
placeholders, rights-encumbered material. Renderers may surface it; curators must be able to
trust it. Demo bundles with fabricated content (e.g. the Beeld & Geluid news placeholders)
must say so here *and* per item (a `fields` entry), so fictional content can never be
mistaken for archival material.
