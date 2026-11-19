module CollectionKit.Explorer.Scene

open System
open System.IO
open System.Threading
open System.Threading.Tasks
open CollectionKit.Core
open CollectionKit.Journey
open SkiaSharp

/// Everything the renderer needs, precomputed from a bundle. Thumbs is a mutable array that a
/// background loader fills in (reference assignment is atomic — the paint loop just sees covers
/// appear); everything else is immutable after load.
type Scene =
    { Bundle: CollectionBundle
      Thumbs: SKBitmap option array
      Aspects: float32 array
      /// Per item: indices of items linked to/from it (both directions), e.g. an album's news items.
      LinkedIndices: int list array
      mutable ThumbsLoaded: int
      /// Memoised base item size per layout — the median-NN computation is O(sample·n) and gets
      /// asked for on every frame AND every mouse-move hit-test; layouts are immutable, so once.
      BaseSizeCache: System.Collections.Generic.Dictionary<string, float32>
      /// Facet groups for the browse panel: (field label, top values with counts). Facet clicks
      /// become search queries, so filtering reuses the search machinery unchanged.
      Facets: (string * (string * int) list) list
      /// Curated opening set (bundle's curated.json; every index when the bundle has none) —
      /// what the Cloud stage shows before any interaction.
      Curated: int[]
      /// Memoised neighbourhoods: item index → (most related indices best first, their
      /// dissimilarity to the item — 0 for the best match, growing with rank).
      RelatedCache: System.Collections.Generic.Dictionary<int, int[] * float32[]>
      /// Memoised local layouts for the network stage, keyed by (layout, focus item).
      NetworkLayoutCache: System.Collections.Generic.Dictionary<string * int, float32[][]>
      /// Fullscreen bitmaps (thumbs are ≤180px). Concurrent: the hi-res loader replaces
      /// entries from a background thread while the paint loop reads them.
      FullImages: System.Collections.Concurrent.ConcurrentDictionary<int, SKBitmap>
      /// Items whose FullImages entry is the full-resolution rendition (0 = downloading,
      /// 1 = ready) — see ensureHiRes.
      HiRes: System.Collections.Concurrent.ConcurrentDictionary<int, byte>
      /// Items whose media rendition is being decoded for the wall on a background thread
      /// (see sharpImageFor).
      Decoding: System.Collections.Concurrent.ConcurrentDictionary<int, byte>
      /// Hosts hook this to repaint when a sharper image lands from a background thread.
      mutable OnImageReady: unit -> unit
      /// Headless rendering decodes on the calling thread so a saved frame is complete.
      mutable SyncImages: bool
      /// Thread chips in a fixed order (profile renderer "threadChips"); empty = the most
      /// frequent threads, as the bundle has them.
      mutable ThreadChips: string list
      /// Per item: an explicit size in layout units from the bundle (fields "w"/"h"; 0 = not
      /// given). Baked layouts such as Tijdbeeld hang each item at its own size and scale 1:1
      /// with the camera; items without one follow the spacing-derived base size.
      Sizes: (float32 * float32) array
      /// Item size multiplier from the profile (renderer "itemScale") — below 1 adds breathing
      /// room between covers so cards stay readable in dense layouts.
      mutable ItemScale: float32
      /// Opening period for time-pinned layouts (renderer "openingPeriod": "1957-1974"): the
      /// wall opens zoomed into an interesting era instead of showing the whole century.
      mutable OpeningPeriod: (int * int) option
      /// Opening zoom for baked layouts (renderer "openingZoom"): a hanging designed in layout
      /// units wants to open at a known scale (1.0 = one layout unit per pixel), not at a fit
      /// that shrinks with the width of the period
      mutable OpeningZoom: float32 option
      /// 3D layouts, projected once: layout name → (projected 2D positions, far-to-near draw
      /// order, per-item perspective scale). 2D layouts are not in here.
      ProjectedCache: System.Collections.Generic.Dictionary<string, float32[][] * int[] * float32[]>
      /// The live-relaxed positions per 2D layout (Relax.fs), when the host runs the relaxation;
      /// `positions` prefers these over the baked layout. Absent = the bake as is.
      Relaxed: System.Collections.Generic.Dictionary<string, float32[][]> }

/// Thumbnails are downscaled once at load so per-frame drawing stays cheap; 180 px covers a
/// zoomed-in wall view comfortably.
let private thumbHeight = 180

let load (bundle: CollectionBundle) : Scene =
    let n = bundle.Items.Count
    let linked = Array.create n []

    let indexById =
        bundle.Items
        |> Seq.mapi (fun i item -> item.Id, i)
        |> dict

    for i in 0 .. n - 1 do
        for link in bundle.Items[i].Links do
            match indexById.TryGetValue link.TargetId with
            | true, target ->
                linked[i] <- target :: linked[i]
                linked[target] <- i :: linked[target]
            | _ -> ()

    // Items without explicit links fall back to the bundle's kNN neighbours ("more like this",
    // the Rijksmuseum case: neighbors.json exists but items carry no curated links)
    match bundle.Neighbors with
    | null -> ()
    | neighbors ->
        for i in 0 .. n - 1 do
            if linked[i].IsEmpty && i < neighbors.Length then
                linked[i] <- neighbors[i] |> Seq.truncate 6 |> List.ofSeq |> List.rev

    // Facets from the conventional field names (works for every profile that fills them);
    // a field only becomes a facet group when it has meaningful diversity. An editorial division
    // (themalijn: ten lines, all of them shown) replaces the raw genre list, whose top eight out
    // of dozens of subgenres says little.
    let hasThemeLines = bundle.Items |> Seq.exists (fun item -> item.Fields.ContainsKey "themalijn")
    let facets =
        [ "soort"; "collectie"; "maker"; "themalijn"; "genre" ]
        |> List.filter (fun field -> not (field = "genre" && hasThemeLines))
        |> List.choose (fun field ->
            let values =
                bundle.Items
                |> Seq.choose (fun item ->
                    match item.Fields.TryGetValue field with
                    | true, value when value <> "" -> Some value
                    | _ -> None)
                |> Seq.countBy id
                |> Seq.sortByDescending snd
                |> Seq.truncate (if field = "themalijn" then 12 else 8)
                |> List.ofSeq
            if values.Length >= 2 then Some(field, values) else None)

    { Bundle = bundle
      Thumbs = Array.create n None
      Aspects = Array.create n 0.7f // typical cover ratio until the real image arrives
      LinkedIndices = linked |> Array.map (List.distinct >> List.rev)
      ThumbsLoaded = 0
      BaseSizeCache = System.Collections.Generic.Dictionary()
      Facets = facets
      Sizes =
        bundle.Items
        |> Seq.map (fun item ->
            let dim key =
                match item.Fields.TryGetValue key with
                | true, v ->
                    match Single.TryParse(v, Globalization.NumberStyles.Float, Globalization.CultureInfo.InvariantCulture) with
                    | true, f -> f
                    | _ -> 0f
                | _ -> 0f
            dim "w", dim "h")
        |> Array.ofSeq
      Curated = (match bundle.Curated with null -> [| 0 .. n - 1 |] | curated -> curated)
      RelatedCache = System.Collections.Generic.Dictionary()
      NetworkLayoutCache = System.Collections.Generic.Dictionary()
      FullImages = System.Collections.Concurrent.ConcurrentDictionary()
      HiRes = System.Collections.Concurrent.ConcurrentDictionary()
      Decoding = System.Collections.Concurrent.ConcurrentDictionary()
      OnImageReady = ignore
      SyncImages = false
      ThreadChips = []
      ItemScale = 1f
      OpeningPeriod = None
      OpeningZoom = None
      ProjectedCache = System.Collections.Generic.Dictionary()
      Relaxed = System.Collections.Generic.Dictionary() }

/// Loads and downscales all item images. Synchronous — run it on a background thread for the
/// interactive app, or directly in --screenshot mode where the frame must be complete.
let loadThumbnails (scene: Scene) =
    let items = scene.Bundle.Items
    // Above ~2000 items decoded bitmaps dominate memory (180 px ≈ 95 KB each ≈ 1 GB at 10k),
    // so large collections drop to 100 px thumbs (~30 KB each)
    let thumbHeight = if items.Count > 2000 then 100 else thumbHeight
    for i in 0 .. items.Count - 1 do
        let path = scene.Bundle.ResolveMediaPath items[i]
        if path <> "" && File.Exists path then
            try
                use decoded = SKBitmap.Decode path
                if not (isNull decoded) then
                    let width = max 1 (int (float32 thumbHeight * float32 decoded.Width / float32 decoded.Height))
                    let resized = decoded.Resize(SKImageInfo(width, thumbHeight), SKFilterQuality.Medium)
                    if not (isNull resized) then
                        scene.Aspects[i] <- float32 resized.Width / float32 resized.Height
                        scene.Thumbs[i] <- Some resized
                        Interlocked.Increment &scene.ThumbsLoaded |> ignore
            with _ ->
                () // unreadable image keeps its placeholder — never fail the viewer over one file

/// Time-pinned layouts (x = date): selection must NOT rearrange these — the timeline IS the
/// story. Convention: the layout name contains "timeline".
let timePinned (layoutName: string) = layoutName.Contains "timeline"

/// 3D layouts (≥3 columns) get a one-time static perspective projection: x/y scale toward the
/// centre with depth, items draw far-to-near and shrink/dim with distance. (Free-orbit 3D is
/// the TouchDesigner renderer's domain; this gives the Skia host the depth READING of 3D.)
let private projected (scene: Scene) (layoutName: string) (layout: float32[][]) =
    match scene.ProjectedCache.TryGetValue layoutName with
    | true, cached -> cached
    | _ ->
        let n = layout.Length
        let mutable zMin = Single.MaxValue
        let mutable zMax = Single.MinValue
        for row in layout do
            zMin <- min zMin row[2]
            zMax <- max zMax row[2]
        let zMid = (zMin + zMax) / 2f
        let zSpan = max 1e-3f (zMax - zMin)
        let mutable cx = 0f
        let mutable cy = 0f
        for row in layout do
            cx <- cx + row[0] / float32 n
            cy <- cy + row[1] / float32 n
        let focal = 1.6f
        let scales = layout |> Array.map (fun row -> focal / (focal + (row[2] - zMid) / zSpan))
        let positions2d =
            Array.init n (fun i ->
                [| cx + (layout[i][0] - cx) * scales[i]
                   cy + (layout[i][1] - cy) * scales[i] |])
        let order = Array.init n id |> Array.sortBy (fun i -> scales[i]) // far first
        let entry = positions2d, order, scales
        scene.ProjectedCache[layoutName] <- entry
        entry

/// Active layout positions, always 2D: 3D layouts come back perspective-projected. An empty
/// layout name yields an empty layout (a bundle that doesn't exist yet — sync still seeding).
let positions (scene: Scene) (layoutName: string) : float32[][] =
    if layoutName = "" then Array.empty
    else
        match scene.Bundle.Layouts.TryGetValue layoutName with
        | true, layout when layout.Length > 0 && layout[0].Length >= 3 ->
            let positions2d, _, _ = projected scene layoutName layout
            positions2d
        | true, layout ->
            match scene.Relaxed.TryGetValue layoutName with
            | true, relaxed when relaxed.Length = layout.Length -> relaxed
            | _ -> layout
        | _ ->
            let available = String.Join(", ", scene.Bundle.Layouts.Keys)
            failwith $"Layout '{layoutName}' not found in bundle. Available: {available}"

/// Cached 2D draw order per bundle: covers first, the text cards (news, movement) after them, so
/// a card is never buried under a cover — it is the smaller thing, and it is the one with words.
let private cardsLastCache = System.Collections.Generic.Dictionary<CollectionBundle, int[]>(HashIdentity.Reference)

let private cardsLast (scene: Scene) =
    lock cardsLastCache (fun () ->
        match cardsLastCache.TryGetValue scene.Bundle with
        | true, order when order.Length = scene.Bundle.Items.Count -> order
        | _ ->
            let items = scene.Bundle.Items
            let isCard i = items[i].Kind = "news" || items[i].Kind = "movement"
            let order = Array.append [| for i in 0 .. items.Count - 1 do if not (isCard i) then i |] [| for i in 0 .. items.Count - 1 do if isCard i then i |]
            cardsLastCache[scene.Bundle] <- order
            order)

/// Far-to-near draw order for 3D layouts; for 2D the bundle order with the text cards on top.
/// The hit test walks the same order backwards, so what is drawn on top is what a tap hits.
let drawOrderFor (scene: Scene) (layoutName: string) : int[] =
    match scene.Bundle.Layouts.TryGetValue layoutName with
    | true, layout when layout.Length > 0 && layout[0].Length >= 3 ->
        let _, order, _ = projected scene layoutName layout
        order
    | true, layout when layout.Length = scene.Bundle.Items.Count -> cardsLast scene
    | true, layout -> Array.init layout.Length id
    | _ -> Array.empty

/// Per-item perspective size scale for 3D layouts; empty = no depth scaling.
let depthScaleFor (scene: Scene) (layoutName: string) : float32[] =
    match scene.Bundle.Layouts.TryGetValue layoutName with
    | true, layout when layout.Length > 0 && layout[0].Length >= 3 ->
        let _, _, scales = projected scene layoutName layout
        scales
    | _ -> Array.empty

/// World-space bounds of a layout (min x, min y, max x, max y) for camera fitting.
let bounds (layout: float32[][]) =
    if layout.Length = 0 then (0f, 0f, 1f, 1f)
    else
        let mutable minX, minY = Single.MaxValue, Single.MaxValue
        let mutable maxX, maxY = Single.MinValue, Single.MinValue
        for row in layout do
            minX <- min minX row[0]
            maxX <- max maxX row[0]
            minY <- min minY row[1]
            maxY <- max maxY row[1]
        (minX, minY, maxX, maxY)

/// Base item height in world units: derived from the layout's typical nearest-neighbour spacing
/// so covers are readable but don't blanket each other, whatever scale the layout provider used.
let baseItemSize (layout: float32[][]) =
    let n = layout.Length
    if n < 2 then 1f
    else
        // median nearest-neighbour distance on a sample (O(sample²) is fine at these sizes)
        let sample = [| 0 .. max 1 (n / 200) .. n - 1 |]
        let nearest =
            sample
            |> Array.map (fun i ->
                let mutable best = Single.MaxValue
                for j in 0 .. n - 1 do
                    if j <> i then
                        let dx = layout[i][0] - layout[j][0]
                        let dy = layout[i][1] - layout[j][1]
                        let d = sqrt (dx * dx + dy * dy)
                        if d < best then best <- d
                best)
            |> Array.sort
        // Floor at a fraction of the layout diagonal: layouts with (near-)coincident points must
        // not collapse the item size to subpixels
        let minX, minY, maxX, maxY = bounds layout
        let diagonal = sqrt ((maxX - minX) * (maxX - minX) + (maxY - minY) * (maxY - minY))
        max (1.05f * nearest[nearest.Length / 2]) (0.03f * diagonal)


/// Cached per-layout item size — use this from render/hit-test paths, not baseItemSize directly.
/// ItemScale (profile renderer "itemScale") shrinks items relative to their spacing for
/// breathing room in dense layouts.
let baseItemSizeFor (scene: Scene) (layoutName: string) =
    match scene.BaseSizeCache.TryGetValue layoutName with
    | true, size -> size * scene.ItemScale
    | _ ->
        // from the bake, never from the relaxed positions: the size must not chase the spacing
        let baked =
            match scene.Bundle.Layouts.TryGetValue layoutName with
            | true, layout when layout.Length > 0 && layout[0].Length = 2 -> layout
            | _ -> positions scene layoutName
        let size = baseItemSize baked
        scene.BaseSizeCache[layoutName] <- size
        size * scene.ItemScale

/// How many works a cloud shows at once — the curated opening set and a work's neighbourhood
/// are both capped here. A wall with hundreds of legible covers reads as wealth; thousands
/// read as noise (and the original installation made the same trade).
let cloudSize = 300

/// Candidate pool for "most related to `item`". With a baked kNN graph (topK ≥ 16, the
/// kNN-only bake path) the 2-hop neighbourhood IS the work's region at any collection size —
/// ~4k candidates instead of scoring 843k. Small bundles and old topK-6 bakes score everything.
let private candidatesFor (scene: Scene) (item: int) : int[] =
    let n = scene.Bundle.Items.Count
    let everything () = [| 0 .. n - 1 |] |> Array.filter (fun j -> j <> item)
    match scene.Bundle.Neighbors with
    | null -> everything ()
    | neighbors when item >= neighbors.Length || neighbors[item].Length < 16 -> everything ()
    | neighbors ->
        let pool = System.Collections.Generic.HashSet<int>()
        let addRow (row: int[]) =
            for j in row do
                if j <> item then pool.Add j |> ignore
        addRow neighbors[item]
        for j in neighbors[item] do
            if j < neighbors.Length then addRow neighbors[j]
        // Widen with a third hop when 2 hops can't fill a cloud (sparse graph corners)
        if pool.Count < cloudSize * 2 then
            for j in pool |> Array.ofSeq do
                if j < neighbors.Length then addRow neighbors[j]
        pool |> Array.ofSeq

/// Blended similarity of the candidates to `item`: e5 cosine (what the work depicts) plus small
/// curatorial bonuses — same maker, same object type, period proximity, same collection.
/// The bonuses break ties between semantically similar works; they never overrule the
/// embedding (a still life won't outrank a related portrait just for sharing a maker).
/// Returned scores align with `candidates`.
let private blendedSimilarities (scene: Scene) (item: int) (candidates: int[]) : float32[] =
    let items = scene.Bundle.Items
    let a = items[item]
    let field key (it: CollectionKit.Core.CollectionItem) =
        match it.Fields.TryGetValue key with
        | true, value -> value
        | _ -> ""
    let makerKnown =
        let m = a.Creator.ToLowerInvariant()
        m <> "" && m <> "anoniem" && m <> "onbekend" && m <> "unknown"
    let soortA = field "soort" a
    let collectieA = field "collectie" a
    let yearA = if a.Date.HasValue then a.Date.Value.Year else 0

    let scores = Array.zeroCreate candidates.Length
    match scene.Bundle.Vectors with
    | null -> ()
    | vectors ->
        // Dot product = cosine similarity on the L2-normalised embedding vectors
        let v = vectors[item]
        for c in 0 .. candidates.Length - 1 do
            let w = vectors[candidates[c]]
            let mutable dot = 0f
            for k in 0 .. v.Length - 1 do
                dot <- dot + v[k] * w[k]
            scores[c] <- dot
    for c in 0 .. candidates.Length - 1 do
        let b = items[candidates[c]]
        let mutable bonus = 0f
        if makerKnown && b.Creator = a.Creator then bonus <- bonus + 0.08f
        if soortA <> "" && field "soort" b = soortA then bonus <- bonus + 0.04f
        if collectieA <> "" && field "collectie" b = collectieA then bonus <- bonus + 0.02f
        if yearA > 0 && b.Date.HasValue then
            bonus <- bonus + 0.04f * max 0f (1f - float32 (abs (b.Date.Value.Year - yearA)) / 100f)
        scores[c] <- scores[c] + bonus
    scores

/// The most related items to a work, best first, with each one's dissimilarity (0 = as close
/// as the best match, growing with rank — the network layout maps this to ring radius).
let relatedWithDistances (scene: Scene) (item: int) : int[] * float32[] =
    match scene.RelatedCache.TryGetValue item with
    | true, cached -> cached
    | _ ->
        let entry =
            match scene.Bundle.Vectors with
            | null ->
                let linked = scene.LinkedIndices[item] |> Array.ofList
                linked, Array.init linked.Length float32 // rank as stand-in distance
            | _ ->
                let candidates = candidatesFor scene item
                let scores = blendedSimilarities scene item candidates
                let order =
                    Array.init candidates.Length id
                    |> Array.sortByDescending (fun c -> scores[c])
                    |> Array.truncate (cloudSize - 1)
                let indices = order |> Array.map (fun c -> candidates[c])
                let best = if order.Length = 0 then 0f else scores[order[0]]
                indices, (order |> Array.map (fun c -> max 0f (best - scores[c])))
        scene.RelatedCache[item] <- entry
        entry

/// The most related items to a work, best first (vector similarity; explicit links as fallback).
let relatedOf (scene: Scene) (item: int) : int[] =
    fst (relatedWithDistances scene item)

/// Which items a cloud stage draws: the search hits, a work's neighbourhood, or the curated
/// opening set. None = draw everything. On a time-pinned layout a selection does NOT narrow
/// the view — the timeline stays whole, the side panel carries the selection.
let private visibleBase (scene: Scene) (layoutName: string) (stage: Stage) (searchResults: int list)
    : System.Collections.Generic.HashSet<int> option =
    if not searchResults.IsEmpty then
        Some(System.Collections.Generic.HashSet(searchResults |> List.truncate cloudSize))
    else
        match stage with
        | Cloud(Some item) when not (timePinned layoutName) ->
            let set = System.Collections.Generic.HashSet(relatedOf scene item)
            set.Add item |> ignore
            Some set
        | _ ->
            if scene.Curated.Length < scene.Bundle.Items.Count
            then Some(System.Collections.Generic.HashSet scene.Curated)
            else None

/// The stream model of a time-pinned layout (Streams.fs), rebuilt when the theme's stream
/// settings or the sizes change. Off = None.
let private streamCache = System.Collections.Generic.Dictionary<string, obj * Streams.Model>()

let streamModelFor (scene: Scene) (layoutName: string) : Streams.Model option =
    if Theme.streams < 0.5 || not (timePinned layoutName) then None
    else
        match scene.Bundle.Layouts.TryGetValue layoutName with
        | true, baked when baked.Length > 0 && baked[0].Length = 2 && baked.Length = scene.Bundle.Items.Count ->
            let minX, minY, maxX, maxY = bounds baked
            let cover = baseItemSizeFor scene layoutName * Theme.albumScale
            let key = box (scene.Bundle, Theme.streamOrder, Theme.streamSigmaYears, Theme.streamThreshold, Theme.streamFill, cover, Theme.newsScale, Theme.streamGap, Theme.streamTakeover, Theme.hiddenKey ())

            lock streamCache (fun () ->
                match streamCache.TryGetValue layoutName with
                | true, (k, model) when k.Equals key -> Some model
                | _ ->
                    let settings: Streams.Settings =
                        { SigmaYears = Theme.streamSigmaYears
                          Threshold = Theme.streamThreshold
                          SwellYears = 0.9
                          Order = (if Theme.streamOrder >= 0.5 then Streams.LongestFirst else Streams.DominantFirst)
                          RiverHeight = (maxY - minY) * float32 Theme.streamFill
                          Centre = (minY + maxY) / 2f
                          CoverWorld = cover
                          CardWorld = (cover * Theme.newsScale * 1.7f, cover * Theme.newsScale)
                          PerYear = 4
                          Gap = cover * float32 Theme.streamGap
                          Takeover = Theme.streamTakeover
                          Hidden = Theme.hiddenOf "themalijn" }

                    let model = Streams.build settings scene.Bundle.Items baked
                    streamCache[layoutName] <- (key, model)
                    Some model)
        | _ -> None

/// What the items aim for: the stream targets when the streams are on, else the bake. The
/// relaxation springs to this; without relaxation it is what is drawn.
let targetsFor (scene: Scene) (layoutName: string) : float32[][] =
    match streamModelFor scene layoutName with
    | Some model -> model.Targets
    | None ->
        match scene.Bundle.Layouts.TryGetValue layoutName with
        | true, layout -> layout
        | _ -> Array.empty

/// Where every newspaper card stands among the cards (Density.quantiles), once per bundle
let private densityCache = System.Collections.Generic.Dictionary<CollectionBundle, float[] * float[]>(HashIdentity.Reference)

/// the news ranks and the album ranks of a bundle, computed once
let private quantilesOf (scene: Scene) =
    lock densityCache (fun () ->
        match densityCache.TryGetValue scene.Bundle with
        | true, q -> q
        | _ ->
            let q = Density.quantiles scene.Bundle.Items, Density.albumQuantiles scene.Bundle.Items
            densityCache[scene.Bundle] <- q
            q)

let newsQuantiles (scene: Scene) : float[] = fst (quantilesOf scene)
let albumQuantiles (scene: Scene) : float[] = snd (quantilesOf scene)

/// … thinned by zoom: of the newspaper cards only the share that theme.json allows at this zoom
/// (`zoomRatio` = camera zoom over home zoom), ranked by how much they matter. A search shows its
/// hits whatever they are, and the focus work is never thinned away.
let visibleFor (scene: Scene) (layoutName: string) (stage: Stage) (searchResults: int list) (zoomRatio: float)
    : System.Collections.Generic.HashSet<int> option =
    let broad = visibleBase scene layoutName stage searchResults
    let share = Density.shareAt Theme.newsShareHome Theme.newsShareZoomed Theme.newsZoomForAll zoomRatio
    // someone near reads more: a share of what the thinning hides comes back
    let share = share + (1.0 - share) * max 0.0 (min 1.0 Density.detailBoost)

    // nothing to thin: every card at this zoom, every album, the events and the era markers on,
    // no line switched off
    let hiddenAny = not Theme.hidden.IsEmpty
    let thinning = share < 1.0 || Theme.albumShare < 1.0 || Theme.newsEvents < 0.5 || Theme.movementShow < 0.5 || hiddenAny
    if not thinning || not searchResults.IsEmpty then broad
    else
        let newsQ, albumQ = quantilesOf scene
        let items = scene.Bundle.Items
        let focus = match stage with Cloud(Some f) -> f | _ -> -1
        // an item of a line (or any field value) that is switched off in theme.json
        let hiddenItem i =
            hiddenAny
            && Theme.hidden |> Map.exists (fun field values -> match items[i].Fields.TryGetValue field with | true, v -> values.Contains v | _ -> false)
        let keep i =
            i = focus
            || (not (hiddenItem i) && Density.shownWith items newsQ albumQ share Theme.albumShare (Theme.newsEvents >= 0.5) (Theme.movementShow >= 0.5) i)

        match broad with
        | Some set ->
            set.RemoveWhere(fun i -> not (keep i)) |> ignore
            Some set
        | None -> Some(System.Collections.Generic.HashSet(seq { for i in 0 .. scene.Bundle.Items.Count - 1 do if keep i then i }))

/// Local layout for the network stage: the focus work keeps its global position; its kin are
/// placed around it with RADIUS = blended dissimilarity (the best matches hug the centre) and
/// DIRECTION preserved from the global map (porcelain stays on the porcelain side). This is
/// what makes the link lines honest — "closest kin" really are closest.
let networkPositionsFor (scene: Scene) (layoutName: string) (item: int) : float32[][] =
    let key = (layoutName, item)
    match scene.NetworkLayoutCache.TryGetValue key with
    | true, cached -> cached
    | _ ->
        let globalPositions = positions scene layoutName
        let related, _ = relatedWithDistances scene item
        let baseSize = baseItemSizeFor scene layoutName
        let cx, cy = globalPositions[item][0], globalPositions[item][1]
        let result = Array.copy globalPositions // only the neighbourhood rows are replaced
        result[item] <- [| cx; cy |] // fresh row — the subset Sammon animation mutates it in place
        let count = float32 (max 1 related.Length)
        related
        |> Array.iteri (fun rank j ->
            let gdx = globalPositions[j][0] - cx
            let gdy = globalPositions[j][1] - cy
            let angle =
                (if abs gdx + abs gdy < 1e-6f
                 then float32 rank * 2.399963f // golden angle for globally coincident works
                 else atan2 gdy gdx)
                + 0.11f * float32 (rank % 9 - 4) // fan out same-direction works a little
            // √rank radius = uniform density over the disc (raw dissimilarities bunch near the
            // max and would pile everything onto one outer ring); ordering stays honest —
            // every step outward is a step less similar. The inner offset is just over one
            // item size: the best matches sit right next to the focus work, no empty moat
            let radius = baseSize * (1.35f + 11.5f * sqrt (float32 (rank + 1) / count))
            result[j] <- [| cx + radius * cos angle; cy + radius * sin angle |])
        scene.NetworkLayoutCache[key] <- result
        result

/// Positions for a stage: the network stage gets its local similarity layout — EXCEPT on
/// time-pinned layouts, where the timeline is the story and selection never rearranges it.
let positionsFor (scene: Scene) (layoutName: string) (stage: Stage) : float32[][] =
    match stage with
    | Cloud(Some item) when not (timePinned layoutName) -> networkPositionsFor scene layoutName item
    | _ ->
        // relaxed positions first; else the stream targets when the streams are on; else the bake
        match scene.Relaxed.TryGetValue layoutName with
        | true, relaxed when relaxed.Length = scene.Bundle.Items.Count -> relaxed
        | _ ->
            match streamModelFor scene layoutName with
            | Some model -> model.Targets
            | None -> positions scene layoutName

/// A lane wall (Tijdbeeld) keeps a band at the top for the thread chips, under the search box, and a
/// line at the bottom for the status text — in logical pixels. The opening camera hangs the wall
/// between them; the renderer fades what passes under the band when the visitor pans or zooms.
let laneChromeTop = 88f
let laneChromeBottom = 26f

/// Thread chips: the entity threads of a lane wall (field "draden", comma separated), most
/// frequent first. Memoised per bundle — the wall never changes underneath a running viewer.
let private threadCache = Collections.Generic.Dictionary<CollectionKit.Core.CollectionBundle, (string * int) list>(HashIdentity.Reference)

let threadsOf (scene: Scene) =
    match threadCache.TryGetValue scene.Bundle with
    | true, cached -> cached
    | _ ->
        let all =
            scene.Bundle.Items
            |> Seq.collect (fun item ->
                match item.Fields.TryGetValue "draden" with
                | true, threads -> threads.Split(", ", StringSplitOptions.RemoveEmptyEntries)
                | _ -> [||])
            |> Seq.countBy id
            |> List.ofSeq
        let counts =
            if not scene.ThreadChips.IsEmpty then
                // The profile's order (the same row the HTML preview shows), threads that exist
                scene.ThreadChips |> List.choose (fun name -> all |> List.tryFind (fun (n, _) -> String.Equals(n, name, StringComparison.OrdinalIgnoreCase)))
            else
                all
                |> List.filter (fun (_, n) -> n >= 3)
                |> List.sortByDescending snd
                |> List.truncate 10
        threadCache[scene.Bundle] <- counts
        counts

/// The chips hang right-aligned in rows, 22 px high and 28 px from row to row; a chip that no longer fits
/// the width starts the next row. Per chip its row and its width, and the number of rows. The renderer
/// draws by this and the opening camera hangs the wall under it, so the two always agree.
let private chipFaces = Collections.Generic.Dictionary<string, SKTypeface>() // looked up once per family; never disposed
let chipRows (names: string list) (viewportW: float32) =
    // measured in the face the chips are drawn in (the theme's sans), or a long name runs out of its chip
    let family = CollectionKit.Explorer.Theme.sansFamily
    let face =
        match chipFaces.TryGetValue family with
        | true, known -> known
        | _ ->
            let found = SKTypeface.FromFamilyName(family, SKFontStyle.Normal)
            chipFaces[family] <- found
            found
    use paint = new SKPaint(TextSize = 11f, Typeface = face)
    let room = viewportW - 24f
    let placed, _, lastRow =
        names
        |> List.fold (fun (acc, used, row) (name: string) ->
            let w = paint.MeasureText(name.ToUpperInvariant()) + 22f
            if used > 0f && used + 6f + w > room then (row + 1, w) :: acc, w, row + 1
            else (row, w) :: acc, (if used > 0f then used + 6f + w else w), row) ([], 0f, 0)
    List.rev placed, lastRow + 1

/// The height of the band for that many rows of chips.
let laneChromeTopFor (rows: int) = laneChromeTop + 28f * float32 (max 0 (rows - 1))

/// Camera for a cloud stage. The curated opening view starts immersed — zoomed past the fit,
/// inside the wealth of the collection instead of looking at it from a distance. A network view
/// fits the neighbourhood with the tapped work in the middle.
let cameraFor (scene: Scene) (layoutName: string) (viewportW: float32) (viewportH: float32) (stage: Stage) : Camera =
    let pos = positionsFor scene layoutName stage
    match stage with
    | Cloud(Some item) when not (timePinned layoutName) ->
        // Fit the neighbourhood's bounds, then step in a little — the visitor should sit
        // INSIDE the neighbourhood, not see its edge. On the (symmetric) sunflower opening
        // this keeps the tapped work centred; after the subset animation it keeps the
        // settled cloud framed.
        let subset = Array.append [| item |] (relatedOf scene item)
        Camera.fit viewportW viewportH (bounds (subset |> Array.map (fun i -> pos[i])))
        |> Camera.immerse viewportW viewportH 1.3f
    | _ ->
        // A profile's openingZoom overrides the fit's scale, keeping its centre
        let atOpeningZoom (cam: Camera) =
            match scene.OpeningZoom with
            | Some z when z > 0f ->
                let cx, cy = Camera.screenToWorld cam (viewportW / 2f, viewportH / 2f)
                { Zoom = z; OffsetX = viewportW / 2f - cx * z; OffsetY = viewportH / 2f - cy * z }
            | _ -> cam
        // Time-pinned layouts open zoomed into an interesting era (profile "openingPeriod",
        // e.g. the sixties): the visitor lands mid-story, panning reveals the rest. A hung item
        // may have slid away from its year (baked museum hanging): frame the period on the
        // items' true-year x (field "x_jaar") where the bundle gives it
        let trueX (i: int) =
            match scene.Bundle.Items[i].Fields.TryGetValue "x_jaar" with
            | true, v ->
                match Single.TryParse(v, Globalization.NumberStyles.Float, Globalization.CultureInfo.InvariantCulture) with
                | true, x -> [| x; pos[i][1] |]
                | _ -> pos[i]
            | _ -> pos[i]
        let inPeriod =
            match scene.OpeningPeriod with
            | Some (fromYear, toYear) when timePinned layoutName && pos.Length > 0 ->
                Seq.init scene.Bundle.Items.Count id
                |> Seq.filter (fun i ->
                    scene.Bundle.Items[i].Date.HasValue
                    && scene.Bundle.Items[i].Date.Value.Year >= fromYear
                    && scene.Bundle.Items[i].Date.Value.Year <= toYear)
                |> Seq.map trueX
                |> Array.ofSeq
            | _ -> [||]
        let opening =
            if inPeriod.Length >= 3 then
                Camera.fit viewportW viewportH (bounds inPeriod)
                |> Camera.immerse viewportW viewportH 1.15f
            else
                // Opening view: well past the fit — immersed in the wealth, no edges in sight
                Camera.fit viewportW viewportH (bounds pos)
                |> Camera.immerse viewportW viewportH 1.9f
        // Wide screens: the period fit leaves the lanes small between empty bands above and
        // below. Raise the zoom until the wall's own height fills about 80% of the view, as
        // long as the whole opening period still fits across; the centre stays put.
        let raiseToHeight (cam: Camera) =
            if inPeriod.Length < 3 then cam
            else
                let ys = pos |> Array.map (fun p -> p[1])
                let yMin, yMax = Array.min ys, Array.max ys
                let extentY = yMax - yMin + 60f // lane centres plus half an item at either end
                let xs = inPeriod |> Array.map (fun p -> p[0])
                let periodW = Array.max xs - Array.min xs + 200f
                let zoomH = viewportH * 0.8f / max 1f extentY
                if zoomH > cam.Zoom && periodW * zoomH <= viewportW then
                    let cx, _ = Camera.screenToWorld cam (viewportW / 2f, viewportH / 2f)
                    let cy = (yMin + yMax) / 2f // the wall's own middle, top band to bottom lane
                    { Zoom = zoomH; OffsetX = viewportW / 2f - cx * zoomH; OffsetY = viewportH / 2f - cy * zoomH }
                else cam
        // A lane wall opens clear of the chip band: when its top row would hang under the band,
        // the wall steps back (at most a quarter, so the hanging stays readable: that covers a
        // 1080-high screen and the 1600x1000 window) and sits between the band and the bottom
        // line. When that is not enough (a small window) the camera stays as it is; the band
        // fades what passes under it.
        let clearChrome (cam: Camera) =
            let items = scene.Bundle.Items
            if items.Count = 0 || pos.Length <> items.Count || not (items[0].Fields.ContainsKey "laag") then cam
            else
                let mutable top = Single.MaxValue
                let mutable bottom = Single.MinValue
                for i in 0 .. items.Count - 1 do
                    let _, ownH = scene.Sizes[i]
                    if ownH > 0f && items[i].Kind <> "period" then
                        top <- min top (pos[i][1] - ownH / 2f)
                        bottom <- max bottom (pos[i][1] + ownH / 2f)
                let labelPx = 24f // the line of text under the lowest lane
                // the band is higher when the chips need a second row at this width
                let chromeTop = laneChromeTopFor (snd (chipRows (threadsOf scene |> List.map fst) viewportW))
                let room = viewportH - chromeTop - laneChromeBottom - labelPx
                if top >= bottom || cam.Zoom * top + cam.OffsetY >= chromeTop then cam
                else
                    let zoom = min cam.Zoom (room / (bottom - top))
                    if zoom < cam.Zoom * 0.75f then cam
                    else
                        let cx, _ = Camera.screenToWorld cam (viewportW / 2f, viewportH / 2f)
                        let slack = max 0f (room - zoom * (bottom - top)) // a wall smaller than the room hangs in its middle
                        { Zoom = zoom; OffsetX = viewportW / 2f - cx * zoom; OffsetY = chromeTop + slack / 2f - zoom * top }
        opening |> atOpeningZoom |> raiseToHeight |> clearChrome

/// Where full-resolution downloads live, alongside the bundle's (typically 400px) media cache.
let private hiResPathFor (scene: Scene) (item: int) =
    Path.Combine(scene.Bundle.Directory, "media-hires", scene.Bundle.Items[item].MediaFile)

/// The printed page behind a newspaper article as the bundle carries it for the background
/// (media-backdrop/, about 400 px wide: below the resolution at which running text can be read).
/// Decoded once per file and kept, a few at a time.
let private backdrops = System.Collections.Concurrent.ConcurrentDictionary<string, SKBitmap>()
let backdropFor (scene: Scene) (item: int) : SKBitmap option =
    let file = scene.Bundle.Items[item].MediaFile
    if file = "" then None
    else
        let path = Path.Combine(scene.Bundle.Directory, "media-backdrop", file)
        match backdrops.TryGetValue path with
        | true, bitmap -> Some bitmap
        | _ when File.Exists path ->
            let decoded = SKBitmap.Decode path
            if isNull decoded then None
            else
                if backdrops.Count >= 8 then
                    for entry in backdrops do entry.Value.Dispose()
                    backdrops.Clear()
                backdrops[path] <- decoded
                Some decoded
        | _ -> None

/// true once the item's media-hires rendition (for a newspaper article: its zones only) is loaded
let hasHiRes (scene: Scene) (item: int) = scene.HiRes.ContainsKey item

/// Decodes the best rendition on disk: the hi-res download when cached, else the bundle's
/// media file. Runs on whichever thread asks — insertion into the caches is the caller's job.
let private decodeBest (scene: Scene) (item: int) : (SKBitmap * bool) option =
    let mediaPath = scene.Bundle.ResolveMediaPath scene.Bundle.Items[item]
    let hiResPath = hiResPathFor scene item
    let path, isHiRes =
        if mediaPath <> "" && File.Exists hiResPath then hiResPath, true
        elif mediaPath <> "" && File.Exists mediaPath then mediaPath, false
        else "", false
    if path = "" then None
    else
        let decoded = SKBitmap.Decode path
        if isNull decoded then None else Some(decoded, isHiRes)

/// The full-image cache is generational: past `budget` entries everything goes (UI thread
/// only — the paint loop is the one holder of these bitmaps, and it is done with them between
/// frames; background decoders only ever ADD entries).
let private trimFullImages (scene: Scene) (budget: int) =
    if scene.FullImages.Count >= budget then
        for entry in scene.FullImages do entry.Value.Dispose()
        scene.FullImages.Clear()
        scene.HiRes.Clear() // those entries are gone from FullImages now

/// Best already-available bitmap for the fullscreen stages, decoded on demand: the hi-res
/// download when it's cached on disk, else the bundle's media rendition (thumbs are ≤180 px).
/// The cache is tiny and generational — fullscreen shows one work at a time.
let fullImageFor (scene: Scene) (item: int) : SKBitmap option =
    match scene.FullImages.TryGetValue item with
    | true, bitmap -> Some bitmap
    | _ ->
        match decodeBest scene item with
        | None -> None
        | Some(decoded, isHiRes) ->
            trimFullImages scene 8
            scene.FullImages[item] <- decoded
            if isHiRes then scene.HiRes[item] <- 1uy
            Some decoded

let private hiResHttp = lazy (
    let http = new System.Net.Http.HttpClient(Timeout = TimeSpan.FromSeconds 60.0)
    http.DefaultRequestHeaders.UserAgent.ParseAdd "CollectionKit-explorer/1.0 (collection disclosure prototype)"
    http)

/// Progressive fullscreen images: the paint loop shows whatever fullImageFor has (thumb →
/// 400px) IMMEDIATELY; this fetches the full-resolution rendition once in the background —
/// items carry their IIIF URL in field "beeld", whose width segment we rewrite — caches it in
/// media-hires/ and swaps it into FullImages. Returns true when a sharper image just landed
/// (hosts repaint); false when nothing better is available or a fetch is already running.
let ensureHiRes (scene: Scene) (item: int) : Task<bool> =
    let info = scene.Bundle.Items[item]
    let url =
        match info.Fields.TryGetValue "beeld" with
        | true, iiif -> iiif.Replace("/full/400,/", "/full/1600,/")
        | _ -> ""
    if info.MediaFile = "" || url = "" || scene.HiRes.ContainsKey item
       || not (scene.HiRes.TryAdd(item, 0uy)) then
        Task.FromResult false
    else
        Task.Run(fun () ->
            try
                let hiResPath = hiResPathFor scene item
                if not (File.Exists hiResPath) then
                    Directory.CreateDirectory(Path.GetDirectoryName hiResPath) |> ignore
                    let bytes = hiResHttp.Value.GetByteArrayAsync(url).GetAwaiter().GetResult()
                    File.WriteAllBytes(hiResPath, bytes)
                let decoded = SKBitmap.Decode hiResPath
                if isNull decoded then
                    scene.HiRes.TryRemove item |> ignore
                    false
                else
                    // Replace, don't dispose: the paint loop may still hold the old bitmap for
                    // the current frame — the generational clear reclaims it on the UI thread
                    scene.FullImages[item] <- decoded
                    scene.HiRes[item] <- 1uy
                    true
            with _ ->
                scene.HiRes.TryRemove item |> ignore // transient network failure — retry later
                false)

/// The best image for an item drawn `screenHeight` px tall on the wall, without ever stalling
/// the paint loop: the 180 px thumb while that suffices; above it the bundle's media rendition
/// (decoded on a background thread, the thumb meanwhile); and once the item outgrows that too,
/// the full-resolution rendition — fetched by ensureHiRes into media-hires/ when the bundle
/// names one (field "beeld"). OnImageReady fires whenever something sharper has landed. The
/// wall's cache budget is wider than the fullscreen one: a zoomed-in lane shows a dozen works.
let sharpImageFor (scene: Scene) (item: int) (screenHeight: float32) : SKBitmap option =
    let thumb = scene.Thumbs[item]
    let thumbHeight = match thumb with Some t -> float32 t.Height | None -> 0f
    if screenHeight <= thumbHeight * 1.25f then thumb
    else
        match scene.FullImages.TryGetValue item with
        | true, bitmap ->
            if screenHeight > float32 bitmap.Height * 1.1f && not (scene.HiRes.ContainsKey item) then
                (ensureHiRes scene item).ContinueWith(fun (fetch: Task<bool>) ->
                    if fetch.Status = TaskStatus.RanToCompletion && fetch.Result then scene.OnImageReady ())
                |> ignore
            Some bitmap
        | _ ->
            if scene.SyncImages then
                match fullImageFor scene item with
                | Some full -> Some full
                | None -> thumb
            else
                trimFullImages scene 16
                if scene.Decoding.TryAdd(item, 0uy) then
                    Task.Run(fun () ->
                        try
                            try
                                match decodeBest scene item with
                                | Some(decoded, isHiRes) ->
                                    scene.FullImages[item] <- decoded
                                    if isHiRes then scene.HiRes[item] <- 1uy
                                    scene.OnImageReady ()
                                | None -> ()
                            with _ -> ()
                        finally
                            scene.Decoding.TryRemove item |> ignore)
                    |> ignore
                thumb
