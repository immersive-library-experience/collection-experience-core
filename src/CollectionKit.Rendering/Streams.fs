module CollectionKit.Explorer.Streams

open System
open CollectionKit.Core

/// The theme lines as streams through time (concept 3c of the shop-window notes). Every line
/// lives in RUNS - stretches where it has content; each run is a band with a rank, laid
/// inside-out around the middle of the wall: the highest-ranked run in the centre, the next
/// above it, the next below. Where a run ends the band ends; the line may come back later at
/// another height. A band swells where an album of its line sits, so every cover has room.
///
/// The model gives every item a TARGET position - x from the baked time axis, y the middle of
/// its run - and the band edges for the glow behind them. The relaxation (Relax.fs) puts the
/// items on springs to those targets, so a crowded run spreads its covers by itself.
type Order =
    /// the heaviest run (most albums at its peak) in the middle
    | DominantFirst
    /// the longest run in the middle: the lines that last, like a river, with the others bulging
    /// above and below
    | LongestFirst

type Settings =
    { /// years of smoothing for the weight of a line
      SigmaYears: float
      /// below this weight a line has no content here: its band stops
      Threshold: float
      /// the swelling around an album, in years
      SwellYears: float
      Order: Order
      /// the river's height at its widest, in world units
      RiverHeight: float32
      /// world y of the river's middle
      Centre: float32
      /// a cover's height in world units: the least a band is wide where an album sits
      CoverWorld: float32
      /// a headline card's width and height in world units, for the rows along the top
      CardWorld: float32 * float32
      /// samples per year of the grid
      PerYear: int
      /// world units of empty space between two bands
      Gap: float32
      /// a run takes the centre from the run holding it when its rank is this many times higher
      Takeover: float
      /// lines switched off (theme.json "hidden"): no band, their items count for nothing
      Hidden: Set<string> }

type Run =
    { Line: string
      /// first and last sample of the run
      K0: int
      K1: int
      Peak: float
      /// what the run is ranked on (peak or length), higher = more central
      Rank: float }

type Model =
    { Lines: string[]
      /// sample grid: year and world x per sample
      Years: float[]
      XOfSample: float32[]
      Runs: Run[]
      /// per run, per sample: (top, bottom) in world y, or NaN outside the run
      Edges: (float32 * float32)[][]
      /// per item: world position to aim for
      Targets: float32[][]
      /// per item: its run, or -1
      RunOf: int[] }

let private yearOf (item: CollectionItem) =
    if item.Date.HasValue then Some(float item.Date.Value.Year + float (item.Date.Value.Month - 1) / 12.0) else None

let private lineOf (item: CollectionItem) =
    match item.Fields.TryGetValue "themalijn" with
    | true, l when l <> "" -> Some l
    | _ -> None

let private isCard (item: CollectionItem) = item.Kind = "news" || item.Kind = "movement"

/// year → world x, read off the baked positions: the median x of the dated albums per year,
/// interpolated between years and extended with the mean slope beyond them. So the streams
/// follow the same (warped) axis as the items.
let axisOf (items: Collections.Generic.IReadOnlyList<CollectionItem>) (positions: float32[][]) : (float -> float32) =
    let perYear = Collections.Generic.Dictionary<int, ResizeArray<float32>>()

    for i in 0 .. min items.Count positions.Length - 1 do
        if not (isCard items[i]) && items[i].Date.HasValue then
            let y = items[i].Date.Value.Year

            match perYear.TryGetValue y with
            | true, xs -> xs.Add(positions[i][0])
            | _ -> perYear[y] <- ResizeArray [ positions[i][0] ]

    let knots =
        perYear
        |> Seq.map (fun (KeyValue(y, xs)) ->
            let sorted = xs |> Seq.sort |> Array.ofSeq
            float y + 0.5, sorted[sorted.Length / 2])
        |> Seq.sortBy fst
        |> Array.ofSeq

    if knots.Length = 0 then (fun _ -> 0f)
    elif knots.Length = 1 then (fun year -> snd (knots[0]) + float32 (year - fst (knots[0])) * 50f)
    else
        let slope = (snd (knots[knots.Length - 1]) - snd (knots[0])) / float32 (fst (knots[knots.Length - 1]) - fst (knots[0]))

        fun year ->
            if year <= fst (knots[0]) then snd (knots[0]) + float32 (year - fst (knots[0])) * slope
            elif year >= fst (knots[knots.Length - 1]) then snd (knots[knots.Length - 1]) + float32 (year - fst (knots[knots.Length - 1])) * slope
            else
                let mutable k = 0
                while fst (knots[k + 1]) < year do k <- k + 1
                let (y0, x0) = knots[k]
                let (y1, x1) = knots[k + 1]
                x0 + (x1 - x0) * float32 ((year - y0) / (y1 - y0))

let build (settings: Settings) (items: Collections.Generic.IReadOnlyList<CollectionItem>) (baked: float32[][]) : Model =
    // a hidden line reads as no line at all
    let lineOf (item: CollectionItem) =
        match lineOf item with
        | Some l when settings.Hidden.Contains l -> None
        | other -> other
    let n = min items.Count baked.Length
    let dated = [| for i in 0 .. n - 1 do match yearOf items[i] with Some y -> yield i, y | None -> () |]
    let axis = axisOf items baked

    let lines =
        dated
        |> Array.choose (fun (i, _) -> if items[i].Kind <> "news" then lineOf items[i] else None)
        |> Array.countBy id
        |> Array.sortByDescending snd
        |> Array.map fst

    if dated.Length = 0 || lines.Length = 0 then
        { Lines = lines; Years = [||]; XOfSample = [||]; Runs = [||]; Edges = [||]; Targets = baked |> Array.map Array.copy; RunOf = Array.create n -1 }
    else
        let y0 = (dated |> Array.map snd |> Array.min) - 6.0
        let y1 = (dated |> Array.map snd |> Array.max) + 6.0
        let per = float settings.PerYear
        let years = [| for k in 0 .. int ((y1 - y0) * per) -> y0 + float k / per |]
        let sampleOf (year: float) = max 0 (min (years.Length - 1) (int (Math.Round((year - y0) * per))))
        let xOfSample = years |> Array.map axis

        // weight per line per sample (albums 1, movements 1.5, smoothed), and the swelling need
        let byLine = lines |> Array.map (fun l -> l, dated |> Array.filter (fun (i, _) -> items[i].Kind <> "news" && lineOf items[i] = Some l)) |> dict
        let s2 = 2.0 * settings.SigmaYears * settings.SigmaYears
        let w2 = 2.0 * settings.SwellYears * settings.SwellYears

        let weight =
            lines
            |> Array.map (fun l ->
                let pts = byLine[l] |> Array.map (fun (i, y) -> y, (if items[i].Kind = "movement" then 1.5 else 1.0))
                l, years |> Array.map (fun x -> pts |> Array.sumBy (fun (y, w) -> w * exp (-((x - y) ** 2.0) / s2))))
            |> dict

        let need =
            lines
            |> Array.map (fun l ->
                let ys = byLine[l] |> Array.filter (fun (i, _) -> items[i].Kind = "album") |> Array.map snd
                l, years |> Array.map (fun x -> if ys.Length = 0 then 0.0 else ys |> Array.map (fun y -> exp (-((x - y) ** 2.0) / w2)) |> Array.max))
            |> dict

        let peakTotal = years |> Array.mapi (fun k _ -> lines |> Array.sumBy (fun l -> weight[l][k])) |> Array.max
        let scale = float settings.RiverHeight / max 1e-6 peakTotal

        let thickness (l: string) (k: int) =
            let w = weight[l][k]
            if w < settings.Threshold then 0.0
            else max (w * scale) (max (need[l][k] * float settings.CoverWorld * 1.2) (float settings.RiverHeight * 0.01))

        // runs
        let runs = ResizeArray<Run>()

        for l in lines do
            let mutable k = 0

            while k < years.Length do
                if weight[l][k] < settings.Threshold then k <- k + 1
                else
                    let mutable j = k
                    while j < years.Length && weight[l][j] >= settings.Threshold do j <- j + 1

                    if j - k >= settings.PerYear then
                        let peak = weight[l][k .. j - 1] |> Array.max
                        runs.Add { Line = l; K0 = k; K1 = j - 1; Peak = peak; Rank = (match settings.Order with DominantFirst -> peak | LongestFirst -> float (j - k)) }

                    k <- j

        let runs = runs.ToArray()
        let edges = runs |> Array.map (fun _ -> Array.create years.Length (nanf, nanf))

        // The stacking, decided over the WHOLE timeline first, so that a busy decade cannot
        // reshuffle the rest:
        //  - every line has a fixed side (above or below the centre), alternating in order of
        //    its weight over all years, and a fixed place on that side (heavier = nearer the
        //    centre). A band that is absent simply leaves its slot; the others close the gap.
        //  - the centre is swept forward: the active run with the highest rank holds it, and
        //    hands it over only to a run whose rank is `Takeover` times higher, or when it ends.
        //    A line that holds the centre leaves its side for that stretch.
        // So bands never cross, except where the main stream really changes hands.
        let lineWeight = lines |> Array.map (fun l -> l, Array.sum weight[l]) |> dict
        let bySize = lines |> Array.sortByDescending (fun l -> lineWeight[l])
        let side = bySize |> Array.mapi (fun i l -> l, (if i % 2 = 0 then 1 else -1)) |> dict
        let place = bySize |> Array.mapi (fun i l -> l, i) |> dict

        let thick r k =
            let run = runs[r]
            let taper = min 1.0 (min (float (k - run.K0 + 1) / per) (float (run.K1 - k + 1) / per))
            max 0.0 (thickness run.Line k * taper)

        let gap = float settings.Gap
        let mutable centre = -1

        for k in 0 .. years.Length - 1 do
            let active = [| for r in 0 .. runs.Length - 1 do if runs[r].K0 <= k && k <= runs[r].K1 then r |]

            if active.Length > 0 then
                let best = active |> Array.maxBy (fun r -> runs[r].Rank)
                if centre < 0 || runs[centre].K1 < k then centre <- best
                elif runs[best].Rank > runs[centre].Rank * settings.Takeover then centre <- best
                let t0 = thick centre k
                edges[centre][k] <- (float32 (float settings.Centre - t0 / 2.0), float32 (float settings.Centre + t0 / 2.0))
                let others = active |> Array.filter (fun r -> r <> centre) |> Array.sortBy (fun r -> place[runs[r].Line])
                let mutable up = float settings.Centre - t0 / 2.0

                for r in others |> Array.filter (fun r -> side[runs[r].Line] > 0) do
                    let t = thick r k
                    up <- up - gap
                    edges[r][k] <- (float32 (up - t), float32 up)
                    up <- up - t

                let mutable down = float settings.Centre + t0 / 2.0

                for r in others |> Array.filter (fun r -> side[runs[r].Line] < 0) do
                    let t = thick r k
                    down <- down + gap
                    edges[r][k] <- (float32 down, float32 (down + t))
                    down <- down + t
            elif centre >= 0 && runs[centre].K1 < k then
                centre <- -1

        let runOf (l: string) (k: int) = runs |> Array.tryFindIndex (fun r -> r.Line = l && r.K0 <= k && k <= r.K1) |> Option.defaultValue -1

        // targets: albums and movements in the middle of their run; news along the top in rows
        let targets = baked |> Array.map Array.copy
        let runOfItem = Array.create n -1
        let cardW, cardH = settings.CardWorld
        // the headlines take their rows in order of importance (Density), so the ones that show
        // at the home zoom get the clean rows; five rows, the rest pile up and the relaxation sorts them
        let rows = Array.init 5 (fun _ -> ResizeArray<float32>())
        let top = float32 settings.Centre - settings.RiverHeight / 2f

        let ordered = dated |> Array.sortBy (fun (i, y) -> (if items[i].Kind = "news" then -Density.newsWeight items[i] else -10.0), y)

        for i, year in ordered do
            let k = sampleOf year
            let x = baked[i][0]

            if items[i].Kind = "news" then
                let row = rows |> Array.tryFindIndex (fun row -> row |> Seq.forall (fun sx -> abs (x - sx) >= cardW * 1.05f))
                let row = defaultArg row (rows.Length - 1)
                rows[row].Add x
                targets[i] <- [| x; top - cardH * 0.45f - float32 row * cardH * 1.2f |]
            else
                match lineOf items[i] with
                | Some l ->
                    let r = runOf l k

                    if r >= 0 && not (Single.IsNaN(fst (edges[r][k]))) then
                        let t, b = edges[r][k]
                        runOfItem[i] <- r
                        // a touch of spread inside the band, stable per item, so a crowded run
                        // does not start with every cover on one line
                        let hash = items[i].Id |> Seq.fold (fun h c -> (h * 31 + int c) &&& 0x7fffffff) 17
                        let f = 0.5f + (float32 (hash % 1000) / 1000f - 0.5f) * 0.5f
                        targets[i] <- [| x; t + (b - t) * f |]
                | None -> ()

        { Lines = lines; Years = years; XOfSample = xOfSample; Runs = runs; Edges = edges; Targets = targets; RunOf = runOfItem }
