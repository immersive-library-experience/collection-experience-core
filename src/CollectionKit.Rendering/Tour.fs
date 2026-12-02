module CollectionKit.Explorer.Tour

open System
open CollectionKit.Core
open CollectionKit.Journey

/// The tour and the walk-up (docs/beeldengeluid-rondleiding.md).
///
/// Nobody in front of the wall: it shows one stream at a time. The stream lights up, the camera
/// comes close, a few of its covers are large and take turns, and the view glides along the
/// stream from its first year to its last (or back), then flies on to another stream. The rest is
/// quiet: the stream's other covers faint, the other streams dim, no news.
///
/// Someone detected: nothing disappears any more (the turns stop), the time walks with them (the
/// joystick), and the closer they come the more the wall fills in - the large covers come down,
/// the streams even out, the other albums come back and then the news, until at the glass the
/// wall is what it always was. What they saw stays: it keeps a little of its size and a thin
/// edge, nothing hides it, and the camera keeps it on the screen.
///
/// Presentation state, like the spotlight and the lift: the host drives it (`advance`, the
/// camera, `engagement`), the renderer asks (`alpha`, `grow`, `streamLight`, `front`). Off
/// (`enabled` false, or no streams on the wall) every answer is the neutral one.

// ── the switch and the engagement ─────────────────────────────────────────────────────────────
/// profile renderer "tour": "true", or --tour
let mutable enabled = false
/// on for this frame: enabled, and the wall shows streams (the host sets it every frame)
let mutable active = false
/// 0 = nobody there: the tour; 1 = engaged: the wall as it always is. The host eases it.
let mutable engagement = 1f

let private clamp01 (v: float32) = max 0f (min 1f v)

/// 0 below a, 1 above b, smooth in between
let smooth (a: float32) (b: float32) (v: float32) =
    let t = clamp01 ((v - a) / max 1e-4f (b - a))
    t * t * (3f - 2f * t)

let private ease (t: float) =
    let t = max 0.0 (min 1.0 t)
    t * t * (3.0 - 2.0 * t)

let private easeMore (t: float) =
    let t = max 0.0 (min 1.0 t)
    t * t * t * (t * (t * 6.0 - 15.0) + 10.0)

/// a stable number 0..1 for two ints: variety without chance (a test sees the same)
let private noise (a: int) (b: int) = float32 (((a * 7919 + b * 104729) &&& 0x7fffffff) % 1000) / 1000f

/// how engaged the wall is for a visitor at this proximity (0 far .. 1 at the glass): being
/// detected brings tourDetect, the glass (the hand-over) all of it
let engagementFor (proximity: float32) (handover: float32) =
    let d = float32 Theme.tourDetect
    d + (1f - d) * smooth 0.05f handover proximity

// ── the plan ──────────────────────────────────────────────────────────────────────────────────
type Phase =
    /// standing at the end of a stream (or before the first plan)
    | Rest
    /// on the way to the next stream
    | Fly
    /// along a stream, from one end to the other
    | Glide

/// the tour's own seconds: they only run while nobody is there, so what is large stays large
let mutable clock = 0.0
/// the run of the stream model the tour is in (-1 = none yet)
let mutable run = -1
/// how much that run is lit, 0..1: down while the flight leaves it, up as it reaches the next
let mutable runLight = 0f
let mutable phase = Rest
/// +1 = along the stream forward in time, -1 = back
let mutable direction = 1f
let mutable private phaseAt = 0.0
let mutable private phaseLength = 0.0
let mutable private glideFrom = 0f
let mutable private glideTo = 0f
let mutable private nextRun = -1
let mutable private flyFrom = Camera.initial
let mutable private flyTo = Camera.initial
/// coming back from a visit along the same stream: the view eases from where it was left
let mutable private settleFrom: Camera option = None
let mutable private settleAt = 0.0
/// false = the next step plans from the view as it is (the first time, and after a visit)
let mutable private planned = false
let mutable private picks = 0
let mutable private nextFeatureAt = 0.0
let private visitedLines = ResizeArray<string>()
let private shownThisRun = Collections.Generic.HashSet<int>()

// ── the large covers ──────────────────────────────────────────────────────────────────────────
type Feature = { Item: int; Born: float; mutable Life: float }

/// the covers that are large now (or growing, or shrinking back)
let featured = ResizeArray<Feature>()
let private fadeIn = 1.4
let private fadeOut = 1.6

/// 0..1: how far a large cover has grown, on the tour's clock
let weightOf (f: Feature) : float32 =
    let age = clock - f.Born
    if age <= 0.0 || age >= f.Life then 0f
    else float32 (min (ease (age / fadeIn)) (ease ((f.Life - age) / fadeOut)))

let featureWeight (i: int) =
    let mutable w = 0f
    for f in featured do
        if f.Item = i then w <- max w (weightOf f)
    w

// ── what the visitor saw ──────────────────────────────────────────────────────────────────────
/// item -> 1 while the visitor is there, fading to 0 over tourKeepSeconds once nobody is
let kept = Collections.Generic.Dictionary<int, float32>()
/// the order they were seen in: six at most stay marked, a seventh lets the oldest go
let private keptOrder = ResizeArray<int>()
let private keptMax = 6
let keep (i: int) =
    if i >= 0 then
        keptOrder.Remove i |> ignore
        keptOrder.Add i
        kept[i] <- 1f
        while keptOrder.Count > keptMax do
            kept.Remove keptOrder[0] |> ignore
            keptOrder.RemoveAt 0
let keptOf (i: int) = match kept.TryGetValue i with | true, k -> k | _ -> 0f

/// someone came: what is large now is what they saw
let keepFeatured () =
    for f in featured do
        if weightOf f > 0.15f then keep f.Item

/// nobody there: what they saw fades
let fadeKept (dt: float32) =
    if kept.Count > 0 then
        let step = if Theme.tourKeepSeconds <= 0.0 then 1f else dt / float32 Theme.tourKeepSeconds
        for i in List.ofSeq kept.Keys do
            let k = kept[i] - step
            if k <= 0f then
                kept.Remove i |> ignore
                keptOrder.Remove i |> ignore
            else kept[i] <- k

/// the visitor took over: the next step of the tour plans from the view they leave behind
let interrupt () = planned <- false

// ── per item, for the renderer ───────────────────────────────────────────────────────────────
let mutable private bound: obj = null
let mutable private kinds: string[] = [||]
let mutable private albumRank: float[] = [||]
let mutable private newsRank: float[] = [||]
let mutable private runOf: int[] = [||]

/// The bundle's kinds and ranks and the stream model's runs. Every frame from the host; it only
/// works when the model is a new one (a new bundle, or a theme save that rebuilt the streams):
/// the run numbers are new then, so the tour starts over.
let bind (items: Collections.Generic.IReadOnlyList<CollectionItem>) (albumQ: float[]) (newsQ: float[]) (model: Streams.Model) =
    if not (obj.ReferenceEquals(bound, model)) then
        bound <- model
        kinds <- [| for i in 0 .. items.Count - 1 -> items[i].Kind |]
        albumRank <- albumQ
        newsRank <- newsQ
        runOf <- model.RunOf
        run <- -1
        nextRun <- -1
        runLight <- 0f
        phase <- Rest
        planned <- false
        settleFrom <- None
        featured.Clear()
        kept.Clear()
        keptOrder.Clear()
        shownThisRun.Clear()

let private detect () = float32 Theme.tourDetect

/// 0..1, how much of item i shows. During the tour: the large covers, the rest of the stream
/// faint, nothing else. As the visitor comes closer the albums come back, the most important of
/// each decade first, and then the news. What the visitor saw always shows.
let alpha (i: int) : float32 =
    if not active || engagement >= 0.999f || i < 0 || i >= kinds.Length then 1f
    else
        let e = engagement
        let d = detect ()
        let reveal (ranks: float[]) (f: float32) =
            let rank = if i < ranks.Length then ranks[i] else 1.0
            let t = float32 (1.0 - rank) * 0.85f
            smooth t (t + 0.15f) f
        let runA = float32 Theme.tourRunAlpha * runLight
        let a =
            match kinds[i] with
            | "album" | "movement" ->
                let back = reveal albumRank (clamp01 ((e - d) / max 0.05f (0.85f - d)))
                if run >= 0 && i < runOf.Length && runOf[i] = run then runA + (1f - runA) * back else back
            | "news" -> reveal newsRank (clamp01 ((e - 0.55f) / 0.45f))
            | _ -> 1f
        let w = featureWeight i
        let a = if w > 0f then max a (runA + (1f - runA) * w) else a
        let k = keptOf i
        if k > 0f then max a (min 1f (k * 4f)) else a

/// The size factor: a large cover of the tour, coming down as the visitor comes closer; what
/// they saw keeps tourKeepGrow.
let grow (i: int) : float32 =
    if not active then 1f
    else
        let w = featureWeight i
        let k = keptOf i
        if w <= 0f && k <= 0f then 1f
        else
            let down = smooth (detect ()) 0.85f engagement
            let large = 1f + (float32 Theme.tourGrow - 1f) * w * (1f - down)
            let seen = 1f + (float32 Theme.tourKeepGrow - 1f) * min 1f (k * 2f)
            max large seen

/// drawn on top of the rest, the biggest last: the large covers and what was seen
let front (i: int) = active && (featureWeight i > 0.01f || keptOf i > 0.01f)

/// a tap or a finger only finds what shows
let hittable (i: int) = alpha i > 0.5f

/// The light of run r: the tour's run lit, the others dim; even again as the visitor comes closer.
let streamLight (r: int) : float32 =
    if not active then 1f
    else
        let dim = float32 Theme.tourStreamDim
        let idle = if r = run then dim + (1f + float32 Theme.tourStreamLift - dim) * runLight else dim
        idle + (1f - idle) * smooth (detect () * 0.5f) 0.75f engagement

/// the stream's name on the wall: with the stream's light, gone once someone comes closer
let titleAlpha () =
    if not active || run < 0 || Theme.tourTitle < 0.5 then 0f
    else runLight * (1f - smooth (detect () * 0.5f) 0.5f engagement)

/// the spotlight's share: none during the tour (the large covers take turns instead)
let spotlightShare () = if not active then 1f else smooth 0.6f 1f engagement

/// the first and last year of run r's albums
let runYears (items: Collections.Generic.IReadOnlyList<CollectionItem>) (r: int) =
    let mutable lo = Int32.MaxValue
    let mutable hi = Int32.MinValue
    for i in 0 .. min items.Count runOf.Length - 1 do
        if runOf[i] = r && items[i].Kind = "album" && items[i].Date.HasValue then
            lo <- min lo items[i].Date.Value.Year
            hi <- max hi items[i].Date.Value.Year
    if lo > hi then None else Some(lo, hi)

// ── the camera ────────────────────────────────────────────────────────────────────────────────
/// what the tour needs to know of the wall as it stands
type View =
    { Model: Streams.Model
      Items: Collections.Generic.IReadOnlyList<CollectionItem>
      /// where the items are now (the relaxed positions)
      Positions: float32[][]
      /// the thinning: what the wall shows at all (theme albumShare, hidden lines)
      Shown: int -> bool
      Width: float32
      Height: float32
      HomeZoom: float32
      Camera: Camera
      /// an item's height on screen under a camera, before anything grows it
      Height0: Camera -> int -> float32 }

let tourZoomOf (v: View) = v.HomeZoom * float32 Theme.tourZoom
let private screenWorld (v: View) = v.Width / max 1e-6f (tourZoomOf v)
let private centreOf (v: View) (cam: Camera) = Camera.screenToWorld cam (v.Width / 2f, v.Height / 2f)
let private camAt (v: View) (cx: float32) (cy: float32) (zoom: float32) =
    { Zoom = zoom; OffsetX = v.Width / 2f - cx * zoom; OffsetY = v.Height / 2f - cy * zoom }

/// between two cameras: the middle in a straight line, the zoom in log space
let private mix (v: View) (a: Camera) (b: Camera) (s: float32) =
    let ax, ay = centreOf v a
    let bx, by = centreOf v b
    camAt v (ax + (bx - ax) * s) (ay + (by - ay) * s) (exp (log a.Zoom + (log b.Zoom - log a.Zoom) * s))

/// world y of the middle of run r at world x: the nearest sample of the run that has a band
let bandMiddle (sm: Streams.Model) (r: int) (wx: float32) : float32 =
    if r < 0 || r >= sm.Runs.Length then nanf
    else
        let rr = sm.Runs[r]
        let mutable best = -1
        let mutable bestD = Single.MaxValue
        for k in rr.K0 .. rr.K1 do
            let t, _ = sm.Edges[r][k]
            if not (Single.IsNaN t) then
                let d = abs (sm.XOfSample[k] - wx)
                if d < bestD then
                    best <- k
                    bestD <- d
        if best < 0 then nanf else (let t, b = sm.Edges[r][best] in (t + b) / 2f)

/// the same over a screen's width, so the camera does not bob with every swelling of the band
let bandMiddleOver (sm: Streams.Model) (r: int) (wx: float32) (span: float32) =
    let mutable sum = 0f
    let mutable n = 0
    for j in -4 .. 4 do
        let y = bandMiddle sm r (wx + span * float32 j / 8f)
        if not (Single.IsNaN y) then
            sum <- sum + y
            n <- n + 1
    if n = 0 then nanf else sum / float32 n

/// the runs worth a glide: at least four albums on the wall; (run, first x, last x, albums)
let candidates (v: View) =
    let n = min v.Model.RunOf.Length (min v.Positions.Length v.Items.Count)
    let xs = Array.init v.Model.Runs.Length (fun _ -> ResizeArray<float32>())
    for i in 0 .. n - 1 do
        let r = v.Model.RunOf[i]
        if r >= 0 && r < xs.Length && v.Items[i].Kind = "album" && v.Shown i then xs[r].Add(v.Positions[i][0])
    [| for r in 0 .. xs.Length - 1 do
         if xs[r].Count >= 4 then yield r, Seq.min xs[r], Seq.max xs[r], xs[r].Count |]

/// where the view's middle goes along a run: from a little inside its first album to a little
/// inside its last (a short run: its middle), in the direction asked
let private glideSpan (v: View) (x0: float32) (x1: float32) (forward: bool) =
    let sw = screenWorld v
    let a, b = x0 + 0.18f * sw, x1 - 0.18f * sw
    let a, b = if a > b then (x0 + x1) / 2f, (x0 + x1) / 2f else a, b
    if forward then a, b else b, a

/// The next stream: close by (a short flight), not one of the last few, with a little variety;
/// it starts at the end nearest to where the view is now.
let chooseNext (v: View) (fromX: float32) =
    let cands = candidates v
    if cands.Length = 0 then None
    else
        let sw = max 1e-6f (screenWorld v)
        let recently (line: string) =
            let k = visitedLines.LastIndexOf line
            if k < 0 then 0f
            else
                let age = visitedLines.Count - 1 - k
                if age < 4 then 10f - 2f * float32 age else 0f
        let score (r: int, x0: float32, x1: float32, count: int) =
            let travel = min (abs (fromX - x0)) (abs (fromX - x1)) / sw
            0.5f * travel + recently v.Model.Runs[r].Line + (if r = run then 50f else 0f) - 0.03f * float32 count + 1.5f * noise picks r
        let r, x0, x1, _ = cands |> Array.minBy score
        picks <- picks + 1
        Some(r, x0, x1, abs (fromX - x0) <= abs (fromX - x1))

/// the tour's camera on run r with the view's middle at world x; the band a little above the
/// screen's middle, the stream's name below it
let private glideCamera (v: View) (r: int) (x: float32) =
    let z = tourZoomOf v
    let y = bandMiddleOver v.Model r x (screenWorld v)
    let y = if Single.IsNaN y then snd (centreOf v v.Camera) else y + 0.06f * v.Height / z
    camAt v x y z

/// on the way: middle and zoom eased from where the flight began to where the glide starts; a
/// long flight steps back a little halfway, so the wall shows where it goes
let private flyCamera (v: View) (t: float) =
    let s = float32 (easeMore t)
    let ax, _ = centreOf v flyFrom
    let bx, _ = centreOf v flyTo
    let travel = abs (bx - ax) / max 1e-6f (screenWorld v)
    let dip = min 0.4f (0.08f * travel)
    let c = mix v flyFrom flyTo s
    let z = c.Zoom * (1f - dip * sin (float32 Math.PI * s))
    let cx, cy = centreOf v c
    camAt v cx cy z

/// One more large cover: of the tour's run, on the wall, not large yet on this pass, between
/// `lo` and `hi` of the screen's width (where the glide brings it in), wholly on the screen once
/// grown and clear of the other large ones; the most important first.
let private spawnOne (v: View) (lo: float32) (hi: float32) (born: float) (life: float) =
    let cam = v.Camera
    let grown i = v.Height0 cam i * float32 Theme.tourGrow
    let clear (i: int) (sx: float32) (sy: float32) =
        featured |> Seq.forall (fun f ->
            f.Item <> i && (f.Item >= v.Positions.Length ||
                            (let fx, fy = Camera.worldToScreen cam (v.Positions[f.Item][0], v.Positions[f.Item][1])
                             let need = 0.5f * (grown i + grown f.Item)
                             abs (fx - sx) > need || abs (fy - sy) > need * 0.9f)))
    let n = min v.Model.RunOf.Length (min v.Positions.Length v.Items.Count)
    let mutable best = -1
    let mutable bestScore = Single.MinValue
    for i in 0 .. n - 1 do
        if v.Model.RunOf[i] = run && v.Items[i].Kind = "album" && v.Shown i && not (shownThisRun.Contains i) then
            let sx, sy = Camera.worldToScreen cam (v.Positions[i][0], v.Positions[i][1])
            let half = 0.5f * grown i
            // wholly on the screen once grown, and above the stream's name in the bottom left
            if sx >= lo * v.Width && sx <= hi * v.Width && sy - half > 0.05f * v.Height && sy + half < 0.8f * v.Height && clear i sx sy then
                let score = float32 (Density.albumWeight v.Items[i]) + 0.25f * noise i picks
                if score > bestScore then
                    best <- i
                    bestScore <- score
    if best >= 0 then
        featured.Add { Item = best; Born = born; Life = life }
        shownThisRun.Add best |> ignore
        true
    else false

/// One step of the tour while nobody is there: the plan (fly, glide, rest), the turns of the
/// large covers, and the camera the tour wants now. `dt` = seconds since the last step.
let advance (v: View) (dt: float) : Camera =
    let dt = max 0.0 (min 0.25 dt)
    clock <- clock + dt
    featured.RemoveAll(fun f -> clock - f.Born >= f.Life) |> ignore
    let sw = max 1e-6f (screenWorld v)
    let speed = max 1e-6f (float32 Theme.tourSpeed * sw) // world units per second
    let startFlight () =
        let cx, _ = centreOf v v.Camera
        match chooseNext v cx with
        | Some(r, x0, x1, forward) ->
            let a, b = glideSpan v x0 x1 forward
            nextRun <- r
            direction <- (if forward then 1f else -1f)
            glideFrom <- a
            glideTo <- b
            flyFrom <- v.Camera
            flyTo <- glideCamera v r a
            phase <- Fly
            phaseAt <- clock
            phaseLength <- float (max 2.8f (min 7f (2.8f + 0.5f * abs (a - cx) / sw)))
            settleFrom <- None
            // the large covers of the stream it leaves go small again
            for f in featured do
                f.Life <- min f.Life (clock - f.Born + fadeOut)
        | None -> ()
    if not planned then
        planned <- true
        let cx, _ = centreOf v v.Camera
        let lo, hi = min glideFrom glideTo, max glideFrom glideTo
        if run >= 0 && run < v.Model.Runs.Length && phase <> Fly && cx >= lo - 0.25f * sw && cx <= hi + 0.25f * sw then
            // back from a visit, still on this stream: on along it from here
            let x = max lo (min hi cx)
            glideFrom <- x
            phase <- Glide
            phaseAt <- clock
            phaseLength <- float (abs (glideTo - x) / speed)
            settleFrom <- Some v.Camera
            settleAt <- clock
        else startFlight ()
    let t = clock - phaseAt
    let cam =
        match phase with
        | Fly ->
            if t >= phaseLength * 0.5 && run <> nextRun then
                run <- nextRun
                shownThisRun.Clear()
            if t >= phaseLength then
                phase <- Glide
                phaseAt <- clock
                phaseLength <- float (abs (glideTo - glideFrom) / speed)
                if run >= 0 && run < v.Model.Runs.Length then
                    visitedLines.Add v.Model.Runs[run].Line
                    if visitedLines.Count > 12 then visitedLines.RemoveAt 0
                nextFeatureAt <- clock + 0.6
                glideCamera v run glideFrom
            else flyCamera v (t / max 0.1 phaseLength)
        | Glide ->
            let p = if phaseLength <= 0.0 then 1.0 else min 1.0 (t / phaseLength)
            if p >= 1.0 then
                phase <- Rest
                phaseAt <- clock
                // a short stream lingers long enough for its covers to take their turns
                phaseLength <- max Theme.tourRest (1.3 * Theme.tourFeatureSeconds - t)
            glideCamera v run (glideFrom + (glideTo - glideFrom) * float32 p)
        | Rest ->
            if run < 0 || t >= phaseLength then
                startFlight ()
                if phase = Fly then flyCamera v 0.0 else v.Camera
            else glideCamera v run glideTo
    let cam =
        match settleFrom with
        | Some from when phase <> Fly ->
            let s = (clock - settleAt) / 2.5
            if s >= 1.0 then
                settleFrom <- None
                cam
            else mix v from cam (float32 (easeMore s))
        | _ -> cam
    // the stream's light: out while the flight leaves it, in as it arrives
    let lightTarget = match phase with Fly when run <> nextRun -> 0f | _ -> 1f
    runLight <- runLight + (lightTarget - runLight) * float32 (1.0 - exp (-dt / 0.5))
    // the large covers take turns along the glide
    if (phase = Glide || phase = Rest) && run >= 0 && clock >= nextFeatureAt then
        let growing = featured |> Seq.filter (fun f -> clock - f.Born < f.Life - fadeOut) |> Seq.length
        if growing < int (Math.Round Theme.tourFeatured) then
            let life = Theme.tourFeatureSeconds
            let lo, hi = if direction > 0f then 0.42f, 0.9f else 0.1f, 0.58f
            let here = { v with Camera = cam }
            if spawnOne here lo hi clock life || spawnOne here 0.1f 0.9f clock life then
                nextFeatureAt <- clock + life / max 1.0 Theme.tourFeatured * 0.85
            else
                // everything in view has had its turn: they may come again
                shownThisRun.Clear()
                nextFeatureAt <- clock + 0.5
    cam

/// While someone is there: the view stays on the stream they saw (the other streams fill in
/// around it), and as they come closer the zoom grows from the tour's towards the one at the
/// glass (`glassZoom`), around `anchorX` (where they stand). What they saw stays inside the
/// screen's height.
let engagedCamera (v: View) (anchorX: float32) (glassZoom: float32) : Camera =
    let s = smooth (detect ()) 1f engagement
    let zt = tourZoomOf v
    let z = exp (log zt + (log (max 1e-6f glassZoom) - log zt) * s)
    let wax, _ = Camera.screenToWorld v.Camera (anchorX, v.Height / 2f)
    let cx, cy0 = centreOf v v.Camera
    let ty = if run >= 0 && run < v.Model.Runs.Length then bandMiddleOver v.Model run cx (screenWorld v) else nanf
    let cy = if Single.IsNaN ty then cy0 else ty + 0.06f * v.Height / z
    let cam = { Zoom = z; OffsetX = anchorX - wax * z; OffsetY = v.Height / 2f - cy * z }
    // the kept item nearest to where they stand
    let mutable best = -1
    let mutable bestD = Single.MaxValue
    for KeyValue(i, k) in kept do
        if k > 0.5f && i < v.Positions.Length then
            let sx, _ = Camera.worldToScreen v.Camera (v.Positions[i][0], v.Positions[i][1])
            let d = abs (sx - anchorX)
            if d < bestD then
                best <- i
                bestD <- d
    if best < 0 then cam
    else
        let _, sy = Camera.worldToScreen cam (v.Positions[best][0], v.Positions[best][1])
        let lo, hi = 0.18f * v.Height, 0.82f * v.Height
        let dy = if sy < lo then lo - sy elif sy > hi then hi - sy else 0f
        { cam with OffsetY = cam.OffsetY + dy }

/// A step from `now` towards `target`, k of the way: the zoom in log space, the height of the
/// view's middle in a straight line, and the world point under `anchorX` stays where it is (the
/// sideways is the visitor's walk, not this).
let easeCamera (now: Camera) (target: Camera) (k: float32) (anchorX: float32) (height: float32) =
    let z = exp (log now.Zoom + (log target.Zoom - log now.Zoom) * k)
    let wax, _ = Camera.screenToWorld now (anchorX, 0f)
    let cyNow = (height / 2f - now.OffsetY) / now.Zoom
    let cyT = (height / 2f - target.OffsetY) / target.Zoom
    let cy = cyNow + (cyT - cyNow) * k
    { Zoom = z; OffsetX = anchorX - wax * z; OffsetY = height / 2f - cy * z }

/// A still of the tour for the headless frame: run r (or the first worth touring), progress p
/// along its glide, its large covers grown. Returns the camera.
let still (v: View) (r: int) (p: float32) : Camera =
    let cands = candidates v
    if cands.Length = 0 then v.Camera
    else
        let r, x0, x1, _ = cands |> Array.tryFind (fun (c, _, _, _) -> c = r) |> Option.defaultValue cands[0]
        let a, b = glideSpan v x0 x1 true
        run <- r
        nextRun <- r
        runLight <- 1f
        phase <- Glide
        direction <- 1f
        glideFrom <- a
        glideTo <- b
        planned <- true
        let cam = glideCamera v r (a + (b - a) * clamp01 p)
        featured.Clear()
        shownThisRun.Clear()
        clock <- 1000.0
        let here = { v with Camera = cam }
        for _ in 1 .. int (Math.Round Theme.tourFeatured) do
            spawnOne here 0.08f 0.92f (clock - fadeIn - 0.5) 1e6 |> ignore
        cam

/// for the log: where the tour is
let describe (v: View) =
    if run < 0 || run >= v.Model.Runs.Length then "tour: -"
    else
        let years = match runYears v.Items run with Some(a, b) -> $"{a}-{b}" | None -> "?"
        let names = featured |> Seq.map (fun f -> v.Items[f.Item].Title) |> String.concat ", "
        $"tour: {phase} run {run} {v.Model.Runs[run].Line} {years}, light {runLight:F2}, large: {names}"
