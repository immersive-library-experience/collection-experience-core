/// The styling room (--tuner): a web page on this machine with every theme.json knob as a
/// slider, its meaning in words, example frames at a low and a high setting, and a live frame of
/// the wall. A change is written into theme.json in place (comments and all) and reaches the wall
/// through its file watcher, so what you see is what the file says, and the file stays the single
/// source of the styling. Presets are copies of the file next to it (theme.<naam>.json).
module CollectionKit.Explorer.Tuner

open System
open System.IO
open System.Net
open System.Text
open System.Text.Json
open System.Threading
open SkiaSharp
open CollectionKit.Core
open CollectionKit.Journey
open CollectionKit.Explorer

// ── What the page gets ──────────────────────────────────────────────────────────────────────────

type KnobDto =
    { key: string; label: string; help: string
      min: float; max: float; step: float; value: float; standard: float
      toggle: bool; exampleScene: string; exampleLo: float; exampleHi: float }

type GroupDto = { name: string; intro: string; knobs: KnobDto[] }

type ColourDto = { key: string; value: string; standard: string }

type FacetValueDto = { value: string; count: int; hidden: bool }

type FacetDto = { field: string; values: FacetValueDto[] }

type StateDto =
    { theme: string; profile: string; live: bool
      groups: GroupDto[]; colours: ColourDto[]; presets: string[]; facets: FacetDto[] }

/// a colour the way theme.json writes it: alpha first, and only when there is any
let colourText (c: SKColor) =
    if c.Alpha = 255uy then sprintf "#%02X%02X%02X" c.Red c.Green c.Blue
    else sprintf "#%02X%02X%02X%02X" c.Alpha c.Red c.Green c.Blue

let private stepFor (lo: float) (hi: float) (info: Knobs.Info option) =
    match info with
    | Some i when i.Step > 0.0 -> i.Step
    | _ ->
        let span = hi - lo
        if span <= 1.0 then 0.01 elif span <= 5.0 then 0.02 elif span <= 20.0 then 0.1 elif span <= 100.0 then 0.5 else 1.0

/// the presets next to the theme file: theme.<naam>.json
let presetsIn (profileDir: string) =
    if profileDir <> "" && Directory.Exists profileDir then
        Directory.GetFiles(profileDir, "theme.*.json")
        |> Array.map (fun f -> let n = Path.GetFileName f in n.Substring(6, n.Length - 11))
        |> Array.filter (fun n -> n <> "")
        |> Array.sort
    else [||]

/// the knobs as the page shows them: Theme's ranges and values, Knobs' words and groups; a knob
/// without words lands in "Overig", so a new knob is never invisible
let state (themePath: string) (profileName: string) (profileDir: string) (live: bool) (facets: (string * (string * int) list) list) : StateDto =
    let numbers = Theme.numberKnobs ()
    let dto (key, lo, hi, value, standard) : KnobDto =
        let info = Knobs.find key
        let example = info |> Option.bind (fun i -> i.Example)
        { key = key
          label = (match info with Some i -> i.Label | None -> key)
          help = (match info with Some i -> i.Help | None -> "")
          min = lo; max = hi; step = stepFor lo hi info; value = value; standard = standard
          toggle = (match info with Some i -> i.Toggle | None -> false)
          exampleScene = (match example with Some e -> e.Scene | None -> "")
          exampleLo = (match example with Some e -> e.Lo | None -> 0.0)
          exampleHi = (match example with Some e -> e.Hi | None -> 0.0) }
    let groupOf key = match Knobs.find key with Some i -> i.Group | None -> "Overig"
    let order = (Knobs.groups |> List.map fst) @ [ "Overig" ]
    let position key = match Knobs.infos |> List.tryFindIndex (fun i -> i.Key = key) with Some i -> i | None -> 100000
    let groups =
        [| for name in order do
             let knobs = numbers |> List.filter (fun (k, _, _, _, _) -> groupOf k = name)
             if not knobs.IsEmpty then
                 let intro =
                     Knobs.groups |> List.tryPick (fun (g, intro) -> if g = name then Some intro else None)
                     |> Option.defaultValue "Knoppen zonder beschrijving (nieuw in Theme.fs, nog niet in Knobs.fs)."
                 ({ name = name; intro = intro
                    knobs = knobs |> List.sortBy (fun (k, _, _, _, _) -> position k) |> List.map dto |> Array.ofList } : GroupDto) |]
    let colours =
        Theme.colourKnobs () |> List.map (fun (k, v, d) -> ({ key = k; value = colourText v; standard = colourText d } : ColourDto)) |> Array.ofList
    let facetDtos =
        [| for (field, values) in facets ->
             let off = Theme.hiddenOf field
             ({ field = field
                values = [| for (value, count) in values -> ({ value = value; count = count; hidden = off.Contains value } : FacetValueDto) |] } : FacetDto) |]
    { theme = themePath; profile = profileName; live = live; groups = groups; colours = colours; presets = presetsIn profileDir; facets = facetDtos }

// ── The server ──────────────────────────────────────────────────────────────────────────────────

let private jsonOptions = JsonSerializerOptions()

/// a file or preset name as given by the page, with only letters, digits, dash, underscore and dot
let private safeName (name: string) =
    let kept = name |> String.filter (fun c -> Char.IsLetterOrDigit c || c = '-' || c = '_' || c = '.')
    if kept.Contains ".." then "" else kept

/// `onUi` runs a change on the wall's UI thread (the host repaints after it): the wall answers
/// the room at once, the file follows, and the file watcher's reload only confirms
type TunerServer(port: int, lan: bool, themePath: string, profileName: string, profileDir: string, frame: (unit -> byte[]) option,
                 facets: unit -> (string * (string * int) list) list, onUi: (unit -> unit) -> unit) =
    let html =
        lazy (
            use s = Reflection.Assembly.GetExecutingAssembly().GetManifestResourceStream "tuner.html"
            if isNull s then "<h1>tuner.html ontbreekt in de build</h1>"
            else
                use r = new StreamReader(s, Encoding.UTF8)
                r.ReadToEnd())
    let examplesDir = Path.Combine(profileDir, "tuner-examples")
    let gate = obj ()
    // the hidden sets as last written here: two quick switches must not read the file's
    // state from before the watcher reloaded it; a state request reseeds from the theme
    let hiddenNow = Collections.Generic.Dictionary<string, Set<string>>()

    // The LAN prefix (http://+:port/) needs a urlacl once; without it Windows refuses, we say how
    // to add it and fall back to localhost
    let listener, prefix =
        let candidates = if lan then [ $"http://+:{port}/"; $"http://localhost:{port}/" ] else [ $"http://localhost:{port}/" ]
        let rec start (prefixes: string list) =
            match prefixes with
            | [] -> failwith $"poort {port} is niet te openen"
            | p :: rest ->
                let l = new HttpListener()
                l.Prefixes.Add p
                try
                    l.Start()
                    l, p
                with ex ->
                    (try l.Close() with _ -> ())
                    eprintfn $"tuner: {p} niet te openen ({ex.Message})"
                    if p.Contains "+" then
                        eprintfn $"tuner: voor toegang vanaf een ander apparaat eenmalig als beheerder: netsh http add urlacl url=http://+:{port}/ user=Everyone"
                    start rest
        start candidates

    let respond (ctx: HttpListenerContext) (status: int) (contentType: string) (body: byte[]) =
        try
            ctx.Response.StatusCode <- status
            ctx.Response.ContentType <- contentType
            ctx.Response.Headers["Cache-Control"] <- "no-store"
            ctx.Response.ContentLength64 <- int64 body.Length
            ctx.Response.OutputStream.Write(body, 0, body.Length)
            ctx.Response.OutputStream.Close()
        with _ -> ()
    let text (ctx: HttpListenerContext) (status: int) (kind: string) (s: string) =
        respond ctx status (kind + "; charset=utf-8") (Encoding.UTF8.GetBytes s)
    let json (ctx: HttpListenerContext) (status: int) (o: obj) =
        text ctx status "application/json" (JsonSerializer.Serialize(o, jsonOptions))
    let readJson (ctx: HttpListenerContext) =
        use r = new StreamReader(ctx.Request.InputStream, Encoding.UTF8)
        JsonDocument.Parse(r.ReadToEnd())
    let str (e: JsonElement) (name: string) =
        match e.TryGetProperty name with
        | true, v when v.ValueKind = JsonValueKind.String -> v.GetString()
        | true, v -> v.ToString()
        | _ -> ""

    /// one value into the file, checked against what Theme knows: numbers clamped to their
    /// range, colours parsed; the wall picks it up through its watcher
    let setValue (section: string) (key: string) (raw: string) : Result<string, string> =
        if themePath = "" || not (File.Exists themePath) then Error "dit profiel heeft geen theme.json"
        else
            match section with
            | "layout" ->
                match Theme.numberKnobs () |> List.tryFind (fun (k, _, _, _, _) -> k = key) with
                | None -> Error $"onbekende knop '{key}'"
                | Some(_, lo, hi, _, _) ->
                    match Double.TryParse(raw, Globalization.NumberStyles.Float, Globalization.CultureInfo.InvariantCulture) with
                    | true, v ->
                        let clamped = max lo (min hi v)
                        onUi (fun () -> Theme.setNumber key clamped) // the wall now
                        let v = ThemeFile.formatNumber clamped
                        ThemeFile.writeValue themePath "layout" key v // the file, for the next start
                        Ok v
                    | _ -> Error $"'{raw}' is geen getal"
            | "colors" ->
                if Theme.colourKnobs () |> List.exists (fun (k, _, _) -> k = key) then
                    match SKColor.TryParse raw with
                    | true, colour ->
                        onUi (fun () -> Theme.setColour key colour)
                        ThemeFile.writeValue themePath "colors" key ("\"" + raw + "\"")
                        Ok raw
                    | _ -> Error $"'{raw}' is geen kleur (#RRGGBB of #AARRGGBB)"
                else Error $"onbekende kleur '{key}'"
            | _ -> Error "sectie moet layout of colors zijn"

    let handle (ctx: HttpListenerContext) =
        try
            let path = ctx.Request.Url.AbsolutePath
            match ctx.Request.HttpMethod, path with
            | "GET", "/" -> text ctx 200 "text/html" html.Value
            | "GET", "/api/state" ->
                lock gate (fun () -> hiddenNow.Clear())
                json ctx 200 (state themePath profileName profileDir frame.IsSome (facets ()))
            | "POST", "/api/hide" ->
                use doc = readJson ctx
                let r = doc.RootElement
                let field, value = str r "field", str r "value"
                let hide = match r.TryGetProperty "hidden" with | true, v -> v.ValueKind = JsonValueKind.True | _ -> false
                if field = "" || value = "" || themePath = "" || not (File.Exists themePath) then json ctx 400 {| ok = false; error = "veld en waarde nodig, en een theme.json" |}
                else
                    let next =
                        lock gate (fun () ->
                            let current = match hiddenNow.TryGetValue field with | true, s -> s | _ -> Theme.hiddenOf field
                            let next = if hide then current.Add value else current.Remove value
                            hiddenNow[field] <- next
                            onUi (fun () -> Theme.hidden <- (if next.IsEmpty then Theme.hidden.Remove field else Theme.hidden.Add(field, next)))
                            ThemeFile.writeValue themePath "hidden" field (JsonSerializer.Serialize(Set.toArray next, jsonOptions))
                            next)
                    json ctx 200 {| ok = true; hidden = Set.toArray next |}
            | "POST", "/api/set" ->
                use doc = readJson ctx
                let r = doc.RootElement
                match lock gate (fun () -> setValue (str r "section") (str r "key") (str r "value")) with
                | Ok v -> json ctx 200 {| ok = true; value = v |}
                | Error e -> json ctx 400 {| ok = false; error = e |}
            | "POST", "/api/presets/save" ->
                use doc = readJson ctx
                let name = safeName (str doc.RootElement "name")
                if name = "" || themePath = "" then json ctx 400 {| ok = false; error = "geef een naam" |}
                else
                    lock gate (fun () -> File.Copy(themePath, Path.Combine(profileDir, $"theme.{name}.json"), true))
                    json ctx 200 {| ok = true; presets = presetsIn profileDir |}
            | "POST", "/api/presets/load" ->
                use doc = readJson ctx
                let name = safeName (str doc.RootElement "name")
                let file = Path.Combine(profileDir, $"theme.{name}.json")
                if name = "" || not (File.Exists file) then json ctx 404 {| ok = false; error = "onbekende preset" |}
                else
                    lock gate (fun () -> File.Copy(file, themePath, true))
                    onUi (fun () -> Theme.reload () |> ignore)
                    json ctx 200 {| ok = true |}
            | "GET", "/api/frame.jpg" ->
                match frame with
                | Some grab ->
                    let bytes = try grab () with _ -> [||]
                    if bytes.Length > 0 then respond ctx 200 "image/jpeg" bytes else text ctx 503 "text/plain" "geen beeld"
                | None -> text ctx 404 "text/plain" "geen live beeld"
            | "GET", p when p.StartsWith "/examples/" ->
                let name = safeName (p.Substring 10)
                let file = Path.Combine(examplesDir, name)
                if name <> "" && File.Exists file then respond ctx 200 "image/jpeg" (File.ReadAllBytes file)
                else text ctx 404 "text/plain" "geen voorbeeld"
            | _ -> text ctx 404 "text/plain" "niet gevonden"
        with ex -> text ctx 500 "text/plain" ex.Message

    let worker =
        Thread((fun () ->
                   while listener.IsListening do
                       try
                           let ctx = listener.GetContext()
                           ThreadPool.QueueUserWorkItem(fun _ -> handle ctx) |> ignore
                       with _ -> ()),
               IsBackground = true, Name = "tuner")
    do
        // the session's starting point, one click away for the rest of the session
        if themePath <> "" && File.Exists themePath then
            try File.Copy(themePath, Path.Combine(profileDir, "theme.start.json"), true) with _ -> ()
        worker.Start()

    /// where the page is; the LAN prefix shows a placeholder for this machine's address
    member _.Url = prefix.Replace("+", (if prefix.Contains "+" then "<ip-van-deze-pc>" else "localhost"))

    interface IDisposable with
        member _.Dispose() =
            try
                listener.Stop()
                listener.Close()
            with _ -> ()

// ── The example frames ──────────────────────────────────────────────────────────────────────────

/// Every described knob at its low and its high setting, in the scene that shows it, rendered
/// in-process (one scene load, the frames in a minute) into <profile>/tuner-examples. The page
/// shows them under the slider; a knob without an example is one you judge live.
module Examples =
    let private liftItemOf (scene: Scene.Scene) =
        let items = scene.Bundle.Items
        [ 0 .. items.Count - 1 ]
        |> List.tryFind (fun i -> items[i].Kind = "album" && items[i].MediaFile <> "")
        |> Option.defaultValue 0

    /// one frame of `sceneKind` at the current theme, and the region worth keeping (physical px)
    let private frame (profile: ExplorerProfile) (scene: Scene.Scene) (uiScale: float32) (sceneKind: string) : SKBitmap * SKRectI =
        let physW, physH = 1920, 1080
        let width, height = int (float32 physW / uiScale), int (float32 physH / uiScale)
        let layouts = scene.Bundle.Layouts.Keys |> List.ofSeq
        let layoutName = if profile.DefaultLayout <> "" then profile.DefaultLayout else defaultArg (List.tryHead layouts) ""
        let swarm = match profile.Renderer.TryGetValue "journey" with | true, j -> j = "swarm" | _ -> false
        let item = liftItemOf scene
        let stage = if sceneKind = "panel" then Cloud(Some item) else Cloud None
        let home = Scene.cameraFor scene layoutName (float32 width) (float32 height) stage
        let model0 = { Journey.init layouts layoutName home with Stage = stage; Swarm = swarm }
        let zoom = match sceneKind with | "zoom" -> 2.2f | "panel" -> 1f | _ -> 0.7f
        let model =
            if abs (zoom - 1f) > 0.01f then Journey.update (ZoomAt(zoom, float32 width / 2f, float32 height / 2f)) model0 |> fst
            else model0
        let baseSize = Scene.baseItemSizeFor scene layoutName
        let positions = Scene.positionsFor scene layoutName model.Stage
        let depth = Scene.depthScaleFor scene layoutName
        let phys (r: SKRect) = SKRectI(int (r.Left * uiScale), int (r.Top * uiScale), int (r.Right * uiScale), int (r.Bottom * uiScale))
        let mutable keep = SKRectI(0, 0, physW, physH)
        let savedLife = Theme.echoLife
        match sceneKind with
        | "lift" | "echo" ->
            let h0 = Rendering.unliftedHeight model.Camera model.HomeCamera.Zoom baseSize scene depth item
            Rendering.Lift.set item (Rendering.liftTargetFor scene item h0 width height)
            Rendering.Lift.complete ()
            if sceneKind = "echo" then Theme.setNumber "echoLife" 5.0 // the burst frozen early: every ring out
            let r = Rendering.Lift.panelRect (Rendering.itemRect model.Camera model.HomeCamera.Zoom baseSize scene positions depth item) width height
            let m = if sceneKind = "echo" then r.Width * 1.3f else r.Width * 0.3f
            keep <- phys (SKRect(r.Left - m, r.Top - m, r.Right + m, r.Bottom + m))
        | "panel" -> keep <- SKRectI(physW - int (560f * uiScale), 0, physW, int (float32 physH * 0.75f))
        | "logo" -> keep <- SKRectI(physW - int (560f * uiScale), physH - int (220f * uiScale), physW, physH)
        | "presence" ->
            let lateral, proximity = 0.5f, 0.7f
            let near, joy, glass = Joystick.zoneWeights (float32 Theme.zoneNear) 0.85f proximity
            Rendering.Presence.x <- lateral * float32 width
            Rendering.Presence.lensX <- lateral * float32 width
            Rendering.Presence.proximity <- proximity
            Rendering.Presence.near <- near
            Rendering.Presence.joystick <- joy
            Rendering.Presence.glass <- glass
            Rendering.Presence.level <- 1f
            Rendering.Presence.year <- Rendering.yearAtScreenX model scene (lateral * float32 width)
        | "attract" -> Rendering.Attract.forced <- 1f
        | _ -> ()
        use surface = SKSurface.Create(SKImageInfo(physW, physH))
        surface.Canvas.Scale uiScale
        Rendering.render model scene 1f surface.Canvas width height
        // a quiet wall again for the next frame
        Rendering.Lift.clear ()
        Rendering.Attract.forced <- -1f
        Rendering.Presence.x <- -1f
        Rendering.Presence.lensX <- -1f
        Rendering.Presence.year <- None
        Theme.setNumber "echoLife" savedLife
        let bmp = new SKBitmap(physW, physH)
        surface.ReadPixels(bmp.Info, bmp.GetPixels(), bmp.RowBytes, 0, 0) |> ignore
        bmp, SKRectI(max 0 keep.Left, max 0 keep.Top, min physW keep.Right, min physH keep.Bottom)

    let private save (bmp: SKBitmap) (keep: SKRectI) (path: string) =
        use sub = new SKBitmap(keep.Width, keep.Height)
        bmp.ExtractSubset(sub, keep) |> ignore
        let scale = min 1f (960f / float32 sub.Width)
        use small =
            if scale < 1f then sub.Resize(SKImageInfo(int (float32 sub.Width * scale), int (float32 sub.Height * scale)), SKFilterQuality.Medium)
            else sub.Copy()
        use image = SKImage.FromBitmap small
        use data = image.Encode(SKEncodedImageFormat.Jpeg, 82)
        use f = File.Create path
        data.SaveTo f

    let render (profile: ExplorerProfile) (scene: Scene.Scene) (uiScale: float32) (outDir: string) =
        scene.SyncImages <- true
        Scene.loadThumbnails scene
        Directory.CreateDirectory outDir |> ignore
        let watch = Diagnostics.Stopwatch.StartNew()
        let mutable count = 0
        for info in Knobs.infos do
            match info.Example, Theme.numberOf info.Key with
            | Some ex, Some current when List.contains ex.Scene Knobs.scenes ->
                for (tag, v) in [ "lo", ex.Lo; "hi", ex.Hi ] do
                    Theme.setNumber info.Key v
                    let bmp, keep = frame profile scene uiScale ex.Scene
                    save bmp keep (Path.Combine(outDir, $"{info.Key}-{tag}.jpg"))
                    bmp.Dispose()
                    count <- count + 1
                Theme.setNumber info.Key current
                printfn $"voorbeeld: {info.Key} ({ex.Scene}) {ex.Lo} / {ex.Hi}"
            | _ -> ()
        printfn $"tuner-examples: {count} frames in {outDir} ({watch.Elapsed.TotalSeconds:F0} s)"
