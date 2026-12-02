module CollectionKit.Explorer.Program

open System
open System.IO
open System.Windows.Forms
open CollectionKit.Core
open CollectionKit.Journey
open CollectionKit.Processing
open SkiaSharp

/// Entry point. Two modes:
///
///   CollectionKit.Explorer --profile <profile.json>                     interactive window
///   CollectionKit.Explorer --profile <p> --screenshot out.png           headless PNG and exit
///                          [--layout <name>] [--select <index>]
///
/// The screenshot mode renders through the exact same Rendering.render as the window, so layout
/// and pipeline changes can be verified without a display (CI, agent sessions).
///
/// The stage flags (--select / --immersed / --network) work in BOTH modes: styling the wall means
/// restarting it a lot, because F# has no hot reload, and they bring the window straight back up
/// on the panel being worked on. Colours and fonts themselves come from theme.json and need no
/// restart at all — the window reloads them when the file is saved.

let private loadEverything (profilePath: string) =
    let profile = ExplorerProfile.Load profilePath
    let bundle =
        // No bundle yet = a fresh install whose sync process hasn't landed its first bake;
        // start with an empty scene, the bundle watcher swaps the real one in when it exists
        if IO.File.Exists(IO.Path.Combine(profile.ResolvedBundlePath, "items.json")) then
            CollectionBundle.Load profile.ResolvedBundlePath
        else
            printfn $"bundle not found at {profile.ResolvedBundlePath} — starting empty (sync fills it)"
            CollectionBundle(Manifest = BundleManifest(Name = profile.Name))

    // Open providers first, then any proprietary plugins the profile points at — Get<T> fails
    // with the list of available names if a plugin path is wrong, which beats a silent fallback.
    let registry = OpenProviders.RegisterAll()
    for plugin in profile.PluginAssemblies do
        let count = registry.LoadPluginAssembly(profile.ResolvePath plugin)
        printfn $"plugin: {plugin} → {count} provider(s)"

    let searchProvider =
        if profile.SearchProvider = "" then None
        else
            let provider = registry.GetSearch(profile.SearchProvider, profile.Search)
            if bundle.Items.Count > 0 then provider.Index bundle
            Some provider

    profile, bundle, searchProvider, registry

/// Renderer tuning from the profile: item breathing room (below 1 = more space), an explicit
/// opening zoom, and the era a time-pinned layout opens on ("openingPeriod": "1957-1974")
let private tuneScene (profile: ExplorerProfile) (scene: Scene.Scene) =
    (match profile.Renderer.TryGetValue "itemScale" with
     | true, scale ->
         match Single.TryParse(scale, Globalization.CultureInfo.InvariantCulture) with
         | true, parsed -> scene.ItemScale <- parsed
         | _ -> ()
     | _ -> ())
    (match profile.Renderer.TryGetValue "openingZoom" with
     | true, zoom ->
         match Single.TryParse(zoom, Globalization.CultureInfo.InvariantCulture) with
         | true, parsed -> scene.OpeningZoom <- Some parsed
         | _ -> ()
     | _ -> ())
    (match profile.Renderer.TryGetValue "threadChips" with
     | true, chips ->
         scene.ThreadChips <- chips.Split(',') |> Array.map (fun s -> s.Trim()) |> Array.filter ((<>) "") |> List.ofArray
     | _ -> ())
    // renderer "dwaal": "true" gathers what is related round a selected work (Rendering.Dwaal; the Fonos wall)
    Rendering.Dwaal.enabled <-
        (match profile.Renderer.TryGetValue "dwaal" with
         | true, v -> v.Trim().ToLowerInvariant() = "true"
         | _ -> false)
    (match profile.Renderer.TryGetValue "openingPeriod" with
     | true, period ->
         match period.Split '-' with
         | [| fromYear; toYear |] ->
             match Int32.TryParse fromYear, Int32.TryParse toYear with
             | (true, a), (true, b) -> scene.OpeningPeriod <- Some(a, b)
             | _ -> ()
         | _ -> ()
     | _ -> ())

/// One profile loaded end to end: the wall the Explorer starts on, and any wall a portal item
/// opens later (the form calls this in the background with the portal's profile path)
let loadWall (profilePath: string) : WallLoad =
    let profile, bundle, searchProvider, registry = loadEverything profilePath
    let scene = Scene.load bundle
    tuneScene profile scene
    { Profile = profile; Scene = scene; SearchProvider = searchProvider; Registry = registry }

/// The stage the wall opens on, from the stage flags. ONE helper for both modes, so the window
/// and the headless frame can never drift apart: --immersed N is the work fullscreen, --select N
/// its story, --network N its neighbourhood. On the swarm journey (profile renderer "journey":
/// "swarm") a tap lands on the neighbourhood with the side panel, so --network is the flag that
/// opens what a B&G visitor actually sees; Reading is reachable there too, but only the way
/// attract-mode reaches it.
let private stageFrom (arg: string -> string option) : Stage =
    // A value that is not a number is a slip at the command line, not a reason to refuse to
    // start: name it and open the wall in its normal opening view
    let index (flag: string) =
        arg flag
        |> Option.bind (fun value ->
            match Int32.TryParse value with
            | true, parsed -> Some parsed
            | _ ->
                eprintfn $"{flag}: '{value}' is not an item index — ignored"
                None)
    match index "--network", index "--immersed", index "--select" with
    | Some n, _, _ -> Cloud(Some n)
    | _, Some n, _ -> Immersed n
    | _, _, Some n -> Reading n
    | _ -> Cloud None

/// The theme file this profile is styled by (colours and font families — see Theme.fs):
/// --theme wins, then the profile's renderer "theme", and a theme.json next to profile.json is
/// picked up without either being set. A profile with no theme file keeps the built-in styling.
let private themePathFor (profile: ExplorerProfile) (explicit: string option) =
    match explicit with
    | Some path -> IO.Path.GetFullPath path
    | None ->
        match profile.Renderer.TryGetValue "theme" with
        | true, name when name <> "" -> profile.ResolvePath name
        | _ -> IO.Path.Combine(profile.ProfileDirectory, "theme.json")

/// Spawns the profile's sync command (typically the importer in --sync mode) detached, unless
/// an importer already runs — a fresh install starts harvesting the moment the wall comes up.
let private startSyncProcess (profile: ExplorerProfile) =
    if profile.SyncCommand <> "" then
        let alreadyRunning =
            Diagnostics.Process.GetProcesses()
            |> Array.exists (fun proc ->
                try proc.ProcessName.StartsWith("CollectionKit.Import", StringComparison.OrdinalIgnoreCase)
                with _ -> false)
        if alreadyRunning then
            printfn "sync: import process already running — not starting another"
        else
            let logPath = IO.Path.Combine(profile.ProfileDirectory, "sync.log")
            let info =
                Diagnostics.ProcessStartInfo(
                    "cmd.exe", $"/c {profile.SyncCommand} >> \"{logPath}\" 2>&1",
                    WorkingDirectory = profile.ProfileDirectory,
                    UseShellExecute = false, CreateNoWindow = true)
            Diagnostics.Process.Start info |> ignore
            printfn $"sync: started — log: {logPath}"

let private screenshot (profile: ExplorerProfile) (scene: Scene.Scene) (searchProvider: ISearchProvider option)
                       (registry: ProviderRegistry) (layoutOverride: string option) (stage: Stage)
                       (search: string option) (animateSteps: int option) (zoomFactor: float32 option)
                       (size: (int * int) option) (uiScale: float32) (lift: int option) (presenceAt: (float32 * float32) option) (others: string option)
                       (tourAt: (int * float32 * float32) option) (outPath: string) =
    scene.SyncImages <- true // headless: every image decodes on this thread, so the frame is complete
    Scene.loadThumbnails scene

    let layouts = scene.Bundle.Layouts.Keys |> List.ofSeq
    let layoutName =
        layoutOverride
        |> Option.orElse (if profile.DefaultLayout <> "" then Some profile.DefaultLayout else None)
        |> Option.defaultValue (defaultArg (List.tryHead layouts) "")

    // --animate N: headless verification of the live-layout stack. With --network it runs the
    // SUBSET Sammon (the accurate second stage — exact distances on the ≤300-work
    // neighbourhood); otherwise it animates the global layout exactly like the 'A' key.
    match animateSteps, stage with
    | Some steps, Cloud(Some item) ->
        match NetworkAnimation.sessionFor registry scene layoutName item with
        | None -> printfn "network-animate: no IAnimatedLayoutProvider plugged in"
        | Some (session, subset, network, reference) ->
            let mutable germinating = true
            let mutable block = 0
            while germinating && block < steps do
                germinating <- session.Step 10
                block <- block + 1
                if block % 5 = 0 || not germinating then
                    printfn $"network-animate: {subset.Length} works, iteration {session.Iteration}, stress {session.Quality:F5}"
            NetworkAnimation.writeBack session subset network reference
    | Some steps, _ ->
        let provider =
            registry.Names<ILayoutProvider>()
            |> Seq.sortByDescending (fun name -> name.Length)
            |> Seq.tryPick (fun name ->
                if layoutName.StartsWith(name, StringComparison.OrdinalIgnoreCase) then
                    match registry.Get<ILayoutProvider> name with
                    | :? IAnimatedLayoutProvider as animated -> Some animated
                    | _ -> None
                else None)
        match provider with
        | None -> printfn $"animate: no IAnimatedLayoutProvider for layout '{layoutName}'"
        | Some provider ->
            let similarity =
                CollectionKit.Processing.CosineSimilarityProvider()
                    .ComputeAsync(scene.Bundle, 6).GetAwaiter().GetResult()
            let layout = Scene.positions scene layoutName
            let session = provider.StartSession(LayoutInput.FromBundle(scene.Bundle, similarity.Distances), layout)
            let mutable germinating = true
            let mutable block = 0
            while germinating && block < steps do
                germinating <- session.Step 10
                block <- block + 1
                if block % 5 = 0 || not germinating then
                    printfn $"animate: iteration {session.Iteration}, stress {session.Quality:F5}"
            let positions = session.Positions
            for i in 0 .. layout.Length - 1 do
                layout[i][0] <- positions[i][0]
                layout[i][1] <- positions[i][1]
            scene.BaseSizeCache.Clear()
    | None, _ -> ()

    // Fullscreen stages fetch the full-resolution rendition first, so the frame verifies the
    // progressive-image path end to end (falls back to the 400px cache offline)
    match stage with
    | Immersed item | Reading item ->
        (try (Scene.ensureHiRes scene item).Wait(TimeSpan.FromSeconds 20.0) |> ignore with _ -> ())
    | Cloud(Some item) when scene.Bundle.Items[item].Kind = "artwork" ->
        // A lane wall's tijdsnede shows the focus work large
        (try (Scene.ensureHiRes scene item).Wait(TimeSpan.FromSeconds 20.0) |> ignore with _ -> ())
    | Cloud _ -> ()

    // --size WxH renders a 4K frame; --ui-scale draws the chrome bigger the way the kiosk
    // window does (logical viewport = physical / scale, the canvas scaled up)
    let physicalW, physicalH = defaultArg size (1600, 1000)
    let width, height = int (float32 physicalW / uiScale), int (float32 physicalH / uiScale)
    // the KB's limits are in device pixels, as on the wall
    Rendering.Rights.thumbMax <- 200f / uiScale
    Rendering.Rights.deviceScale <- uiScale
    // The cloud camera comes from the same helper the interactive host uses — immersed opening
    // view, or the focus work centred for a network stage
    let home = Scene.cameraFor scene layoutName (float32 width) (float32 height) stage
    // --search exercises the profile's search provider synchronously so the frame shows the
    // filter — lets fuzzy/basic search be verified headlessly too
    let searchResults =
        match search, searchProvider with
        | Some query, Some provider -> provider.Search(query, 100) |> Seq.map (fun h -> h.ItemIndex) |> List.ofSeq
        | _ -> []

    let model =
        { Journey.init layouts layoutName home with
            Stage = stage
            Swarm = (match profile.Renderer.TryGetValue "journey" with
                     | true, journey -> journey = "swarm"
                     | _ -> false)
            SearchQuery = defaultArg search ""
            SearchResults = searchResults }
    // --zoom factor: zoom around the viewport centre relative to the home view, through the
    // same ZoomAt message the interactive host dispatches — verifies the size-zoom curve too
    let model =
        match zoomFactor with
        | Some factor ->
            Journey.update (ZoomAt(factor, float32 width / 2f, float32 height / 2f)) model |> fst
        | None -> model

    // --tour run,progress[,engagement]: a still of the tour (Tour.fs) - the camera close on one
    // stream, its large covers grown; engagement 0 = nobody there, more = someone coming closer
    // (with --presence the visitor's distance sets it, and they keep what was large)
    let model =
        match tourAt with
        | Some(r, p, e) ->
            Tour.enabled <- true
            match Scene.streamModelFor scene layoutName with
            | Some sm when sm.Runs.Length > 0 ->
                Tour.active <- true
                Tour.bind scene.Bundle.Items (Scene.albumQuantiles scene) (Scene.newsQuantiles scene) sm
                let visible = Scene.visibleFor scene layoutName model.Stage model.SearchResults 1.0
                let baseSize = Scene.baseItemSizeFor scene layoutName
                let depth = Scene.depthScaleFor scene layoutName
                let view: Tour.View =
                    { Model = sm; Items = scene.Bundle.Items; Positions = Scene.positionsFor scene layoutName model.Stage
                      Shown = (fun i -> match visible with Some set -> set.Contains i | None -> true)
                      Width = float32 width; Height = float32 height; HomeZoom = model.HomeCamera.Zoom; Camera = model.Camera
                      Height0 = (fun cam i -> Rendering.unliftedHeight cam model.HomeCamera.Zoom baseSize scene depth i) }
                for (c, _, _, n) in Tour.candidates view do
                    let years = match Tour.runYears scene.Bundle.Items c with Some(a, b) -> $"{a}-{b}" | None -> "?"
                    printfn $"tour: run {c} = {sm.Runs[c].Line} {years}, {n} albums"
                let cam = Tour.still view r p
                let e = match presenceAt with Some(_, proximity) -> Tour.engagementFor proximity 0.85f | None -> e
                Tour.engagement <- e
                let cam =
                    if e > 0.02f then
                        Tour.keepFeatured ()
                        let anchorX = match presenceAt with Some(lateral, _) -> lateral * float32 width | None -> float32 width / 2f
                        Tour.engagedCamera { view with Camera = cam } anchorX (model.HomeCamera.Zoom * (1f + float32 Theme.presenceZoomNear))
                    else cam
                printfn $"{Tour.describe { view with Camera = cam }}, engagement {e:F2}"
                { model with Camera = cam }
            | _ ->
                eprintfn "tour: no streams on this layout"
                model
        | None -> model

    // --lift N: the item lifted, its growth complete (the neighbours stay where the bake put
    // them: the relaxation only runs in the window), for styling the panel and its text
    match lift with
    | Some i when i >= 0 && i < scene.Bundle.Items.Count ->
        let baseSize = Scene.baseItemSizeFor scene layoutName
        let h0 = Rendering.unliftedHeight model.Camera model.HomeCamera.Zoom baseSize scene (Scene.depthScaleFor scene layoutName) i
        Rendering.Lift.set i (Rendering.liftTargetFor scene i h0 width height)
        Rendering.Lift.complete ()
        printfn $"lift: item {i} ({scene.Bundle.Items[i].Title}) from {h0:F0} to {Rendering.liftTargetFor scene i h0 width height:F0} px"
    | _ -> ()
    // --presence lateral,proximity: a radar visitor standing there (the column, the lens, the
    // guide's rings, the invitation), for styling without a radar
    match presenceAt with
    | Some(lateral, proximity) ->
        let near, joy, glass = Joystick.zoneWeights (float32 Theme.zoneNear) 0.85f proximity
        Rendering.Presence.x <- lateral * float32 width
        Rendering.Presence.proximity <- proximity
        Rendering.Presence.near <- near
        Rendering.Presence.joystick <- joy
        Rendering.Presence.glass <- glass
        Rendering.Presence.level <- 1f
        Rendering.Presence.year <- Rendering.yearAtScreenX model scene (lateral * float32 width)
        Rendering.Presence.inviteSince <- Rendering.Spotlight.clock () - 1.0
        let positions = Scene.positionsFor scene layoutName model.Stage
        let baseSize = Scene.baseItemSizeFor scene layoutName
        let depth = Scene.depthScaleFor scene layoutName
        let colX = lateral * float32 width
        Rendering.Guide.rings <-
            [ for i in 0 .. min scene.Bundle.Items.Count positions.Length - 1 do
                let r = Rendering.itemRect model.Camera model.HomeCamera.Zoom baseSize scene positions depth i
                let d = abs (r.MidX - colX) / float32 Theme.lensWidth
                if d < 1f && Rendering.Guide.importance scene i >= float32 Theme.guideMin then yield i, Rendering.Guide.importance scene i * (1f - 0.5f * d), 1f - d ]
            |> List.sortByDescending (fun (_, s, _) -> s) |> List.truncate 2 |> List.map (fun (i, _, p) -> i, p)
        printfn $"presence: visitor at lateral {lateral:F2}, proximity {proximity:F2} (near {near:F2} joystick {joy:F2} glass {glass:F2}), year {Rendering.Presence.year}, rings {Rendering.Guide.rings}"
        // --others "0.2,0.5;0.9,0.3": more people in front of the wall, each a thinner column
        Rendering.Presence.others <-
            [ for pair in (defaultArg others "").Split(';', StringSplitOptions.RemoveEmptyEntries) do
                let p = pair.Split ','
                if p.Length = 2 then
                    let l, pr = Single.Parse(p[0], Globalization.CultureInfo.InvariantCulture), Single.Parse(p[1], Globalization.CultureInfo.InvariantCulture)
                    let n, _, _ = Joystick.zoneWeights (float32 Theme.zoneNear) 0.85f pr
                    yield l * float32 width, pr, n ]
    | None -> ()
    use surface = SKSurface.Create(SKImageInfo(physicalW, physicalH))
    surface.Canvas.Scale uiScale
    Rendering.render model scene 1f surface.Canvas width height
    use image = surface.Snapshot()
    use data = image.Encode(SKEncodedImageFormat.Png, 95)
    use stream = File.OpenWrite outPath
    data.SaveTo stream
    printfn $"Saved {layoutName} view ({scene.ThumbsLoaded} covers) → {outPath}"

[<EntryPoint; STAThread>]
let main argv =
    // Logs and CLI numbers stay machine-readable whatever the OS locale; visitor-facing dates
    // pick their culture explicitly in Rendering
    Threading.Thread.CurrentThread.CurrentCulture <- Globalization.CultureInfo.InvariantCulture
    let arg name =
        argv
        |> Array.tryFindIndex (fun a -> a = name)
        |> Option.bind (fun i -> if i + 1 < argv.Length then Some argv[i + 1] else None)

    match arg "--profile" with
    | None ->
        eprintfn "usage: CollectionKit.Explorer --profile <profile.json> [--windowed [--maximized]] [--osc-port 7401] [--input-log]"
        eprintfn "                              [--kiosk [--not-on-top]] [--monitor N|span|0,1,2,3] [--ui-scale 1.5] [--telemetry <dir>] [--cpu]"
        eprintfn "                              [--select-method panel|lift|lift-lidar] [--dwaal]"
        eprintfn "                              [--theme theme.json] [--select index | --immersed index | --network index]"
        eprintfn "       CollectionKit.Explorer --profile <profile.json> --screenshot out.png [--layout name] [--select index] [--zoom factor]"
        eprintfn "                              [--size 3840x2160] [--ui-scale 1.5] [--theme theme.json] [--lift index] [--presence 0.6,0.7] [--others 0.2,0.5;0.9,0.3]"
        eprintfn "                              [--dwaal]  (with --network or --lift: the swarm of related works round it)"
        eprintfn "                              [--tour run,progress[,engagement]]   (the window: --tour switches the tour on)"
        eprintfn ""
        eprintfn "styling:  colours and fonts live in theme.json next to the profile (see docs/styling.md);"
        eprintfn "          the window reloads it on save, or on T. The stage flags open the window straight"
        eprintfn "          on one panel: --select = the story, --network = the swarm side panel."
        1
    | Some profilePath ->
        let wall = loadWall profilePath
        let profile, scene, searchProvider, registry = wall.Profile, wall.Scene, wall.SearchProvider, wall.Registry
        // --dwaal: de dwaal on this wall even when its profile does not ask for it (to try it out); a still shows the
        // swarm gathered (it has no time to fly)
        if Array.contains "--dwaal" argv then Rendering.Dwaal.enabled <- true
        if (arg "--screenshot").IsSome then Rendering.Dwaal.animate <- false

        // Styling (colours, font families) comes from theme.json so it can be changed without a
        // rebuild — the interactive host watches the file and restyles on save. Applied before
        // anything is drawn, so the headless frame is styled identically.
        let themePath = themePathFor profile (arg "--theme")
        if Theme.apply themePath then printfn $"theme: {themePath}"
        elif (arg "--theme").IsSome then eprintfn $"theme: {themePath} not applied — built-in styling"

        // Where the wall opens: the curated cloud, or the stage a stage flag names
        let stage = stageFrom arg

        // The tour (Tour.fs): nobody in front of the wall, it shows its streams one by one.
        // --tour or renderer "tour": "true"
        Tour.enabled <-
            Array.contains "--tour" argv
            || (match profile.Renderer.TryGetValue "tour" with
                | true, flag -> flag.Trim().ToLowerInvariant() = "true"
                | _ -> false)

        // Chrome scale for big screens (--ui-scale or renderer "uiScale"): labels, chips and
        // the tijdsnede grow with it; the wall keeps its camera
        let uiScale =
            arg "--ui-scale"
            |> Option.map (fun s -> Single.Parse(s, Globalization.CultureInfo.InvariantCulture))
            |> Option.orElse (
                match profile.Renderer.TryGetValue "uiScale" with
                | true, value ->
                    match Single.TryParse(value, Globalization.CultureInfo.InvariantCulture) with
                    | true, parsed -> Some parsed
                    | _ -> None
                | _ -> None)
            |> Option.defaultValue 1f
            |> max 0.5f

        // --tuner-examples <map>: the example frames for the styling room (every described knob
        // at a low and a high setting), rendered in-process into that folder, then exit
        match arg "--tuner-examples" with
        | Some outDir ->
            Tuner.Examples.render profile scene uiScale outDir
            exit 0
        | None -> ()

        match arg "--screenshot" with
        | Some outPath ->
            if Array.contains "--attract" argv then Rendering.Attract.forced <- 1f // the attract shapes and badge, as after the fade-in
            if Array.contains "--kiosk" argv then // the frame a visitor sees: no development chrome, no small buttons
                Rendering.showFacets <- false
                Rendering.Lift.minimalChrome <- true
            screenshot profile scene searchProvider registry (arg "--layout") stage
                       (arg "--search") (arg "--animate" |> Option.map int)
                       (arg "--zoom" |> Option.map (fun z -> Single.Parse(z, Globalization.CultureInfo.InvariantCulture)))
                       (arg "--size" |> Option.map (fun size ->
                            match size.ToLowerInvariant().Split 'x' with
                            | [| w; h |] -> int w, int h
                            | _ -> failwith "--size expects WxH, e.g. 3840x2160"))
                       uiScale (arg "--lift" |> Option.map int)
                       (arg "--presence" |> Option.map (fun s -> let p = s.Split ',' in Single.Parse(p[0], Globalization.CultureInfo.InvariantCulture), Single.Parse(p[1], Globalization.CultureInfo.InvariantCulture)))
                       (arg "--others")
                       (arg "--tour" |> Option.bind (fun s ->
                            let p = s.Split ','
                            let f (k: int) (d: float32) = if p.Length > k then Single.Parse(p[k], Globalization.CultureInfo.InvariantCulture) else d
                            match Int32.TryParse p[0] with
                            | true, r -> Some(r, f 1 0.4f, f 2 0f)
                            | _ -> None))
                       outPath
            0
        | None ->
            startSyncProcess profile
            // Kiosk mode (--kiosk or renderer "kiosk": "true"): one monitor, no cursor, the
            // display kept awake, and a crash ENDS the process (exit 2, explorer-crash.log next
            // to the profile) instead of a dialog nobody is there to click —
            // tools/kiosk/run-kiosk.ps1 is the watchdog that starts it again
            let kiosk =
                Array.contains "--kiosk" argv
                || (match profile.Renderer.TryGetValue "kiosk" with
                    | true, flag -> flag = "true"
                    | _ -> false)
            let monitor =
                match arg "--monitor" with
                | Some m -> MonitorTarget.parse m
                | None ->
                    match profile.Renderer.TryGetValue "monitor" with
                    | true, m -> MonitorTarget.parse m
                    | _ -> SingleMonitor 0
            // Telemetry (docs/monitoring-contract.md): --telemetry <dir> or renderer "telemetry"
            // (relative to the profile). Usage events, a heartbeat per minute, alarms — as JSONL
            // the monitor uploader ships. Off = a writer that does nothing.
            let telemetry =
                let dir =
                    match arg "--telemetry" with
                    | Some d -> Some d
                    | None ->
                        match profile.Renderer.TryGetValue "telemetry" with
                        | true, d when d <> "" -> Some(profile.ResolvePath d)
                        | _ -> None
                match dir with
                | Some d ->
                    let full = IO.Path.GetFullPath d
                    printfn $"telemetry: {full}"
                    Telemetry.Writer(full, "explorer")
                | None -> Telemetry.none
            if kiosk then
                let crashLog = IO.Path.Combine(profile.ProfileDirectory, "explorer-crash.log")
                let logCrash (ex: obj) =
                    try IO.File.AppendAllText(crashLog, $"{DateTime.Now:s} {ex}{Environment.NewLine}{Environment.NewLine}")
                    with _ -> ()
                    // The alarm carries the exception type only; the text stays in the local log
                    telemetry.Alarm("explorer_crash", [ "instance", box "explorer"; "type", box (match ex with :? exn as e -> e.GetType().Name | _ -> "unknown") ])
                Application.SetUnhandledExceptionMode UnhandledExceptionMode.ThrowException
                AppDomain.CurrentDomain.UnhandledException.Add(fun e -> logCrash e.ExceptionObject; Environment.Exit 2)
            Application.EnableVisualStyles()
            // Kiosk: native pixels on the big screen (no bitmap-stretching of a scaled desktop);
            // development keeps the system-aware default so the window looks normal on a laptop
            Application.SetHighDpiMode(if kiosk then HighDpiMode.PerMonitorV2 else HighDpiMode.SystemAware) |> ignore
            let swarm =
                match profile.Renderer.TryGetValue "journey" with
                | true, journey -> journey = "swarm"
                | _ -> false
            let windowed =
                Array.contains "--windowed" argv
                || (match profile.Renderer.TryGetValue "window" with
                    | true, mode -> mode = "windowed"
                    | _ -> false)
            // Sensor-service / conductor OSC (contract v0.2): --osc-port beats the profile's
            // renderer "oscPort"; neither = the wall runs on mouse/touch only
            let oscPort =
                match arg "--osc-port" with
                | Some port -> int port
                | None ->
                    match profile.Renderer.TryGetValue "oscPort" with
                    | true, port -> (match Int32.TryParse port with | true, v -> v | _ -> 0)
                    | _ -> 0
            let inputLog = Array.contains "--input-log" argv || Array.contains "--osc-log" argv
            // --tuner [poort]: the styling room, a web page with every theme.json knob and a live
            // frame, on localhost (default 7520); --tuner-lan also on this machine's address. The
            // profile can switch it on with renderer "tuner": "<poort>".
            let tunerPort =
                if Array.contains "--tuner" argv then
                    match arg "--tuner" with
                    | Some p when fst (Int32.TryParse p) -> int p
                    | _ -> 7520
                else
                    match profile.Renderer.TryGetValue "tuner" with
                    | true, p -> (match Int32.TryParse p with | true, v -> v | _ -> 0)
                    | _ -> 0
            let tunerLan = Array.contains "--tuner-lan" argv
            // The GPU (OpenGL) draws the wall unless --cpu or renderer "gpu": "false" says
            // otherwise; a machine without a usable OpenGL falls back to the CPU by itself
            let gpu =
                not (Array.contains "--cpu" argv)
                && (match profile.Renderer.TryGetValue "gpu" with
                    | true, flag -> flag <> "false"
                    | _ -> true)
            // How a select shows: "panel" (the side panel), "lift" (the item grows in place until
            // its text fits, for every input) or "lift-lidar" (the lift for the lidar's dwell only)
            let selectMethod =
                match arg "--select-method" with
                | Some m -> m
                | None ->
                    match profile.Renderer.TryGetValue "select" with
                    | true, m -> m
                    | _ -> "panel"
            // renderer "presence*": how the wall answers the radar — presenceDamping (s to settle;
            // higher = calmer), presenceLean (px per side), presenceZoom (fraction closer),
            // presenceHandover (proximity from which the lidar is in charge), presenceHold (s of
            // quiet after a gesture)
            let rendererFloat (key: string) (fallback: float32) =
                match profile.Renderer.TryGetValue key with
                | true, s ->
                    match Double.TryParse(s, Globalization.NumberStyles.Float, Globalization.CultureInfo.InvariantCulture) with
                    | true, v when v >= 0.0 -> float32 v
                    | _ -> fallback
                | _ -> fallback
            let d = PresenceSettings.defaults
            let presence =
                { Damping = rendererFloat "presenceDamping" d.Damping
                  Lean = rendererFloat "presenceLean" d.Lean
                  Zoom = rendererFloat "presenceZoom" d.Zoom
                  Handover = rendererFloat "presenceHandover" d.Handover
                  Hold = rendererFloat "presenceHold" d.Hold
                  // renderer "presenceZone": "halfWidth,yMin,yMax" in metres, as the radar's zone
                  Zone =
                    match profile.Renderer.TryGetValue "presenceZone" with
                    | true, v ->
                        let p = v.Split ',' |> Array.map (fun s -> Single.Parse(s.Trim(), Globalization.CultureInfo.InvariantCulture))
                        if p.Length = 3 then (p[0], p[1], p[2]) else d.Zone
                    | _ -> d.Zone }
            // renderer "articleBrowser": "true" reads a newspaper article on Delpher in the kiosk's own
            // window instead of the system browser (ArticleBrowser.fs); "articleBrowserIdle" seconds
            ArticleBrowser.enabled <-
                (match profile.Renderer.TryGetValue "articleBrowser" with
                 | true, v -> v.Trim().ToLowerInvariant() = "true"
                 | _ -> false)
            ArticleBrowser.idleSeconds <- float (rendererFloat "articleBrowserIdle" 120f)
            use form = new ExplorerForm(scene, searchProvider, profile.Name, profile.DefaultLayout,
                                        registry, profile.ResolvedBundlePath, swarm, windowed, oscPort, inputLog,
                                        kiosk, monitor, uiScale, gpu, selectMethod, profile.ProfileDirectory, loadWall, telemetry,
                                        stage, presence, tunerPort, tunerLan)
            Application.Run form
            0
