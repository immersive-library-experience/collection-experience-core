namespace CollectionKit.Explorer

open System
open System.Diagnostics
open System.Threading.Tasks
open System.Windows.Forms
open CollectionKit.Core
open CollectionKit.Journey
open CollectionKit.Explorer.Scene
open CollectionKit.Explorer.Theme
open SkiaSharp
open SkiaSharp.Views.Desktop

/// The interactive host: owns the MVU loop (a ~20-line dispatcher — all real logic is in the pure
/// Journey.update), translates WinForms input into Msgs, interprets Effects (search, open URL,
/// camera refits), and repaints via SkiaSharp. Swapping this form for a Fabulous shell later
/// changes nothing in Journey or Rendering.
///
/// One profile loaded end to end (Program.loadWall builds it): the wall the Explorer starts on,
/// and any wall a portal item opens.
type WallLoad =
    { Profile: ExplorerProfile; Scene: Scene; SearchProvider: ISearchProvider option; Registry: ProviderRegistry }

/// Kiosk plumbing: keep the display awake for as long as the wall runs (thread-affine — the
/// UI thread calls it once and lives as long as the process).
module private Kiosk =
    [<System.Runtime.InteropServices.DllImport("kernel32.dll")>]
    extern uint32 SetThreadExecutionState(uint32 esFlags)
    let private ES_CONTINUOUS = 0x80000000u
    let private ES_SYSTEM_REQUIRED = 0x00000001u
    let private ES_DISPLAY_REQUIRED = 0x00000002u
    let keepAwake () = SetThreadExecutionState(ES_CONTINUOUS ||| ES_SYSTEM_REQUIRED ||| ES_DISPLAY_REQUIRED) |> ignore

/// One finger the lidar sees on the glass, in logical pixels; `Up` starts its fade.
type LidarBlob = { X: float32; Y: float32; Seen: DateTime; Down: DateTime; Up: DateTime option }

/// How the wall answers the radar (renderer "presence*" in the profile): the visitor at a distance
/// steers the wall with their body; close enough to touch, the lidar takes over and the body
/// steers nothing any more.
type PresenceSettings =
    { Damping: float32    // s the sensor values take to settle (glow, focus line, lean)
      Lean: float32       // px the view leans towards where the visitor stands (per side)
      Zoom: float32       // fraction the view comes closer as they approach
      Handover: float32   // proximity (0 far .. 1 at the glass) from which the lidar is in charge
      Hold: float32       // s after any gesture that the body steers nothing
      /// the radar's zone in metres (half-width, nearest y, farthest y), as radar.<install>.json
      /// has it: places the OTHER persons (/person/{i}/pos) the way the service places the locked one
      Zone: float32 * float32 * float32 }

module PresenceSettings =
    let defaults = { Damping = 1.5f; Lean = 90f; Zoom = 0.06f; Handover = 0.85f; Hold = 20f; Zone = (1.2f, 0.3f, 2.5f) }

/// Which screen(s) the kiosk window covers — "--monitor N" (or renderer "monitor"): one
/// monitor by index as before, "span"/"all" for one window across every attached screen
/// (the videowall), or "0,1,2" for a window across just those screens.
type MonitorTarget =
    | SingleMonitor of int
    | SpanMonitors of int list // empty = every screen

module MonitorTarget =
    let parse (value: string) =
        match value.Trim().ToLowerInvariant() with
        | "span" | "all" -> SpanMonitors []
        | v when v.Contains "," ->
            let picks =
                v.Split ','
                |> Array.choose (fun p -> match Int32.TryParse(p.Trim()) with | true, i -> Some i | _ -> None)
                |> Array.toList
            match picks with
            | [] | [ _ ] -> SingleMonitor (picks |> List.tryHead |> Option.defaultValue 0)
            | _ -> SpanMonitors picks
        | v -> SingleMonitor (match Int32.TryParse v with | true, i -> i | _ -> 0)

    let describe = function
        | SingleMonitor i -> string i
        | SpanMonitors [] -> "span (alle schermen)"
        | SpanMonitors picks -> "span " + String.Join(",", picks)

    /// The desktop rectangle the kiosk window covers: one monitor's bounds, or the union of
    /// the chosen (or all) monitors — out-of-range indices clamp, duplicates collapse.
    let bounds (screens: Screen[]) target =
        let at i = screens[max 0 (min i (screens.Length - 1))]
        match target with
        | SingleMonitor i -> (at i).Bounds
        | SpanMonitors picks ->
            let chosen =
                match picks with
                | [] -> screens |> Array.toList
                | l -> l |> List.map at |> List.distinct
            chosen |> List.map (fun s -> s.Bounds) |> List.reduce (fun a b -> Drawing.Rectangle.Union(a, b))

/// The scene is mutable: a sync process (profile syncCommand) keeps rebaking the bundle, and
/// this form hot-swaps to the bigger collection whenever a bake lands — but only while the
/// visitor idles in the opening cloud, never mid-journey.
type ExplorerForm(initialScene: Scene, searchProvider: ISearchProvider option, profileName: string,
                  defaultLayout: string, registry: ProviderRegistry, bundlePath: string,
                  swarm: bool, windowed: bool, oscPort: int, inputLog: bool,
                  kiosk: bool, monitor: MonitorTarget, uiScale: float32, gpu: bool, selectMethod: string,
                  profileDirectory: string, loadWall: string -> WallLoad,
                  telemetry: Telemetry.Writer, initialStage: Stage, presence: PresenceSettings,
                  tunerPort: int, tunerLan: bool) as this =
    inherit Form(Text = $"CollectionKit Explorer — {profileName}",
                 ClientSize = Drawing.Size(1600, 1000),
                 StartPosition = FormStartPosition.CenterScreen,
                 KeyPreview = true,
                 BackColor = Drawing.Color.FromArgb(int backgroundColor.Red, int backgroundColor.Green, int backgroundColor.Blue))

    let surface = DrawingSurface.create gpu
    let skControl = surface.Control

    // As wide as the detail/side panel it floats above (the panel starts below it)
    let searchBox =
        new TextBox(Width = int (496f * uiScale), PlaceholderText = "zoeken (Ctrl+F)",
                    Font = new Drawing.Font("Segoe UI", 12f * uiScale),
                    Anchor = (AnchorStyles.Top ||| AnchorStyles.Right),
                    BackColor = Drawing.Color.FromArgb(30, 30, 45),
                    ForeColor = Drawing.Color.WhiteSmoke, BorderStyle = BorderStyle.FixedSingle)

    let mutable scene = initialScene
    let mutable searchProvider = searchProvider
    let mutable swarm = swarm
    let mutable defaultLayout = defaultLayout
    let mutable profileName = profileName
    let mutable profileDirectory = profileDirectory
    // Walls entered through a portal item (field "portal" = another profile, relative to the
    // current profile) stack up here; leaving a wall restores the one beneath exactly as left
    let mutable wallStack : (Scene * ISearchProvider option * bool * string * string * string * Model) list = []
    let mutable enterPortalRef : string -> unit = ignore
    let mutable leaveWallRef : unit -> unit = ignore
    let mutable returnChip : SKRect option = None
    let mutable layouts = scene.Bundle.Layouts.Keys |> List.ofSeq

    // The wall works in a LOGICAL viewport: physical pixels / uiScale. The paint handler scales
    // the canvas up and every input coordinate is scaled down, so on a 4K kiosk with uiScale
    // 1.5 the chrome (labels, chips, the tijdsnede) is 1.5× bigger while nothing else changes.
    let viewW () = float32 this.ClientSize.Width / uiScale
    let viewH () = float32 this.ClientSize.Height / uiScale

    let homeCameraFor (layoutName: string) =
        Scene.cameraFor scene layoutName (viewW ())
                        (viewH ()) (Cloud None)

    let mutable model =
        Journey.init layouts defaultLayout Camera.initial

    let mutable dragging = false
    let mutable dragMoved = 0f
    let mutable lastMouse = Drawing.Point.Empty
    // Kiosk: the pointer disappears a few seconds after the mouse stops (touch never shows one;
    // WM_POINTER touch input bypasses the mouse events entirely)
    let mutable lastMouseMove = DateTime.UtcNow
    let mutable cursorHidden = false

    // Chrome fade-in for the Reading stage (the original's storyboard feel, ~0.6 s); a
    // short-lived timer keeps invalidating until the fade completes
    let mutable chromeSince = DateTime.MinValue
    let fadeTimer = new Timer(Interval = 30)

    let chromeAlphaNow () =
        match model.Stage with
        | Reading _ -> min 1f (float32 (DateTime.UtcNow - chromeSince).TotalSeconds / 0.6f)
        | _ -> 1f

    // ── Live subset Sammon in the network stage ───────────────────────────────
    // The sunflower opening arrangement animates into the subset's TRUE pairwise-distance
    // arrangement (exact cosine on ≤300 works — the accurate second stage at any collection
    // size), recreating the original's live NLM look on every network hop.
    let mutable networkAnimation : System.Threading.CancellationTokenSource option = None

    let stopNetworkAnimation () =
        networkAnimation |> Option.iter (fun cts -> cts.Cancel())
        networkAnimation <- None

    let startNetworkAnimation (item: int) =
        stopNetworkAnimation ()
        match NetworkAnimation.sessionFor registry scene model.LayoutName item with
        | None -> () // no animated provider plugged in — the sunflower arrangement stands
        | Some (session, subset, network, reference) ->
            let cts = new System.Threading.CancellationTokenSource()
            networkAnimation <- Some cts
            System.Threading.Tasks.Task.Run(fun () ->
                let mutable germinating = true
                while germinating && not cts.Token.IsCancellationRequested do
                    germinating <- session.Step 5
                    NetworkAnimation.writeBack session subset network reference
                    this.BeginInvoke(fun () -> skControl.Invalidate()) |> ignore
                    System.Threading.Thread.Sleep 30 // ≈30 fps pacing — subset steps are fast
            ) |> ignore

    // ── Attract-mode (etalage) ────────────────────────────────────────────────
    // Na een minuut zonder aanraking drijft de camera traag door de collectie en licht
    // af en toe één kaart fullscreen uit (ShowCase). De attract-loop is een spookbezoeker:
    // hij stuurt gewone Msgs, dus alle journey-regels blijven gelden. Elke echte input
    // geeft de bezoeker meteen de macht terug — precies over wat er dan op het scherm staat.
    // COLLECTIONKIT_ATTRACT_AFTER (seconds) shortens the idle wait for a test; COLLECTIONKIT_ATTRACT=1 runs attract mode in a window too
    let attractAfter =
        match Double.TryParse(Environment.GetEnvironmentVariable "COLLECTIONKIT_ATTRACT_AFTER", Globalization.NumberStyles.Float, Globalization.CultureInfo.InvariantCulture) with
        | true, s when s > 0.0 -> TimeSpan.FromSeconds s
        | _ -> TimeSpan.FromSeconds 60.0
    let attractRandom = Random()
    let mutable lastInteraction = DateTime.UtcNow
    let mutable attractActive = false
    let mutable attractCardUntil = DateTime.MinValue
    let mutable attractNextCardAt = DateTime.MinValue
    let mutable attractLiftUntil = DateTime.MinValue   // the attract lift open until then
    // what the wall brought forward last (the guide, the attract lift): events and iconic albums
    // take turns, so the walk through time is not a string of headlines
    let mutable forwardLastKind = ""
    let otherKindFirst (kindOf: int -> string) (ordered: int list) =
        // after an event an album (a movement card only when no album is within reach), after
        // anything else an event; the best of that kind in `ordered` (importance first)
        let first kind = ordered |> List.tryFind (fun i -> kindOf i = kind)
        let pick =
            if forwardLastKind = "news" then first "album" |> Option.orElse (first "movement")
            else first "news"
        defaultArg pick (List.head ordered)
    let mutable attractHomeStepAt = DateTime.MinValue
    let mutable attractDriftAngle = 0.0

    // Who is interacting (for the usage events) and the visitor session: a gap longer than the
    // attract delay separates sessions — counters and durations only, nobody is identified
    let mutable oscHeartbeatSeen : unit -> unit = ignore
    let mutable lastInputSource = "touch"
    let mutable sessionStart : DateTime option = None
    let mutable sessionSelects = 0
    let endSession (at: DateTime) =
        match sessionStart with
        | Some s ->
            telemetry.Event("session_end", [ "dur_s", box (int (at - s).TotalSeconds); "selects", box sessionSelects ])
            sessionStart <- None
        | None -> ()
    let noteInteraction () =
        let now = DateTime.UtcNow
        if now - lastInteraction > attractAfter then
            endSession lastInteraction
            sessionStart <- Some now
            sessionSelects <- 0
            telemetry.Event("session_start", [ "via", box lastInputSource ])
        lastInteraction <- now
        attractActive <- false

    // ── MVU loop ──────────────────────────────────────────────────────────────
    // The camera never loses the wall: after a pan or zoom the viewport centre stays inside the
    // wall's bounds (plus a small margin) and the zoom stays between 0.45x and 8x the opening
    // view. Applies to hands, touch, mouse, flick inertia and the presence spring alike.
    let clampCamera (cam: Camera) =
        let pos = Scene.positionsFor scene model.LayoutName model.Stage
        if pos.Length = 0 then cam
        else
            let minX, minY, maxX, maxY = Scene.bounds pos
            let w, h = viewW (), viewH ()
            let home = max 1e-4f model.HomeCamera.Zoom
            let zoom = max (home * 0.45f) (min (home * 8f) cam.Zoom)
            let cx, cy = Camera.screenToWorld cam (w / 2f, h / 2f)
            let mx, my = (maxX - minX) * 0.12f + 40f, (maxY - minY) * 0.12f + 40f
            let cx = max (minX - mx) (min (maxX + mx) cx)
            let cy = max (minY - my) (min (maxY + my) cy)
            { Zoom = zoom; OffsetX = w / 2f - cx * zoom; OffsetY = h / 2f - cy * zoom }

    let rec dispatch (msg: Msg) =
        let before = model.Stage
        // a real move of the wall (a finger, the wheel - not the radar's nudge or the attract
        // drift, which are fractions of a pixel) or a change of stage ends the lift
        (match msg with
         | PanBy(dx, dy) when abs dx + abs dy > 3f -> Rendering.Lift.releaseUnlessGuided ()
         | ZoomAt(factor, _, _) when abs (factor - 1f) > 0.02f -> Rendering.Lift.releaseUnlessGuided ()
         | ShowCase _ | GoBack | ShowNetwork _ | Activate _ -> Rendering.Lift.release ()
         | _ -> ())
        let updated, effects = Journey.update msg model
        model <- updated
        (match msg, model.Stage with
         | (PanBy _ | ZoomAt _), Cloud _ -> model <- { model with Camera = clampCamera model.Camera }
         | _ -> ())
        // Entering Reading starts the chrome fade; the search box only belongs to the cloud
        (match model.Stage, before with
         | Reading _, Reading _ -> ()
         | Reading _, _ -> chromeSince <- DateTime.UtcNow; fadeTimer.Start()
         | _ -> ())
        // Leaving a network cloud stops its subset animation (positions freeze where they are)
        (match before, model.Stage with
         | Cloud(Some _), Cloud(Some _) -> ()
         | Cloud(Some _), _ -> stopNetworkAnimation ()
         | _ -> ())
        // Fullscreen stages show the cached rendition immediately and swap in the
        // full-resolution download as soon as it lands
        let prefetchHiRes item =
            (Scene.ensureHiRes scene item)
                .ContinueWith(fun (fetch: Task<bool>) ->
                    if fetch.Status = TaskStatus.RanToCompletion && fetch.Result then
                        this.BeginInvoke(fun () -> skControl.Invalidate()) |> ignore)
            |> ignore
        (match model.Stage with
         | Immersed item | Reading item -> prefetchHiRes item
         | Cloud(Some item) when scene.Bundle.Items[item].Kind = "artwork" ->
             prefetchHiRes item // a lane wall's tijdsnede shows the work large
         | Cloud _ -> ())
        searchBox.Visible <- not kiosk && (match model.Stage with Cloud _ -> true | _ -> false) // a kiosk has no keyboard
        effects |> List.iter interpret
        skControl.Invalidate()

    and interpret (effect: Effect) =
        match effect with
        | RunSearch query ->
            match searchProvider with
            | Some provider ->
                let searched = query
                Task.Run(fun () ->
                    let hits = provider.Search(searched, 100) |> Seq.map (fun h -> h.ItemIndex) |> List.ofSeq
                    this.BeginInvoke(fun () ->
                        // Ignore results for queries the user has already typed past
                        if model.SearchQuery = searched then dispatch (SearchCompleted hits))
                    |> ignore)
                |> ignore
            | None -> ()
        | OpenItemUrl itemIndex ->
            let url = scene.Bundle.Items[itemIndex].Url
            if url <> "" then
                // the whole newspaper article is read on Delpher itself (the KB's link-through):
                // in the kiosk's own window when the profile says so, else in the system browser
                if ArticleBrowser.enabled && ArticleBrowser.isAllowed url then
                    telemetry.Event("article_read", [ "item", box scene.Bundle.Items[itemIndex].Id; "via", box lastInputSource ])
                    ArticleBrowser.show this url (fun () -> skControl.Invalidate())
                else
                    Process.Start(ProcessStartInfo(url, UseShellExecute = true)) |> ignore
        | RefitCamera focus ->
            // On a time-pinned layout the timeline stays put: no camera jump, no re-layout —
            // the side panel alone carries the selection
            if not (Scene.timePinned model.LayoutName) then
                model <- { model with
                             Camera = Scene.cameraFor scene model.LayoutName
                                          (viewW ())
                                          (viewH ()) (Cloud focus) }
                focus |> Option.iter startNetworkAnimation

    let positionsNow () = Scene.positionsFor scene model.LayoutName model.Stage
    let baseSizeNow () = Scene.baseItemSizeFor scene model.LayoutName
    let visibleNow () = Scene.visibleFor scene model.LayoutName model.Stage model.SearchResults (float (model.Camera.Zoom / max 1e-4f model.HomeCamera.Zoom))
    let depthScaleNow () =
        match model.Stage with
        | Cloud(Some _) when not (Scene.timePinned model.LayoutName) -> Array.empty
        | _ -> Scene.depthScaleFor scene model.LayoutName

    let inCloud () = match model.Stage with Cloud _ -> true | _ -> false

    let hitAt (point: float32 * float32) =
        Rendering.hitTest model scene (baseSizeNow ()) (positionsNow ()) (depthScaleNow ()) (visibleNow ()) point

    let itemLabel (hit: int option) = match hit with Some i -> string i | None -> "none"

    /// The lift (Rendering.Lift): the item grows in place until its text fits, its neighbours
    /// make room. The selection method "lift" uses it for every tap, "lift-lidar" only for the
    /// lidar's dwell (a finger on the glass still opens the panel), "panel" never.
    let liftItem (i: int) =
        let h0 = Rendering.unliftedHeight model.Camera model.HomeCamera.Zoom (baseSizeNow ()) scene (depthScaleNow ()) i
        Rendering.Lift.set i (Rendering.liftTargetFor scene i h0 (int (viewW ())) (int (viewH ())))
        if inputLog then printfn $"lift: item {i} ({scene.Bundle.Items[i].Title}) via {lastInputSource}"
    let selectByLift () = selectMethod = "lift" || (selectMethod = "lift-lidar" && lastInputSource = "lidar")
    /// the same lift, but the wall's own (attract mode, the guide): a pan does not end it
    let liftItemGuided (i: int) =
        let h0 = Rendering.unliftedHeight model.Camera model.HomeCamera.Zoom (baseSizeNow ()) scene (depthScaleNow ()) i
        Rendering.Lift.setGuided i (Rendering.liftTargetFor scene i h0 (int (viewW ())) (int (viewH ())))
    // the lift-and-dwell wall shows its fullscreen story without the small controls (see tapAt)
    do Rendering.Lift.minimalChrome <- (selectMethod = "lift" || selectMethod = "lift-lidar")
    // the KB's 200 x 200 device pixels for a protected article's page thumbnail, in logical pixels
    do Rendering.Rights.thumbMax <- 200f / uiScale
    do Rendering.Rights.deviceScale <- uiScale

    /// The primary gesture at a screen point — one path for mouse taps, touch and sensor selects.
    let tapAt (point: float32 * float32) =
        match model.Stage with
        | Reading item when selectByLift () ->
            // The lift-and-dwell wall: the story came up in one step; a tap on the QR or the link
            // reads the whole article on Delpher, a tap anywhere else closes the story
            match Rendering.hitTestChrome point with
            | Some Rendering.ChromeOpenUrl -> dispatch (Activate item)
            | _ -> dispatch GoBack
        | Reading item ->
            // Chrome first (icons, QR, link); taps outside it fold the story away
            match Rendering.hitTestChrome point with
            | Some Rendering.ChromeBack -> dispatch GoBack
            | Some Rendering.ChromeNetwork -> dispatch (ShowNetwork item)
            | Some Rendering.ChromeOpenUrl -> dispatch (Activate item)
            | Some Rendering.ChromePanel | Some Rendering.ChromeImmerse | Some Rendering.ChromePortal -> ()
            | None -> dispatch (Tap None)
        | Immersed _ ->
            dispatch (Tap None) // any tap reveals the story
        | Cloud _ when (match returnChip with Some chip -> chip.Contains(fst point, snd point) | None -> false) ->
            leaveWallRef () // the "back to the previous wall" chip
        | Cloud _ ->
            // The swarm side panel's QR/link first, then facets, then the cloud
            match Rendering.hitTestChrome point, model.Stage with
            | Some Rendering.ChromeOpenUrl, Cloud(Some focusItem) -> dispatch (Activate focusItem)
            | Some Rendering.ChromePortal, Cloud(Some focusItem) ->
                (match scene.Bundle.Items[focusItem].Fields.TryGetValue "portal" with
                 | true, portal when portal <> "" -> enterPortalRef portal
                 | _ -> ())
            | Some Rendering.ChromeBack, Cloud(Some _) -> dispatch GoBack   // a panel's close ring
            | Some Rendering.ChromeImmerse, Cloud(Some focusItem) ->
                telemetry.Event("item_showcase", [ "item", box scene.Bundle.Items[focusItem].Id; "via", box lastInputSource ])
                dispatch (ShowCase focusItem) // panel image: fullscreen
            | Some Rendering.ChromePanel, _ -> ()                         // taps on a panel stay there
            | _ ->
                match Rendering.hitTestFacets point with
                | Some facetValue ->
                    if facetValue <> "" then telemetry.Event("thread_select", [ "thread", box facetValue ])
                    searchBox.Text <- facetValue // facet = search shortcut
                | None ->
                    let hit = hitAt point
                    hit |> Option.iter (fun i ->
                        sessionSelects <- sessionSelects + 1
                        telemetry.Event("item_select", [ "item", box scene.Bundle.Items[i].Id; "via", box lastInputSource ]))
                    if inputLog then printfn $"tap: ({fst point:F0},{snd point:F0}) -> item {itemLabel hit}, method {selectMethod}, via {lastInputSource}, stage {model.Stage}"
                    match hit with
                    | Some i when selectByLift () && model.Stage = Cloud None ->
                        // the lift instead of the panel; a tap on the lifted item itself is the
                        // click-through: the work fullscreen WITH its story and QR at once — a
                        // sleeve or a printed article never fills the width, so nothing is hidden
                        // by the margin (the two steps, work first, are the museum's)
                        if Rendering.Lift.isLifted i then
                            telemetry.Event("item_showcase", [ "item", box scene.Bundle.Items[i].Id; "via", box lastInputSource ])
                            Rendering.Lift.release ()
                            dispatch (ShowCase i)
                            dispatch (Tap None)   // Immersed → Reading: the story beside the work
                        else
                            liftItem i
                            Sound.select (if scene.Bundle.Items[i].Date.HasValue then Some scene.Bundle.Items[i].Date.Value.Year else None) Theme.soundVolume
                    | _ ->
                        Rendering.Lift.release ()
                        dispatch (Tap hit)

    // ── Sensor-service → Msgs (OSC, contract v0.2) ────────────────────────────
    // Hands and the radar speak the same intent vocabulary the mouse does; the mapping below
    // is the whole "conductor" of the .NET wall. Cursor coordinates arrive normalised to the
    // visitor's view (0..1) and become screen pixels here. Runs on the UI thread.
    let handCursors : (float32 * float32 * DateTime) option[] = Array.create 2 None
    let mutable dwellProgress = 0f
    let mutable zoomScaleLast = 1f
    let mutable engageState = "idle"
    let oscDragGain = 1.15f // a hand crossing the interaction box pans a little more than a screen
    let oscZoomGain = 0.55f // two-hand zoom: the hands' distance ratio, damped (ratio ** gain)

    // ── Presence (radar) ──────────────────────────────────────────────────────
    // Before anyone touches anything the wall already notices them: the view leans a little
    // towards where they stand and comes slightly closer as they approach, a warm glow marks
    // their place along the bottom edge, and an attract card folds away for them. All of it is
    // spring-smoothed and tiny — atmosphere, not control — and it fades out when the radar
    // stops reporting.
    let mutable presenceLateral = 0.5f      // 0..1 along the window, as the sensor last said
    let mutable presenceProximity = 0f      // 0 far .. 1 near, as the sensor last said
    // What everything draws and leans on: the sensor values low-passed with time constant
    // presenceDamping (s, renderer "presenceDamping", default 1.5). A radar wanders a few cm even
    // when the visitor stands still; undamped, the glow, the focus line and the chosen work followed it.
    let mutable presenceLateralS = 0.5f
    let mutable presenceProximityS = 0f
    // ... and lightly smoothed (0.1 s): the column follows the visitor at once, so they see they
    // are seen; the steering, the zoom, the lens and the guide follow the damped values
    let mutable presenceLateralF = 0.5f
    let mutable presenceProximityF = 0f
    let mutable presenceSeen = DateTime.MinValue
    let mutable leanNow = 0f                // px currently applied to the camera
    let mutable zoomNow = 1f                // zoom factor currently applied
    let mutable presenceFrames = 0
    let leanMax = presence.Lean
    let zoomMax = presence.Zoom
    let presenceFresh () = (DateTime.UtcNow - presenceSeen).TotalSeconds < 1.5
    // The hand-over: within reach of the glass (proximity ≥ Handover), or for Hold seconds after
    // any gesture, the body steers nothing — the lidar and the touch screen do. The lean, the
    // zoom and the focus line hold their breath; the glow dims to a trace. Released again a step
    // back (hysteresis 0.1) once the gestures have stopped for Hold seconds.
    let mutable presenceHanded = false
    let mutable presenceLevel = 1f          // 0..1: how much the body steers right now (eased)
    let mutable presenceWhy = "body steers" // for the log: what the body steers, or why not
    // P held down: a visitor at the mouse (lateral from x, proximity from y: bottom = at the
    // glass), for trying the column, the lens, the guide and the stream light without a radar
    let mutable presenceByKey = false
    // ── The others (radar): every tracked person that is not the locked user gets a thinner
    //    column of their own and the wave, and steers nothing (docs/beeldengeluid-human-joystick.md §3.6)
    let persons = Collections.Generic.Dictionary<int, float32 * float32 * DateTime>()   // slot -> raw lateral, proximity, seen
    let personsS = Collections.Generic.Dictionary<int, float32 * float32>()             // slot -> smoothed
    let mutable presenceUser = -1           // the service's /engage/user: the one that steers
    let personPlace (x: float32) (y: float32) =
        let halfW, yMin, yMax = presence.Zone
        let lateral = (x + halfW) / (2f * halfW)
        let proximity = 1f - (y - yMin) / max 0.1f (yMax - yMin)
        if abs x <= halfW * 1.15f && y >= yMin * 0.5f && y <= yMax * 1.15f then Some(max 0f (min 1f lateral), max 0f (min 1f proximity)) else None

    // ── Focus line (radar) ────────────────────────────────────────────────────
    // What passers-by find out by themselves is that where they stand controls something, and
    // that standing still is rewarded (docs/beeldengeluid-gebaren-onderzoek.md). So a line of
    // light follows the visitor along the window, the work hanging there lights up, and once
    // they stand still it gets its caption: content before anything is touched. A little later
    // a fingertip shows the swipe, at the place where it has to be made; it stays away once the
    // visitor has made a gesture of their own.
    let mutable focusStill : Focus.Still option = None
    let mutable focusItem : int option = None        // picked by the line; Hovered follows it
    let mutable focusCaption = 0f                    // 0..1, fades in once the visitor stands still
    let mutable focusCaptionLogged : int option = None
    let mutable swipeHintLogged = false
    let mutable lastGestureAt = DateTime.MinValue    // touch, lidar, hands or mouse: they know how it works
    let captionAfter = 0.7                           // seconds of standing still
    let hintAfter = 2.5
    let hintQuietAfterGesture = 20.0
    // the tour (Tour.fs) waits for hands-on quiet: a touch, the lidar, a hand, a click, the wheel
    // or a key - not the radar, and not a mouse that only moves
    let mutable tourTouchedAt = DateTime.UtcNow
    let noteGesture () =
        lastGestureAt <- DateTime.UtcNow
        tourTouchedAt <- DateTime.UtcNow

    let mutable cursorFrames, dragFrames, zoomFrames = 0, 0, 0 // continuous streams, summarised in the log

    let oscEvent (m: OscMessage) (mapped: string) =
        if inputLog then printfn $"osc <- {Osc.format m}  -> {mapped}"

    // /pointer/* contacts (the lidar touch plane): the Touch engine is defined further down, so the
    // OSC handler calls through this hook. Logical pixels, like every other input.
    let mutable remoteContact : Touch.Phase -> uint32 -> float32 -> float32 -> unit = fun _ _ _ _ -> ()

    // ── The lidar's finger on the glass, as a gold light ──────────────────────
    // What the TU Delft wall taught about a sensor cursor: show it the moment there is a detection,
    // let it go with a short fade (~0.3 s) the moment there is none, never leave a dot parked, and
    // keep the last place only internally. The light lands with a small bloom on Down, follows the
    // stream between the revolutions, and dies away after Up (or when the stream goes quiet).
    let lidarBlobs = Collections.Generic.Dictionary<uint32, LidarBlob>()
    let blobFadeSeconds = 0.3
    let blobQuietSeconds = 0.5
    let noteLidar (phase: Touch.Phase) (id: uint32) (x: float32) (y: float32) =
        let now = DateTime.UtcNow
        match phase with
        | Touch.Down -> lidarBlobs[id] <- { X = x; Y = y; Seen = now; Down = now; Up = None }
        | Touch.Move ->
            match lidarBlobs.TryGetValue id with
            | true, b -> lidarBlobs[id] <- { b with X = x; Y = y; Seen = now }
            | _ -> lidarBlobs[id] <- { X = x; Y = y; Seen = now; Down = now; Up = None }
        | Touch.Up ->
            match lidarBlobs.TryGetValue id with
            | true, b -> lidarBlobs[id] <- { b with X = x; Y = y; Seen = now; Up = Some now }
            | _ -> ()
        skControl.Invalidate()

    let onOsc (m: OscMessage) =
        let w, h = viewW (), viewH ()
        if m.Address = "/sensors/heartbeat" then oscHeartbeatSeen () // feeds the ops heartbeat's osc_age_s
        match m.Address with
        | "/engage/state" ->
            let state = Osc.stringAt 0 m
            let arrived = engageState = "idle" && state <> "idle"
            engageState <- state
            if state = "idle" then
                // Nobody there: let attract mode resume soon instead of after the full minute
                let soon = DateTime.UtcNow - attractAfter + TimeSpan.FromSeconds 8.0
                if lastInteraction > soon then lastInteraction <- soon
            else noteInteraction ()
            // Someone walked up while an attract card filled the screen: fold it away so the
            // collection greets them, ready to be touched
            let wokeFromCard =
                arrived && attractCardUntil > DateTime.UtcNow
                && (match model.Stage with Immersed _ -> true | _ -> false)
            if wokeFromCard then
                attractCardUntil <- DateTime.MinValue
                dispatch GoBack
            oscEvent m (if wokeFromCard then $"engagement {state} (attract card folded away)" else $"engagement {state}")
        | "/engage/lateral" ->
            presenceLateral <- Osc.floatAt 0 m
            presenceSeen <- DateTime.UtcNow
            noteInteraction ()
        | "/engage/proximity" ->
            presenceProximity <- Osc.floatAt 0 m
            presenceSeen <- DateTime.UtcNow
            presenceFrames <- presenceFrames + 1
            if inputLog && presenceFrames % 30 = 1 then
                let who = presenceWhy
                printfn $"presence: lateral {presenceLateral:F2} proximity {presenceProximity:F2} -> lean {leanNow:F0}px zoom {zoomNow:F3} ({who})"
        | "/hand/0/present" | "/hand/1/present" ->
            let slot = if m.Address[6] = '0' then 0 else 1
            let present = Osc.intAt 0 m = 1
            if not present then
                handCursors[slot] <- None
                if slot = 0 && inCloud () then dispatch (Hover None)
            let word = if present then "present" else $"gone ({cursorFrames} cursor, {dragFrames} drag, {zoomFrames} zoom frames verwerkt)"
            if not present && slot = 0 then
                cursorFrames <- 0; dragFrames <- 0; zoomFrames <- 0
            oscEvent m $"hand {slot} {word}"
            skControl.Invalidate()
        | "/hand/0/cursor" | "/hand/1/cursor" ->
            let slot = if m.Address[6] = '0' then 0 else 1
            let x, y = Osc.floatAt 0 m * w, Osc.floatAt 1 m * h
            handCursors[slot] <- Some(x, y, DateTime.UtcNow)
            cursorFrames <- cursorFrames + 1
            noteInteraction ()
            if slot = 0 && inCloud () then dispatch (Hover(hitAt (x, y))) else skControl.Invalidate()
        | "/intent/dwell" ->
            dwellProgress <- Osc.floatAt 0 m
            skControl.Invalidate()
        | "/intent/grab" ->
            noteInteraction ()
            let phase = if Osc.intAt 0 m = 1 then "begin" else "end"
            let slot = Osc.intAt 1 m
            oscEvent m $"grab {phase} slot {slot}"
        | "/intent/drag" ->
            // The primary hand pans; the secondary hand only ever drags as half of a zoom
            if Osc.intAt 4 m = 0 && inCloud () then
                noteInteraction ()
                noteGesture ()
                dragFrames <- dragFrames + 1
                dispatch (PanBy(Osc.floatAt 0 m * w * oscDragGain, Osc.floatAt 1 m * h * oscDragGain))
        | "/intent/select" ->
            lastInputSource <- "hand"
            noteInteraction ()
            noteGesture ()
            let px, py = Osc.floatAt 0 m * w, Osc.floatAt 1 m * h
            oscEvent m $"tap at ({px:F0},{py:F0}) -> item {itemLabel (hitAt (px, py))}"
            tapAt (px, py)
        | "/intent/zoom_active" ->
            zoomScaleLast <- 1f
            oscEvent m (if Osc.intAt 0 m = 1 then "zoom begin" else "zoom end")
        | "/intent/zoom" ->
            // The service sends the scale since zoom start; the camera wants per-step factors
            let scale = max 0.05f (Osc.floatAt 0 m)
            let factor = exp (log (scale / zoomScaleLast) * oscZoomGain)
            zoomScaleLast <- scale
            if inCloud () then
                noteInteraction ()
                zoomFrames <- zoomFrames + 1
                dispatch (ZoomAt(factor, Osc.floatAt 1 m * w, Osc.floatAt 2 m * h))
        | "/intent/swipe" ->
            noteInteraction ()
            let dir = float32 (Osc.intAt 0 m)
            let way = if dir > 0f then "right" else "left"
            oscEvent m $"swipe {way}"
            telemetry.Event("swipe", [ "dir", box (Osc.intAt 0 m); "via", box "hand" ])
            if inCloud () then dispatch (PanBy(dir * 0.35f * w, 0f))
        | "/pointer/down" | "/pointer/move" | "/pointer/up" ->
            match PointerInput.tryParse m with
            | Some(phase, id, u, v) ->
                if phase <> Touch.Move then oscEvent m $"pointer {phase} at ({u * w:F0},{v * h:F0})"
                remoteContact phase id (u * w) (v * h)
            | None -> ()
        | "/sensors/heartbeat" when inputLog ->
            printfn $"osc <- {Osc.format m}"
        | "/engage/user" -> presenceUser <- Osc.intAt 0 m
        | address when address.StartsWith "/person/" && address.EndsWith "/pos" ->
            // /person/{i}/pos x y (metres, 0-centred): the others' columns; the locked user comes
            // through /engage/lateral|proximity (smoothed by the service and by us)
            match Int32.TryParse(address.Substring(8, address.Length - 12)) with
            | true, slot ->
                match personPlace (Osc.floatAt 0 m) (Osc.floatAt 1 m) with
                | Some(lateral, proximity) -> persons[slot] <- (lateral, proximity, DateTime.UtcNow)
                | None -> persons.Remove slot |> ignore
            | _ -> ()
        | address when address.StartsWith "/person/" && address.EndsWith "/present" ->
            if Osc.intAt 0 m = 0 then
                match Int32.TryParse(address.Substring(8, address.Length - 16)) with
                | true, slot -> persons.Remove slot |> ignore; personsS.Remove slot |> ignore
                | _ -> ()
        | _ -> () // /hand/*/pinch|gesture: not used by this host yet

    // ── Touch → Msgs ──────────────────────────────────────────────────────────
    // Raw contacts come from the TouchSurface (WM_POINTER); the pure Touch engine turns them into
    // gestures. One finger pans and flicks into an inertial glide, two fingers pinch-zoom around
    // their midpoint, a tap selects (same path as the mouse and the sensors), a long press pulls
    // a work fullscreen — deliberately no "open URL" gesture on a wall.
    let clock = Stopwatch.StartNew()
    let mutable touch = Touch.initial
    let mutable inertia = (0f, 0f)
    let mutable touchPanFrames, touchZoomFrames = 0, 0
    let inertiaTimer = new Timer(Interval = 16)

    let stopInertia () =
        inertia <- (0f, 0f)
        inertiaTimer.Stop()

    /// One step of the flick's coasting, by the time since the previous one — called by the
    /// timer and by the frame, whichever comes first (while the wall animates the frame does;
    /// see `inputTick`).
    let mutable inertiaLast = 0.0
    let inertiaStep () =
        let now = clock.Elapsed.TotalSeconds
        let dt = float32 (min 0.1 (now - inertiaLast))
        inertiaLast <- now
        let vx, vy = inertia
        if sqrt (vx * vx + vy * vy) < 30f || not (inCloud ()) then stopInertia ()
        elif dt > 0f then
            dispatch (PanBy(vx * dt, vy * dt))
            let decay = float32 Theme.flickDecay ** (dt / 0.016f)
            inertia <- (vx * decay, vy * decay)

    // ── The pan, damped: a finger's (or the lidar's) pan deltas pile up in a pending amount
    //    that the wall covers with a lag (panFollow per 16 ms) and never faster than panMaxStep
    //    per 16 ms, so a wild move spreads over frames instead of throwing the wall; one delta
    //    that no finger makes (panJumpReject) is a ghost point or an id swap and is dropped ──
    let mutable panPending = (0f, 0f)
    let mutable panRejected = 0
    let panPush (dx: float32) (dy: float32) =
        if sqrt (dx * dx + dy * dy) > float32 Theme.panJumpReject then
            panRejected <- panRejected + 1
            if inputLog then printfn $"touch: pan of {sqrt (dx * dx + dy * dy):F0} px in one step dropped (panJumpReject {Theme.panJumpReject:F0})"
        else
            let px, py = panPending
            panPending <- (px + dx, py + dy)
    /// one frame of the wall following the finger, by the ms since the previous frame
    let panStep (sinceLastMs: float) =
        let px, py = panPending
        let len = sqrt (px * px + py * py)
        if len < 0.2f then panPending <- (0f, 0f)
        elif inCloud () then
            let frames = float32 (max 0.25 (min 6.0 (sinceLastMs / 16.0)))
            let share = 1f - (1f - float32 Theme.panFollow) ** frames
            let step = min (len * share) (float32 Theme.panMaxStep * frames)
            let sx, sy = px * step / len, py * step / len
            dispatch (PanBy(sx, sy))
            panPending <- (px - sx, py - sy)
        else panPending <- (0f, 0f)

    let applyTouch (output: Touch.Output) =
        match output with
        // Once the dwell has become a selection, the finger that made it may leave at a slant:
        // no pan, zoom or flick from it until it is gone (the engine keeps LongPressFired up
        // while any of those contacts is down)
        | Touch.Pan _ | Touch.Zoom _ | Touch.Flick _ when touch.LongPressFired -> ()
        | Touch.Pan(dx, dy) ->
            if inCloud () then
                touchPanFrames <- touchPanFrames + 1
                panPush dx dy
        | Touch.Zoom(factor, cx, cy) ->
            if inCloud () then
                touchZoomFrames <- touchZoomFrames + 1
                dispatch (ZoomAt(factor, cx, cy))
        | Touch.Tap(x, y) ->
            if inputLog then printfn $"touch: tap at ({x:F0},{y:F0}) -> item {itemLabel (hitAt (x, y))}"
            tapAt (x, y)
        | Touch.LongPress(x, y) ->
            // The lidar's finger held still in the plane is the dwell: it selects, like a tap. Only
            // a finger pressed on the glass pulls a work fullscreen.
            let viaLidar = touch.Contacts |> List.exists (fun c -> c.Id >= PointerInput.idBase)
            if viaLidar then
                if inputLog then printfn $"touch: dwell at ({x:F0},{y:F0}) -> item {itemLabel (hitAt (x, y))}"
                tapAt (x, y)
            elif inCloud () then
                let hit = hitAt (x, y)
                if inputLog then printfn $"touch: long-press at ({x:F0},{y:F0}) -> item {itemLabel hit}"
                hit |> Option.iter (fun i -> telemetry.Event("item_showcase", [ "item", box scene.Bundle.Items[i].Id; "via", box "touch" ]))
                hit |> Option.iter (ShowCase >> dispatch)
        | Touch.Flick(vx, vy) ->
            if inCloud () then
                if inputLog then printfn $"touch: flick {sqrt (vx * vx + vy * vy):F0} px/s"
                telemetry.Event("swipe", [ "dir", box (if vx < 0f then -1 else 1); "via", box "touch" ])
                // capped: the lidar's last samples before the finger leaves can be wild
                let speed = sqrt (vx * vx + vy * vy)
                let cap = float32 Theme.flickMaxSpeed
                let vx, vy = if cap > 0f && speed > cap then vx * cap / speed, vy * cap / speed else vx, vy
                inertia <- (vx, vy)
                inertiaLast <- clock.Elapsed.TotalSeconds
                inertiaTimer.Start()
        | Touch.Fingers n ->
            if inputLog then
                if n = 0 then printfn $"touch: fingers 0 ({touchPanFrames} pan, {touchZoomFrames} zoom frames)"
                else printfn $"touch: fingers {n}"
            if n = 0 then
                touchPanFrames <- 0
                touchZoomFrames <- 0

    let mutable pointerWatch = PointerInput.empty
    let isLidar (id: uint32) = id >= PointerInput.idBase
    let fingerOnGlass () = touch.Contacts |> List.exists (fun c -> not (isLidar c.Id))

    // ── Which of the lidar's pointers are fingers (rules and numbers: LidarGate) ──
    let held = Collections.Generic.Dictionary<uint32, LidarGate.Held>()
    let mutable spots : LidarGate.Spot list = []
    let mutable lidarStats = LidarGate.zero
    let mutable lidarStatsShown = LidarGate.zero   // as last printed
    let mutable lidarStatsBeat = LidarGate.zero    // as of the last heartbeat
    let mutable lidarStatsAt = 0.0

    /// Take one of the lidar's fingers out of the engine without a word (no tap, no flick) and
    /// hold it back — until it ends, or until it moves and shows it was a finger after all.
    let holdBack (c: Touch.Contact) (why: LidarGate.Reason) =
        let now = clock.Elapsed.TotalSeconds
        let next, _ = Touch.step Touch.Up c.Id c.X c.Y now touch
        touch <- next
        pointerWatch <- PointerInput.note now Touch.Up c.Id c.X c.Y pointerWatch
        held[c.Id] <- { Why = why; X0 = c.X; Y0 = c.Y; T0 = now; X = c.X; Y = c.Y }

    /// One raw contact in logical pixels, from the touch screen or from the lidar plane. A finger
    /// on the glass is the truth: the moment one lands, the lidar's fingers are let go and the
    /// lidar is not listened to until it is lifted — otherwise the lidar's view of that same hand
    /// (or of something parked in its plane) becomes a second finger, and a pan turns into a zoom.
    let rec contactAt (now: float) (source: string) (phase: Touch.Phase) (id: uint32) (x: float32) (y: float32) =
        let still = // a lidar finger that has not strayed yet is not a gesture, only a presence
            source = "lidar" && phase = Touch.Move
            && (touch.Contacts |> List.exists (fun c -> c.Id = id && c.Reach < c.Slop))
        if source = "touch" && phase = Touch.Down then
            for c in touch.Contacts |> List.filter (fun c -> isLidar c.Id) do
                if inputLog then printfn $"pointer {c.Id}: a finger landed on the glass, released"
                holdBack c LidarGate.Glass
        lastInputSource <- source
        if not still then
            noteInteraction ()
            noteGesture ()
        if phase = Touch.Down then
            stopInertia ()
            panPending <- (0f, 0f) // a finger down holds the wall where it is
        if inputLog && phase = Touch.Up then
            touch.Contacts |> List.tryFind (fun c -> c.Id = id) |> Option.iter (fun c ->
                printfn $"touch: up {id} after {now - c.StartTime:F2} s, strayed {c.Reach:F0} px (slop {c.Slop:F0}), {touch.Contacts.Length} down, multi {touch.Multi}")
        let rules = if source = "lidar" then Touch.lidar else Touch.screen
        let next, outputs = Touch.stepWith rules phase id x y now touch
        touch <- next
        outputs |> List.iter applyTouch

    and contact source phase id x y = contactAt clock.Elapsed.TotalSeconds source phase id x y

    /// A held-back pointer turns out to be a finger: into the engine as if it had been there
    /// since it landed (so a dwell still counts from the landing), then to where it is now.
    let admit (id: uint32) (h: LidarGate.Held) (why: string) =
        let now = clock.Elapsed.TotalSeconds
        held.Remove id |> ignore
        if inputLog then printfn $"pointer {id}: {why}, admitted"
        lidarStats <- { lidarStats with Admitted = lidarStats.Admitted + 1
                                        MovedOn = lidarStats.MovedOn + (if h.Why = LidarGate.Probation then 0 else 1) }
        pointerWatch <- PointerInput.note now Touch.Down id h.X h.Y pointerWatch
        contactAt h.T0 "lidar" Touch.Down id h.X0 h.Y0
        if h.X <> h.X0 || h.Y <> h.Y0 then contactAt now "lidar" Touch.Move id h.X h.Y

    /// One of the lidar's pointers: admitted to the engine at once when it is alone and lands on
    /// a clean place; otherwise held back until it behaves like a finger (LidarGate).
    let lidarMoves = Collections.Generic.Dictionary<uint32, int>()   // moves heard per pointer, for the log
    let rec lidarContact (phase: Touch.Phase) (id: uint32) (x: float32) (y: float32) =
        let now = clock.Elapsed.TotalSeconds
        if ArticleBrowser.isOpen () then
            // Delpher's window lies over the wall: the lidar's finger becomes a Windows touch there
            let p = this.PointToScreen(Drawing.Point(int (x * uiScale), int (y * uiScale)))
            ArticleBrowser.injectTouch phase id p.X p.Y
            ArticleBrowser.touched ()
            noteInteraction ()
        else
        noteLidar phase id x y
        match phase with
        | Touch.Down ->
            lidarMoves[id] <- 0
            lidarStats <- { lidarStats with Landed = lidarStats.Landed + 1 }
            let spots', suspect = LidarGate.landing now x y spots
            spots <- spots'
            let beside =
                touch.Contacts |> List.exists (fun c -> isLidar c.Id)
                || held.Values |> Seq.exists (fun h -> h.Why = LidarGate.Probation)
            let hold why =
                held[id] <- { Why = why; X0 = x; Y0 = y; T0 = now; X = x; Y = y }
            if fingerOnGlass () then
                if inputLog then printfn $"pointer {id}: a finger is on the glass, held"
                hold LidarGate.Glass
            elif suspect then
                if inputLog then printfn $"pointer {id}: lands where the lidar keeps seeing landings, held until it moves"
                lidarStats <- { lidarStats with HeldAtSpot = lidarStats.HeldAtSpot + 1 }
                hold LidarGate.Spot
            elif beside then
                hold LidarGate.Probation   // beside a finger: a quarter second, or a move, decides
            else
                lidarStats <- { lidarStats with Admitted = lidarStats.Admitted + 1 }
                pointerWatch <- PointerInput.note now phase id x y pointerWatch
                contactAt now "lidar" phase id x y
        | Touch.Move ->
            lidarMoves[id] <- (match lidarMoves.TryGetValue id with | true, n -> n + 1 | _ -> 1)
            match held.TryGetValue id with
            | true, h ->
                let h' = { h with X = x; Y = y }
                held[id] <- h'
                if h.Why <> LidarGate.Glass && LidarGate.reach h' >= Touch.lidar.Slop then admit id h' "moved on after all"
            | _ ->
                if touch.Contacts |> List.exists (fun c -> c.Id = id) then
                    pointerWatch <- PointerInput.note now phase id x y pointerWatch
                    contactAt now "lidar" phase id x y
                else
                    // a pointer the engine let go (it fell silent) that moves again: a landing, so
                    // the light never travels the wall without the wall coming along
                    if inputLog then printfn $"pointer {id}: moves after it was let go, lands again"
                    lidarContact Touch.Down id x y
        | Touch.Up ->
            if inputLog then
                match lidarMoves.TryGetValue id with
                | true, n -> printfn $"pointer {id}: {n} moves heard"
                | _ -> ()
            lidarMoves.Remove id |> ignore
            match held.TryGetValue id with
            | true, h ->
                held.Remove id |> ignore
                if h.Why = LidarGate.Probation then
                    if inputLog then printfn $"pointer {id}: gone within {LidarGate.probation:F2} s beside a finger, never counted"
                    lidarStats <- { lidarStats with Flickers = lidarStats.Flickers + 1 }
            | _ ->
                pointerWatch <- PointerInput.note now phase id x y pointerWatch
                contactAt now "lidar" phase id x y

    /// The presence glow: a soft warm light along the bottom edge where the radar sees the
    /// visitor stand, wider and brighter as they come closer. Screen space, behind the cursors.
    let drawPresence (canvas: SKCanvas) (width: int) (height: int) =
        if presenceFresh () && inCloud () then
            let x = presenceLateralS * float32 width
            let y = float32 height + 60f
            let radius = 220f + 260f * presenceProximityS
            let alpha = byte ((40f + 60f * presenceProximityS) * (0.35f + 0.65f * presenceLevel))
            use paint = new SKPaint(IsAntialias = true)
            paint.Shader <-
                SKShader.CreateRadialGradient(
                    SKPoint(x, y), radius,
                    [| focusGlowColor.WithAlpha alpha; focusGlowColor.WithAlpha 0uy |],
                    [| 0f; 1f |], SKShaderTileMode.Clamp)
            canvas.DrawCircle(x, y, radius, paint)

    /// The focus line: a column of light where the visitor stands, a warm frame around the work
    /// hanging there, and its caption once they stand still. Screen space, over the scene.
    let drawFocus (canvas: SKCanvas) (width: int) (height: int) =
        if presenceFresh () && inCloud () && presenceLevel > 0.02f then
            let w, h = float32 width, float32 height
            let x = presenceLateralS * w
            let warm (alpha: byte) = focusWarmColor.WithAlpha(byte (float32 alpha * presenceLevel))
            use line = new SKPaint(IsAntialias = true)
            line.Shader <-
                SKShader.CreateLinearGradient(SKPoint(x, h), SKPoint(x, h * 0.1f),
                                              [| warm 130uy; warm 0uy |], [| 0f; 1f |], SKShaderTileMode.Clamp)
            canvas.DrawRect(SKRect(x - 2f, h * 0.1f, x + 2f, h), line)
            match focusItem with
            | Some i when i < scene.Bundle.Items.Count ->
                let item = scene.Bundle.Items[i]
                let rect = Rendering.itemRect model.Camera model.HomeCamera.Zoom (baseSizeNow ()) scene (positionsNow ()) (depthScaleNow ()) i
                use glow = new SKPaint(Color = warm 70uy, IsAntialias = true, Style = SKPaintStyle.Stroke, StrokeWidth = 9f,
                                       MaskFilter = SKMaskFilter.CreateBlur(SKBlurStyle.Normal, 7f))
                use frame = new SKPaint(Color = warm 235uy, IsAntialias = true, Style = SKPaintStyle.Stroke, StrokeWidth = 2.5f)
                let outline = SKRect(rect.Left - 4f, rect.Top - 4f, rect.Right + 4f, rect.Bottom + 4f)
                canvas.DrawRoundRect(outline, 4f, 4f, glow)
                canvas.DrawRoundRect(outline, 4f, 4f, frame)
                if focusCaption > 0.02f then
                    let a (value: byte) = byte (float32 value * focusCaption)
                    use bold = SKTypeface.FromFamilyName(sansFamily, SKFontStyle.Bold)
                    use regular = SKTypeface.FromFamilyName sansFamily
                    use kindPaint = new SKPaint(Color = warm (a 255uy), TextSize = 12f, IsAntialias = true, Typeface = bold)
                    use titlePaint = new SKPaint(Color = hintTitleColor.WithAlpha(a 255uy), TextSize = 20f, IsAntialias = true, Typeface = bold)
                    use subPaint = new SKPaint(Color = hintSubColor.WithAlpha(a 230uy), TextSize = 15f, IsAntialias = true, Typeface = regular)
                    use bodyPaint = new SKPaint(Color = hintBodyColor.WithAlpha(a 215uy), TextSize = 14f, IsAntialias = true, Typeface = regular)
                    use hintPaint = new SKPaint(Color = warm (a 210uy), TextSize = 13f, IsAntialias = true, Typeface = regular)
                    let cardW, pad = 330f, 16f
                    let kindWord =
                        match item.Kind with
                        | "album" | "music" -> "ALBUM"
                        | "news" -> "UIT DE KRANT"
                        | "article" -> "ARTIKEL"
                        | "movement" -> "STROMING"
                        | other -> other.ToUpperInvariant()
                    // the theme line of the editorial framework places the work: "ALBUM · JAZZ EN IMPROVISATIE"
                    let kindWord =
                        match item.Fields.TryGetValue "themalijn" with
                        | true, line when line <> "" -> kindWord + "  ·  " + line.ToUpperInvariant()
                        | _ -> kindWord
                    let year = if item.Date.HasValue then string item.Date.Value.Year else ""
                    let sub = [ item.Creator; year ] |> List.filter (fun s -> not (String.IsNullOrWhiteSpace s)) |> String.concat "  ·  "
                    let titleLines = Focus.wrap titlePaint.MeasureText (cardW - 2f * pad) 3 item.Title
                    let bodyLines =
                        if String.IsNullOrWhiteSpace item.Summary then []
                        else Focus.wrap bodyPaint.MeasureText (cardW - 2f * pad) 4 item.Summary
                    let cardH =
                        pad + 16f + float32 titleLines.Length * 25f + (if sub = "" then 0f else 24f)
                        + (if bodyLines.IsEmpty then 0f else 8f + float32 bodyLines.Length * 19f) + 30f + pad * 0.5f
                    // beside the work, on the side with room; never over the visitor's own line of sight to it
                    let left = if outline.Right + 18f + cardW < w - 12f then outline.Right + 18f else outline.Left - 18f - cardW
                    let left = max 12f (min left (w - 12f - cardW))
                    let top = max 12f (min (outline.MidY - cardH / 2f) (h - 12f - cardH))
                    let slide = (1f - focusCaption) * 14f
                    let card = SKRect(left, top + slide, left + cardW, top + slide + cardH)
                    use fill = new SKPaint(Color = hintFillColor.WithAlpha(a 246uy), IsAntialias = true)
                    use lift = new SKPaint(Color = SKColor(0uy, 0uy, 0uy, a 150uy), IsAntialias = true,
                                           MaskFilter = SKMaskFilter.CreateBlur(SKBlurStyle.Normal, 16f))
                    canvas.DrawRoundRect(SKRect(card.Left - 4f, card.Top + 2f, card.Right + 4f, card.Bottom + 10f), 12f, 12f, lift)
                    use edge = new SKPaint(Color = warm (a 120uy), IsAntialias = true, Style = SKPaintStyle.Stroke, StrokeWidth = 1f)
                    canvas.DrawRoundRect(card, 10f, 10f, fill)
                    canvas.DrawRoundRect(card, 10f, 10f, edge)
                    let mutable y = card.Top + pad + 10f
                    canvas.DrawText(kindWord, card.Left + pad, y, kindPaint)
                    y <- y + 8f
                    for l in titleLines do
                        y <- y + 25f
                        canvas.DrawText(l, card.Left + pad, y, titlePaint)
                    if sub <> "" then
                        y <- y + 24f
                        canvas.DrawText(sub, card.Left + pad, y, subPaint)
                    if not bodyLines.IsEmpty then
                        y <- y + 8f
                        for l in bodyLines do
                            y <- y + 19f
                            canvas.DrawText(l, card.Left + pad, y, bodyPaint)
                    canvas.DrawText("tik om te openen", card.Left + pad, card.Bottom - pad * 0.8f, hintPaint)
            | _ -> ()

    /// The swipe, shown where it has to be made: a fingertip gliding along below the visitor's
    /// work after they have stood still for a moment without touching anything. A call to act
    /// at the place of action works better than instructions elsewhere on the screen.
    let drawSwipeHint (canvas: SKCanvas) (width: int) (height: int) =
        let quiet = (DateTime.UtcNow - lastGestureAt).TotalSeconds > hintQuietAfterGesture
        match focusStill with
        | Some still when presenceFresh () && inCloud () && quiet && touch.Contacts.IsEmpty
                          && Focus.heldFor clock.Elapsed.TotalSeconds still >= hintAfter ->
            if not swipeHintLogged then
                swipeHintLogged <- true
                telemetry.Event("swipe_hint", [])
            let w, h = float32 width, float32 height
            let centre = max (w * 0.2f) (min (presenceLateralS * w) (w * 0.8f))
            let x0, x1 = centre + w * 0.13f, centre - w * 0.13f
            let y = h * 0.82f
            let period = 2.8
            let t = float32 ((clock.Elapsed.TotalSeconds % period) / period)
            // 0–0.12 touch down, 0.12–0.62 glide, 0.62–0.78 lift, then a pause
            let fade =
                if t < 0.12f then t / 0.12f
                elif t < 0.62f then 1f
                elif t < 0.78f then 1f - (t - 0.62f) / 0.16f
                else 0f
            let travel =
                let u = max 0f (min 1f ((t - 0.12f) / 0.5f))
                u * u * (3f - 2f * u)
            let x = x0 + (x1 - x0) * travel
            if fade > 0.01f then
                let a (value: float32) = byte (value * fade)
                use trail = new SKPaint(IsAntialias = true, Style = SKPaintStyle.Stroke, StrokeWidth = 10f, StrokeCap = SKStrokeCap.Round)
                trail.Shader <-
                    SKShader.CreateLinearGradient(SKPoint(x0, y), SKPoint(x, y),
                                                  [| SKColor(255uy, 255uy, 255uy, 0uy); SKColor(255uy, 255uy, 255uy, a 110f) |],
                                                  [| 0f; 1f |], SKShaderTileMode.Clamp)
                if abs (x - x0) > 2f then canvas.DrawLine(x0, y, x, y, trail)
                use halo = new SKPaint(Color = focusWarmColor.WithAlpha(a 70f), IsAntialias = true,
                                       MaskFilter = SKMaskFilter.CreateBlur(SKBlurStyle.Normal, 10f))
                use tip = new SKPaint(Color = SKColor(255uy, 255uy, 255uy, a 235f), IsAntialias = true)
                use ring = new SKPaint(Color = focusWarmColor.WithAlpha(a 255f), IsAntialias = true,
                                       Style = SKPaintStyle.Stroke, StrokeWidth = 3f)
                canvas.DrawCircle(x, y, 34f, halo)
                canvas.DrawCircle(x, y, 16f, tip)
                canvas.DrawCircle(x, y, 24f, ring)
            use regular = SKTypeface.FromFamilyName sansFamily
            use label = new SKPaint(Color = labelTextColor.WithAlpha 220uy, TextSize = 17f, IsAntialias = true,
                                    Typeface = regular, TextAlign = SKTextAlign.Center)
            use shade = new SKPaint(Color = SKColor(0uy, 0uy, 0uy, 150uy), TextSize = 17f, IsAntialias = true,
                                    Typeface = regular, TextAlign = SKTextAlign.Center,
                                    MaskFilter = SKMaskFilter.CreateBlur(SKBlurStyle.Normal, 4f))
            let words = "veeg om door de tijd te gaan  ·  tik om te openen"
            let half = label.MeasureText words / 2f + 22f
            use pill = new SKPaint(Color = pillColor.WithAlpha 215uy, IsAntialias = true)
            canvas.DrawRoundRect(SKRect(centre - half, y + 28f, centre + half, y + 64f), 18f, 18f, pill)
            canvas.DrawText(words, centre, y + 52f, shade)
            canvas.DrawText(words, centre, y + 52f, label)
        | _ -> ()

    /// Hand cursors from the sensor-service: a ring per hand, the dwell ring filling up around
    /// the primary one. Screen space, on top of everything; a stale cursor fades out by itself.
    let drawHandCursors (canvas: SKCanvas) =
        let now = DateTime.UtcNow
        for slot in 0 .. 1 do
            match handCursors[slot] with
            | Some(x, y, seen) when (now - seen).TotalSeconds < 0.6 ->
                let r = if slot = 0 then 14f else 10f
                use halo = new SKPaint(Color = SKColor(0uy, 0uy, 0uy, 90uy), IsAntialias = true,
                                       Style = SKPaintStyle.Stroke, StrokeWidth = 6f)
                use ring = new SKPaint(Color = SKColor(255uy, 255uy, 255uy, 210uy), IsAntialias = true,
                                       Style = SKPaintStyle.Stroke, StrokeWidth = 2.5f)
                canvas.DrawCircle(x, y, r, halo)
                canvas.DrawCircle(x, y, r, ring)
                if slot = 0 && dwellProgress > 0.02f then
                    use arc = new SKPaint(Color = accentColor, IsAntialias = true,
                                          Style = SKPaintStyle.Stroke, StrokeWidth = 4f, StrokeCap = SKStrokeCap.Round)
                    let box = SKRect(x - r - 8f, y - r - 8f, x + r + 8f, y + r + 8f)
                    canvas.DrawArc(box, -90f, 360f * dwellProgress, false, arc)
            | _ -> ()

    /// The gold light under the lidar's finger: a wide soft glow, a bright core, a thin ring; blooms
    /// in on Down, fades out over 0.3 s after Up or when the stream goes quiet. Screen space, on top.
    let drawLidarBlobs (canvas: SKCanvas) =
        let now = DateTime.UtcNow
        let gold (a: float32) = SKColor(255uy, 196uy, 84uy, byte (max 0f (min 255f a)))
        for id in List.ofSeq lidarBlobs.Keys do
            let b = lidarBlobs[id]
            let sinceSeen = (now - b.Seen).TotalSeconds
            let fadeFrom =
                match b.Up with
                | Some up -> Some up
                | None when sinceSeen > blobQuietSeconds -> Some(b.Seen.AddSeconds blobQuietSeconds)
                | None -> None
            let alpha =
                match fadeFrom with
                | Some t -> 1.0 - (now - t).TotalSeconds / blobFadeSeconds
                | None -> 1.0
            if alpha <= 0.0 then lidarBlobs.Remove id |> ignore
            else
                let a = float32 alpha
                let bloom = float32 (min 1.0 ((now - b.Down).TotalSeconds / 0.15))   // lands in 150 ms
                let ease = bloom * (2f - bloom)
                let r = 22f * ease
                use glow = new SKPaint(IsAntialias = true)
                glow.Shader <-
                    SKShader.CreateRadialGradient(SKPoint(b.X, b.Y), 95f * (0.6f + 0.4f * ease),
                                                  [| gold (150f * a); gold (60f * a); gold 0f |], [| 0f; 0.35f; 1f |], SKShaderTileMode.Clamp)
                canvas.DrawCircle(b.X, b.Y, 95f, glow)
                use ring = new SKPaint(Color = gold (200f * a), IsAntialias = true, Style = SKPaintStyle.Stroke, StrokeWidth = 2f)
                canvas.DrawCircle(b.X, b.Y, r + 8f, ring)
                use core = new SKPaint(Color = SKColor(255uy, 240uy, 200uy, byte (240f * a)), IsAntialias = true)
                canvas.DrawCircle(b.X, b.Y, r * 0.45f, core)
                use warm = new SKPaint(Color = gold (230f * a), IsAntialias = true, Style = SKPaintStyle.Stroke, StrokeWidth = 4f)
                canvas.DrawCircle(b.X, b.Y, r * 0.45f + 2f, warm)

    // ── Live layout animation (the original Rijksmuseum app's signature look) ──
    // The active layout's provider must implement IAnimatedLayoutProvider (e.g. the proprietary
    // Sammon plugin). Convention: layout "sammon2d" belongs to the provider named "sammon".
    // The background loop mutates the active layout's arrays IN PLACE while the paint loop reads
    // them — per-element float tears are possible and harmless (visual only, exactly how the
    // original animated); all bookkeeping happens on the UI thread via BeginInvoke.
    let mutable animation : System.Threading.CancellationTokenSource option = None

    let animatedProviderFor (layoutName: string) =
        registry.Names<ILayoutProvider>()
        |> Seq.sortByDescending (fun name -> name.Length) // most specific prefix wins
        |> Seq.tryPick (fun name ->
            if layoutName.StartsWith(name, StringComparison.OrdinalIgnoreCase) then
                match registry.Get<ILayoutProvider> name with
                | :? IAnimatedLayoutProvider as animated -> Some animated
                | _ -> None
            else None)

    let setTitle text = this.Text <- $"CollectionKit Explorer — {profileName}%s{text}"

    let stopAnimation () =
        animation |> Option.iter (fun cts -> cts.Cancel())
        animation <- None

    let startAnimation () =
        match animatedProviderFor model.LayoutName, scene.Bundle.Vectors with
        | None, _ -> setTitle $" | geen animeerbare provider voor layout '{model.LayoutName}'"
        | _, null -> setTitle " | animatie vereist vectors in de bundle"
        | Some provider, _ ->
            let cts = new System.Threading.CancellationTokenSource()
            animation <- Some cts
            // Always animate the GLOBAL bundle layout, never a synthetic network layout
            let layout = Scene.positions scene model.LayoutName
            System.Threading.Tasks.Task.Run(fun () ->
                try
                    this.BeginInvoke(fun () -> setTitle " | afstandsmatrix berekenen…") |> ignore
                    let similarity =
                        CollectionKit.Processing.CosineSimilarityProvider()
                            .ComputeAsync(scene.Bundle, 6, ct = cts.Token)
                            .GetAwaiter().GetResult()
                    let input = LayoutInput.FromBundle(scene.Bundle, similarity.Distances)
                    let session = provider.StartSession(input, layout)
                    // Alignment reference: Sammon's free rotation put a slow anticlockwise
                    // spin on the whole collection — derotate every block against the start
                    let reference = layout |> Array.map Array.copy
                    let mutable germinating = true
                    while germinating && not cts.Token.IsCancellationRequested do
                        germinating <- session.Step 10
                        let positions = session.Positions
                        NetworkAnimation.derotate reference positions
                        for i in 0 .. layout.Length - 1 do
                            layout[i][0] <- positions[i][0]
                            layout[i][1] <- positions[i][1]
                        scene.BaseSizeCache.Clear() // item scale follows the evolving spacing
                        this.BeginInvoke(fun () ->
                            setTitle $" | live layout: iteratie {session.Iteration}, stress {session.Quality:F4}"
                            skControl.Invalidate()) |> ignore
                    this.BeginInvoke(fun () ->
                        setTitle (if cts.Token.IsCancellationRequested then "" else $" | layout geconvergeerd (stress {session.Quality:F4})")
                        skControl.Invalidate()) |> ignore
                with ex ->
                    this.BeginInvoke(fun () -> setTitle $" | animatie mislukt: {ex.Message}") |> ignore
            ) |> ignore

    do
        // Installation mode by default: fullscreen, no title bar (profile renderer
        // "window": "windowed" opts out for development). Esc still quits from the base state.
        if kiosk then
            Rendering.showFacets <- false // the themalijn panel is development chrome; the styling room switches lines
            // The chosen monitor edge to edge, above everything (unless --not-on-top), display kept awake. Esc from
            // the opening cloud still ends the process — exit 0 tells the watchdog the
            // operator meant it.
            let screens = Screen.AllScreens
            let targetBounds = MonitorTarget.bounds screens monitor
            this.FormBorderStyle <- FormBorderStyle.None
            this.StartPosition <- FormStartPosition.Manual
            // WinForms rescales a form's bounds to the monitor's DPI when the handle is
            // created (a 4K screen at 125% made the window 25% larger than the screen), so
            // the physical bounds are applied again once the window exists. When spanning,
            // every screen must run the same scaling (100% on the wall) or the union below
            // mixes coordinate spaces.
            this.AutoScaleMode <- AutoScaleMode.None
            this.Bounds <- targetBounds
            // --not-on-top (Titus 27-11-2026): the wall still fills its monitor, but other windows (a
            // browser with the styling room, a terminal) can come in front of it; Alt+Tab brings it back
            this.TopMost <- not (Array.contains "--not-on-top" (Environment.GetCommandLineArgs()))
            this.Shown.Add(fun _ ->
                this.Bounds <- targetBounds
                printfn $"kiosk: window {this.ClientSize.Width}×{this.ClientSize.Height} at {this.Location.X},{this.Location.Y}, dpi {this.DeviceDpi}")
            Kiosk.keepAwake ()
            printfn $"kiosk: monitor {MonitorTarget.describe monitor} ({screens.Length} aangesloten) {targetBounds.Width}×{targetBounds.Height} at {targetBounds.X},{targetBounds.Y}, ui-scale {uiScale}"
        elif not windowed then
            this.FormBorderStyle <- FormBorderStyle.None
            this.WindowState <- FormWindowState.Maximized
        elif Array.contains "--maximized" (Environment.GetCommandLineArgs()) then
            // a window with its title bar (move it, close it), but filling the screen from the start
            this.WindowState <- FormWindowState.Maximized

        this.Controls.Add skControl
        this.Controls.Add searchBox
        if kiosk then searchBox.Visible <- false
        searchBox.BringToFront()
        searchBox.Location <- Drawing.Point(this.ClientSize.Width - searchBox.Width - int (12f * uiScale), int (8f * uiScale))
        this.Resize.Add(fun _ ->
            searchBox.Location <- Drawing.Point(this.ClientSize.Width - searchBox.Width - int (12f * uiScale), int (8f * uiScale)))

        // ── Attract-loop ──────────────────────────────────────────────────────
        // Kaartkeuze: bij voorkeur een nieuws-voorpagina die nu in beeld drijft, anders
        // een willekeurig zichtbaar werk. None = de camera is de collectie uit gedreven.
        let pickAttractCard () =
            let positions = positionsNow ()
            let cam = model.Camera
            let w, h = viewW (), viewH ()
            let candidates : seq<int> =
                match visibleNow () with
                | Some set -> set :> seq<int>
                | None -> Seq.init scene.Bundle.Items.Count id
            let inView =
                candidates
                // a schakel (a person, a group) hangs in de dwaal only: never brought forward on its own
                |> Seq.filter (fun i -> scene.Bundle.Items[i].Kind <> "schakel")
                |> Seq.filter (fun i ->
                    let sx, sy = Camera.worldToScreen cam (positions[i][0], positions[i][1])
                    sx > w * 0.15f && sx < w * 0.85f && sy > h * 0.12f && sy < h * 0.88f)
                |> Seq.toArray
            // the interesting ones first (the guide's importance), the rest when there are none
            let inView =
                let good = inView |> Array.filter (fun i -> Rendering.Guide.importance scene i >= float32 Theme.guideMin)
                if good.Length > 0 then good else inView
            if inView.Length = 0 then None
            else
                // turns: not the kind that came forward last, when there is a choice
                let others = inView |> Array.filter (fun i -> scene.Bundle.Items[i].Kind <> forwardLastKind)
                let pool = if others.Length > 0 then others else inView
                let pick = pool[attractRandom.Next pool.Length]
                forwardLastKind <- scene.Bundle.Items[pick].Kind
                Some pick

        let attractTimer = new Timer(Interval = 50)
        attractTimer.Tick.Add(fun _ ->
            Rendering.Attract.set attractActive
            if attractActive then
                match model.Stage with
                | Cloud None when Tour.active -> () // the tour does the idle wall (Tour.fs)
                | Cloud None ->
                    // Drift: op de tijdlijn een gestage reis door de tijd, elders een lome lus
                    if Scene.timePinned model.LayoutName then dispatch (PanBy(-0.6f, 0f))
                    else
                        attractDriftAngle <- attractDriftAngle + 0.0035
                        dispatch (PanBy(0.45f * float32 (cos attractDriftAngle),
                                        0.30f * float32 (sin attractDriftAngle)))
                    if Theme.attractShowcase >= 0.5 && DateTime.UtcNow >= attractNextCardAt then
                        attractNextCardAt <- DateTime.UtcNow.AddSeconds(float (attractRandom.Next(18, 31)))
                        match pickAttractCard () with
                        | Some item ->
                            attractCardUntil <- DateTime.UtcNow.AddSeconds 9.0
                            dispatch (ShowCase item)
                        | None -> dispatch ResetView // de collectie uit gedreven: opnieuw vanaf huis
                    elif Theme.attractShowcase < 0.5 && Theme.attractLiftSeconds > 0.0 && DateTime.UtcNow >= attractNextCardAt then
                        // the showcase is off: an interesting item opens by itself, in place (the
                        // lift), and closes again after attractLiftSeconds
                        attractNextCardAt <- DateTime.UtcNow.AddSeconds(float (attractRandom.Next(18, 31)))
                        match pickAttractCard () with
                        | Some item ->
                            attractLiftUntil <- DateTime.UtcNow.AddSeconds Theme.attractLiftSeconds
                            liftItemGuided item
                            if inputLog then printfn $"attract: lift {item} ({scene.Bundle.Items[item].Title}) for {Theme.attractLiftSeconds:F0} s"
                            Sound.tile (if scene.Bundle.Items[item].Date.HasValue then Some scene.Bundle.Items[item].Date.Value.Year else None) (Theme.soundVolume * 0.6)
                            telemetry.Event("item_showcase", [ "item", box scene.Bundle.Items[item].Id; "via", box "attract" ])
                        | None -> dispatch ResetView
                    if attractLiftUntil <> DateTime.MinValue && DateTime.UtcNow >= attractLiftUntil then
                        attractLiftUntil <- DateTime.MinValue
                        if Rendering.Lift.isGuided () then Rendering.Lift.release ()
                | Immersed _ when DateTime.UtcNow >= attractCardUntil ->
                    dispatch GoBack // kaart terug de zwerm in; de drift-camera staat in de history
                | _ -> ()
            elif attractLiftUntil <> DateTime.MinValue then
                // the visitor took over: the attract lift closes
                attractLiftUntil <- DateTime.MinValue
                if Rendering.Lift.isGuided () then Rendering.Lift.release ()
            elif DateTime.UtcNow - lastInteraction >= attractAfter then
                match model.Stage with
                | Cloud None ->
                    if model.SearchQuery <> "" then searchBox.Text <- "" // programmatic: telt niet als input
                    else
                        attractActive <- true
                        attractDriftAngle <- attractRandom.NextDouble() * Math.PI * 2.0
                        attractNextCardAt <- DateTime.UtcNow.AddSeconds(float (attractRandom.Next(8, 16)))
                | _ ->
                    // Achtergelaten midden in een verhaal: stap voor stap terug naar de basis
                    if DateTime.UtcNow >= attractHomeStepAt then
                        attractHomeStepAt <- DateTime.UtcNow.AddSeconds 1.2
                        dispatch GoBack)
        // Alleen in installatiemodus; in venstermodus (ontwikkeling) blijft het scherm van jou
        if not windowed || Environment.GetEnvironmentVariable "COLLECTIONKIT_ATTRACT" = "1" then
            attractTimer.Start()
            if inputLog then printfn $"attract: armed, after {attractAfter.TotalSeconds:F0} s without interaction (showcase {Theme.attractShowcase}, lift {Theme.attractLiftSeconds:F0} s)"

        // ── The frame loop ────────────────────────────────────────────────────
        // While a cloud is on screen the wall animates all the time (the spotlight, the
        // relaxation, the drift), so every frame asks for the next one itself, paced to 60 a
        // second: on the GPU the swap waits for the display and the request lands right after
        // it, on the CPU a short wait fills what is left of the frame. A WinForms timer could
        // only tick every 15.6 ms, which made frames alternate between 16 and 31 ms.
        let frameInterval = 1000.0 / 60.0
        let frameClock = Stopwatch.StartNew()
        // Per second of the minute: frames drawn, and whether the wall was animating (a cloud
        // on screen) - so the heartbeat's fps is the rate while it mattered, fps_min the worst
        // second, and a stalled second counts as zero
        let fpsFrames = Array.zeroCreate<int> 60
        let fpsAnimated = Array.zeroCreate<bool> 60
        let mutable frameMsMax = 0.0
        let fpsSecond () = int frameClock.Elapsed.TotalSeconds % 60
        let mutable frameStart = 0.0
        let mutable framePending = false
        /// what the frame does before drawing (the relaxation), given the ms since the last one
        let mutable beforeFrame: float -> unit = ignore
        let paintNow () =
            if not skControl.IsDisposed && skControl.IsHandleCreated then skControl.Invalidate()
        /// The input's clock: the lidar's silence, the long press, the parked point. WinForms
        /// timers (WM_TIMER, the lowest-priority message) do not get a turn while a paint is
        /// always pending — measured on the CPU path, where a frame outlasts its slot — so the
        /// frame calls this as well; whichever comes first.
        let mutable inputTick : unit -> unit = ignore
        /// The presence spring and the focus line, for the same reason
        let mutable presenceStep : unit -> unit = ignore
        /// The tour (Tour.fs): its plan, the camera, how engaged the wall is
        let mutable tourStep : unit -> unit = ignore
        let requestFrame () =
            if not framePending then
                framePending <- true
                let due = frameStart + frameInterval - frameClock.Elapsed.TotalMilliseconds
                // never from inside the frame itself: a millisecond's wait (timeBeginPeriod 1) at
                // least gives the queue a chance to run dry
                Task.Delay(max 1 (int due)).ContinueWith(fun _ ->
                        try
                            if not skControl.IsDisposed && skControl.IsHandleCreated then
                                skControl.BeginInvoke(fun () -> paintNow ()) |> ignore
                        with _ -> ()) |> ignore
        TimerResolution.raise ()
        this.FormClosed.Add(fun _ -> TimerResolution.restore ())

        // The starter and the safety net: a frame that never came (the window hidden or
        // minimised) leaves the loop stopped; four times a second it is asked for again
        let spotlightTimer = new Timer(Interval = 250)
        spotlightTimer.Tick.Add(fun _ ->
            match model.Stage with
            | Cloud _ ->
                fpsAnimated[fpsSecond ()] <- true
                framePending <- false
                requestFrame ()
            | _ -> if lidarBlobs.Count > 0 then skControl.Invalidate())
        spotlightTimer.Start()

        // Journey opens immersed in the curated cloud; the profile picks the journey style
        model <- { model with Camera = homeCameraFor model.LayoutName
                              HomeCamera = homeCameraFor model.LayoutName
                              Swarm = swarm }
        // The opening view belongs to the window's size. A window that opens maximized only has
        // that size once it is shown (until then the form reports its 1600x1000), and a window
        // can be resized: the home camera is taken anew, and the view follows it as long as
        // nobody has moved it.
        this.Resize.Add(fun _ ->
            if this.WindowState <> FormWindowState.Minimized && this.ClientSize.Width > 0 && this.ClientSize.Height > 0 then
                let home = homeCameraFor model.LayoutName
                if home <> model.HomeCamera then
                    let untouched = model.Camera = model.HomeCamera
                    model <- { model with HomeCamera = home
                                          Camera = (if untouched then home else model.Camera) }
                    skControl.Invalidate())

        // ── Opening on a stage (--select / --immersed / --network) ─────────────
        // A styling session restarts this wall over and over (F# has no hot reload, so dotnet
        // watch rebuilds and restarts), and re-navigating to the panel being styled after every
        // restart is the real cost. So the flags that aim the headless frame aim the window too.
        // Dispatched on Shown — the handle exists, the kiosk bounds have been applied, so the
        // camera refit lands right — and through the same Msgs a visitor's gesture produces, so
        // the refit, the hi-res prefetch and the network animation all happen as usual.
        (match initialStage with
         | Cloud None -> ()
         | stage ->
             let item = match stage with Cloud(Some i) | Immersed i | Reading i -> i | Cloud None -> 0
             if item < 0 || item >= scene.Bundle.Items.Count then
                 eprintfn $"opening stage: item {item} does not exist in this bundle ({scene.Bundle.Items.Count} works) — opening in the cloud"
             else
                 this.Shown.Add(fun _ ->
                     (match stage with
                      | Cloud _ -> dispatch (ShowNetwork item)
                      | Immersed _ -> dispatch (ShowCase item)
                      // The story is one tap deeper than the fullscreen image
                      | Reading _ ->
                          dispatch (ShowCase item)
                          dispatch (Tap None))
                     let where =
                         match model.Stage with
                         | Cloud(Some _) when swarm -> "side panel"
                         | Cloud(Some _) -> "network"
                         | Immersed _ -> "fullscreen"
                         | Reading _ -> "story"
                         | Cloud None -> "cloud"
                     printfn $"opening on: {where} of [{item}] {scene.Bundle.Items[item].Title}"))

        // Sharper renditions decode on background threads (Scene.sharpImageFor); the scene may
        // be hot-swapped, so the repaint hook is (re)attached every frame — a field write
        let repaintWhenSharper () =
            if this.IsHandleCreated then
                try this.BeginInvoke(fun () -> skControl.Invalidate()) |> ignore with _ -> ()
        // On a wall entered through a portal: a chip bottom-left that leads back
        let drawReturnChip (canvas: SKCanvas) (h: int) =
            match wallStack, model.Stage with
            | (_, _, _, sourceName, _, _, _) :: _, Cloud _ ->
                use text = new SKPaint(Color = returnChipTextColor, TextSize = 14f, IsAntialias = true)
                let label = "\u2190  " + sourceName
                let rect = SKRect(12f, float32 h - 68f, 12f + text.MeasureText label + 28f, float32 h - 38f)
                use fill = new SKPaint(Color = returnChipColor, IsAntialias = true)
                canvas.DrawRoundRect(rect, 15f, 15f, fill)
                canvas.DrawText(label, rect.Left + 14f, rect.Bottom - 10f, text)
                returnChip <- Some rect
            | _ -> returnChip <- None
        let mutable paintFrames = 0
        let mutable lastOscHeartbeat = DateTime.MinValue
        oscHeartbeatSeen <- fun () -> lastOscHeartbeat <- DateTime.UtcNow
        let heartbeatTimer = new Timer(Interval = 60000)
        heartbeatTimer.Tick.Add(fun _ ->
            let frames = paintFrames
            paintFrames <- 0
            let animated = [ for s in 0 .. 59 do if fpsAnimated[s] then fpsFrames[s] ]
            let fps = if animated.IsEmpty then float frames / 60.0 else List.averageBy float animated
            let fpsMin = if animated.IsEmpty then -1 else List.min animated
            let frameMax = int frameMsMax
            Array.fill fpsFrames 0 60 0
            Array.fill fpsAnimated 0 60 false
            frameMsMax <- 0.0
            let stage = match model.Stage with Cloud None -> "cloud" | Cloud(Some _) -> "panel" | Immersed _ -> "immersed" | Reading _ -> "reading"
            let oscAge = if lastOscHeartbeat = DateTime.MinValue then -1 else int (DateTime.UtcNow - lastOscHeartbeat).TotalSeconds
            // the lidar's minute: pointers seen, admitted as fingers, held back (numbers, no places)
            let lidarMinute = { lidarStats with
                                  Landed = lidarStats.Landed - lidarStatsBeat.Landed
                                  Admitted = lidarStats.Admitted - lidarStatsBeat.Admitted }
            lidarStatsBeat <- lidarStats
            telemetry.Heartbeat(
                [ "lidar_seen", box lidarMinute.Landed
                  "lidar_fingers", box lidarMinute.Admitted
                  "fps", box (Math.Round(fps, 1))
                  "fps_min", box fpsMin
                  "frame_ms_max", box frameMax
                  "items", box scene.Bundle.Items.Count
                  "stage", box stage
                  "wall", box profileName
                  "mem_mb", box (int (Diagnostics.Process.GetCurrentProcess().WorkingSet64 / 1048576L))
                  "uptime_s", box telemetry.UptimeSeconds
                  "thumbs", box scene.ThumbsLoaded
                  "hires", box scene.HiRes.Count
                  "osc_age_s", box oscAge
                  "status", box "ok" ]))
        heartbeatTimer.Start()
        this.FormClosed.Add(fun _ -> endSession DateTime.UtcNow)
        // F12: the frame on screen saved as a PNG (works for the OpenGL window too, which a
        // PrintWindow from outside cannot capture) - the styling loop's own camera
        let mutable snapshotPath: string option = None
        surface.Paint.Add(fun (skSurface, info) ->
            paintFrames <- paintFrames + 1
            framePending <- false
            let now = frameClock.Elapsed.TotalMilliseconds
            let sinceLast = now - frameStart
            frameStart <- now
            let second = fpsSecond ()
            fpsFrames[second] <- fpsFrames[second] + 1
            if inCloud () then
                fpsAnimated[second] <- true
                frameMsMax <- max frameMsMax (min 1000.0 sinceLast)
            // the dwell: one still finger (the lidar's) on an item, before the long press fires,
            // makes it grow and light up already; the lift then carries on from that size
            (match touch.Contacts with
             | [ c ] when model.Stage = Cloud None && not touch.LongPressFired && c.Reach < c.Slop
                          && (selectMethod = "lift" || (selectMethod = "lift-lidar" && isLidar c.Id)) ->
                 let held = clock.Elapsed.TotalSeconds - c.StartTime
                 let p = float32 (min 1.0 ((held - 0.1) / (Touch.longPressSeconds - 0.1)))
                 match (if p > 0f then hitAt (c.X, c.Y) else None) with
                 | Some i when not (Rendering.Lift.isLifted i) -> Rendering.Lift.dwell i p
                 | _ -> Rendering.Lift.dwell -1 0f
             | _ -> Rendering.Lift.dwell -1 0f)
            beforeFrame (min 100.0 sinceLast)
            inputTick ()
            presenceStep ()
            tourStep ()
            if inertiaTimer.Enabled then inertiaStep ()
            panStep (min 100.0 sinceLast)
            scene.OnImageReady <- repaintWhenSharper
            let canvas = skSurface.Canvas
            canvas.Scale uiScale
            let w, h = int (float32 info.Width / uiScale), int (float32 info.Height / uiScale)
            Rendering.render model scene (chromeAlphaNow ()) canvas w h
            if Theme.joystickMode < 0.5 then
                drawPresence canvas w h
                drawFocus canvas w h
            drawSwipeHint canvas w h
            drawHandCursors canvas
            drawLidarBlobs canvas
            drawReturnChip canvas h
            match snapshotPath with
            | Some path ->
                snapshotPath <- None
                try
                    IO.Directory.CreateDirectory(IO.Path.GetDirectoryName path) |> ignore
                    // the pixels come off the surface here (the GPU reads back on its own thread);
                    // the PNG encode took 400 ms, so it runs in the background
                    use image = skSurface.Snapshot()
                    let raster = image.ToRasterImage(true)
                    Task.Run(fun () ->
                        try
                            use raster = raster
                            use data = raster.Encode(SKEncodedImageFormat.Png, 90)
                            use file = IO.File.OpenWrite path
                            data.SaveTo file
                            printfn $"frame: saved {path}"
                        with ex -> eprintfn $"frame: could not save {path}: {ex.Message}") |> ignore
                with ex -> eprintfn $"frame: could not save {path}: {ex.Message}"
            | None -> ()
            // and the next one, while the wall animates
            if inCloud () then requestFrame ())

        // ── Sensor-service / conductor OSC in (contract v0.2) ─────────────────
        // Datagrams arrive on the listener's thread; every message is marshalled to the UI
        // thread so the mapping above touches the model like any other input
        let mutable oscListener : OscListener option = None
        if oscPort > 0 then
            this.HandleCreated.Add(fun _ ->
                if oscListener.IsNone then
                    let listener =
                        new OscListener(oscPort, fun m ->
                            if this.IsHandleCreated && not this.IsDisposed then
                                try this.BeginInvoke(fun () -> onOsc m) |> ignore with _ -> ())
                    oscListener <- Some listener
                    let logNote = if inputLog then ", log aan" else ""
                    printfn $"osc: luistert op poort {oscPort} (contract v0.2){logNote}")
            this.FormClosed.Add(fun _ -> oscListener |> Option.iter (fun l -> (l :> IDisposable).Dispose()))

        // ── Stylingkamer (--tuner) ───────────────────────────────────────────────
        // A web page with every theme.json knob as a slider and a live frame of this wall; a
        // change is written into theme.json and arrives through the theme watcher like a save
        // by hand. The frame is this model rendered again at half size, on the UI thread.
        if tunerPort > 0 then
            let captureFrame () : byte[] =
                let w, h = max 1 (int (viewW ())), max 1 (int (viewH ()))
                let scale = 0.5f
                use surface = SKSurface.Create(SKImageInfo(max 1 (int (float32 w * scale)), max 1 (int (float32 h * scale))))
                surface.Canvas.Scale scale
                Rendering.render model scene (chromeAlphaNow ()) surface.Canvas w h
                use image = surface.Snapshot()
                use data = image.Encode(SKEncodedImageFormat.Jpeg, 78)
                data.ToArray()
            this.HandleCreated.Add(fun _ ->
                let grab () =
                    if this.IsHandleCreated && not this.IsDisposed then this.Invoke(Func<byte[]>(captureFrame)) else [||]
                // a change from the room lands on the UI thread like every other write to Theme,
                // and the wall repaints at once; the file watcher's reload later finds the same values
                let onUi (change: unit -> unit) =
                    if this.IsHandleCreated && not this.IsDisposed then
                        this.BeginInvoke(fun () ->
                            change ()
                            this.BackColor <- Drawing.Color.FromArgb(int Theme.backgroundColor.Red, int Theme.backgroundColor.Green, int Theme.backgroundColor.Blue)
                            skControl.Invalidate()) |> ignore
                try
                    let server = new Tuner.TunerServer(tunerPort, tunerLan, Theme.filePath, profileName, profileDirectory, Some grab, (fun () -> scene.Facets), onUi)
                    this.FormClosed.Add(fun _ -> (server :> IDisposable).Dispose())
                    printfn $"tuner: stylingkamer op {server.Url}"
                with ex -> eprintfn $"tuner: {ex.Message}")

        fadeTimer.Tick.Add(fun _ ->
            skControl.Invalidate()
            if chromeAlphaNow () >= 1f then fadeTimer.Stop())

        // Covers stream in on a background thread; poll-repaint until they're all there
        let loadingTimer = new Timer(Interval = 400)
        loadingTimer.Tick.Add(fun _ ->
            skControl.Invalidate()
            if scene.ThumbsLoaded >= scene.Bundle.Items.Count then loadingTimer.Stop())
        loadingTimer.Start()
        Task.Run(fun () -> Scene.loadThumbnails scene) |> ignore

        // ── Portals: from one wall into another and back ──────────────────────
        // A tap on a portal item's button loads that profile (in the background), stacks the
        // current wall with its model, and opens the new wall on its own opening view. The
        // return chip (or Esc from the opening cloud) pops the stack: the visitor is back on
        // the wall exactly where they left it, thumbs and all.
        let mutable switching = false
        let applyWall (wall: WallLoad) =
            scene <- wall.Scene
            searchProvider <- wall.SearchProvider
            profileName <- wall.Profile.Name
            profileDirectory <- wall.Profile.ProfileDirectory
            defaultLayout <- wall.Profile.DefaultLayout
            swarm <- (match wall.Profile.Renderer.TryGetValue "journey" with
                      | true, journey -> journey = "swarm"
                      | _ -> false)
            layouts <- scene.Bundle.Layouts.Keys |> List.ofSeq
            stopInertia ()
            stopNetworkAnimation ()
            searchBox.Text <- ""
            let layoutName = if List.contains defaultLayout layouts then defaultLayout else defaultArg (List.tryHead layouts) ""
            model <- { Journey.init layouts layoutName (homeCameraFor layoutName) with
                         Swarm = swarm
                         HomeCamera = homeCameraFor layoutName }
            setTitle $" | {scene.Bundle.Items.Count} werken"
            if scene.ThumbsLoaded < scene.Bundle.Items.Count then
                loadingTimer.Start()
                Task.Run(fun () -> Scene.loadThumbnails scene) |> ignore
            skControl.Invalidate()
        enterPortalRef <- fun portal ->
            if not switching then
                switching <- true
                let path = IO.Path.GetFullPath(IO.Path.Combine(profileDirectory, portal))
                let source = (scene, searchProvider, swarm, profileName, defaultLayout, profileDirectory, model)
                setTitle " | andere wand wordt geladen…"
                if inputLog then printfn $"portal -> {path}"
                telemetry.Event("portal", [ "to", box (IO.Path.GetFileName(IO.Path.GetDirectoryName path)) ])
                Task.Run(fun () ->
                    try
                        let wall = loadWall path
                        this.BeginInvoke(fun () ->
                            wallStack <- source :: wallStack
                            applyWall wall
                            switching <- false) |> ignore
                    with ex ->
                        this.BeginInvoke(fun () ->
                            setTitle $" | portaal mislukt: {ex.Message}"
                            switching <- false) |> ignore)
                |> ignore
        leaveWallRef <- fun () ->
            match wallStack with
            | (s, sp, sw, name, layout, dir, m) :: rest ->
                wallStack <- rest
                scene <- s
                searchProvider <- sp
                swarm <- sw
                profileName <- name
                defaultLayout <- layout
                profileDirectory <- dir
                layouts <- scene.Bundle.Layouts.Keys |> List.ofSeq
                stopInertia ()
                stopNetworkAnimation ()
                searchBox.Text <- ""
                model <- m
                setTitle $" | {scene.Bundle.Items.Count} werken"
                if inputLog then printfn $"portal <- {name}"
                telemetry.Event("portal_return", [ "from", box name ])
                skControl.Invalidate()
            | [] -> ()

        // ── Living collection: hot-swap when the sync process lands a bigger bake ──
        // A cheap manifest poll spots growth; the reload (bundle + scene + search index) runs
        // in the background and the swap happens on the UI thread, only while the visitor
        // idles in the opening cloud. A bundle caught mid-write fails validation and simply
        // retries on a later tick.
        let mutable loadedItemCount = scene.Bundle.Items.Count
        let mutable reloading = false
        let bundleWatcher = new Timer(Interval = 15000)
        bundleWatcher.Tick.Add(fun _ ->
            let manifestPath = IO.Path.Combine(bundlePath, "manifest.json")
            let idle = (match model.Stage with Cloud None -> true | _ -> false)
            if not reloading && wallStack.IsEmpty && bundlePath <> "" && idle && IO.File.Exists manifestPath then
                let grown =
                    try
                        use manifest = System.Text.Json.JsonDocument.Parse(IO.File.ReadAllText manifestPath)
                        match manifest.RootElement.TryGetProperty "itemCount" with
                        | true, count -> count.GetInt32() > loadedItemCount
                        | _ -> false
                    with _ -> false
                if grown then
                    reloading <- true
                    setTitle " | collectie wordt bijgewerkt…"
                    Task.Run(fun () ->
                        try
                            let bundle = CollectionBundle.Load bundlePath
                            let fresh = Scene.load bundle
                            searchProvider |> Option.iter (fun provider -> provider.Index bundle)
                            this.BeginInvoke(fun () ->
                                scene <- fresh
                                layouts <- scene.Bundle.Layouts.Keys |> List.ofSeq
                                loadedItemCount <- bundle.Items.Count
                                let layoutName =
                                    if List.contains model.LayoutName layouts then model.LayoutName
                                    else defaultArg (List.tryHead layouts) ""
                                model <- Journey.init layouts layoutName (homeCameraFor layoutName)
                                setTitle $" | {bundle.Items.Count} werken"
                                loadingTimer.Start()
                                Task.Run(fun () -> Scene.loadThumbnails scene) |> ignore
                                reloading <- false
                                skControl.Invalidate()) |> ignore
                        with _ ->
                            this.BeginInvoke(fun () -> reloading <- false) |> ignore)
                    |> ignore)
        bundleWatcher.Start()

        // ── Styling loop: saving theme.json restyles the running wall ─────────
        // The renderer reads every colour from Theme at draw time, so a reload plus a repaint is
        // the whole job — no restart, which is what makes styling F# bearable. Editors write a
        // file in several steps (and some write it twice), so the watcher only marks it dirty and
        // a short timer does the reload once the writing has settled. The reload itself therefore
        // runs on the UI thread, like every other write to Theme.
        let mutable themeDirty = false
        let themeWatcher =
            if Theme.filePath = "" then None
            else
                let full = IO.Path.GetFullPath Theme.filePath
                let watcher = new IO.FileSystemWatcher(IO.Path.GetDirectoryName full, IO.Path.GetFileName full)
                watcher.NotifyFilter <- IO.NotifyFilters.LastWrite ||| IO.NotifyFilters.Size ||| IO.NotifyFilters.FileName
                watcher.Changed.Add(fun _ -> themeDirty <- true)
                watcher.Created.Add(fun _ -> themeDirty <- true)
                watcher.Renamed.Add(fun _ -> themeDirty <- true)
                watcher.EnableRaisingEvents <- true
                printfn $"theme: {full} — save the file to restyle, T reloads by hand"
                Some watcher
        let themeTimer = new Timer(Interval = 120)
        themeTimer.Tick.Add(fun _ ->
            if themeDirty then
                themeDirty <- false
                if Theme.reload () then
                    this.BackColor <- Drawing.Color.FromArgb(int Theme.backgroundColor.Red,
                                                             int Theme.backgroundColor.Green,
                                                             int Theme.backgroundColor.Blue)
                    skControl.Invalidate()
                    printfn "theme: reloaded")
        if themeWatcher.IsSome then themeTimer.Start()
        this.FormClosed.Add(fun _ -> themeWatcher |> Option.iter (fun watcher -> watcher.Dispose()))

        // ── Touch → Msgs (wiring; the mapping lives in applyTouch) ────────────
        surface.Contact.Add(fun (phase, id, x, y) -> contact "touch" phase id (x / uiScale) (y / uiScale))

        remoteContact <- lidarContact

        // A still finger becomes a long press; polled because nothing else moves — by the frame
        // while the wall animates, by this timer when it does not
        inputTick <- fun () ->
            // a lidar pointer that fell silent for seconds is let go — the service only speaks when
            // the finger moves (a still finger is silence) and ends a lost finger itself within a
            // second, so this only catches a service that died or a cable that came out
            let gone, alive = PointerInput.expired clock.Elapsed.TotalSeconds LidarGate.silentSeconds pointerWatch
            pointerWatch <- alive
            for id, x, y in gone do
                if inputLog then printfn $"pointer {id}: silent for {LidarGate.silentSeconds:F0} s, released"
                noteLidar Touch.Up id x y
                contact "lidar" Touch.Up id x y
            // ... one that has stood still for seconds is something, not someone — until it moves
            let now = clock.Elapsed.TotalSeconds
            for c in touch.Contacts |> List.filter (fun c -> isLidar c.Id && c.Reach < c.Slop && now - c.StartTime > LidarGate.parkedSeconds) do
                if inputLog then printfn $"pointer {c.Id}: still for {LidarGate.parkedSeconds:F0} s, held until it moves"
                lidarStats <- { lidarStats with Parked = lidarStats.Parked + 1 }
                holdBack c LidarGate.Parked
            // ... and a second pointer that has lived its probation beside a finger is one too
            for id in List.ofSeq held.Keys do
                let h = held[id]
                if h.Why = LidarGate.Probation && now - h.T0 >= LidarGate.probation then admit id h "lived beside a finger"
            spots <- LidarGate.forget now spots
            if inputLog && now - lidarStatsAt > 60.0 && lidarStats <> lidarStatsShown then
                printfn "%s" (LidarGate.describe lidarStats spots)
                lidarStatsShown <- lidarStats
                lidarStatsAt <- now
            if not touch.Contacts.IsEmpty then
                let next, outputs = Touch.tick clock.Elapsed.TotalSeconds touch
                touch <- next
                outputs |> List.iter applyTouch
        let longPressTimer = new Timer(Interval = 60)
        longPressTimer.Tick.Add(fun _ -> inputTick ())
        longPressTimer.Start()

        if kiosk then
            let cursorTimer = new Timer(Interval = 1000)
            cursorTimer.Tick.Add(fun _ ->
                if not cursorHidden && (DateTime.UtcNow - lastMouseMove).TotalSeconds > 3.0 then
                    Cursor.Hide()
                    cursorHidden <- true)
            cursorTimer.Start()

        // Inertial glide after a flick: exponential decay, ~1 s to rest
        inertiaTimer.Tick.Add(fun _ -> inertiaStep ())

        // ── Live relaxation (theme.json layout.relax = 1): the wall settles itself at every zoom ──
        // Warm on a zoom, a resize or a change in what is shown; cool once nothing moves more
        // than a third of a pixel; never a step while a finger is down. R (ResetView) and a
        // switch of layout drop the relaxed positions, so the bake is always one key away.
        let mutable relaxHeat = 0
        let mutable relaxLastZoom = 0f
        let mutable relaxLastSize = (0, 0)
        let mutable relaxLastShown = -1
        let mutable relaxLastTargets: float32[][] = Array.empty
        let mutable relaxVelocity: float32[][] = Array.empty
        /// one frame's worth of relaxation: two steps per 16 ms, whatever the frame rate
        let relaxStep (sinceLastMs: float) =
            if Theme.relax < 0.5 then
                if scene.Relaxed.Count > 0 then scene.Relaxed.Clear()
            elif inCloud () && Scene.timePinned model.LayoutName && (touch.Contacts |> List.forall (fun c -> c.Reach < c.Slop)) && model.Stage = Cloud None then
                let name = model.LayoutName
                // the targets: the stream model when the streams are on, else the bake; when they
                // change (a theme save) the relaxed positions start over from them
                let baked = Scene.targetsFor scene name
                if not (obj.ReferenceEquals(baked, relaxLastTargets)) then
                    relaxLastTargets <- baked
                    scene.Relaxed.Remove name |> ignore
                if baked.Length > 0 && baked[0].Length = 2 then
                    let current =
                        match scene.Relaxed.TryGetValue name with
                        | true, r when r.Length = baked.Length -> r
                        | _ ->
                            let copy = baked |> Array.map Array.copy
                            scene.Relaxed[name] <- copy
                            relaxHeat <- 400
                            copy
                    if relaxVelocity.Length <> current.Length then
                        relaxVelocity <- current |> Array.map (fun _ -> [| 0f; 0f |])
                    let visible = visibleNow ()
                    let lifted = Rendering.Lift.current ()
                    let shown i = lifted = Some i || ((match visible with Some set -> set.Contains i | None -> true) && Tour.alpha i > 0.05f)
                    let shownCount = match visible with Some set -> set.Count | None -> baked.Length
                    let size = (int (viewW ()), int (viewH ()))
                    if abs (model.Camera.Zoom - relaxLastZoom) > 0.02f * relaxLastZoom || size <> relaxLastSize || shownCount <> relaxLastShown then
                        relaxLastZoom <- model.Camera.Zoom
                        relaxLastSize <- size
                        relaxLastShown <- shownCount
                        relaxHeat <- max relaxHeat 400
                    // rising items grow and shrink all the time: keep stepping while that is on
                    if Theme.spotlightGrow > 1.0 || (Rendering.Lift.current ()).IsSome || (Rendering.Lift.dwelling ()).IsSome then
                        Rendering.Spotlight.advance ()
                        relaxHeat <- max relaxHeat 2
                    if relaxHeat > 0 then
                        let settings =
                            { Relax.Settings.defaults with
                                Spring = float32 Theme.relaxSpring
                                XStiffness = float32 Theme.relaxXStiffness
                                Overlap = float32 Theme.relaxOverlap
                                Damping = float32 Theme.relaxDamping }
                        let baseSize = baseSizeNow ()
                        let depth = depthScaleNow ()
                        let rectOf i = Rendering.itemRect model.Camera model.HomeCamera.Zoom baseSize scene current depth i
                        // the held or lifted item stays where it is: the neighbours do the moving
                        let mass i = if Rendering.Lift.holds i then 100f else Relax.massOf (float32 Theme.relaxCardMass) scene.Bundle.Items[i].Kind
                        let mutable largest = 0f
                        for _ in 1 .. max 1 (min 6 (int (round (sinceLastMs / 8.0)))) do
                            largest <- max largest (Relax.step settings model.Camera.Zoom baked current relaxVelocity rectOf mass shown)
                        relaxHeat <- (if largest < 0.3f then 0 else relaxHeat - 1)
                        if relaxHeat = 0 then
                            // for the styling loop: how far the wall moved from its bake to settle
                            let moved = [| for i in 0 .. baked.Length - 1 do if shown i then sqrt ((current[i][0] - baked[i][0]) ** 2f + (current[i][1] - baked[i][1]) ** 2f) * model.Camera.Zoom |]
                            if moved.Length > 0 then
                                let mean = Array.average moved
                                printfn $"relax: settled, {moved.Length} items shown, moved {mean:F1} px on average, {Array.max moved:F0} px at most (zoom {model.Camera.Zoom / model.HomeCamera.Zoom:F2}x home)"
        beforeFrame <- relaxStep

        // ── Presence spring: lean and approach follow the radar, and return when it goes quiet ──
        // Applied as small camera nudges through the normal Msgs, only while nobody is actively
        // panning or zooming (touch or hands), so it never fights the visitor's own gesture
        // Stepped by the frame while the wall animates and by a timer when it does not (a WinForms
        // timer gets no turn while a paint is always pending), by the time since the last step.
        let mutable presenceWasFresh = false
        let mutable presenceLast = clock.Elapsed.TotalSeconds
        // ── The human joystick (docs/beeldengeluid-human-joystick.md) ─────────
        // Modes, zones and knobs in the theme (`joystickMode` …, key J cycles the mode live).
        // The body's sideways walk goes through the same damped pan as a finger's.
        let mutable joyPrevX = 0.5f          // the visitor's lateral position last tick
        let mutable joySpeed = 0f            // window widths per second, eased
        let mutable joyMovedPx = 0f          // the wall's travel in this visit
        let mutable joyMaxProx = 0f
        let mutable joyWasSteering = false
        let mutable joyLastLeft = -100.0     // clock seconds the previous visitor left (the landing effect)
        let mutable guideItem = -1
        let mutable guideAt = -100.0
        let mutable trailAt = -100.0
        let mutable zoomAnchorX = -1f          // where the proximity zoom grows, eased: a jumpy anchor pans the view
        let mutable presenceHomeAt = -1.0      // clock seconds at which the wall goes home after the last visitor left
        /// the timeline back at its opening period and zoom: for the next visitor, and for idling
        let presenceHome () =
            if touch.Contacts.IsEmpty && model.Stage = Cloud None then
                Rendering.Lift.release ()
                if not Tour.active then dispatch ResetView // with the tour the wall goes on from where it is
                zoomNow <- 1f
                leanNow <- 0f
                zoomAnchorX <- -1f
                panPending <- (0f, 0f)
        let presenceTick () =
            let dt = float32 (min 0.1 (clock.Elapsed.TotalSeconds - presenceLast))
            presenceLast <- clock.Elapsed.TotalSeconds
            if presenceByKey then
                let m = skControl.PointToClient Cursor.Position
                presenceLateral <- max 0f (min 1f (float32 m.X / uiScale / max 1f (viewW ())))
                presenceProximity <- max 0f (min 1f (1f - float32 m.Y / uiScale / max 1f (viewH ())))
                presenceSeen <- DateTime.UtcNow
            let fresh = presenceFresh ()
            let arrived = fresh && not presenceWasFresh
            let left = not fresh && presenceWasFresh
            if fresh then
                // someone who just arrived is placed at once; after that the values glide
                let a = if not presenceWasFresh then 1f else 1f - exp (-dt / max presence.Damping 0.05f)
                presenceLateralS <- presenceLateralS + (presenceLateral - presenceLateralS) * a
                presenceProximityS <- presenceProximityS + (presenceProximity - presenceProximityS) * a
                let f = if not presenceWasFresh then 1f else 1f - exp (-dt / 0.1f)
                presenceLateralF <- presenceLateralF + (presenceLateral - presenceLateralF) * f
                presenceProximityF <- presenceProximityF + (presenceProximity - presenceProximityF) * f
            presenceWasFresh <- fresh
            // the hand-over (see presenceHanded)
            let gestured = (DateTime.UtcNow - lastGestureAt).TotalSeconds < float presence.Hold
            let near = fresh && presenceProximityS >= presence.Handover
            let stillNear = fresh && presenceProximityS >= presence.Handover - 0.1f
            let handed = near || gestured || not touch.Contacts.IsEmpty || (presenceHanded && stillNear)
            presenceWhy <-
                if not touch.Contacts.IsEmpty then "lidar in charge: a finger is down"
                elif near then "hand-over: within reach of the glass"
                elif gestured then $"hand-over: a gesture {int (DateTime.UtcNow - lastGestureAt).TotalSeconds} s ago (presenceHold)"
                elif handed then "hand-over: still near the glass"
                else "body steers"
            if handed <> presenceHanded && inputLog then
                printfn (if handed then "presence: hand-over, the lidar is in charge" else "presence: the body steers again")
            if handed && not presenceHanded && near then Sound.arrive Theme.soundVolume
            presenceHanded <- handed
            presenceLevel <- presenceLevel + ((if handed then 0f else 1f) - presenceLevel) * (1f - exp (-dt / 0.6f))
            let mode = Joystick.modeOf Theme.joystickMode
            let zoneNear = float32 Theme.zoneNear
            let wNear, wJoy, wGlass = Joystick.zoneWeights zoneNear presence.Handover presenceProximityS
            if arrived then joyPrevX <- presenceLateralS
            let rawSpeed = if dt > 0f then abs (presenceLateralS - joyPrevX) / dt else 0f
            joySpeed <- joySpeed + (rawSpeed - joySpeed) * (1f - exp (-dt / 0.4f))
            let passerBy = joySpeed > float32 Theme.joystickMaxSpeed
            if passerBy && not handed then presenceWhy <- $"passer-by: {joySpeed:F2} window widths/s (joystickMaxSpeed {Theme.joystickMaxSpeed:F2})"
            elif not handed && wJoy < 0.01f then presenceWhy <- (if fresh then $"body steers the lean/zoom only: proximity {presenceProximityS:F2} below zoneNear {Theme.zoneNear:F2}" else "nobody")
            let leanTarget = if fresh && mode = Joystick.Lean then (presenceLateralS - 0.5f) * 2f * leanMax else 0f
            let zoomTarget =
                if not fresh then 1f
                elif mode = Joystick.Lean then 1f + zoomMax * presenceProximityS
                else 1f + float32 Theme.presenceZoomNear * Joystick.smooth zoneNear (max (zoneNear + 0.05f) presence.Handover) presenceProximityS
            let busy = not touch.Contacts.IsEmpty || not (inCloud ()) || handed
            if not busy then
                let k = 1f - exp (-dt / 1.1f)    // the lean's own pace: about a second to settle
                let kz = 1f - exp (-dt / max 0.2f (float32 Theme.presenceZoomDamping)) // the zoom slower still
                let lean' = leanNow + (leanTarget - leanNow) * k
                let zoom' = zoomNow + (zoomTarget - zoomNow) * kz
                let dLean = lean' - leanNow
                if abs dLean > 0.05f then dispatch (PanBy(dLean, 0f))
                // walking into the timeline: the zoom grows around the year in front of the
                // visitor (their column) - an anchor that follows as slowly as the zoom itself,
                // because zooming around a point that jumps pans the view
                let anchorTarget = if mode <> Joystick.Lean && fresh then presenceLateralS * viewW () else viewW () / 2f
                zoomAnchorX <- (if zoomAnchorX < 0f then anchorTarget else zoomAnchorX + (anchorTarget - zoomAnchorX) * kz)
                if abs (zoom' - zoomNow) > 3e-4f && not Tour.active then // with the tour its camera zooms (tourStep)
                    dispatch (ZoomAt(zoom' / zoomNow, zoomAnchorX, viewH () * 0.55f))
                leanNow <- lean'
                zoomNow <- zoom'
                // the joystick: the sideways walk moves the time, through the damped pan
                if mode <> Joystick.Lean && fresh && wJoy > 0.01f && not passerBy then
                    let px = Joystick.pan mode (float32 Theme.joystickGain) (float32 Theme.joystickRoll) (float32 Theme.joystickBand)
                                          (float32 Theme.joystickDeadband) (viewW ()) (presenceLateralS - 0.5f) (joyPrevX - 0.5f) dt
                    if abs px > 0.01f then
                        panPush (px * wJoy) 0f
                        joyMovedPx <- joyMovedPx + abs px * wJoy
                        joyWasSteering <- true
                // the tour: from the moment someone is detected the time walks with them (tourWalk 1:
                // what is in front of them stays in front of them; below 0 they walk through time),
                // until the joystick zone takes over
                let farWalk = if Tour.active && mode <> Joystick.Lean then 1f - wJoy else 0f
                if fresh && farWalk > 0.01f && not passerBy then
                    let px = (presenceLateralS - joyPrevX) * float32 Theme.tourWalk * viewW ()
                    if abs px > 0.01f then
                        panPush (px * farWalk) 0f
                        joyMovedPx <- joyMovedPx + abs px * farWalk
                        joyWasSteering <- true
            elif fresh then skControl.Invalidate() // keep the glow alive while the visitor gestures
            joyPrevX <- presenceLateralS

            // what the wall draws of the visitor
            let w, h = viewW (), viewH ()
            let colX = presenceLateralS * w
            let clockNow = Rendering.Spotlight.clock ()
            Rendering.Presence.x <- (if fresh then presenceLateralF * w else -1f)
            Rendering.Presence.lensX <- (if fresh then colX else -1f)
            Rendering.Presence.proximity <- presenceProximityF
            Rendering.Presence.near <- wNear
            Rendering.Presence.joystick <- (if passerBy then 0f else wJoy)
            Rendering.Presence.glass <- wGlass
            Rendering.Presence.level <- presenceLevel
            Rendering.Presence.speed <- (if presenceLateralS >= joyPrevX then joySpeed else -joySpeed)
            Rendering.Presence.gestured <- (DateTime.UtcNow - lastGestureAt).TotalSeconds < hintQuietAfterGesture
            Rendering.Spotlight.pace <- 1.0 + Theme.spotlightLively * float (if fresh then wNear else 0f)
            if fresh then
                Rendering.Presence.year <- Rendering.yearAtScreenX model scene colX
                joyMaxProx <- max joyMaxProx presenceProximityS
                if wNear > 0.3f && clockNow - trailAt > 0.25 then
                    trailAt <- clockNow
                    Rendering.Presence.trail.Add(struct (colX, defaultArg Rendering.Presence.year 0, clockNow))
                    while Rendering.Presence.trail.Count > 0 && (let struct (_, _, t) = Rendering.Presence.trail[0] in clockNow - t > Theme.trailSeconds) do
                        Rendering.Presence.trail.RemoveAt 0
                if wGlass > 0.5f && Rendering.Presence.inviteSince < 0.0 then Rendering.Presence.inviteSince <- clockNow
                elif wGlass < 0.3f then Rendering.Presence.inviteSince <- -100.0
            // the others: smoothed a little (the radar wanders), gone after 1.5 s of silence
            let nowUtc = DateTime.UtcNow
            for slot in List.ofSeq persons.Keys do
                let lateral, proximity, seen = persons[slot]
                if (nowUtc - seen).TotalSeconds > 1.5 then
                    persons.Remove slot |> ignore
                    personsS.Remove slot |> ignore
                else
                    let k = 1f - exp (-dt / 0.35f)
                    let sl, sp = match personsS.TryGetValue slot with | true, v -> v | _ -> (lateral, proximity)
                    personsS[slot] <- (sl + (lateral - sl) * k, sp + (proximity - sp) * k)
            Rendering.Presence.others <-
                [ for kv in personsS do
                    if kv.Key <> presenceUser then
                        let sl, sp = kv.Value
                        let near, _, _ = Joystick.zoneWeights zoneNear presence.Handover sp
                        // the locked user is also in /person/*; when the service told us no user, keep
                        // whoever stands where the steering column is out of the list
                        if not (fresh && abs (sl - presenceLateralS) < 0.06f && abs (sp - presenceProximityS) < 0.12f) then
                            yield sl * w, sp, near ]
            if arrived then
                // a visitor starts at the opening period, whatever the previous one left behind
                if (DateTime.UtcNow - lastGestureAt).TotalSeconds > float presence.Hold then presenceHome ()
                presenceHomeAt <- -1.0
                Rendering.Presence.arrivedAt <- clockNow
                joyMovedPx <- 0f
                joyMaxProx <- 0f
                joyWasSteering <- false
                if clockNow - joyLastLeft < 6.0 then telemetry.Event("landing", [ "after_s", box (Math.Round(clockNow - joyLastLeft, 1)) ])
            if left then
                presenceHomeAt <- clockNow + 3.0
                Rendering.Presence.leftAt <- clockNow
                Rendering.Presence.lastYear <- defaultArg Rendering.Presence.year 0
                Rendering.Presence.inviteSince <- -100.0
                joyLastLeft <- clockNow
                if joyMaxProx < zoneNear then telemetry.Event("pass", [ "max_prox", box (Math.Round(float joyMaxProx, 2)) ])
                elif joyWasSteering && joyMovedPx > 0.2f * w then telemetry.Event("joystick", [ "px", box (int joyMovedPx); "mode", box (int Theme.joystickMode) ])

            if presenceHomeAt > 0.0 && clockNow >= presenceHomeAt then
                presenceHomeAt <- -1.0
                if not fresh then presenceHome ()
            // the guide: in the lens the important items get the ring, the most important a short lift
            let guiding = mode <> Joystick.Lean && fresh && not handed && not passerBy && wJoy > 0.2f && inCloud () && model.Stage = Cloud None
            if guiding then
                let positions, baseSize, depth, visible = positionsNow (), baseSizeNow (), depthScaleNow (), visibleNow ()
                let shown i = match visible with Some set -> set.Contains i | None -> true
                let lensW = float32 Theme.lensWidth
                let candidates =
                    [ for i in 0 .. min scene.Bundle.Items.Count positions.Length - 1 do
                        let kind = scene.Bundle.Items[i].Kind
                        if shown i && Tour.hittable i && (kind = "album" || kind = "news" || kind = "movement") then
                            let r = Rendering.itemRect model.Camera model.HomeCamera.Zoom baseSize scene positions depth i
                            let d = abs (r.MidX - colX) / lensW
                            if d < 1f && r.Bottom > 0f && r.Top < h then
                                let imp = Rendering.Guide.importance scene i
                                if imp >= float32 Theme.guideMin then yield i, imp * (1f - 0.5f * d), d ]
                    |> List.sortByDescending (fun (_, s, _) -> s)
                Rendering.Guide.rings <- candidates |> List.truncate 2 |> List.map (fun (i, _, d) -> i, (1f - d) * wJoy)
                let within = candidates |> List.filter (fun (_, _, d) -> d < 0.35f) |> List.map (fun (i, _, _) -> i)
                let next = if within.IsEmpty then None else Some(otherKindFirst (fun i -> scene.Bundle.Items[i].Kind) within)
                match next with
                | Some i when i <> guideItem && clockNow - guideAt >= Theme.guideGap
                              && (Rendering.Lift.current().IsNone || Rendering.Lift.isGuided ()) ->
                    forwardLastKind <- scene.Bundle.Items[i].Kind
                    if inputLog then printfn $"guide: lift {i} ({scene.Bundle.Items[i].Kind}) {scene.Bundle.Items[i].Title}"
                    let h0 = Rendering.unliftedHeight model.Camera model.HomeCamera.Zoom baseSize scene depth i
                    Rendering.Lift.setGuided i (Rendering.liftTargetFor scene i h0 (int w) (int h))
                    guideItem <- i
                    guideAt <- clockNow
                    telemetry.Event("guide_tile", [ "item", box scene.Bundle.Items[i].Id ])
                    Sound.tile (if scene.Bundle.Items[i].Date.HasValue then Some scene.Bundle.Items[i].Date.Value.Year else None) Theme.soundVolume
                | _ -> ()
                if guideItem >= 0 && Rendering.Lift.isGuided () && clockNow - guideAt > Theme.guideLiftSeconds then
                    Rendering.Lift.release ()
                    guideItem <- -1
            else
                if not Rendering.Guide.rings.IsEmpty then Rendering.Guide.rings <- []
                if Rendering.Lift.isGuided () then
                    Rendering.Lift.release ()
                    guideItem <- -1

            // Focus line: the work in front of the visitor answers; its caption once they stand still.
            // Hands and fingers have a cursor of their own, so the line yields to them.
            let handsSeen =
                handCursors |> Array.exists (fun c ->
                    match c with
                    | Some(_, _, seen) -> (DateTime.UtcNow - seen).TotalSeconds < 0.6
                    | None -> false)
            if fresh && inCloud () && touch.Contacts.IsEmpty && not handsSeen && not handed then
                let now = clock.Elapsed.TotalSeconds
                let still =
                    match focusStill with
                    | Some s -> Focus.step now presenceLateralS s
                    | None -> Focus.start now presenceLateralS
                focusStill <- Some still
                let w, h = viewW (), viewH ()
                let positions, baseSize, depth, visible = positionsNow (), baseSizeNow (), depthScaleNow (), visibleNow ()
                let shown i = match visible with Some set -> set.Contains i | None -> true
                let candidates =
                    seq {
                        for i in 0 .. scene.Bundle.Items.Count - 1 do
                            let kind = scene.Bundle.Items[i].Kind
                            if shown i && Tour.hittable i && kind <> "period" && kind <> "event" then
                                let rect = Rendering.itemRect model.Camera model.HomeCamera.Zoom baseSize scene positions depth i
                                if rect.Right > 0f && rect.Left < w then
                                    yield { Focus.Index = i; Focus.CenterX = rect.MidX; Focus.CenterY = rect.MidY
                                            Focus.Width = rect.Width; Focus.Height = rect.Height }
                    }
                let picked = Focus.pick focusItem (presenceLateralS * w) w h candidates
                if picked <> focusItem then
                    focusItem <- picked
                    if model.Hovered <> picked then dispatch (Hover picked)
                let target = if picked.IsSome && Focus.heldFor now still >= captionAfter then 1f else 0f
                focusCaption <- focusCaption + (target - focusCaption) * 0.16f
                match picked with
                | Some i when focusCaption > 0.5f && focusCaptionLogged <> Some i ->
                    focusCaptionLogged <- Some i
                    telemetry.Event("focus_caption", [ "item", box scene.Bundle.Items[i].Id ])
                | _ -> ()
                skControl.Invalidate()
            elif focusItem.IsSome || focusStill.IsSome then
                if focusItem.IsSome && model.Hovered = focusItem && not handsSeen then dispatch (Hover None)
                focusItem <- None
                focusCaption <- 0f
                if not fresh then
                    // the visitor left: the next one gets the caption and the hint afresh
                    focusStill <- None
                    focusCaptionLogged <- None
                    swipeHintLogged <- false
                skControl.Invalidate()
        presenceStep <- presenceTick

        // ── The tour (Tour.fs, docs/beeldengeluid-rondleiding.md) ─────────────
        // Nothing touched for tourAfter seconds and nobody detected: the wall tours its streams.
        // Someone detected: the turns stop, the time walks with them and the wall fills in as they
        // come closer. A touch, a click, the wheel or a key: the wall is theirs at once.
        let mutable tourLast = clock.Elapsed.TotalSeconds
        let mutable tourWasEngaged = true
        let mutable tourLogAt = 0.0
        tourStep <- fun () ->
            let now = clock.Elapsed.TotalSeconds
            let dt = min 0.1 (now - tourLast)
            tourLast <- now
            let streamModel = if Tour.enabled && model.Stage = Cloud None then Scene.streamModelFor scene model.LayoutName else None
            match streamModel with
            | Some sm when sm.Runs.Length > 0 ->
                Tour.active <- true
                Tour.bind scene.Bundle.Items (Scene.albumQuantiles scene) (Scene.newsQuantiles scene) sm
                let visible = visibleNow ()
                let baseSize = baseSizeNow ()
                let depth = depthScaleNow ()
                let view: Tour.View =
                    { Model = sm; Items = scene.Bundle.Items; Positions = positionsNow ()
                      Shown = (fun i -> match visible with Some set -> set.Contains i | None -> true)
                      Width = viewW (); Height = viewH (); HomeZoom = model.HomeCamera.Zoom; Camera = model.Camera
                      Height0 = (fun cam i -> Rendering.unliftedHeight cam model.HomeCamera.Zoom baseSize scene depth i) }
                let quietFor = (DateTime.UtcNow - tourTouchedAt).TotalSeconds
                let handsOn = quietFor < Theme.tourAfter || not touch.Contacts.IsEmpty || not model.SearchResults.IsEmpty || ArticleBrowser.isOpen ()
                let fresh = presenceFresh ()
                let target =
                    if handsOn then 1f
                    elif fresh then Tour.engagementFor presenceProximityS presence.Handover
                    else 0f
                let e = Tour.engagement
                let e' =
                    if handsOn && quietFor < 1.0 then 1f // a touch: the wall is theirs at once
                    elif target > e then e + (target - e) * (1f - exp (-float32 dt / 0.5f))
                    else e + (target - e) * (1f - exp (-float32 dt / 2.0f))
                Tour.engagement <- (if abs (e' - target) < 0.002f then target else e')
                // someone there (detected, or a hand on the wall): the tour holds still; nobody: it
                // runs, also while the wall is still thinning out (no empty pause before the flight)
                let engaged = target > 0f
                if engaged && not tourWasEngaged then
                    Tour.keepFeatured ()
                    Tour.interrupt ()
                    if inputLog then printfn $"""tour: {(if handsOn then "a touch" else "someone detected")} - the large covers stay ({Tour.kept.Count}), the wall fills in"""
                elif not engaged && tourWasEngaged && inputLog then printfn "tour: nobody there - the tour goes on"
                tourWasEngaged <- engaged
                if engaged then
                    // what they see now stays: the guide's rings, the lift, the caption they stood still for
                    for (i, p) in Rendering.Guide.rings do
                        if p > 0.5f then Tour.keep i
                    Rendering.Lift.current () |> Option.iter Tour.keep
                    if focusCaption > 0.5f then focusItem |> Option.iter Tour.keep
                if target <= 0f && Tour.engagement < 0.3f then Tour.fadeKept (float32 dt)
                if not engaged then
                    // nobody there: what was lifted goes back first, and the dwaal's swarm round it with
                    // it; otherwise the swarm would ride along on the tour's camera (release is guarded:
                    // nothing while nothing is lifted or it is already going back)
                    Rendering.Lift.release ()
                    model <- { model with Camera = clampCamera (Tour.advance view dt) }
                    if inputLog && now - tourLogAt > 10.0 then
                        tourLogAt <- now
                        printfn $"{Tour.describe view}"
                elif fresh && not handsOn && not presenceHanded && touch.Contacts.IsEmpty then
                    // from the tour's framing to the wall's own as they come closer
                    let w, h = viewW (), viewH ()
                    let anchorX = presenceLateralS * w
                    let glassZoom = model.HomeCamera.Zoom * (1f + float32 Theme.presenceZoomNear)
                    let goal = Tour.engagedCamera view anchorX glassZoom
                    let k = 1f - exp (-float32 dt / max 0.2f (float32 Theme.presenceZoomDamping))
                    model <- { model with Camera = clampCamera (Tour.easeCamera model.Camera goal k anchorX h) }
            | _ -> Tour.active <- false
        let presenceTimer = new Timer(Interval = 33)
        presenceTimer.Tick.Add(fun _ -> presenceTick ())
        presenceTimer.Start()

        // ── Mouse → Msgs ──────────────────────────────────────────────────────
        skControl.MouseDown.Add(fun e ->
            lastInputSource <- "mouse"
            noteInteraction ()
            noteGesture ()
            dragging <- true
            dragMoved <- 0f
            lastMouse <- e.Location)

        skControl.MouseUp.Add(fun e ->
            dragging <- false
            if dragMoved < 5f then tapAt (float32 e.X / uiScale, float32 e.Y / uiScale))

        skControl.MouseMove.Add(fun e ->
            if e.Location <> lastMouse then noteInteraction ()
            let dx, dy = float32 (e.X - lastMouse.X) / uiScale, float32 (e.Y - lastMouse.Y) / uiScale
            lastMouse <- e.Location
            if kiosk && cursorHidden then
                Cursor.Show()
                cursorHidden <- false
            lastMouseMove <- DateTime.UtcNow
            if dragging && inCloud () then
                dragMoved <- dragMoved + abs dx + abs dy
                dispatch (PanBy(dx, dy))
            elif dragging then
                dragMoved <- dragMoved + abs dx + abs dy
            elif inCloud () then
                dispatch (Hover(Rendering.hitTest model scene (baseSizeNow ()) (positionsNow ())
                                    (depthScaleNow ()) (visibleNow ()) (float32 e.X / uiScale, float32 e.Y / uiScale))))

        skControl.MouseWheel.Add(fun e ->
            tourTouchedAt <- DateTime.UtcNow
            noteInteraction ()
            if inCloud () then
                dispatch (ZoomAt(exp (float32 e.Delta / 800f), float32 e.X / uiScale, float32 e.Y / uiScale)))

        skControl.MouseDoubleClick.Add(fun e ->
            if inCloud () then
                Rendering.hitTest model scene (baseSizeNow ()) (positionsNow ()) (depthScaleNow ())
                                  (visibleNow ()) (float32 e.X / uiScale, float32 e.Y / uiScale)
                |> Option.iter (Activate >> dispatch))

        // ── Keyboard → Msgs ───────────────────────────────────────────────────
        searchBox.TextChanged.Add(fun _ -> dispatch (SearchInput searchBox.Text))

        this.KeyUp.Add(fun e -> if e.KeyCode = Keys.P then presenceByKey <- false)
        this.KeyDown.Add(fun e ->
            if e.KeyCode <> Keys.F12 then noteInteraction () // the frame capture is not a visitor
            if e.KeyCode <> Keys.F12 && e.KeyCode <> Keys.P && e.KeyCode <> Keys.I then tourTouchedAt <- DateTime.UtcNow
            if searchBox.Focused && e.KeyCode <> Keys.Escape then () // let the textbox type
            else
                match e.KeyCode with
                | Keys.H -> dispatch ToggleHelp
                // Styling: the file watcher already reloads on save — this is for the times you
                // want to see the same file applied again (or wrote it from another machine)
                | Keys.T ->
                    if Theme.reload () then
                        printfn $"theme: {Theme.filePath} reloaded"
                        skControl.Invalidate()
                    else printfn "theme: no theme file loaded — point at one with --theme"
                | Keys.A ->
                    match animation with
                    | Some _ -> stopAnimation ()
                    | None -> startAnimation ()
                | Keys.O ->
                    // the stream order, live: the heaviest or the longest line in the middle. The
                    // stream model rebuilds on its settings key, the relaxation restarts from the
                    // new targets by itself
                    Theme.streamOrder <- (if Theme.streamOrder >= 0.5 then 0.0 else 1.0)
                    scene.Relaxed.Clear() // the items jump to the new targets now, whatever the relaxation is doing
                    printfn $"""streams: {(if Theme.streamOrder >= 0.5 then "de langste stroming in het midden" else "de zwaarste stroming in het midden")} (streamOrder {int Theme.streamOrder}; theme.json wint bij de volgende save)"""
                    skControl.Invalidate()
                | Keys.P ->
                    if not presenceByKey && inputLog then printfn "presence: P held - a visitor at the mouse (x = place along the window, y = distance: the top is the glass)"
                    presenceByKey <- true
                | Keys.I when Tour.enabled ->
                    // the tour now, for trying it: as if nobody had touched anything for a while
                    tourTouchedAt <- DateTime.MinValue
                    Tour.engagement <- min Tour.engagement 0.3f
                    printfn "tour: now (I) - a click, the wheel or another key ends it"
                | Keys.J ->
                    Theme.joystickMode <- float ((int (Math.Round Theme.joystickMode) + 1) % 4)
                    printfn $"joystick: {Joystick.describe (Joystick.modeOf Theme.joystickMode)} (joystickMode {int Theme.joystickMode}; theme.json wint bij de volgende save)"
                    skControl.Invalidate()
                | Keys.F12 ->
                    let dir = IO.Path.Combine(IO.Path.GetTempPath(), "CollectionKit-frames")
                    snapshotPath <- Some(IO.Path.Combine(dir, DateTime.Now.ToString("yyyyMMdd-HHmmss-fff") + ".png"))
                    skControl.Invalidate()
                | Keys.R ->
                    scene.Relaxed.Clear() // back to the bake; the relaxation warms up again by itself
                    dispatch ResetView
                | Keys.L ->
                    // Cycle layouts; re-fit the camera because layout scales differ. Switching
                    // to a time-pinned layout ends any network re-arrangement: the timeline is
                    // the way back from a rearranged neighbourhood.
                    match layouts with
                    | [] | [ _ ] -> ()
                    | _ ->
                        let currentIndex = layouts |> List.findIndex (fun l -> l = model.LayoutName)
                        let next = layouts[(currentIndex + 1) % layouts.Length]
                        if Scene.timePinned next then stopNetworkAnimation ()
                        scene.Relaxed.Clear()
                        dispatch (SwitchLayout next)
                        model <- { model with Camera = homeCameraFor next; HomeCamera = homeCameraFor next }
                        skControl.Invalidate()
                | Keys.F when e.Control -> searchBox.Focus() |> ignore
                | Keys.Escape ->
                    if searchBox.Focused then skControl.Focus() |> ignore
                    elif model.SearchQuery <> "" then searchBox.Text <- ""
                    elif (match model.Stage with Cloud None -> false | _ -> true) || not model.History.IsEmpty then
                        dispatch GoBack
                    elif not wallStack.IsEmpty then leaveWallRef ()
                    else this.Close()
                | _ -> ())
