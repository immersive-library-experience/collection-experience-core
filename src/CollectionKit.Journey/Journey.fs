namespace CollectionKit.Journey

/// The pure MVU core of every CollectionKit explorer.
///
/// Architecture note (why this module looks the way it does):
///  • Model / Msg / update are pure — no I/O, no UI types, no framework references. Hosts
///    (WinForms+Skia today; Fabulous, the TouchDesigner conductor, or a Fable web app later)
///    own the render loop and translate their input events into Msgs.
///  • Side effects are returned as DATA (the Effect list): the host interprets them (runs the
///    search provider, opens a browser, …) and dispatches result Msgs back in. This keeps the
///    core deterministic and unit-testable, and is exactly the shape Fable can compile for web.
///  • Items are referred to by INDEX into the bundle's canonical item order — the same convention
///    the bundle format uses for vectors/layouts, so no id lookups are needed in the hot path.

/// 2D camera: screen = world * Zoom + Offset. (3D layouts are the TouchDesigner renderer's
/// domain; .NET explorers are 2D-first by design.)
type Camera =
    { OffsetX: float32
      OffsetY: float32
      Zoom: float32 }

module Camera =
    let initial = { OffsetX = 0f; OffsetY = 0f; Zoom = 1f }

    let worldToScreen (cam: Camera) (wx: float32, wy: float32) =
        (wx * cam.Zoom + cam.OffsetX, wy * cam.Zoom + cam.OffsetY)

    let screenToWorld (cam: Camera) (sx: float32, sy: float32) =
        ((sx - cam.OffsetX) / cam.Zoom, (sy - cam.OffsetY) / cam.Zoom)

    /// Camera that shows the world rectangle centred in a viewport, with margin.
    let fit (viewportW: float32) (viewportH: float32) (minX, minY, maxX, maxY) =
        let worldW = max 1e-3f (maxX - minX)
        let worldH = max 1e-3f (maxY - minY)
        let zoom = 0.9f * min (viewportW / worldW) (viewportH / worldH)
        { Zoom = zoom
          OffsetX = viewportW / 2f - (minX + worldW / 2f) * zoom
          OffsetY = viewportH / 2f - (minY + worldH / 2f) * zoom }

    /// Zoom as applied to ITEM SIZES. Past the home zoom sizes follow the SQUARE ROOT of the
    /// camera zoom (anchored so sizeZoom homeZoom = homeZoom): distances spread 1:1 but sizes
    /// only half as fast, so zooming in opens space between overlapping items. Below the home
    /// zoom sizes stay 1:1 — the far overview keeps items proportional to their spacing
    /// (the square root there would do the opposite: relative overlap growing into mush).
    let sizeZoom (homeZoom: float32) (cam: Camera) =
        let hz = max 1e-6f homeZoom
        if cam.Zoom <= hz then cam.Zoom else sqrt (cam.Zoom * hz)

    /// Zoom further in around the viewport centre. Opening views use this so the visitor
    /// starts INSIDE the wealth of the collection instead of seeing it as a distant ball.
    let immerse (viewportW: float32) (viewportH: float32) (factor: float32) (cam: Camera) =
        let cx, cy = viewportW / 2f, viewportH / 2f
        let wx, wy = screenToWorld cam (cx, cy)
        let zoom = cam.Zoom * factor
        { Zoom = zoom; OffsetX = cx - wx * zoom; OffsetY = cy - wy * zoom }

/// The visitor journey (modelled on the original Rijksmuseum touch installation):
/// a curated cloud → tap a work → the work alone, fullscreen → tap again → its story
/// (description, QR, actions) → the network of related works around it.
type Stage =
    /// The cloud. focus = None shows the bundle's curated opening set;
    /// focus = Some i shows the items most related to i, centred on it.
    | Cloud of focus: int option
    /// One work fullscreen — the image and nothing else.
    | Immersed of item: int
    /// The fullscreen work with its story: description, QR code, source link, back / network.
    | Reading of item: int

type Model =
    { /// Name of the active layout (must exist in the bundle's layouts).
      LayoutName: string
      AvailableLayouts: string list
      Camera: Camera
      /// Camera that frames the whole collection — target of ResetView.
      HomeCamera: Camera
      Stage: Stage
      /// Back stack: where the back gesture returns to, with the camera each stage had.
      History: (Stage * Camera) list
      /// Swarm journey (profile renderer "journey": "swarm" — the B&G/JazzSwarm behaviour):
      /// tapping a work goes STRAIGHT to its network with a side panel, no fullscreen stages —
      /// every tap re-centres the swarm on the new selection.
      Swarm: bool
      Hovered: int option
      SearchQuery: string
      /// Item indices matching the current search, best first. Empty = no active search filter.
      SearchResults: int list
      ShowHelp: bool }

type Msg =
    | PanBy of dx: float32 * dy: float32
    | ZoomAt of factor: float32 * screenX: float32 * screenY: float32
    | Hover of int option
    /// Primary gesture on the scene: an item (or empty space) was tapped. What it means
    /// depends on the stage — see update.
    | Tap of int option
    /// "Open" gesture on an item (double-click / long-press) — produces the OpenUrl effect.
    | Activate of int
    /// The back icon / Esc: return to the previous stage (and its camera).
    | GoBack
    /// Attract-mode / conductor: pull one work fullscreen regardless of journey style
    /// (the swarm journey never reaches Immersed via Tap). Back returns to where the
    /// visitor — or the drifting attract camera — was.
    | ShowCase of int
    /// The network icon in Reading: show the cloud of items related to this one.
    | ShowNetwork of int
    | SearchInput of string
    | SearchCompleted of int list
    | SwitchLayout of string
    | ToggleHelp
    | ResetView

/// Side effects as data, interpreted by the host.
type Effect =
    | RunSearch of query: string
    | OpenItemUrl of itemIndex: int
    /// The stage now needs a different framing (e.g. a network cloud centred on an item);
    /// only the host knows viewport + positions, so it computes and applies the camera.
    | RefitCamera of focus: int option

module Journey =
    let init (availableLayouts: string list) (defaultLayout: string) (homeCamera: Camera) : Model =
        { LayoutName =
            if List.contains defaultLayout availableLayouts then defaultLayout
            else List.tryHead availableLayouts |> Option.defaultValue ""
          AvailableLayouts = availableLayouts
          Camera = homeCamera
          HomeCamera = homeCamera
          Stage = Cloud None
          History = []
          Swarm = false
          Hovered = None
          SearchQuery = ""
          SearchResults = []
          ShowHelp = false }

    /// Enter a stage, remembering where we came from (capped: a wall runs for days).
    let private enter (stage: Stage) (model: Model) =
        { model with Stage = stage
                     History = (model.Stage, model.Camera) :: model.History |> List.truncate 32
                     Hovered = None }

    let update (msg: Msg) (model: Model) : Model * Effect list =
        match msg with
        | PanBy (dx, dy) ->
            let cam = model.Camera
            { model with Camera = { cam with OffsetX = cam.OffsetX + dx; OffsetY = cam.OffsetY + dy } }, []

        | ZoomAt (factor, sx, sy) ->
            // Zoom around the cursor: the world point under it must stay put on screen
            let cam = model.Camera
            let zoom = max 0.02f (min 100f (cam.Zoom * factor))
            let wx, wy = Camera.screenToWorld cam (sx, sy)
            { model with Camera = { Zoom = zoom; OffsetX = sx - wx * zoom; OffsetY = sy - wy * zoom } }, []

        | Hover hovered ->
            (if hovered = model.Hovered then model else { model with Hovered = hovered }), []

        | Tap target ->
            match model.Stage, target with
            // Swarm journey: a tap re-centres the swarm on the tapped work immediately —
            // side panel + neighbourhood in one gesture (the JazzSwarm behaviour)
            | Cloud _, Some item when model.Swarm ->
                enter (Cloud(Some item)) model, [ RefitCamera(Some item) ]
            // Cloud: tapping a work pulls it fullscreen; tapping space does nothing
            | Cloud _, Some item -> enter (Immersed item) model, []
            | Cloud _, None -> model, []
            // Fullscreen image: any tap reveals the story. Same item, one step deeper —
            // no history push, so back returns to the cloud (like the original's close)
            | Immersed item, _ -> { model with Stage = Reading item }, []
            // Reading: taps outside the chrome fold the story away again
            | Reading item, _ -> { model with Stage = Immersed item }, []

        | Activate itemIndex ->
            model, [ OpenItemUrl itemIndex ]

        | GoBack ->
            match model.History with
            | (stage, camera) :: rest ->
                { model with Stage = stage; Camera = camera; History = rest }, []
            | [] ->
                (match model.Stage with
                 | Cloud None -> model, []
                 | _ -> { model with Stage = Cloud None; Camera = model.HomeCamera }, [])

        | ShowCase item ->
            enter (Immersed item) model, []

        | ShowNetwork item ->
            // From the story to the work's neighbourhood; back returns to the story
            enter (Cloud(Some item)) model, [ RefitCamera(Some item) ]

        | SearchInput query ->
            if System.String.IsNullOrWhiteSpace query then
                // Clearing the query drops the filter immediately — no round-trip needed
                { model with SearchQuery = ""; SearchResults = [] }, []
            else
                { model with SearchQuery = query }, [ RunSearch query ]

        | SearchCompleted hits ->
            // Stale results (query already cleared) must not resurrect the filter
            (if model.SearchQuery = "" then model else { model with SearchResults = hits }), []

        | SwitchLayout name ->
            (if List.contains name model.AvailableLayouts then { model with LayoutName = name } else model), []

        | ToggleHelp ->
            { model with ShowHelp = not model.ShowHelp }, []

        | ResetView ->
            { model with Camera = model.HomeCamera; Stage = Cloud None; History = []; Hovered = None }, []
