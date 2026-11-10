namespace CollectionKit.Explorer

open System
open System.Runtime.InteropServices
open System.Windows.Forms
open SkiaSharp
open SkiaSharp.Views.Desktop

/// Multi-touch → gestures, pure and testable. The host feeds raw contact events (from WM_POINTER)
/// plus a clock and gets back what the visitor meant: pan, pinch-zoom, tap, long-press, flick.
/// Mirrors the sensor-service intents on purpose — touch, hands and the mouse end in the same Msgs.
module Touch =

    type Phase = Down | Move | Up

    type Contact =
        { Id: uint32
          X: float32; Y: float32
          StartX: float32; StartY: float32
          StartTime: float
          LastTime: float
          Path: float32                 // distance travelled
          Reach: float32                // farthest it strayed from where it landed: decides tap vs drag
          Slop: float32                 // how far it may stray and still be a tap (per input, see Rules)
          TapMax: float                 // how long a tap may be held, seconds
          PanFromSlop: bool             // pans only once Reach has passed Slop
          VX: float32; VY: float32 }    // smoothed velocity, px/s (for the flick)

    type Output =
        | Pan of dx: float32 * dy: float32
        | Zoom of factor: float32 * cx: float32 * cy: float32
        | Tap of x: float32 * y: float32
        | LongPress of x: float32 * y: float32
        | Flick of vx: float32 * vy: float32
        | Fingers of int                // contact count changed (feedback, logging)

    type State =
        { Contacts: Contact list        // oldest first; the two oldest drive a pinch
          PinchDist: float32
          PinchCX: float32; PinchCY: float32
          Multi: bool                   // two fingers were down at some point in this gesture
          LongPressFired: bool }

    let initial = { Contacts = []; PinchDist = 0f; PinchCX = 0f; PinchCY = 0f; Multi = false; LongPressFired = false }

    let tapSlop = 12f            // px a finger on the glass may stray and still count as a tap
    let tapMaxSeconds = 0.5
    let longPressSeconds = 0.6
    let flickMinSpeed = 300f     // px/s at release

    /// How forgiving a tap is depends on what reports the finger.
    type Rules =
        { Slop: float32
          TapMaxSeconds: float
          PanFromSlop: bool }           // no pan while the finger is still within its slop

    /// The touch screen: precise, so tight, and it pans from the first pixel.
    let screen = { Slop = tapSlop; TapMaxSeconds = tapMaxSeconds; PanFromSlop = false }
    /// The lidar's finger in the plane before the glass: the scan jitters a few millimetres and the
    /// finger enters at a slant, so it may stray three times as far; a finger held in the plane is
    /// a choice, not a press, so a tap may last right up to the dwell (which the host turns into a
    /// select as well); and the jitter must not tremble the wall, so a pan only starts once the
    /// finger has clearly left where it landed.
    let lidar = { Slop = 36f; TapMaxSeconds = longPressSeconds; PanFromSlop = true }

    let private dist (a: Contact) (b: Contact) = sqrt ((a.X - b.X) * (a.X - b.X) + (a.Y - b.Y) * (a.Y - b.Y))
    let private centroid (a: Contact) (b: Contact) = (a.X + b.X) / 2f, (a.Y + b.Y) / 2f

    /// A contact that has not left the place it landed and pans only from its slop: still deciding
    /// whether it is a finger at all (the lidar's view of a knuckle, a speck beside the hand).
    let private still (c: Contact) = c.PanFromSlop && c.Reach < c.Slop

    let private withPinchBaseline (s: State) =
        match s.Contacts with
        | a :: b :: _ ->
            let cx, cy = centroid a b
            // two fingers on the glass are a pinch from the start; the lidar's second point only
            // counts once it has moved (see the Move branch)
            { s with PinchDist = dist a b; PinchCX = cx; PinchCY = cy; Multi = s.Multi || not (still a || still b) }
        | _ -> s

    /// One raw contact event; time in seconds from any monotonic clock. The rules are taken at Down
    /// and travel with the contact, so fingers from different inputs can be down together.
    let stepWith (rules: Rules) (phase: Phase) (id: uint32) (x: float32) (y: float32) (time: float) (s: State) : State * Output list =
        match phase with
        | Down ->
            let c = { Id = id; X = x; Y = y; StartX = x; StartY = y; StartTime = time; LastTime = time
                      Path = 0f; Reach = 0f; Slop = rules.Slop; TapMax = rules.TapMaxSeconds; PanFromSlop = rules.PanFromSlop
                      VX = 0f; VY = 0f }
            let contacts = (s.Contacts |> List.filter (fun k -> k.Id <> id)) @ [ c ]
            // a long press that already fired stays fired while its finger is down: a speck
            // landing beside it must not make it fire (and select) again
            let s' = withPinchBaseline { s with Contacts = contacts; LongPressFired = s.LongPressFired && not s.Contacts.IsEmpty }
            s', [ Fingers contacts.Length ]
        | Move ->
            match s.Contacts |> List.tryFind (fun k -> k.Id = id) with
            | None -> s, []
            | Some c ->
                let dt = max 1e-3 (time - c.LastTime)
                let dx, dy = x - c.X, y - c.Y
                let vx, vy = float32 (float dx / dt), float32 (float dy / dt)
                let fromStart = sqrt ((x - c.StartX) * (x - c.StartX) + (y - c.StartY) * (y - c.StartY))
                let c' = { c with X = x; Y = y; LastTime = time; Path = c.Path + abs dx + abs dy; Reach = max c.Reach fromStart
                                  VX = 0.6f * c.VX + 0.4f * vx; VY = 0.6f * c.VY + 0.4f * vy }
                let contacts = s.Contacts |> List.map (fun k -> if k.Id = id then c' else k)
                // What one finger's move pans: nothing while it is still within its slop; when it
                // leaves, the whole way from where it landed, so the wall joins the finger and the
                // work under it stays under it from then on
                let ownPan =
                    if still c' || (dx = 0f && dy = 0f) then []
                    elif still c then [ Pan(x - c.StartX, y - c.StartY) ]
                    else [ Pan(dx, dy) ]
                match contacts with
                | [ _ ] -> { s with Contacts = contacts }, ownPan
                | a :: b :: _ when (a.Id = id || b.Id = id) && (still a || still b || still c) ->
                    // one of the two has not left its landing place (or is leaving it just now):
                    // the older finger pans alone, the pinch baseline follows, so a second finger
                    // zooms from where it starts moving — with no jump of the wall at that moment
                    let cx, cy = centroid a b
                    { s with Contacts = contacts; PinchDist = dist a b; PinchCX = cx; PinchCY = cy }, (if a.Id = id then ownPan else [])
                | a :: b :: _ when a.Id = id || b.Id = id ->
                    // Windows reports the two fingers as separate messages: acting on the first
                    // alone would wobble the midpoint by half a step each frame. Emit once the
                    // other finger has reported in this frame too — or is provably at rest.
                    let other = if a.Id = id then b else a
                    let age = time - other.LastTime
                    let sameFrame = age < 0.004
                    let atRest = age > 0.03
                    if not (sameFrame || atRest) then { s with Contacts = contacts }, []
                    else
                        let d = dist a b
                        let cx, cy = centroid a b
                        let outputs =
                            [ if abs (cx - s.PinchCX) > 0.01f || abs (cy - s.PinchCY) > 0.01f then Pan(cx - s.PinchCX, cy - s.PinchCY)
                              if s.PinchDist > 1f && d > 1f && abs (d - s.PinchDist) > 0.01f then Zoom(d / s.PinchDist, cx, cy) ]
                        { s with Contacts = contacts; PinchDist = d; PinchCX = cx; PinchCY = cy; Multi = true }, outputs
                | _ -> { s with Contacts = contacts }, [] // a third finger is ignored
        | Up ->
            match s.Contacts |> List.tryFind (fun k -> k.Id = id) with
            | None -> s, []
            | Some c ->
                let remaining = s.Contacts |> List.filter (fun k -> k.Id <> id)
                // the oldest contact taps or flicks if nothing else that counts as a finger is down
                let alone = s.Contacts.Head.Id = id && List.forall still remaining
                let outputs =
                    [ if alone && not s.Multi then
                          let held = time - c.StartTime
                          if c.Reach < c.Slop && held < c.TapMax && not s.LongPressFired then Tap(c.X, c.Y)
                          elif c.Reach >= c.Slop && time - c.LastTime < 0.1 then
                              let speed = sqrt (c.VX * c.VX + c.VY * c.VY)
                              if speed > flickMinSpeed then Flick(c.VX, c.VY)
                      Fingers remaining.Length ]
                let s' = { s with Contacts = remaining; LongPressFired = (s.LongPressFired && not remaining.IsEmpty); Multi = (s.Multi && not remaining.IsEmpty) }
                withPinchBaseline s', outputs

    /// A contact from the touch screen.
    let step = stepWith screen

    /// Clock tick while fingers are down: a single, still finger becomes a long-press.
    let tick (time: float) (s: State) : State * Output list =
        match s.Contacts with
        | c :: rest when not s.LongPressFired && not s.Multi && c.Reach < c.Slop && List.forall still rest
                         && time - c.StartTime >= longPressSeconds ->
            { s with LongPressFired = true }, [ LongPress(c.X, c.Y) ]
        | _ -> s, []

/// Contacts that arrive over OSC instead of from the touch screen (contract v0.3): the lidar touch
/// service reports `/pointer/{down,move,up} id u v` for a finger in its scan plane in front of the
/// glass, u v in 0-1 of the screen. They feed the same Touch engine as WM_POINTER contacts.
module PointerInput =
    /// lidar pointer ids live above the ids Windows hands out, so the two never collide
    let idBase = 0x10000u

    let tryParse (m: OscMessage) : (Touch.Phase * uint32 * float32 * float32) option =
        let phase =
            match m.Address with
            | "/pointer/down" -> Some Touch.Down
            | "/pointer/move" -> Some Touch.Move
            | "/pointer/up" -> Some Touch.Up
            | _ -> None
        match phase, m.Args with
        | Some p, [ id; u; v ] ->
            let clamp (x: float32) = max 0f (min 1f x)
            Some(p, idBase + uint32 (max 0 (Osc.toInt id)), clamp (Osc.toFloat u), clamp (Osc.toFloat v))
        | _ -> None

    /// The pointers that are down, with when and where they were last heard of. The service sends a
    /// move every scan while a finger is down; one that goes quiet (the service died, the cable
    /// came out) is let go by `expired` so nothing stays pressed forever.
    type Watch = Map<uint32, float * float32 * float32>

    let empty : Watch = Map.empty

    let note (time: float) (phase: Touch.Phase) (id: uint32) (x: float32) (y: float32) (watch: Watch) : Watch =
        match phase with
        | Touch.Up -> Map.remove id watch
        | _ -> Map.add id (time, x, y) watch

    let expired (time: float) (timeout: float) (watch: Watch) : (uint32 * float32 * float32) list * Watch =
        let gone, alive = watch |> Map.partition (fun _ (t, _, _) -> time - t > timeout)
        (gone |> Map.toList |> List.map (fun (id, (_, x, y)) -> id, x, y)), alive

/// Not everything the lidar reports is a finger: something parked in its scan plane, a place that
/// keeps lighting up, a speck beside the hand. A pointer is admitted to the touch engine once it
/// has behaved like a finger — and whatever was held back is counted, so the numbers can say
/// whether the gate is too strict. The rules and the arithmetic live here; the host keeps the
/// per-pointer bookkeeping.
module LidarGate =
    /// Why a pointer is held back from the engine
    type Reason =
        | Probation   // a second pointer beside a finger: counts once it has lived a quarter second, or moved
        | Spot        // landed where the lidar keeps seeing landings: counts once it moves
        | Glass       // arrived while a finger was on the glass: never, until it ends
        | Parked      // stood still for seconds inside the engine: counts again once it moves

    type Held = { Why: Reason; X0: float32; Y0: float32; T0: float; X: float32; Y: float32 }

    let reach (h: Held) = sqrt ((h.X - h.X0) * (h.X - h.X0) + (h.Y - h.Y0) * (h.Y - h.Y0))

    /// A place where landings keep happening
    type Spot = { X: float32; Y: float32; Hits: int; LastHit: float }

    type Stats =
        { Landed: int        // every pointer the lidar reported
          Admitted: int      // ... that reached the engine (at once, after probation, or after moving on)
          Flickers: int      // second pointers gone within probation without moving
          HeldAtSpot: int    // landings on a spot
          Parked: int        // pointers taken out of the engine for standing still
          MovedOn: int }     // held-back pointers (spot, parked) that moved after all and were admitted

    let zero = { Landed = 0; Admitted = 0; Flickers = 0; HeldAtSpot = 0; Parked = 0; MovedOn = 0 }

    let spotRadius = 40f      // px: landings this close are the same place
    let spotHits = 5          // landings within spotWindow that make a place a spot
    let spotWindow = 60.0     // s
    let spotForget = 300.0    // s without a landing and the place is clean again
    let probation = 0.25      // s a second pointer must live to count as a finger
    let parkedSeconds = 3.0   // s still inside the engine and a pointer is something, not someone
    let silentSeconds = 5.0   // s without a word from the service and a pointer is let go (the service is gone)

    /// A landing at (x, y): the spots afterwards, and whether this place has lit up so often
    /// lately that the landing is suspect.
    let landing (time: float) (x: float32) (y: float32) (spots: Spot list) : Spot list * bool =
        match spots |> List.tryFind (fun s -> sqrt ((s.X - x) * (s.X - x) + (s.Y - y) * (s.Y - y)) < spotRadius) with
        | Some s ->
            let hits = if time - s.LastHit > spotWindow then 1 else s.Hits + 1
            let s' = { X = 0.8f * s.X + 0.2f * x; Y = 0.8f * s.Y + 0.2f * y; Hits = hits; LastHit = time }
            (spots |> List.map (fun k -> if k = s then s' else k)), hits >= spotHits
        | None -> { X = x; Y = y; Hits = 1; LastHit = time } :: spots, false

    let forget (time: float) (spots: Spot list) = spots |> List.filter (fun s -> time - s.LastHit < spotForget)

    let describe (s: Stats) (spots: Spot list) =
        let places =
            spots |> List.filter (fun p -> p.Hits >= spotHits) |> List.sortByDescending (fun p -> p.Hits)
            |> List.truncate 3 |> List.map (fun p -> $"({p.X:F0},{p.Y:F0}) {p.Hits}x") |> String.concat " "
        $"lidar: {s.Landed} pointers, {s.Admitted} admitted, {s.Flickers} flickers beside a finger, {s.HeldAtSpot} on a spot, {s.Parked} parked; {s.MovedOn} of the held moved on and were admitted"
        + (if places = "" then "" else $"; spots {places}")

module private TouchNative =
    [<DllImport("user32.dll", SetLastError = true)>]
    extern bool GetPointerType(uint32 pointerId, int& pointerType)

/// Windows wakes sleeping threads every 15.6 ms unless a process asks for finer ticks; the frame
/// loop waits a few milliseconds between frames and needs them to be a few milliseconds
module TimerResolution =
    [<DllImport("winmm.dll")>]
    extern uint32 private timeBeginPeriod(uint32 ms)

    [<DllImport("winmm.dll")>]
    extern uint32 private timeEndPeriod(uint32 ms)

    let raise () = timeBeginPeriod 1u |> ignore
    let restore () = timeEndPeriod 1u |> ignore

/// The WM_POINTER handling shared by the two surfaces below: consumes touch/pen messages itself
/// instead of letting Windows promote them to mouse clicks (which keeps only the first finger and
/// adds press-and-hold right-clicks). Raises one contact per message, in client pixels, on the
/// UI thread; returns false when the message is not ours. Mouse input keeps arriving as
/// ordinary mouse events.
module private TouchPointer =
    let handle (control: Control) (contact: Event<Touch.Phase * uint32 * float32 * float32>) (m: byref<Message>) : bool =
        let msg = m.Msg
        // WM_POINTERUPDATE, WM_POINTERDOWN, WM_POINTERUP, WM_POINTERLEAVE, WM_POINTERCAPTURECHANGED
        if msg = 0x0245 || msg = 0x0246 || msg = 0x0247 || msg = 0x024A || msg = 0x024C then
            let wparam = int64 m.WParam
            let id = uint32 (wparam &&& 0xFFFFL)
            let inContact = ((wparam >>> 16) &&& 0x4L) <> 0L // POINTER_FLAG_INCONTACT
            let mutable pointerType = 0
            let touchOrPen = TouchNative.GetPointerType(id, &pointerType) && (pointerType = 2 || pointerType = 3)
            if touchOrPen && (msg <> 0x0245 || inContact) then
                let lparam = int64 m.LParam
                let sx = int (int16 (lparam &&& 0xFFFFL))
                let sy = int (int16 ((lparam >>> 16) &&& 0xFFFFL))
                let p = control.PointToClient(System.Drawing.Point(sx, sy))
                let phase =
                    match msg with
                    | 0x0246 -> Touch.Down
                    | 0x0245 -> Touch.Move
                    | _ -> Touch.Up
                contact.Trigger((phase, id, float32 p.X, float32 p.Y))
                m.Result <- IntPtr.Zero
                true
            else false
        else false

/// The CPU surface: Skia draws into a bitmap that GDI copies to the window
type TouchSurface() =
    inherit SKControl()

    let contact = Event<Touch.Phase * uint32 * float32 * float32>()

    [<CLIEvent>]
    member _.Contact = contact.Publish

    override this.WndProc(m: byref<Message>) =
        if not (TouchPointer.handle this contact &m) then base.WndProc(&m)

/// The GPU surface: Skia draws through OpenGL straight into the window's framebuffer. Blurs,
/// scaled bitmaps and text cost next to nothing there; on a 4K wall the CPU path spends most of
/// a frame just moving pixels
type TouchGLSurface() =
    inherit SKGLControl()

    let contact = Event<Touch.Phase * uint32 * float32 * float32>()

    [<CLIEvent>]
    member _.Contact = contact.Publish

    override this.WndProc(m: byref<Message>) =
        if not (TouchPointer.handle this contact &m) then base.WndProc(&m)

/// What the form draws on, either way: the control to host and wire, the touch contacts, and
/// a paint event with the Skia surface and its pixel size
type DrawingSurface =
    { Control: Control
      Contact: IEvent<Touch.Phase * uint32 * float32 * float32>
      Paint: IEvent<SKSurface * SKImageInfo>
      Gpu: bool }

module DrawingSurface =
    let private cpu () =
        let c = new TouchSurface(Dock = DockStyle.Fill)
        { Control = c; Contact = c.Contact; Paint = c.PaintSurface |> Event.map (fun e -> e.Surface, e.Info); Gpu = false }

    /// the GPU when asked for and available (the OpenGL context is created here, so a machine
    /// without a usable driver falls back to the CPU at once instead of dying at the first frame)
    let create (gpu: bool) : DrawingSurface =
        if gpu then
            try
                let c = new TouchGLSurface(Dock = DockStyle.Fill, VSync = true)
                c.CreateControl()
                printfn "surface: OpenGL (GPU); --cpu or renderer \"gpu\": \"false\" for the CPU"
                { Control = c; Contact = c.Contact; Paint = c.PaintSurface |> Event.map (fun e -> e.Surface, e.Info); Gpu = true }
            with ex ->
                eprintfn $"surface: OpenGL failed ({ex.Message}); drawing on the CPU"
                cpu ()
        else
            printfn "surface: CPU"
            cpu ()
