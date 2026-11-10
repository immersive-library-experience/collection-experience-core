namespace CollectionKit.Lidar

open System

/// Millimetres in the scan plane as the VISITOR in front of the glass sees it: x to the right
/// along the glass, y downwards from the sensor. Every threshold below is in these units, never
/// in sample indices (a lesson of the TU Delft wall: the resolution changes, a millimetre does not).
type Roi =
    { XMin: float
      XMax: float
      YMin: float
      YMax: float }

    member r.Contains(x: float, y: float) = x >= r.XMin && x <= r.XMax && y >= r.YMin && y <= r.YMax
    member r.Width = r.XMax - r.XMin
    member r.Height = r.YMax - r.YMin

/// How the sensor hangs: the lidar angle that points straight along +y (down to the glass area),
/// and whether lidar angles run clockwise as the visitor sees them (top of the sensor towards the
/// visitor) or counter-clockwise (top towards the glass).
type Mount =
    { ZeroAngleDeg: float
      Clockwise: bool }

/// One touch area (a screen behind the glass) and where its pointer events go
type Surface =
    { Name: string
      Roi: Roi
      /// u = a·x + b·y + c, v = d·x + e·y + f from the tap calibration; None = straight from the Roi
      Calibration: float[] option
      /// the real size of the picture, width and height in mm, when somebody measured it: the
      /// calibration can then say how far its own measure is off
      PictureMm: (float * float) option
      /// where this surface's pointer events go: every target gets every event (the Explorer on 7401,
      /// OpenStack/LidarMan on 7420, ...), in the order the config named them
      OscTargets: (string * int) list }

type TrackerSettings =
    { /// two neighbouring returns further apart than this are different objects
      ClusterGapMm: float
      /// one return is no object, whatever the range: the guard against noise, not a size
      MinPoints: int
      /// the narrowest thing that may be a finger. Compared with the width as the SAMPLING at that
      /// range allows it to be known (see Blob.WidthMm), so the same finger passes nearby and far away
      MinWidthMm: float
      /// wider than a hand: an arm, a bag, a window cleaner. Counted, never a pointer
      MaxWidthMm: float
      /// UltraDense only; 0 = take everything
      MinQuality: int
      /// returns closer to the sensor than this are never a finger. For the S3: just outside its own
      /// housing (55.6 mm wide, so 27.8 mm from the axis). Its datasheet guarantees the accuracy from
      /// 50 mm on but it does report nearer targets ("for reference only"); the S2 of the TU Delft
      /// wall is blind below 50 mm, which is where the 50 there came from
      MinRangeMm: float
      /// how deep a finger is, seen from the sensor. A return this much further away than a nearer
      /// one right beside it is not a second object but a reflection (glass, a glossy screen): on
      /// the TU Delft wall a finger spread 15 mm in range and its first ghosts sat 90 mm behind it.
      /// The same band decides where a blob IS: at its returns nearest the sensor, the fingertip of
      /// a hand that reaches in from below, not at the middle of everything that crosses the plane
      NearBandMm: float
      /// "right beside it", across the line of sight; 0 switches the rule off
      ShadowWidthMm: float
      /// scans a blob has to persist before it becomes a pointer ...
      ConfirmScans: int
      /// ... unless it has at least this many returns (a hand rather than a raindrop)
      ConfirmPointsFast: int
      /// scans a pointer may go unseen before it is released
      ReleaseScans: int
      MaxJumpMm: float
      /// weight of the new measurement, 0..1 (1 = no smoothing)
      Smoothing: float
      /// the reported position stays put until the finger has really moved this far: the range
      /// noise of the lidar would otherwise turn every tap into a drag
      MoveDeadbandMm: float
      /// a pointer that has not moved for this long is an object, not a visitor: released and ignored
      StuckSeconds: float }

module TrackerSettings =
    let defaults =
        { ClusterGapMm = 25.0
          MinPoints = 2
          MinWidthMm = 3.0
          MaxWidthMm = 160.0
          MinQuality = 0
          MinRangeMm = 30.0
          NearBandMm = 45.0
          ShadowWidthMm = 60.0
          ConfirmScans = 2
          ConfirmPointsFast = 5
          ReleaseScans = 2
          MaxJumpMm = 150.0
          Smoothing = 0.5
          MoveDeadbandMm = 15.0
          StuckSeconds = 20.0 }

[<Struct>]
type PlanePoint =
    { X: float
      Y: float
      /// degrees from straight down, positive towards +x
      Theta: float
      Quality: byte }

type Blob =
    { X: float
      Y: float
      /// from the first return to the last, plus the arc between two returns at this range: every
      /// return stands for one step of the sweep, so the object reaches about half a step past its
      /// outer returns on either side. Without that step a finger seen in two returns at 0.75 m
      /// measured 2 mm and was refused as too narrow, while the same finger nearby, seen in twenty,
      /// measured its true 15 (TU Delft wall, 26-08-2026: a person of 58 cm at 3 m was 15 cm at
      /// 3.5 m by the count of samples, 2 mm from being refused as a chair leg)
      WidthMm: float
      Points: int
      Quality: float }

/// why a group of returns is not a pointer candidate
type Reject =
    | TooFewPoints
    | TooNarrow

module Reject =
    let name (r: Reject) =
        match r with
        | TooFewPoints -> "fewPoints"
        | TooNarrow -> "narrow"

/// One scan, sorted out: what may become a pointer, and everything that was dropped with the reason
type Detection =
    { Blobs: Blob list
      /// wider than a hand: counted, never a pointer
      Large: Blob list
      Rejected: (Blob * Reject) list
      /// returns in the shadow of a nearer object: reflections
      Shadowed: PlanePoint[] }

type Phase =
    | Down
    | Move
    | Up

type PointerEvent =
    { Phase: Phase
      Id: int
      Surface: string
      /// plane millimetres
      X: float
      Y: float
      /// 0..1 on the surface, (0,0) top-left as the visitor sees it
      U: float
      V: float }

module Geometry =
    let private rad = Math.PI / 180.0

    /// Lidar polar → plane millimetres; None for "no return"
    let toPlane (mount: Mount) (node: Node) : PlanePoint voption =
        if node.DistMm <= 0f then
            ValueNone
        else
            let mutable theta = float node.AngleDeg - mount.ZeroAngleDeg

            while theta > 180.0 do
                theta <- theta - 360.0

            while theta <= -180.0 do
                theta <- theta + 360.0
            // seen by the visitor, y down: clockwise from "down" heads to the LEFT (-x)
            let theta = if mount.Clockwise then -theta else theta
            let d = float node.DistMm

            ValueSome
                { X = d * Math.Sin(theta * rad)
                  Y = d * Math.Cos(theta * rad)
                  Theta = theta
                  Quality = node.Quality }

    /// Where a place in the plane lies on the surface, 0..1 across and down; outside the surface it
    /// runs below 0 or above 1 (the live views show what happens just off the screen as well)
    let onSurface (surface: Surface) (x: float) (y: float) : float * float =
        match surface.Calibration with
        | Some [| a; b; c; d; e; f |] -> a * x + b * y + c, d * x + e * y + f
        | _ -> (x - surface.Roi.XMin) / surface.Roi.Width, (y - surface.Roi.YMin) / surface.Roi.Height

    /// Is this place ON the surface? With a calibration that is the picture itself. The roi of a
    /// calibrated surface is only the upright box around a picture that may hang a little turned,
    /// and at its corners the box reaches past the picture: measured 17-09-2026 on a screen turned
    /// 1.5 degrees, 26 mm - enough to take the foot of the monitor, 25 mm under the picture, for
    /// a finger.
    let covers (surface: Surface) (x: float) (y: float) : bool =
        match surface.Calibration with
        | Some [| _; _; _; _; _; _ |] ->
            let u, v = onSurface surface x y
            u >= 0.0 && u <= 1.0 && v >= 0.0 && v <= 1.0
        | _ -> surface.Roi.Contains(x, y)

    /// 0..1 on the surface, clamped
    let toSurface (surface: Surface) (x: float) (y: float) : float * float =
        let clamp v = max 0.0 (min 1.0 v)
        let u, v = onSurface surface x y
        clamp u, clamp v

module Blobs =
    /// The returns inside any surface, ordered along the sweep
    let foreground (mount: Mount) (surfaces: Surface list) (settings: TrackerSettings) (scan: Scan) : PlanePoint[] =
        let points = ResizeArray<PlanePoint>()

        for node in scan.Nodes do
            match Geometry.toPlane mount node with
            | ValueSome p when
                int p.Quality >= settings.MinQuality
                && float node.DistMm >= settings.MinRangeMm
                && surfaces |> List.exists (fun s -> Geometry.covers s p.X p.Y)
                ->
                points.Add p
            | _ -> ()

        let sorted = points.ToArray()
        Array.sortInPlaceBy (fun p -> p.Theta) sorted
        sorted

    let private range (p: PlanePoint) = sqrt (p.X * p.X + p.Y * p.Y)

    /// The nearest surface wins (lesson of the TU Delft touch wall): a finger on glass brings
    /// ghost returns with it, and those always lie FURTHER from the sensor. The lidar cannot see
    /// through a finger, so a return right beside a nearer object and more than the near band
    /// behind it cannot be a second finger. A lone near return does not count as that object
    /// (a glint without a neighbour must not wipe out the finger behind it).
    /// `points` sorted by Theta. Returns (kept, shadowed), both still sorted.
    let shadowFilter (settings: TrackerSettings) (points: PlanePoint[]) : PlanePoint[] * PlanePoint[] =
        if settings.ShadowWidthMm <= 0.0 || points.Length < 2 then
            points, [||]
        else
            let rad = Math.PI / 180.0
            let r = points |> Array.map range
            let nearest = max 1.0 (Array.min r)
            // no pair further apart in angle than this can be within the width of each other; capped,
            // so a plane that runs into the screen (thousands of returns) stays cheap to sort out
            let window = min 20.0 (settings.ShadowWidthMm / nearest / rad)

            let beside (i: int) (j: int) = (min r[i] r[j]) * abs (points[i].Theta - points[j].Theta) * rad <= settings.ShadowWidthMm

            // the stretch of the sweep within the window of every return (two pointers: sorted)
            let lo = Array.zeroCreate<int> points.Length
            let hi = Array.zeroCreate<int> points.Length
            let mutable a = 0
            let mutable b = 0

            for i in 0 .. points.Length - 1 do
                while points[i].Theta - points[a].Theta > window do
                    a <- a + 1

                if b < i then b <- i

                while b + 1 < points.Length && points[b + 1].Theta - points[i].Theta <= window do
                    b <- b + 1

                lo[i] <- a
                hi[i] <- b

            let neighbours (i: int) = seq { for j in lo[i] .. hi[i] do if j <> i then yield j }

            // an object is at least two returns at about the same range next to each other
            let solid = Array.init points.Length (fun i -> neighbours i |> Seq.exists (fun j -> beside i j && abs (r[j] - r[i]) <= settings.NearBandMm))

            let shadowed =
                Array.init points.Length (fun i -> neighbours i |> Seq.exists (fun j -> solid[j] && beside i j && r[i] - r[j] > settings.NearBandMm))

            let pick (flag: bool) = points |> Array.indexed |> Array.filter (fun (i, _) -> shadowed[i] = flag) |> Array.map snd
            pick false, pick true

    /// the arc between two neighbouring returns at this range, for a sweep of `stepDeg` per return
    let spacing (stepDeg: float) (rangeMm: float) = rangeMm * stepDeg * Math.PI / 180.0

    /// Neighbouring returns closer than the gap belong together; ghosts behind a nearer object are
    /// taken out first, or one of them between two returns of a finger would cut that finger in two.
    /// `stepDeg` = degrees of sweep per return (360 / returns per revolution, empty ones included).
    let detect (settings: TrackerSettings) (stepDeg: float) (points: PlanePoint[]) : Detection =
        let kept, shadowed = shadowFilter settings points
        let blobs = ResizeArray<Blob>()
        let large = ResizeArray<Blob>()
        let rejected = ResizeArray<Blob * Reject>()
        let current = ResizeArray<PlanePoint>()

        let flush () =
            if current.Count > 0 then
                let first, last = current[0], current[current.Count - 1]
                let width = sqrt ((first.X - last.X) ** 2.0 + (first.Y - last.Y) ** 2.0) + spacing stepDeg (current |> Seq.averageBy range)
                // where it is: the returns nearest the sensor (a nearest return without a neighbour
                // in the band is a glint, then the next one leads)
                let ranges = current |> Seq.map range |> Seq.sort |> Array.ofSeq

                let lead =
                    ranges
                    |> Array.pairwise
                    |> Array.tryFind (fun (a, b) -> b - a <= settings.NearBandMm)
                    |> Option.map fst
                    |> Option.defaultValue ranges[0]

                // half the band: the finger itself (it spreads about 15 mm in range), not the
                // knuckles that follow it through the plane
                let front =
                    current
                    |> Seq.filter (fun p ->
                        let d = range p
                        d >= lead && d <= lead + settings.NearBandMm / 2.0)
                    |> Array.ofSeq

                let front = if front.Length = 0 then current.ToArray() else front

                let blob =
                    { X = front |> Array.averageBy (fun p -> p.X)
                      Y = front |> Array.averageBy (fun p -> p.Y)
                      WidthMm = width
                      Points = current.Count
                      Quality = current |> Seq.averageBy (fun p -> float p.Quality) }

                if width > settings.MaxWidthMm then large.Add blob
                elif current.Count < settings.MinPoints then rejected.Add(blob, TooFewPoints)
                elif width < settings.MinWidthMm then rejected.Add(blob, TooNarrow)
                else blobs.Add blob

                current.Clear()

        for p in kept do
            if current.Count > 0 then
                let q = current[current.Count - 1]

                if sqrt ((p.X - q.X) ** 2.0 + (p.Y - q.Y) ** 2.0) > settings.ClusterGapMm then
                    flush ()

            current.Add p

        flush ()

        { Blobs = List.ofSeq blobs
          Large = List.ofSeq large
          Rejected = List.ofSeq rejected
          Shadowed = shadowed }

    /// (pointer candidates, too wide)
    let cluster (settings: TrackerSettings) (stepDeg: float) (points: PlanePoint[]) : Blob list * Blob list =
        let d = detect settings stepDeg points
        d.Blobs, d.Large

/// Blobs per scan → pointers with a stable id, down / move / up. Pure: state in, state and events out.
module Tracker =
    type Track =
        { Id: int
          Surface: Surface
          /// smoothed position
          X: float
          Y: float
          /// reported position: frozen until the finger leaves the deadband
          HeldX: float
          HeldY: float
          Moving: bool
          Hits: int
          Missed: int
          Confirmed: bool
          /// where and when the track last moved more than the deadband (for "stuck")
          AnchorX: float
          AnchorY: float
          AnchorTime: float
          Stuck: bool }

    type State = { Tracks: Track list; NextId: int }

    let initial = { Tracks = []; NextId = 1 }

    /// pointers a visitor is holding down right now
    let active (s: State) = s.Tracks |> List.filter (fun t -> t.Confirmed && not t.Stuck) |> List.length

    let private dist (ax: float) (ay: float) (bx: float) (by: float) = sqrt ((ax - bx) ** 2.0 + (ay - by) ** 2.0)

    let private event (phase: Phase) (t: Track) =
        let u, v = Geometry.toSurface t.Surface t.HeldX t.HeldY

        { Phase = phase
          Id = t.Id
          Surface = t.Surface.Name
          X = t.HeldX
          Y = t.HeldY
          U = u
          V = v }

    /// One scan. `time` in seconds from any monotonic clock.
    let step (settings: TrackerSettings) (surfaces: Surface list) (time: float) (blobs: Blob list) (state: State) : State * PointerEvent list =
        let events = ResizeArray<PointerEvent>()
        let mutable free = blobs
        let kept = ResizeArray<Track>()

        for t in state.Tracks do
            // the surface as it is NOW: a calibration that was just saved, or a session that just
            // ended, counts for the finger that is still down as well
            let t = { t with Surface = surfaces |> List.tryFind (fun s -> s.Name = t.Surface.Name) |> Option.defaultValue t.Surface }

            let nearest =
                free
                |> List.map (fun b -> b, dist b.X b.Y t.X t.Y)
                |> List.filter (fun (_, d) -> d <= settings.MaxJumpMm)
                |> List.sortBy snd
                |> List.tryHead

            match nearest with
            | Some(b, _) ->
                free <- free |> List.filter (fun x -> not (obj.ReferenceEquals(x, b)))
                let a = settings.Smoothing
                let x, y = t.X + a * (b.X - t.X), t.Y + a * (b.Y - t.Y)
                let moving = t.Moving || dist x y t.HeldX t.HeldY > settings.MoveDeadbandMm
                let anchored = dist x y t.AnchorX t.AnchorY <= settings.MoveDeadbandMm
                let wasConfirmed = t.Confirmed
                let hits = t.Hits + 1
                let confirmed = wasConfirmed || hits >= settings.ConfirmScans || b.Points >= settings.ConfirmPointsFast

                let t' =
                    { t with
                        X = x
                        Y = y
                        HeldX = (if moving then x else t.HeldX)
                        HeldY = (if moving then y else t.HeldY)
                        Moving = moving
                        Hits = hits
                        Missed = 0
                        Confirmed = confirmed
                        AnchorX = (if anchored then t.AnchorX else x)
                        AnchorY = (if anchored then t.AnchorY else y)
                        AnchorTime = (if anchored then t.AnchorTime else time) }

                if t'.Stuck then
                    kept.Add t'
                elif confirmed && settings.StuckSeconds > 0.0 && time - t'.AnchorTime > settings.StuckSeconds then
                    // an object in the plane, not a visitor: let go and stay silent until it leaves
                    if wasConfirmed then events.Add(event Up t')
                    kept.Add { t' with Stuck = true }
                else
                    if confirmed then events.Add(event (if wasConfirmed then Move else Down) t')
                    kept.Add t'
            | None ->
                let t' = { t with Missed = t.Missed + 1 }

                if t'.Missed > settings.ReleaseScans then
                    if t.Confirmed && not t.Stuck then events.Add(event Up t)
                else
                    kept.Add t'

        let mutable nextId = state.NextId

        for b in free do
            match surfaces |> List.tryFind (fun s -> Geometry.covers s b.X b.Y) with
            | None -> ()
            | Some surface ->
                let confirmed = settings.ConfirmScans <= 1 || b.Points >= settings.ConfirmPointsFast

                let t =
                    { Id = nextId
                      Surface = surface
                      X = b.X
                      Y = b.Y
                      HeldX = b.X
                      HeldY = b.Y
                      Moving = false
                      Hits = 1
                      Missed = 0
                      Confirmed = confirmed
                      AnchorX = b.X
                      AnchorY = b.Y
                      AnchorTime = time
                      Stuck = false }

                nextId <- nextId + 1
                if confirmed then events.Add(event Down t)
                kept.Add t

        { Tracks = List.ofSeq kept; NextId = nextId }, List.ofSeq events

    /// Every held pointer is let go (the source stopped): nobody stays pressed forever
    let releaseAll (state: State) : State * PointerEvent list =
        let ups = state.Tracks |> List.filter (fun t -> t.Confirmed && not t.Stuck) |> List.map (event Up)
        { state with Tracks = [] }, ups
