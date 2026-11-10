namespace CollectionKit.Lidar

open System

/// Tap calibration: targets appear on the screen, the visitor's finger touches them through the
/// glass, and the places where that finger crossed the scan plane give the mapping from plane
/// millimetres to the screen by least squares. It calibrates what a person perceives: the offset
/// of the plane from the glass, a sensor that does not hang exactly above the middle or exactly
/// level, a mirrored mount — all of it ends up in six numbers, with the misfit in millimetres.
///
/// On the TU Delft wall the transform was tuned by hand; it went stale when the sensor moved
/// (40 cm off) and nobody could tell how good it was. Here it is a three-minute procedure with a
/// number at the end.
type CalibrationSettings =
    { /// 5 (corners and centre) or 9 (a 3 × 3 grid)
      Points: int
      /// scans the finger has to rest on a target: the window the place is taken from. 16 at 15 Hz is
      /// a good second; more scans is a steadier place (the noise of the sensor averages out)
      HoldScans: int
      /// the first scans of a finger are not measured: it is still finding its place on the target
      SettleScans: int
      /// ... within this radius of their median. Not tighter than the sensor is noisy: on the TU
      /// Delft wall a finger that lay still wandered about 26 mm
      StableMm: float
      /// ... in at least this share of those scans (0.85 of 8 = one may miss): one wild return does
      /// not start the hold over, a finger that slides along slowly is still refused.
      /// The place that is kept is the median, so the wild one does not pull it either
      SteadyShare: float
      /// the surface accepts touches this far outside its roi during a session: the roi is what is
      /// being found
      MarginMm: float
      /// a target nobody touches for this long ends the session
      TimeoutSeconds: float
      /// the session begins with this long of "hands off": whatever returns by itself inside the
      /// widened surface (a bezel, a riser, a cable, also when it only flickers) becomes the mask
      MaskSeconds: float
      MaskCellMm: float
      /// a cell is masked when it returned in at least this share of the mask scans
      MaskShare: float
      /// more of the surface masked than this: the plane is not free, calibrating makes no sense
      MaxMaskedShare: float
      /// a new target takes no finger for this long: nobody moves that fast, a flicker does
      ArmSeconds: float
      /// a finger this close to where an earlier target was taken is not on the next target: it
      /// lifted and came down again in the same place, or it is an object that was taken once
      MinSeparationMm: float }

module CalibrationSettings =
    let defaults =
        { Points = 9
          HoldScans = 16
          SettleScans = 4
          StableMm = 30.0
          SteadyShare = 0.85
          MarginMm = 60.0
          TimeoutSeconds = 60.0
          MaskSeconds = 2.0
          MaskCellMm = 25.0
          MaskShare = 0.1
          MaxMaskedShare = 0.3
          ArmSeconds = 0.6
          MinSeparationMm = 80.0 }

type CalibrationSample =
    { U: float
      V: float
      /// where the finger rested, plane millimetres: the median of the scans of the hold that lay
      /// within stableMm of each other (what strayed is left out)
      X: float
      Y: float
      /// how much those scans wandered around that place (rms): the noise of this one measurement
      SpreadMm: float
      /// scans the place was taken from
      Scans: int }

type CalibrationPoint =
    { Sample: CalibrationSample
      /// distance between where this target's tap was measured and where the fit puts the target
      ErrorMm: float }

/// The taps against a picture whose real size is known (pictureMm of the surface)
type SizeCheck =
    { PictureMm: float * float
      /// measured size against the real one, per cent
      WidthPct: float
      HeightPct: float
      /// the taps laid on the real picture as a rigid whole: turned and shifted, not stretched
      RigidRotationDeg: float
      RigidRmsMm: float
      /// the constant error in the lidar's range that fits the taps best (+ = it reads too far),
      /// and the misfit that is left with it. A lidar close to the screen shows such an error as
      /// a picture that measures too wide, and wider in its top row than in its bottom row
      RangeOffsetMm: float
      OffsetRmsMm: float
      TopWidthMm: float option
      BottomWidthMm: float option }

type CalibrationSolution =
    { /// u = a·x + b·y + c, v = d·x + e·y + f
      Coefficients: float[]
      Points: CalibrationPoint list
      RmsMm: float
      MaxMm: float
      /// the picture as the fit sees it: compare with the real size of the screen
      WidthMm: float
      HeightMm: float
      /// how far the screen's horizontal (its top edge) is turned in the plane frame: what
      /// zeroAngleDeg is off by, if the screen hangs level
      RotationDeg: float
      /// the same from the screen's vertical (its left edge). The fit is free to stretch and skew,
      /// so the two edges need not agree; how far they differ is a measure of the noise
      RotationVDeg: float
      /// one standard deviation of those two angles, from the misfit and the spread of the taps
      RotationSigmaDeg: float
      RotationVSigmaDeg: float
      /// the mount's `clockwise` is the wrong way round (the fit compensates for it)
      Mirrored: bool
      /// the box around the picture, plane millimetres
      Roi: Roi }

    /// a fit to trust: a careless tap or a moved sensor shows up here
    member s.Good = s.RmsMm <= 20.0 && s.MaxMm <= 40.0

module Calibration =
    /// targets as fractions of the screen; kept off the edges, where a finger tip leaves the roi
    let targets (points: int) : (float * float) list =
        let lo, mid, hi = 0.12, 0.5, 0.88

        if points <= 5 then
            [ lo, lo; hi, lo; mid, mid; lo, hi; hi, hi ]
        else
            [ for v in [ lo; mid; hi ] do
                  for u in [ lo; mid; hi ] -> u, v ]

    let private median (values: float list) =
        let sorted = List.sort values
        let n = sorted.Length
        if n % 2 = 1 then sorted[n / 2] else (sorted[n / 2 - 1] + sorted[n / 2]) / 2.0

    /// Where a finger rests, from the scans of a hold: the median says roughly where, what lies
    /// further than stableMm from it is left out (the approach, a wild return), and the median of
    /// the rest is the place. The median, not the mean: the scans of a finger that is still sliding
    /// into place all err to one side. Returns (x, y, scans used, spread in mm).
    let rest (settings: CalibrationSettings) (positions: (float * float) list) : float * float * int * float =
        match positions with
        | [] -> 0.0, 0.0, 0, 0.0
        | _ ->
            let mx, my = median (positions |> List.map fst), median (positions |> List.map snd)
            let near = positions |> List.filter (fun (x, y) -> sqrt ((x - mx) ** 2.0 + (y - my) ** 2.0) <= settings.StableMm)
            let near = if near.IsEmpty then positions else near
            let x, y = median (near |> List.map fst), median (near |> List.map snd)
            x, y, near.Length, sqrt (near |> List.averageBy (fun (px, py) -> (px - x) ** 2.0 + (py - y) ** 2.0))

    /// scans of a full window that have to lie together before the place is taken
    let needed (settings: CalibrationSettings) = int (Math.Ceiling(settings.SteadyShare * float settings.HoldScans))

    /// Is the finger still on its way? The newer half of the window against the older half: a
    /// finger that slides along slowly keeps most of its scans within stableMm of their median,
    /// so lying together is not enough. `positions` newest first.
    let drifting (settings: CalibrationSettings) (positions: (float * float) list) : bool =
        if positions.Length < 4 then
            false
        else
            let newer, older = positions |> List.splitAt (positions.Length / 2)
            let centre (part: (float * float) list) = median (part |> List.map fst), median (part |> List.map snd)
            let (nx, ny), (ox, oy) = centre newer, centre older
            sqrt ((nx - ox) ** 2.0 + (ny - oy) ** 2.0) > settings.StableMm / 2.0

    /// least squares for w = p·x + q·y + r over the samples (normal equations, 3 × 3)
    let private fit (samples: CalibrationSample list) (value: CalibrationSample -> float) : (float * float * float) option =
        let n = float samples.Length
        let sum f = samples |> List.sumBy f
        let sx, sy = sum (fun s -> s.X), sum (fun s -> s.Y)
        let sxx, syy, sxy = sum (fun s -> s.X * s.X), sum (fun s -> s.Y * s.Y), sum (fun s -> s.X * s.Y)
        let sw, sxw, syw = sum value, sum (fun s -> s.X * value s), sum (fun s -> s.Y * value s)
        // | sxx sxy sx | p   | sxw |
        // | sxy syy sy | q = | syw |
        // | sx  sy  n  | r   | sw  |
        let det = sxx * (syy * n - sy * sy) - sxy * (sxy * n - sy * sx) + sx * (sxy * sy - syy * sx)

        if abs det < 1e-6 then
            None
        else
            let p = (sxw * (syy * n - sy * sy) - sxy * (syw * n - sy * sw) + sx * (syw * sy - syy * sw)) / det
            let q = (sxx * (syw * n - sy * sw) - sxw * (sxy * n - sy * sx) + sx * (sxy * sw - syw * sx)) / det
            let r = (sxx * (syy * sw - syw * sy) - sxy * (sxy * sw - syw * sx) + sxw * (sxy * sy - syy * sx)) / det
            Some(p, q, r)

    /// Six numbers from the taps, and how well they fit. Error when the taps do not span a plane
    /// (fewer than three, or all on one line).
    let solve (samples: CalibrationSample list) : Result<CalibrationSolution, string> =
        if samples.Length < 3 then
            Error "at least three taps are needed"
        else
            match fit samples (fun s -> s.U), fit samples (fun s -> s.V) with
            | Some(a, b, c), Some(d, e, f) ->
                let det = a * e - b * d

                if abs det < 1e-12 then
                    Error "the taps lie on one line: they do not define a screen"
                else
                    /// screen fraction → plane millimetres (the inverse of the fit)
                    let toPlane (u: float) (v: float) =
                        let du, dv = u - c, v - f
                        (e * du - b * dv) / det, (a * dv - d * du) / det

                    let points =
                        samples
                        |> List.map (fun s ->
                            let x, y = toPlane s.U s.V
                            { Sample = s; ErrorMm = sqrt ((x - s.X) ** 2.0 + (y - s.Y) ** 2.0) })

                    let corners = [ toPlane 0.0 0.0; toPlane 1.0 0.0; toPlane 0.0 1.0; toPlane 1.0 1.0 ]
                    let (x00, y00), (x10, y10), (x01, y01) = corners[0], corners[1], corners[2]
                    let rms = sqrt (points |> List.averageBy (fun p -> p.ErrorMm * p.ErrorMm))

                    // how well these taps can know the direction of an edge: the misfit (three numbers
                    // per axis were fitted) over the spread of the taps along that edge
                    let sigmaDeg (ex: float, ey: float) =
                        let len = sqrt (ex * ex + ey * ey)
                        let along = samples |> List.map (fun s -> (s.X * ex + s.Y * ey) / len)
                        let mean = List.average along
                        let spread = sqrt (along |> List.sumBy (fun a -> (a - mean) ** 2.0))
                        let n = float samples.Length
                        if spread < 1e-9 then 0.0 else rms * sqrt (n / max 1.0 (n - 3.0)) / spread * 180.0 / Math.PI

                    Ok
                        { Coefficients = [| a; b; c; d; e; f |]
                          Points = points
                          RmsMm = rms
                          MaxMm = points |> List.map (fun p -> p.ErrorMm) |> List.max
                          WidthMm = sqrt ((x10 - x00) ** 2.0 + (y10 - y00) ** 2.0)
                          HeightMm = sqrt ((x01 - x00) ** 2.0 + (y01 - y00) ** 2.0)
                          RotationDeg = Math.Atan2(y10 - y00, abs (x10 - x00)) * 180.0 / Math.PI
                          RotationVDeg = Math.Atan2(-(x01 - x00) * (if x10 < x00 then -1.0 else 1.0), y01 - y00) * 180.0 / Math.PI
                          RotationSigmaDeg = sigmaDeg (x10 - x00, y10 - y00)
                          RotationVSigmaDeg = sigmaDeg (x01 - x00, y01 - y00)
                          Mirrored = x10 < x00
                          Roi =
                            { XMin = Math.Floor(corners |> List.map fst |> List.min)
                              XMax = Math.Ceiling(corners |> List.map fst |> List.max)
                              YMin = Math.Floor(corners |> List.map snd |> List.min)
                              YMax = Math.Ceiling(corners |> List.map snd |> List.max) } }
            | _ -> Error "the taps lie on one line: they do not define a screen"

    /// model points laid on measured points by turning and shifting only (mirrored when that fits
    /// better): (rotation in degrees, rms misfit)
    let private rigid (model: (float * float) list) (measured: (float * float) list) : float * float =
        let centre (pts: (float * float) list) = pts |> List.averageBy fst, pts |> List.averageBy snd
        let qx, qy = centre measured

        let attempt (flip: bool) =
            let model = model |> List.map (fun (x, y) -> (if flip then -x else x), y)
            let mx, my = centre model
            let pairs = List.zip model measured |> List.map (fun ((ax, ay), (bx, by)) -> ax - mx, ay - my, bx - qx, by - qy)
            let c = pairs |> List.sumBy (fun (ax, ay, bx, by) -> ax * bx + ay * by)
            let s = pairs |> List.sumBy (fun (ax, ay, bx, by) -> ax * by - ay * bx)
            let theta = Math.Atan2(s, c)
            let co, si = cos theta, sin theta
            let misfit = pairs |> List.averageBy (fun (ax, ay, bx, by) -> (co * ax - si * ay - bx) ** 2.0 + (si * ax + co * ay - by) ** 2.0)
            theta * 180.0 / Math.PI, sqrt misfit

        [ attempt false; attempt true ] |> List.minBy snd

    /// The taps against the real picture. None with fewer than four taps.
    let sizeCheck (pictureMm: float * float) (solution: CalibrationSolution) : SizeCheck option =
        let w, h = pictureMm
        let samples = solution.Points |> List.map (fun p -> p.Sample)

        if samples.Length < 4 || w <= 0.0 || h <= 0.0 then
            None
        else
            let model = samples |> List.map (fun s -> s.U * w, s.V * h)
            // the lidar sits at the origin of the plane: a range that reads `offset` too far puts
            // every tap that much further out along its own line of sight
            let without (offset: float) =
                samples
                |> List.map (fun s ->
                    let r = sqrt (s.X * s.X + s.Y * s.Y)
                    if r < 1.0 then s.X, s.Y else s.X * (r - offset) / r, s.Y * (r - offset) / r)

            let rotation, plain = rigid model (without 0.0)
            let offset, best = [ -40.0 .. 0.5 .. 40.0 ] |> List.map (fun o -> o, snd (rigid model (without o))) |> List.minBy snd

            // the width the picture would have, judged by one row of taps alone
            let rowWidth (v: float) =
                match samples |> List.filter (fun s -> abs (s.V - v) < 1e-6) |> List.sortBy (fun s -> s.U) with
                | first :: rest when not rest.IsEmpty ->
                    let last = List.last rest
                    Some(sqrt ((last.X - first.X) ** 2.0 + (last.Y - first.Y) ** 2.0) / (last.U - first.U))
                | _ -> None

            let vs = samples |> List.map (fun s -> s.V)

            Some
                { PictureMm = pictureMm
                  WidthPct = (solution.WidthMm / w - 1.0) * 100.0
                  HeightPct = (solution.HeightMm / h - 1.0) * 100.0
                  RigidRotationDeg = rotation
                  RigidRmsMm = plain
                  RangeOffsetMm = offset
                  OffsetRmsMm = best
                  TopWidthMm = rowWidth (List.min vs)
                  BottomWidthMm = rowWidth (List.max vs) }

    /// why a session stopped: the page says it in Dutch, the log in English
    type FailReason =
        /// this share of the surface returns by itself
        | PlaneNotFree of share: float
        /// this target (1-based) was not touched in time
        | NobodyTouched of target: int * seconds: float
        | Unsolvable of string

    let describeFailure (reason: FailReason) =
        match reason with
        | PlaneNotFree share -> $"{share * 100.0:F0}%% of the surface returns by itself: the scan plane is not free, clear it first"
        | NobodyTouched(target, seconds) -> $"nobody touched target {target} within {seconds:F0} s"
        | Unsolvable message -> message

    /// a finger on a target
    type Hold =
        { TrackId: int
          /// scans since this finger appeared, the settling ones included
          Seen: int
          /// where it was seen last: to find it again when the tracker gives it a new id
          Last: float * float
          /// newest first, at most HoldScans; the settling scans are not in it
          Positions: (float * float) list }

    type Phase =
        /// hands off: learning what returns by itself, so it cannot pass for a finger later
        | Masking
        /// the target is up, waiting for a finger that was not there before
        | Waiting
        /// a finger is on it: collecting positions until it has rested long enough
        | Holding of Hold
        /// captured: THAT finger has to leave before the next target appears (anything else that
        /// shows up meanwhile is put on the ignore list, it must not hold the session up)
        | Lifting of trackId: int
        | Finished of CalibrationSolution
        | Failed of FailReason

    type Session =
        { Surface: string
          /// the surface's roi widened by the margin: where this session listens
          Area: Roi
          Targets: (float * float) list
          Samples: CalibrationSample list
          Phase: Phase
          /// tracks that were already there when the target appeared: not the visitor's finger
          Ignore: Set<int>
          TargetShown: float
          Started: float
          /// while masking: in how many scans each cell returned, and how many scans there were
          MaskCounts: Map<int * int, int>
          MaskScans: int
          /// cells that return by themselves (with their neighbours): never a finger
          Mask: Set<int * int>
          /// share of the area that is masked
          MaskedShare: float
          /// a finger is in the plane but rests where an earlier target was taken (for the page)
          NearPrevious: bool }

        member s.Index = s.Samples.Length
        member s.Active = match s.Phase with Finished _ | Failed _ -> false | _ -> true

        /// 0..1 of the mask phase or of the hold
        member s.Progress(settings: CalibrationSettings, time: float) =
            match s.Phase with
            | Masking -> if settings.MaskSeconds <= 0.0 then 1.0 else max 0.0 (min 1.0 ((time - s.Started) / settings.MaskSeconds))
            | Holding hold ->
                // the ring fills as the window fills AND as its scans come to lie together: it
                // shrinks again under a finger that moves
                let _, _, together, _ = rest settings hold.Positions
                min (float hold.Positions.Length / float settings.HoldScans) (float together / float (needed settings)) |> min 1.0
            | Lifting _ -> 1.0
            | _ -> 0.0

    let private cellOf (settings: CalibrationSettings) (x: float) (y: float) =
        int (Math.Floor(x / settings.MaskCellMm)), int (Math.Floor(y / settings.MaskCellMm))

    /// does this place return by itself? (always false before the mask is made)
    let isMasked (settings: CalibrationSettings) (session: Session) (x: float) (y: float) =
        not session.Mask.IsEmpty && session.Mask.Contains(cellOf settings x y)

    /// `area` = the surface's roi widened by the margin
    let start (settings: CalibrationSettings) (surface: string) (area: Roi) (time: float) (tracks: Tracker.Track list) : Session =
        { Surface = surface
          Area = area
          Targets = targets settings.Points
          Samples = []
          Phase = (if settings.MaskSeconds > 0.0 then Masking else Waiting)
          Ignore = tracks |> List.map (fun t -> t.Id) |> Set.ofList
          TargetShown = time
          Started = time
          MaskCounts = Map.empty
          MaskScans = 0
          Mask = Set.empty
          MaskedShare = 0.0
          NearPrevious = false }

    /// One scan: every return inside the listening area, and the tracks the tracker holds
    let step (settings: CalibrationSettings) (time: float) (points: PlanePoint[]) (tracks: Tracker.Track list) (session: Session) : Session =
        let mine =
            tracks
            |> List.filter (fun t ->
                t.Surface.Name = session.Surface
                && not t.Stuck
                && not (session.Ignore.Contains t.Id)
                && not (isMasked settings session t.X t.Y))

        match session.Phase with
        | Finished _
        | Failed _ -> session
        | Masking ->
            let cells = points |> Array.filter (fun p -> session.Area.Contains(p.X, p.Y)) |> Array.map (fun p -> cellOf settings p.X p.Y) |> Array.distinct
            let counts = cells |> Array.fold (fun (m: Map<int * int, int>) c -> m.Add(c, (defaultArg (m.TryFind c) 0) + 1)) session.MaskCounts
            let scans = session.MaskScans + 1

            if time - session.Started < settings.MaskSeconds then
                { session with MaskCounts = counts; MaskScans = scans }
            else
                // what returned now and then is masked too (a flicker is the very thing that ran
                // the calibration through by itself), and so are its neighbours: returns jitter
                let needed = max 2 (int (Math.Ceiling(settings.MaskShare * float scans)))
                let own = counts |> Map.toSeq |> Seq.filter (fun (_, n) -> n >= needed) |> Seq.map fst |> Set.ofSeq
                let mask = own |> Seq.collect (fun (c, r) -> seq { for dc in -1..1 do for dr in -1..1 -> c + dc, r + dr }) |> Set.ofSeq
                let (c0, r0), (c1, r1) = cellOf settings session.Area.XMin session.Area.YMin, cellOf settings session.Area.XMax session.Area.YMax
                let total = max 1 ((c1 - c0 + 1) * (r1 - r0 + 1))
                let inside = mask |> Set.filter (fun (c, r) -> c >= c0 && c <= c1 && r >= r0 && r <= r1) |> Set.count
                let share = float inside / float total

                if share > settings.MaxMaskedShare then
                    { session with
                        Mask = mask
                        MaskedShare = share
                        Phase = Failed(PlaneNotFree share) }
                else
                    { session with
                        Mask = mask
                        MaskedShare = share
                        MaskCounts = Map.empty
                        Phase = Waiting
                        TargetShown = time
                        Ignore = tracks |> List.map (fun t -> t.Id) |> Set.ofList }
        | Waiting when time - session.TargetShown > settings.TimeoutSeconds ->
            { session with Phase = Failed(NobodyTouched(session.Index + 1, settings.TimeoutSeconds)) }
        | Waiting when time - session.TargetShown < settings.ArmSeconds -> session // not armed yet
        | Waiting ->
            // Never within minSeparationMm of an earlier tap (a finger or object left lying would take
            // the next target) — but never more than half the closest spacing the taps so far show: on
            // a laptop screen (190 mm high) the rows of a 3x3 grid are 72 mm apart, and a fixed 80 mm
            // refused the target under an earlier one (28-09)
            let dist (ax: float, ay: float) (bx: float, by: float) = sqrt ((ax - bx) ** 2.0 + (ay - by) ** 2.0)
            let spacing =
                [ for a in session.Samples do
                      for b in session.Samples do
                          if (a.X, a.Y) < (b.X, b.Y) then dist (a.X, a.Y) (b.X, b.Y) ]
            let minSeparation =
                match spacing with
                | [] -> settings.MinSeparationMm
                | ds -> min settings.MinSeparationMm (0.5 * List.min ds)
            let apart (t: Tracker.Track) =
                session.Samples |> List.forall (fun s -> dist (s.X, s.Y) (t.X, t.Y) >= minSeparation)

            match mine |> List.tryFind apart with
            | Some t ->
                let first = if settings.SettleScans >= 1 then [] else [ t.X, t.Y ]
                { session with Phase = Holding { TrackId = t.Id; Seen = 1; Last = (t.X, t.Y); Positions = first }; NearPrevious = false }
            | None -> { session with NearPrevious = not mine.IsEmpty }
        | Holding hold ->
            let hx, hy = if hold.Positions.IsEmpty then hold.Last else (let x, y, _, _ = rest settings hold.Positions in x, y)

            // the tracker may lose a finger for a moment and find it again under a new id: a track
            // that shows up where the finger rests IS that finger, the hold goes on
            let held =
                mine
                |> List.tryFind (fun t -> t.Id = hold.TrackId)
                |> Option.orElse (mine |> List.tryFind (fun t -> sqrt ((t.X - hx) ** 2.0 + (t.Y - hy) ** 2.0) <= 2.0 * settings.StableMm))

            match held with
            | None -> { session with Phase = Waiting } // lifted too soon: same target again
            | Some t when hold.Seen < settings.SettleScans ->
                // still finding its place on the target: seen, not measured
                { session with Phase = Holding { hold with TrackId = t.Id; Seen = hold.Seen + 1; Last = (t.X, t.Y) } }
            | Some t ->
                // the window slides: the last HoldScans scans, judged again at every scan, so the
                // approach drops out by itself and the place is taken the moment the finger rests
                let recent = (t.X, t.Y) :: hold.Positions |> List.truncate settings.HoldScans
                let x, y, together, spread = rest settings recent

                if recent.Length >= settings.HoldScans && together >= needed settings && not (drifting settings recent) then
                    let u, v = session.Targets[session.Index]
                    { session with Samples = session.Samples @ [ { U = u; V = v; X = x; Y = y; SpreadMm = spread; Scans = together } ]; Phase = Lifting t.Id }
                else
                    { session with Phase = Holding { TrackId = t.Id; Seen = hold.Seen + 1; Last = (t.X, t.Y); Positions = recent } }
        | Lifting id ->
            if tracks |> List.exists (fun t -> t.Id = id) then
                session
            elif session.Samples.Length >= session.Targets.Length then
                match solve session.Samples with
                | Ok solution -> { session with Phase = Finished solution }
                | Error message -> { session with Phase = Failed(Unsolvable message) }
            else
                { session with
                    Phase = Waiting
                    TargetShown = time
                    Ignore = tracks |> List.map (fun t -> t.Id) |> Set.ofList }

/// The one calibration session the service may be running, shared between the scan thread (which
/// feeds it returns and tracks) and the live view (which starts, shows and saves it)
type CalibrationController() =
    let gate = obj ()
    let mutable session: Calibration.Session option = None
    let mutable lastTracks: Tracker.Track list = []
    let mutable lastTime = 0.0

    /// the surface under calibration: it accepts touches outside its roi and sends no pointers
    member _.ActiveSurface = lock gate (fun () -> session |> Option.filter (fun s -> s.Active) |> Option.map (fun s -> s.Surface))

    member _.Session = lock gate (fun () -> session)
    member _.Time = lock gate (fun () -> lastTime)

    /// `area` = the surface's roi widened by the calibration margin
    member _.Start(settings: CalibrationSettings, surface: string, area: Roi) =
        lock gate (fun () -> session <- Some(Calibration.start settings surface area lastTime lastTracks))

    member _.Cancel() = lock gate (fun () -> session <- None)

    /// The returns the tracker may see: during a session, without what the mask covers. A finger
    /// right next to a masked bezel then stays a finger instead of melting into one wide blob.
    member _.Filter(settings: CalibrationSettings, points: PlanePoint[]) : PlanePoint[] =
        match lock gate (fun () -> session) with
        | Some s when s.Active && not s.Mask.IsEmpty -> points |> Array.filter (fun p -> not (Calibration.isMasked settings s p.X p.Y))
        | _ -> points

    /// `points` = every return inside the surfaces this scan, BEFORE the mask filter
    member _.OnScan(settings: CalibrationSettings, time: float, points: PlanePoint[], tracks: Tracker.Track list) =
        lock gate (fun () ->
            lastTracks <- tracks
            lastTime <- time
            session <- session |> Option.map (Calibration.step settings time points tracks))
