namespace CollectionKit.Lidar

open System
open System.Collections.Generic
open System.IO
open System.Text.Json

/// Has the sensor moved? A calibration is only as good as the pose it was made in: a bracket that
/// gets bumped, a screw that lets go, and every touch lands beside its target without anything
/// looking wrong (on the TU Delft wall the transform was 40 cm off for weeks before anyone noticed).
///
/// The lidar sees more than the screen: the frame, the plinth, the pavement, the walls. That static
/// world is captured once as the reference; after that every window is laid over it, and the rigid
/// move that fits best (a rotation and a shift) says how far the sensor has gone. What counts is
/// what it does to a touch, so the verdict is in millimetres ON THE SCREEN.
type ReferenceSettings =
    { /// angular bins of the static profile
      BinDeg: float
      /// one profile, one comparison per window
      WindowSeconds: float
      MinRangeMm: float
      MaxRangeMm: float
      /// a bin counts as static when its returns stay within this spread (p10 to p90) ...
      MaxSpreadMm: float
      /// ... and it returned in at least this share of the window's scans
      MinShare: float
      /// returns inside a surface, or this close to one, are hands, not the world
      ExcludeMarginMm: float
      /// a touch on the screen may land this far off before the sensor counts as moved
      ToleranceMm: float
      /// below this share of recognised points the scene is not the reference any more
      MinMatch: float
      /// a sensor that stays moved this long raises the alarm lidar_moved; 0 = never
      AlarmAfterSeconds: float }

module ReferenceSettings =
    let defaults =
        { BinDeg = 0.25
          WindowSeconds = 10.0
          MinRangeMm = 150.0
          MaxRangeMm = 6000.0
          MaxSpreadMm = 40.0
          MinShare = 0.6
          ExcludeMarginMm = 100.0
          ToleranceMm = 15.0
          MinMatch = 0.4
          AlarmAfterSeconds = 60.0 }

/// The static world as the sensor sees it: (lidar angle in degrees, distance in mm) per stable bin.
/// Kept in the SENSOR's own frame, so changing zeroAngleDeg or clockwise in the config does not
/// make a reference stale — only the sensor moving does.
type Profile = (float * float)[]

type ReferenceState =
    /// no reference has been captured yet
    | NoReference
    | InPlace
    | Moved
    /// too little of the reference is recognised: the sensor moved a lot, or the surroundings changed
    | Unrecognised

module ReferenceState =
    let name state =
        match state with
        | NoReference -> "none"
        | InPlace -> "ok"
        | Moved -> "moved"
        | Unrecognised -> "lost"

type ReferenceReport =
    { State: ReferenceState
      /// how the SENSOR turned, degrees, clockwise positive as the visitor sees it
      RotationDeg: float
      /// where the sensor went, plane millimetres (x to the visitor's right, y down)
      DxMm: float
      DyMm: float
      /// the worst a touch on any surface lands off because of it
      TouchErrorMm: float
      /// share of the current points that found the reference within 60 mm after alignment
      Matched: float
      Points: int }

module Reference =
    let private rad = Math.PI / 180.0

    /// sensor polar → plane millimetres, through the mount
    let toPlane (mount: Mount) (angleDeg: float, distMm: float) : float * float =
        match Geometry.toPlane mount { AngleDeg = float32 angleDeg; DistMm = float32 distMm; Quality = 0uy } with
        | ValueSome p -> p.X, p.Y
        | ValueNone -> 0.0, 0.0

    let private apply (theta: float, tx: float, ty: float) (x: float, y: float) =
        let c, s = Math.Cos theta, Math.Sin theta
        c * x - s * y + tx, s * x + c * y + ty

    /// nearest reference point to p, and its squared distance (brute force: a few hundred points)
    let private nearest (reference: (float * float)[]) (x: float, y: float) =
        let mutable best = -1
        let mutable bestD = Double.MaxValue

        for i in 0 .. reference.Length - 1 do
            let rx, ry = reference[i]
            let d = (rx - x) * (rx - x) + (ry - y) * (ry - y)

            if d < bestD then
                bestD <- d
                best <- i

        best, bestD

    /// The direction ALONG the surface at each reference point, from its neighbours in the profile
    /// (they are ordered by angle); None where the neighbours belong to something else (an edge)
    let private tangents (reference: (float * float)[]) : (float * float) option[] =
        reference
        |> Array.mapi (fun i (x, y) ->
            if i = 0 || i = reference.Length - 1 then
                None
            else
                let (ax, ay), (bx, by) = reference[i - 1], reference[i + 1]
                let near (px: float, py: float) = (px - x) ** 2.0 + (py - y) ** 2.0 <= 200.0 * 200.0
                let tx, ty = bx - ax, by - ay
                let length = sqrt (tx * tx + ty * ty)
                if near (ax, ay) && near (bx, by) && length > 1.0 then Some(tx / length, ty / length) else None)

    /// Solves the 3 × 3 system a·x = b (Gauss with pivoting); None when it is singular
    let private solve3 (a: float[,]) (b: float[]) : float[] option =
        let m = Array2D.init 3 4 (fun r c -> if c < 3 then a[r, c] else b[r])
        let mutable ok = true

        for col in 0..2 do
            let pivot = [ col..2 ] |> List.maxBy (fun r -> abs m[r, col])

            if abs m[pivot, col] < 1e-9 then
                ok <- false
            else
                for c in 0..3 do
                    let t = m[col, c]
                    m[col, c] <- m[pivot, c]
                    m[pivot, c] <- t

                for r in 0..2 do
                    if r <> col then
                        let f = m[r, col] / m[col, col]
                        for c in 0..3 do
                            m[r, c] <- m[r, c] - f * m[col, c]

        if ok then Some [| for r in 0..2 -> m[r, 3] / m[r, r] |] else None

    /// Iterative closest point from a starting rotation: the move that lays `current` over
    /// `reference`, and the share of current points that then sit within 60 mm of the reference.
    ///
    /// Point-to-LINE: a current point is pulled towards the surface its nearest reference point
    /// lies on, not towards that point itself. Point-to-point would not do here: a sensor that
    /// turns makes every return slide along the wall it hits, where the next reference point is
    /// always close by, so small turns would all but vanish (measured: 0,2 degrees read as 0,03).
    let private icp (reference: (float * float)[]) (along: (float * float) option[]) (current: (float * float)[]) (startDeg: float) =
        let mutable move = (startDeg * rad, 0.0, 0.0)
        let mutable iteration = 0
        let mutable settled = false

        while not settled && iteration < 30 do
            // the gate closes in: wide enough to catch a real move first, tight enough to shrug
            // off what changed in the scene at the end
            let gate = max 60.0 (400.0 * Math.Pow(0.7, float iteration))
            let a = Array2D.zeroCreate<float> 3 3
            let b = Array.zeroCreate<float> 3
            let mutable used = 0

            for p in current do
                let px, py = apply move p
                let i, d2 = nearest reference (px, py)

                if i >= 0 && d2 <= gate * gate then
                    match along[i] with
                    | Some(tx, ty) ->
                        let nx, ny = -ty, tx // the normal of the surface
                        let qx, qy = reference[i]
                        let residual = nx * (px - qx) + ny * (py - qy)
                        // a small turn dθ and shift (dx, dy) change the residual by j · (dθ, dx, dy)
                        let j = [| nx * -py + ny * px; nx; ny |]

                        for r in 0..2 do
                            b[r] <- b[r] - j[r] * residual
                            for c in 0..2 do
                                a[r, c] <- a[r, c] + j[r] * j[c]

                        used <- used + 1
                    | None -> ()

            match (if used >= 10 then solve3 a b else None) with
            | None -> settled <- true
            | Some step ->
                let dTheta, dx, dy = step[0], step[1], step[2]
                let theta, tx, ty = move
                // compose: first `move`, then the correction
                let c, sn = Math.Cos dTheta, Math.Sin dTheta
                move <- (theta + dTheta, c * tx - sn * ty + dx, sn * tx + c * ty + dy)
                settled <- abs dTheta < 1e-6 && abs dx < 0.01 && abs dy < 0.01
                iteration <- iteration + 1

        let moved = current |> Array.map (apply move)
        let close = moved |> Array.filter (fun p -> snd (nearest reference p) <= 60.0 * 60.0)
        move, float close.Length / float (max 1 current.Length)

    /// Lays the current profile over the reference. `surfaces` decide what the move means for a touch.
    let compare (settings: ReferenceSettings) (mount: Mount) (surfaces: Surface list) (reference: Profile) (current: Profile) : ReferenceReport =
        let referencePoints = reference |> Array.map (toPlane mount)
        // a few hundred points carry the pose; more only costs time
        let stride = max 1 (current.Length / 400)
        let currentPoints = current |> Array.mapi (fun i p -> i, p) |> Array.filter (fun (i, _) -> i % stride = 0) |> Array.map (snd >> toPlane mount)

        if referencePoints.Length < 20 || currentPoints.Length < 20 then
            { State = Unrecognised; RotationDeg = 0.0; DxMm = 0.0; DyMm = 0.0; TouchErrorMm = 0.0; Matched = 0.0; Points = currentPoints.Length }
        else
            let along = tangents referencePoints
            let first = icp referencePoints along currentPoints 0.0

            // a sensor knocked well out of place: nearest neighbours from a zero start would not
            // find their way, so try a few starting angles and keep the best
            let (theta, tx, ty), matched =
                if snd first >= 0.7 then
                    first
                else
                    [ -16.0; -12.0; -8.0; -4.0; 4.0; 8.0; 12.0; 16.0 ]
                    |> List.map (icp referencePoints along currentPoints)
                    |> List.fold (fun best candidate -> if snd candidate > snd best + 0.02 then candidate else best) first

            // what a touch suffers: the move maps current coordinates onto reference coordinates,
            // so a point p is read where it is and meant where `apply move p` is
            let corners =
                [ for s in surfaces do
                      for x in [ s.Roi.XMin; s.Roi.XMax ] do
                          for y in [ s.Roi.YMin; s.Roi.YMax ] -> x, y ]

            let touchError =
                match corners with
                | [] -> sqrt (tx * tx + ty * ty)
                | _ ->
                    corners
                    |> List.map (fun (x, y) ->
                        let mx, my = apply (theta, tx, ty) (x, y)
                        sqrt ((mx - x) ** 2.0 + (my - y) ** 2.0))
                    |> List.max

            { State =
                (if matched < settings.MinMatch then Unrecognised
                 elif touchError > settings.ToleranceMm then Moved
                 else InPlace)
              RotationDeg = theta / rad
              DxMm = tx
              DyMm = ty
              TouchErrorMm = touchError
              Matched = matched
              Points = currentPoints.Length }

    /// One line for the log
    let describe (r: ReferenceReport) =
        let turn = if r.RotationDeg >= 0.0 then "clockwise" else "counter-clockwise"
        let numbers = $"turned {abs r.RotationDeg:F2} deg {turn}, shifted {r.DxMm:F0} mm right and {r.DyMm:F0} mm down, a touch lands up to {r.TouchErrorMm:F0} mm off ({r.Matched * 100.0:F0}%% of {r.Points} points recognised)"

        match r.State with
        | NoReference -> "no reference yet: capture one on the live view when the sensor hangs right (a saved calibration captures it too)"
        | InPlace -> $"the sensor is where it was: {numbers}"
        | Moved -> $"THE SENSOR HAS MOVED: {numbers}. Put it back, or calibrate again and capture a new reference."
        | Unrecognised -> $"THE SURROUNDINGS DO NOT MATCH THE REFERENCE ({r.Matched * 100.0:F0}%% of {r.Points} points recognised): the sensor moved a lot, or what it sees has changed. Check it, then capture a new reference."

/// Scans → the static profile of one window
type ProfileBuilder(settings: ReferenceSettings) =
    let bins = int (Math.Round(360.0 / settings.BinDeg))
    let values = Array.init bins (fun _ -> ResizeArray<float32>())
    let seen = Array.zeroCreate<int> bins
    let stamp = Array.create bins -1
    let mutable scans = 0

    member _.Scans = scans

    member _.Add(scan: Scan, mount: Mount, surfaces: Surface list) =
        let m = settings.ExcludeMarginMm

        for node in scan.Nodes do
            let d = float node.DistMm

            if d >= settings.MinRangeMm && d <= settings.MaxRangeMm then
                match Geometry.toPlane mount node with
                | ValueSome p when not (surfaces |> List.exists (fun s -> p.X >= s.Roi.XMin - m && p.X <= s.Roi.XMax + m && p.Y >= s.Roi.YMin - m && p.Y <= s.Roi.YMax + m)) ->
                    let bin = (int (float node.AngleDeg / settings.BinDeg) % bins + bins) % bins
                    values[bin].Add node.DistMm

                    if stamp[bin] <> scans then
                        stamp[bin] <- scans
                        seen[bin] <- seen[bin] + 1
                | _ -> ()

        scans <- scans + 1

    /// The stable bins, and a fresh start
    member _.Complete() : Profile =
        let profile =
            [| for bin in 0 .. bins - 1 do
                   let v = values[bin]

                   if scans > 0 && float seen[bin] >= settings.MinShare * float scans && v.Count >= 3 then
                       let sorted = v.ToArray()
                       Array.sortInPlace sorted
                       let at (q: float) = float sorted[min (sorted.Length - 1) (int (q * float sorted.Length))]

                       if at 0.9 - at 0.1 <= settings.MaxSpreadMm then
                           yield (float bin + 0.5) * settings.BinDeg, at 0.5 |]

        for bin in 0 .. bins - 1 do
            values[bin].Clear()
            seen[bin] <- 0
            stamp[bin] <- -1

        scans <- 0
        profile

module ReferenceStore =
    /// lidar.json → lidar.reference.json
    let pathFor (configPath: string) = Path.ChangeExtension(configPath, ".reference.json")

    let save (path: string) (profile: Profile) : Result<unit, string> =
        try
            use stream = new MemoryStream()

            (use w = new Utf8JsonWriter(stream, JsonWriterOptions(Indented = false))
             w.WriteStartObject()
             w.WriteNumber("schema", 1)
             w.WriteString("_doc", "The static world as the lidar saw it when it hung right: [lidar angle deg, distance mm] per stable bin. Written by CollectionKit.Lidar; capture a new one after the sensor is moved on purpose.")
             w.WriteString("captured", DateTime.Now.ToString "yyyy-MM-dd HH:mm:ss")
             w.WriteStartArray "profile"

             for a, d in profile do
                 w.WriteStartArray()
                 w.WriteNumberValue(Math.Round(a, 3))
                 w.WriteNumberValue(Math.Round(d, 1))
                 w.WriteEndArray()

             w.WriteEndArray()
             w.WriteEndObject())

            File.WriteAllBytes(path, stream.ToArray())
            Ok()
        with ex ->
            Error ex.Message

    /// (profile, when it was captured); Error with the reason when the file is there but unusable
    let load (path: string) : Result<(Profile * string) option, string> =
        if not (File.Exists path) then
            Ok None
        else
            try
                use doc = JsonDocument.Parse(File.ReadAllText path)
                let root = doc.RootElement

                if root.GetProperty("schema").GetInt32() <> 1 then
                    Error $"{path}: unknown schema"
                else
                    let profile = [| for p in root.GetProperty("profile").EnumerateArray() -> p[0].GetDouble(), p[1].GetDouble() |]
                    Ok(Some(profile, root.GetProperty("captured").GetString()))
            with ex ->
                Error $"{path}: {ex.Message}"

/// The reference, the running window and the wish to capture a new one
type ReferenceMonitor(initial: ReferenceSettings, path: string) =
    let gate = obj ()
    let mutable settings = initial
    let mutable builder = ProfileBuilder initial
    let mutable windowStart = nan
    let mutable reference: (Profile * string) option = None
    let mutable captureReason: string option = None
    let mutable loadError: string option = None

    do
        match ReferenceStore.load path with
        | Ok found -> reference <- found
        | Error message -> loadError <- Some message

    member _.Path = path
    /// why a reference file that exists could not be used (said once, at the start)
    member _.LoadError = loadError
    member _.Reference = lock gate (fun () -> reference)
    member _.CapturePending = lock gate (fun () -> captureReason.IsSome)

    /// The next complete window becomes the reference
    member _.RequestCapture(reason: string) =
        lock gate (fun () ->
            captureReason <- Some reason
            // start a fresh window: what is captured is measured from now on
            builder <- ProfileBuilder settings
            windowStart <- nan)

    member _.UpdateSettings(next: ReferenceSettings) =
        lock gate (fun () ->
            if next <> settings then
                settings <- next
                builder <- ProfileBuilder next
                windowStart <- nan)

    /// Some (report, captured-because) when this scan completed a window
    member _.Add(time: float, scan: Scan, mount: Mount, surfaces: Surface list) : (ReferenceReport * string option) option =
        lock gate (fun () ->
            if Double.IsNaN windowStart then windowStart <- time
            builder.Add(scan, mount, surfaces)

            if time - windowStart >= settings.WindowSeconds && builder.Scans >= 5 then
                let profile = builder.Complete()
                windowStart <- time

                match captureReason with
                | Some reason when profile.Length >= 20 ->
                    captureReason <- None

                    match ReferenceStore.save path profile with
                    | Ok() ->
                        reference <- Some(profile, DateTime.Now.ToString "yyyy-MM-dd HH:mm:ss")
                        Some({ State = InPlace; RotationDeg = 0.0; DxMm = 0.0; DyMm = 0.0; TouchErrorMm = 0.0; Matched = 1.0; Points = profile.Length }, Some reason)
                    | Error message ->
                        loadError <- Some $"the reference could not be written: {message}"
                        None
                | _ ->
                    match reference with
                    | None -> Some({ State = NoReference; RotationDeg = 0.0; DxMm = 0.0; DyMm = 0.0; TouchErrorMm = 0.0; Matched = 0.0; Points = profile.Length }, None)
                    | Some(stored, _) -> Some(Reference.compare settings mount surfaces stored profile, None)
            else
                None)
