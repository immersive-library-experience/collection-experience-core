namespace CollectionKit.Lidar

open System
open System.IO
open System.Text
open System.Text.Json

/// A reach trial: who can touch what, how fast and how precisely? Targets appear one by one on the
/// screen behind the glass, the visitor taps them, the experimenter skips what somebody cannot
/// reach. The instrument for the question of the shop window: the picture hangs at 1.5 to 2.0 m,
/// and the comfortable zone of everybody lies below it (docs/beeldengeluid-etalage-bereik-gebaren.md).
type TrialSettings =
    { Rows: int
      Cols: int
      /// the outer targets lie this share of the picture from its edge
      EdgeShare: float
      /// a target nobody touches in this time counts as not reached
      TimeoutSeconds: float
      /// a tap within this distance of the target is a hit; further off it is a miss, with its error
      HitRadiusMm: float
      /// between two targets, so that the finger is off the glass again
      PauseSeconds: float }

module TrialSettings =
    let defaults =
        { Rows = 4
          Cols = 5
          EdgeShare = 0.08
          TimeoutSeconds = 8.0
          HitRadiusMm = 60.0
          PauseSeconds = 0.7 }

/// No names: a code the experimenter makes up, a body height, and a free note ("kind", "rolstoel", "links")
type Participant =
    { Code: string
      HeightCm: int
      Note: string }

type TrialOutcome =
    | Hit
    | Miss
    | TimedOut
    /// the experimenter pressed the space bar: this one is out of reach
    | Skipped

module TrialOutcome =
    let name (o: TrialOutcome) =
        match o with
        | Hit -> "hit"
        | Miss -> "miss"
        | TimedOut -> "timeout"
        | Skipped -> "skipped"

type TargetResult =
    { Index: int
      U: float
      V: float
      /// the target above the floor
      HeightCm: float
      Outcome: TrialOutcome
      /// from the moment the page drew the target to the down
      Seconds: float option
      ErrorMm: float option
      TapU: float option
      TapV: float option }

module Trial =
    type Phase =
        /// `shownAt` = when the page reported that the target is on the screen: the clock runs from there
        | Showing of index: int * shownAt: float option * since: float
        | Pausing of next: int * until: float
        | Finished

    type Session =
        { Surface: string
          Participant: Participant
          /// the lower edge of the picture above the floor
          BottomCm: float
          PictureHeightMm: float
          Settings: TrialSettings
          Targets: (float * float)[]
          Results: TargetResult list
          Phase: Phase
          StartedUtc: DateTime }

    /// the grid, in an order that differs per participant but is the same for the same seed
    let targets (settings: TrialSettings) (seed: int) : (float * float)[] =
        let along (n: int) (i: int) =
            if n <= 1 then 0.5
            else settings.EdgeShare + (1.0 - 2.0 * settings.EdgeShare) * float i / float (n - 1)

        let grid = [| for r in 0 .. settings.Rows - 1 do for c in 0 .. settings.Cols - 1 -> along settings.Cols c, along settings.Rows r |]
        let random = Random seed

        for i in grid.Length - 1 .. -1 .. 1 do
            let j = random.Next(i + 1)
            let t = grid[i]
            grid[i] <- grid[j]
            grid[j] <- t

        grid

    /// where a place on the picture lies in the scan plane (mm): the inverse of Geometry.onSurface
    let planeOf (surface: Surface) (u: float) (v: float) : float * float =
        match surface.Calibration with
        | Some [| a; b; c; d; e; f |] when abs (a * e - b * d) > 1e-12 ->
            let det = a * e - b * d
            let p, q = u - c, v - f
            (e * p - b * q) / det, (a * q - d * p) / det
        | _ -> surface.Roi.XMin + u * surface.Roi.Width, surface.Roi.YMin + v * surface.Roi.Height

    /// the height of the picture in mm: as measured by somebody, else as the calibration has it
    let pictureHeightMm (surface: Surface) : float =
        match surface.PictureMm with
        | Some(_, h) when h > 0.0 -> h
        | _ ->
            let x0, y0 = planeOf surface 0.5 0.0
            let x1, y1 = planeOf surface 0.5 1.0
            sqrt ((x1 - x0) ** 2.0 + (y1 - y0) ** 2.0)

    let heightCm (session: Session) (v: float) = session.BottomCm + (1.0 - v) * session.PictureHeightMm / 10.0

    let start (settings: TrialSettings) (surface: Surface) (participant: Participant) (bottomCm: float) (seed: int) (time: float) (utc: DateTime) : Session =
        { Surface = surface.Name
          Participant = participant
          BottomCm = bottomCm
          PictureHeightMm = pictureHeightMm surface
          Settings = settings
          Targets = targets settings seed
          Results = []
          Phase = Showing(0, None, time)
          StartedUtc = utc }

    let private after (time: float) (index: int) (result: TargetResult) (session: Session) =
        let results = session.Results @ [ result ]

        if index + 1 >= session.Targets.Length then
            { session with Results = results; Phase = Finished }
        else
            { session with Results = results; Phase = Pausing(index + 1, time + session.Settings.PauseSeconds) }

    let private blank (session: Session) (index: int) (outcome: TrialOutcome) =
        let u, v = session.Targets[index]

        { Index = index
          U = u
          V = v
          HeightCm = heightCm session v
          Outcome = outcome
          Seconds = None
          ErrorMm = None
          TapU = None
          TapV = None }

    /// the page drew target `index`
    let shown (time: float) (index: int) (session: Session) : Session =
        match session.Phase with
        | Showing(i, None, since) when i = index -> { session with Phase = Showing(i, Some time, since) }
        | _ -> session

    /// a finger came down on the surface at (x, y) plane mm
    let tap (surface: Surface) (time: float) (x: float) (y: float) (session: Session) : Session =
        match session.Phase with
        | Showing(index, shownAt, since) ->
            let u, v = session.Targets[index]
            let tx, ty = planeOf surface u v
            let error = sqrt ((x - tx) ** 2.0 + (y - ty) ** 2.0)
            let tapU, tapV = Geometry.onSurface surface x y

            let result =
                { blank session index (if error <= session.Settings.HitRadiusMm then Hit else Miss) with
                    Seconds = Some(time - defaultArg shownAt since)
                    ErrorMm = Some error
                    TapU = Some tapU
                    TapV = Some tapV }

            after time index result session
        | _ -> session // between two targets, or done: a finger that is still down

    let skip (time: float) (session: Session) : Session =
        match session.Phase with
        | Showing(index, _, _) -> after time index (blank session index Skipped) session
        | _ -> session

    let tick (time: float) (session: Session) : Session =
        match session.Phase with
        | Showing(index, shownAt, since) when time - defaultArg shownAt since > session.Settings.TimeoutSeconds ->
            after time index (blank session index TimedOut) session
        | Pausing(next, until) when time >= until -> { session with Phase = Showing(next, None, time) }
        | _ -> session

    /// reach per band of height, for the table at the end and for the report
    let bands (bandCm: float) (results: TargetResult list) : (float * int * int) list =
        results
        |> List.groupBy (fun r -> floor (r.HeightCm / bandCm) * bandCm)
        |> List.sortByDescending fst
        |> List.map (fun (low, rs) -> low, rs |> List.filter (fun r -> r.Outcome = Hit || r.Outcome = Miss) |> List.length, rs.Length)

module TrialStore =
    let private options = JsonWriterOptions(Indented = false)

    let private line (write: Utf8JsonWriter -> unit) =
        use stream = new MemoryStream()

        (use w = new Utf8JsonWriter(stream, options)
         w.WriteStartObject()
         write w
         w.WriteEndObject())

        Encoding.UTF8.GetString(stream.ToArray())

    let private number (w: Utf8JsonWriter) (name: string) (value: float option) (digits: int) =
        match value with
        | Some v -> w.WriteNumber(name, Math.Round(v, digits))
        | None -> w.WriteNull name

    /// One file per session, JSON lines: the session first, then a line per target
    let lines (session: Trial.Session) : string list =
        let head =
            line (fun w ->
                w.WriteString("type", "session")
                w.WriteString("started", session.StartedUtc.ToString "yyyy-MM-ddTHH:mm:ssZ")
                w.WriteString("surface", session.Surface)
                w.WriteString("participant", session.Participant.Code)
                w.WriteNumber("height_cm", session.Participant.HeightCm)
                w.WriteString("note", session.Participant.Note)
                w.WriteNumber("bottom_cm", Math.Round(session.BottomCm, 1))
                w.WriteNumber("picture_height_mm", Math.Round session.PictureHeightMm)
                w.WriteNumber("rows", session.Settings.Rows)
                w.WriteNumber("cols", session.Settings.Cols)
                w.WriteNumber("timeout_s", session.Settings.TimeoutSeconds)
                w.WriteNumber("hit_radius_mm", session.Settings.HitRadiusMm))

        let rows =
            session.Results
            |> List.map (fun r ->
                line (fun w ->
                    w.WriteString("type", "target")
                    w.WriteString("participant", session.Participant.Code)
                    w.WriteNumber("index", r.Index)
                    w.WriteNumber("u", Math.Round(r.U, 4))
                    w.WriteNumber("v", Math.Round(r.V, 4))
                    w.WriteNumber("target_cm", Math.Round(r.HeightCm, 1))
                    w.WriteString("outcome", TrialOutcome.name r.Outcome)
                    number w "seconds" r.Seconds 3
                    number w "error_mm" r.ErrorMm 1
                    number w "tap_u" r.TapU 4
                    number w "tap_v" r.TapV 4))

        head :: rows

    let private safe (s: string) = String(s |> Seq.map (fun c -> if Char.IsLetterOrDigit c || c = '-' || c = '_' then c else '_') |> Array.ofSeq)

    let save (dir: string) (session: Trial.Session) : Result<string, string> =
        try
            Directory.CreateDirectory dir |> ignore
            let stamp = session.StartedUtc.ToLocalTime().ToString "yyyyMMdd-HHmmss"
            let path = Path.Combine(dir, $"trial-{stamp}-{safe session.Participant.Code}.jsonl")
            File.WriteAllLines(path, lines session)
            Ok path
        with ex ->
            Error ex.Message

/// What the scan thread and the live view share of a running trial. `clock` = the service's own
/// seconds, the same the tracker counts in.
type TrialController(dir: string, clock: unit -> float) =
    let gate = obj ()
    let mutable session: Trial.Session option = None
    let mutable lastPolled = 0.0
    let mutable saved: Result<string, string> option = None

    let finish (s: Trial.Session) =
        if s.Phase = Trial.Finished && saved.IsNone then saved <- Some(TrialStore.save dir s)

    member _.Directory = dir
    member _.Session = lock gate (fun () -> session)
    /// where the finished session went, or why it could not be written
    member _.Saved = lock gate (fun () -> saved)

    /// the surface whose taps are for the targets now, not for the Explorer
    member _.ActiveSurface =
        lock gate (fun () ->
            match session with
            | Some s when s.Phase <> Trial.Finished -> Some s.Surface
            | _ -> None)

    member _.Start(settings: TrialSettings, surface: Surface, participant: Participant, bottomCm: float) =
        lock gate (fun () ->
            let time = clock ()
            saved <- None
            lastPolled <- time
            session <- Some(Trial.start settings surface participant bottomCm (Environment.TickCount ^^^ participant.Code.GetHashCode()) time DateTime.UtcNow))

    member _.Shown(index: int) = lock gate (fun () -> session <- session |> Option.map (Trial.shown (clock ()) index))

    member _.Skip() =
        lock gate (fun () ->
            session <- session |> Option.map (Trial.skip (clock ()))
            session |> Option.iter finish)

    member _.Cancel() =
        lock gate (fun () ->
            session <- None
            saved <- None)

    /// the page is looking: a trial whose page has gone is ended, so that the surface is not muted for ever
    member _.Polled() = lock gate (fun () -> lastPolled <- clock ())

    /// every revolution: the downs on the trial's surface, the timeout and the pause
    member _.OnScan(surfaces: Surface list, events: PointerEvent list) =
        lock gate (fun () ->
            match session with
            | Some s when s.Phase <> Trial.Finished ->
                let time = clock ()

                if time - lastPolled > 10.0 then
                    session <- None
                else
                    let mutable next = s

                    match surfaces |> List.tryFind (fun x -> x.Name = s.Surface) with
                    | Some surface ->
                        for e in events do
                            if e.Phase = Down && e.Surface = s.Surface then next <- Trial.tap surface time e.X e.Y next
                    | None -> ()

                    next <- Trial.tick time next
                    session <- Some next
                    finish next
            | _ -> ())
