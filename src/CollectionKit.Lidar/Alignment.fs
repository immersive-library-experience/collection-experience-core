namespace CollectionKit.Lidar

open System
open System.Collections.Generic

/// Is the scan plane free? The plane should cross nothing but air inside a surface: whatever
/// returns there scan after scan is either the surface itself (the sensor hangs at an angle and the
/// plane runs into the screen or the glass) or something standing in the plane. Both break touch
/// quietly, so both are measured, shown and reported instead of left to be discovered.
///
/// How the two look, measured on the desk set-up of 17-09-2026 (a tilted sensor on a 42 inch
/// screen, fixtures/s3_tilted_plane_900rpm.bin): a plane that runs into a glossy screen does NOT
/// give a dense band, it gives patches — but patches SPREAD over the whole width, stable and with
/// ordinary quality. An object is a patch in one place. Several objects can look like a tilted
/// plane, so the verdict says "most likely" and gives the numbers.
type AlignmentSettings =
    { CellMm: float
      /// one verdict per window
      WindowSeconds: float
      /// a cell is static when it returned in at least this share of the window's scans
      StaticShare: float
      /// static cells in at least this many of eight equal strips (across the width or down the
      /// height) count as "spread over the screen" rather than "an object somewhere"
      SpreadSectors: int
      /// fewer static returns per turn than this is a clear plane
      ClearBelow: float
      /// a plane that stays blocked this long raises the alarm lidar_blocked; 0 = never
      AlarmAfterSeconds: float }

module AlignmentSettings =
    let defaults =
        { CellMm = 25.0
          WindowSeconds = 10.0
          StaticShare = 0.8
          SpreadSectors = 5
          ClearBelow = 3.0
          AlarmAfterSeconds = 300.0 }

type AlignmentState =
    | Clear
    /// static returns spread over the screen: most likely the plane runs into the surface (tilt)
    | TouchesSurface
    /// static returns in one place: something stands in the plane
    | Objects

module AlignmentState =
    let name state =
        match state with
        | Clear -> "clear"
        | TouchesSurface -> "surface"
        | Objects -> "objects"

type AlignmentReport =
    { Surface: string
      State: AlignmentState
      /// returns per turn that fall in static cells
      StaticPerTurn: float
      /// the box around the static cells, plane millimetres (the roi itself when there are none)
      Extent: Roi
      /// in how many of eight equal strips across the width / down the height static cells lie
      SectorsX: int
      SectorsY: int
      /// centres of the static cells, plane millimetres
      Cells: (float * float) list
      CellMm: float }

module Alignment =
    /// Verdict over one window for one surface. `hits` = in how many scans a cell (column, row)
    /// returned at all; `returns` = how many returns it collected; `scans` = scans in the window.
    let classify (settings: AlignmentSettings) (surface: Surface) (scans: int) (hits: IDictionary<struct (int * int), int>) (returns: IDictionary<struct (int * int), int>) : AlignmentReport =
        let roi = surface.Roi
        let columns = max 1 (int (Math.Ceiling(roi.Width / settings.CellMm)))
        let rows = max 1 (int (Math.Ceiling(roi.Height / settings.CellMm)))
        let needed = max 1 (int (Math.Ceiling(settings.StaticShare * float scans)))

        let staticCells =
            [ for KeyValue(cell, n) in hits do
                  if scans > 0 && n >= needed then cell ]

        let perTurn =
            if scans = 0 then
                0.0
            else
                float (staticCells |> List.sumBy (fun cell -> returns[cell])) / float scans

        let centre (struct (c, r)) = roi.XMin + (float c + 0.5) * settings.CellMm, roi.YMin + (float r + 0.5) * settings.CellMm
        let cells = staticCells |> List.map centre
        let half = settings.CellMm / 2.0

        let extent =
            match cells with
            | [] -> roi
            | _ ->
                { XMin = (cells |> List.map fst |> List.min) - half
                  XMax = (cells |> List.map fst |> List.max) + half
                  YMin = (cells |> List.map snd |> List.min) - half
                  YMax = (cells |> List.map snd |> List.max) + half }

        let sectors (values: float list) (low: float) (size: float) =
            values |> List.map (fun v -> max 0 (min 7 (int ((v - low) / size * 8.0)))) |> List.distinct |> List.length

        let sectorsX = sectors (cells |> List.map fst) roi.XMin roi.Width
        let sectorsY = sectors (cells |> List.map snd) roi.YMin roi.Height

        let state =
            if perTurn < settings.ClearBelow then Clear
            elif max sectorsX sectorsY >= settings.SpreadSectors then TouchesSurface
            else Objects

        { Surface = surface.Name
          State = state
          StaticPerTurn = perTurn
          Extent = extent
          SectorsX = sectorsX
          SectorsY = sectorsY
          Cells = cells
          CellMm = settings.CellMm }

    /// One line for the log
    let describe (r: AlignmentReport) =
        let e = r.Extent
        let where = $"x {e.XMin:F0} to {e.XMax:F0}, y {e.YMin:F0} to {e.YMax:F0} mm"

        match r.State with
        | Clear -> $"{r.Surface}: the scan plane is clear ({r.StaticPerTurn:F1} static returns per turn)"
        | TouchesSurface ->
            $"{r.Surface}: STATIC RETURNS SPREAD OVER THE SCREEN, {where} ({r.StaticPerTurn:F0} per turn, {r.SectorsX}/8 of the width, {r.SectorsY}/8 of the height). Most likely the scan plane runs into the surface: is the sensor tilted? Straighten it or move it further out. (Several objects in the plane look the same.)"
        | Objects -> $"{r.Surface}: something stands in the scan plane at {where} ({r.StaticPerTurn:F0} static returns per turn)"

/// Collects the returns inside each surface per scan and gives a verdict per window
type AlignmentMonitor(settings: AlignmentSettings, surfaces: Surface list) =
    let hits = surfaces |> List.map (fun s -> s.Name, Dictionary<struct (int * int), int>()) |> dict
    let returns = surfaces |> List.map (fun s -> s.Name, Dictionary<struct (int * int), int>()) |> dict
    let thisScan = HashSet<struct (int * int)>()
    let mutable windowStart = nan
    let mutable scans = 0

    /// Some reports when this scan completed a window
    member _.Add(time: float, foreground: PlanePoint[]) : AlignmentReport list option =
        if Double.IsNaN windowStart then windowStart <- time

        for s in surfaces do
            thisScan.Clear()
            let h, n = hits[s.Name], returns[s.Name]

            for p in foreground do
                if s.Roi.Contains(p.X, p.Y) then
                    let cell = struct (int ((p.X - s.Roi.XMin) / settings.CellMm), int ((p.Y - s.Roi.YMin) / settings.CellMm))
                    n[cell] <- (match n.TryGetValue cell with | true, v -> v + 1 | _ -> 1)
                    thisScan.Add cell |> ignore

            for cell in thisScan do
                h[cell] <- (match h.TryGetValue cell with | true, v -> v + 1 | _ -> 1)

        scans <- scans + 1

        if time - windowStart >= settings.WindowSeconds && scans >= 5 then
            let reports = surfaces |> List.map (fun s -> Alignment.classify settings s scans hits[s.Name] returns[s.Name])

            for s in surfaces do
                hits[s.Name].Clear()
                returns[s.Name].Clear()

            scans <- 0
            windowStart <- time
            Some reports
        else
            None

/// When to speak about a state that is judged window after window: the first verdict always
/// (also when all is well: silence would mean "did not run"), after that only a change that held
/// for two windows, and the alarm once per episode when a bad state lasts.
type StateAnnouncer<'State when 'State: equality>(alarmAfterSeconds: float, isBad: 'State -> bool) =
    let announced = Dictionary<string, 'State>()
    let pending = Dictionary<string, 'State * int>()
    let badSince = Dictionary<string, float>()
    let alarmed = HashSet<string>()

    /// (log this verdict, raise the alarm for it)
    member _.Note(time: float, key: string, state: 'State) : bool * bool =
        let speak =
            match announced.TryGetValue key with
            | false, _ ->
                announced[key] <- state
                true
            | true, current when current = state ->
                pending.Remove key |> ignore
                false
            | true, _ ->
                match pending.TryGetValue key with
                | true, (waiting, n) when waiting = state && n + 1 >= 2 ->
                    pending.Remove key |> ignore
                    announced[key] <- state
                    true
                | true, (waiting, n) when waiting = state ->
                    pending[key] <- (waiting, n + 1)
                    false
                | _ ->
                    pending[key] <- (state, 1)
                    false

        let alarm =
            if not (isBad state) then
                badSince.Remove key |> ignore
                alarmed.Remove key |> ignore
                false
            else
                if not (badSince.ContainsKey key) then badSince[key] <- time
                alarmAfterSeconds > 0.0 && time - badSince[key] >= alarmAfterSeconds && alarmed.Add key

        speak, alarm

/// The alignment verdicts through the announcer: a hand resting on the glass for a few seconds is
/// not a misaligned sensor
type AlignmentAnnouncer(settings: AlignmentSettings) =
    let inner = StateAnnouncer<AlignmentState>(settings.AlarmAfterSeconds, (fun state -> state <> Clear))

    /// (log this report, raise the alarm for it)
    member _.Note(time: float, report: AlignmentReport) : bool * bool = inner.Note(time, report.Surface, report.State)
