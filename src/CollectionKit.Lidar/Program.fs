namespace CollectionKit.Lidar

open System
open System.Diagnostics
open System.IO
open System.Threading

/// A click in a console window puts it in "quick edit" (selection) mode, and from then on the
/// process freezes on its next write until someone presses a key. A frozen service is a demo
/// without touch, so the service switches that mode off on its own console at start. Started
/// without a console (hidden, or with its output redirected) nothing happens.
module QuickEdit =
    open System.Runtime.InteropServices

    [<DllImport("kernel32.dll", SetLastError = true)>]
    extern nativeint GetStdHandle(int nStdHandle)

    [<DllImport("kernel32.dll", SetLastError = true)>]
    extern bool GetConsoleMode(nativeint hConsoleHandle, uint32& lpMode)

    [<DllImport("kernel32.dll", SetLastError = true)>]
    extern bool SetConsoleMode(nativeint hConsoleHandle, uint32 dwMode)

    let private stdInput = -10
    let private quickEdit = 0x0040u
    let private extendedFlags = 0x0080u // has to be set for the quick-edit bit to count

    /// True when the console had quick edit on and it is off now. Never throws.
    let disable () =
        if not (OperatingSystem.IsWindows()) then
            false
        else
            try
                let handle = GetStdHandle stdInput
                let mutable mode = 0u

                handle <> nativeint -1
                && GetConsoleMode(handle, &mode)
                && (mode &&& quickEdit) <> 0u
                && SetConsoleMode(handle, (mode ||| extendedFlags) &&& ~~~quickEdit)
            with _ ->
                false

module Program =
    let private usage () =
        eprintfn "CollectionKit.Lidar --profile <profile dir> [--install <name>] | --config <lidar.json>"
        eprintfn "                    [--port COM7|auto] [--baud 1000000] [--replay <file.bin> [--loop] [--speed 1]]"
        eprintfn "                    [--record <dir>] [--view <port>] [--osc-log] [--seconds N] [--probe]"
        eprintfn "  --profile  the profile's lidar.<installation>.json; which installation this machine is (42, etalage)"
        eprintfn "             stands in <profile dir>\\active.install, or is named with --install"
        eprintfn "  --probe    ask the lidar for its model, health and scan modes, then exit (no config needed);"
        eprintfn "             without --port every serial port is tried, the CP210x adapter first, a CH340 (radar) never"
        eprintfn "  --port     a port, or auto: the service looks for the lidar itself; a configured port that is"
        eprintfn "             not there any more is looked for on the other ports too"
        eprintfn "  --replay   a recording instead of the serial port: the real pipeline on recorded bytes"
        eprintfn "  --record   write the raw stream to <dir>\\lidar-<time>.bin (stops at 64 MB)"
        eprintfn "  --osc-log  print every pointer event"
        eprintfn "  --seconds  stop by itself after N seconds (a recording session, a trial run)"
        eprintfn "  lidar.json is read again whenever it changes; the tap calibration lives on http://localhost:<view port>/calibrate"
        eprintfn "  stop cleanly (motor at rest) with Ctrl+C or POST http://localhost:<view port>/quit; a killed process leaves the lidar spinning"

    let private arg (args: string[]) (name: string) =
        match Array.IndexOf(args, name) with
        | i when i >= 0 && i + 1 < args.Length -> Some args[i + 1]
        | _ -> None

    let private flag (args: string[]) (name: string) = Array.contains name args

    let private probe (port: string) (baud: int) =
        let source = new SerialSource(port, baud, "typical", 0, None)

        match source.Probe() with
        | Error message ->
            eprintfn "%s" message
            2
        | Ok(info, health, modes, typical) ->
            let healthText = health |> Option.map Protocol.healthName |> Option.defaultValue "unknown"
            printfn "%s: %s, firmware %d.%02d, hardware %d, serial %s, health %s" source.Port info.ModelName info.FirmwareMajor info.FirmwareMinor info.Hardware info.Serial healthText

            for m in modes do
                let mark = if m.Id = typical then " (typical)" else ""
                let decodable = if (Capsule.ofAnswerType m.AnswerType).IsSome then "" else " - not decoded by this service"
                printfn "  mode %d %-11s answer 0x%02X  %5.0f samples/s  %3.0f m%s%s" m.Id m.Name m.AnswerType m.SamplesPerSecond m.MaxDistanceM mark decodable

            0

    /// Every return of a revolution in plane mm, for the scan channel (nothing left out, nothing thinned)
    let private planePoints (mount: Mount) (scan: Scan) =
        let keep = ResizeArray<float32>(scan.Nodes.Length * 2)

        for node in scan.Nodes do
            match Geometry.toPlane mount node with
            | ValueSome p ->
                keep.Add(float32 p.X)
                keep.Add(float32 p.Y)
            | _ -> ()

        keep.ToArray()

    /// Returns inside the window the live view can show, thinned to a few thousand
    let private viewPoints (mount: Mount) (scan: Scan) =
        let keep = ResizeArray<float32>(4096)
        let stride = max 1 (scan.Nodes.Length / 2500)
        let mutable i = 0

        while i < scan.Nodes.Length do
            match Geometry.toPlane mount scan.Nodes[i] with
            | ValueSome p when abs p.X <= 3500.0 && p.Y >= -600.0 && p.Y <= 4500.0 ->
                keep.Add(float32 p.X)
                keep.Add(float32 p.Y)
            | _ -> ()

            i <- i + stride

        keep.ToArray()

    /// What only takes effect at a start: a reload keeps the running values and says so
    let private pinned (running: Config) (next: Config) =
        let changed =
            [ if next.Port <> running.Port then "port"
              if next.Baud <> running.Baud then "baud"
              if next.ScanMode <> running.ScanMode then "scanMode"
              if next.Rpm <> running.Rpm then "rpm"
              if next.ViewPort <> running.ViewPort then "view.port"
              if next.TelemetryDir <> running.TelemetryDir then "telemetry"
              if next.Instance <> running.Instance then "instance" ]

        { next with
            Port = running.Port
            Baud = running.Baud
            ScanMode = running.ScanMode
            Rpm = running.Rpm
            ViewPort = running.ViewPort
            TelemetryDir = running.TelemetryDir
            Instance = running.Instance },
        changed

    let private run (args: string[]) (configPath: string) (initial: Config) =
        let overrides (c: Config) =
            { c with
                Port = arg args "--port" |> Option.defaultValue c.Port
                Baud = arg args "--baud" |> Option.map int |> Option.defaultValue c.Baud
                ViewPort = arg args "--view" |> Option.map int |> Option.defaultValue c.ViewPort }

        let startConfig = overrides initial
        let oscLog = flag args "--osc-log"

        let recorder =
            arg args "--record"
            |> Option.map (fun dir ->
                Directory.CreateDirectory dir |> ignore
                let path = Path.Combine(dir, $"""lidar-{DateTime.Now.ToString "yyyyMMdd-HHmmss"}.bin""")
                Log.info $"recording the raw stream to {path}"
                new Recorder(path, 64_000_000L))

        let replay = arg args "--replay"

        let source: ISource =
            match replay with
            | Some file ->
                let speed = arg args "--speed" |> Option.map (fun s -> Double.Parse(s, Globalization.CultureInfo.InvariantCulture)) |> Option.defaultValue 1.0
                new ReplaySource(file, flag args "--loop", speed)
            | None -> new SerialSource(startConfig.Port, startConfig.Baud, startConfig.ScanMode, startConfig.Rpm, recorder)

        let telemetry = TelemetryWriter(startConfig.TelemetryDir, startConfig.Instance)
        use osc = new OscSender()
        let clock = Stopwatch.StartNew()
        // between the revolutions the pointers keep moving: see Stream.fs
        use stream = new PointerStream(osc, (fun () -> clock.Elapsed.TotalSeconds))
        let gate = obj ()
        // everything below `gate` is shared between the scan thread, the main loop and the live view
        let mutable current = startConfig
        let mutable tracker = Tracker.initial
        let mutable alignment = AlignmentMonitor(startConfig.Alignment, startConfig.Surfaces)
        let mutable announcer = AlignmentAnnouncer(startConfig.Alignment)
        let mutable lastAlignment: AlignmentReport list = []
        let mutable lastScan = clock.Elapsed.TotalSeconds
        let mutable lastRate = 0.0
        let mutable lastNodes = 0
        let mutable downs = 0L
        let calibration = CalibrationController()
        // reach trials: their results go next to the config, in trials/ (not tracked)
        let trial = TrialController(Path.Combine(Path.GetDirectoryName(Path.GetFullPath configPath), "trials"), (fun () -> clock.Elapsed.TotalSeconds))
        let reference = ReferenceMonitor(startConfig.Reference, ReferenceStore.pathFor configPath)
        let referenceAnnouncer = StateAnnouncer<ReferenceState>(startConfig.Reference.AlarmAfterSeconds, (fun state -> state = Moved || state = Unrecognised))
        let mutable lastReference: ReferenceReport option = None
        reference.LoadError |> Option.iter (fun message -> Log.error $"reference: {message}")

        // what returns by itself on the surfaces, kept from the last calibration of each
        let mutable masks: Map<string, SurfaceMask> =
            match MaskStore.load (MaskStore.pathFor configPath) with
            | Ok loaded -> loaded
            | Error message ->
                Log.error $"mask: {message}; running without"
                Map.empty

        let describeMasks (config: Config) (all: Map<string, SurfaceMask>) =
            for s in config.Surfaces do
                match all.TryFind s.Name with
                | Some m when not m.Cells.IsEmpty ->
                    Log.info $"mask: {s.Name} leaves out {m.Cells.Count} cells of {m.CellMm:F0} mm ({Masks.share s m * 100.0:F1}%% of the picture), learnt {m.Learnt}"
                | Some m -> Log.info $"mask: {s.Name} has nothing to leave out (learnt {m.Learnt})"
                | None -> Log.info $"mask: {s.Name} has none yet: a tap calibration makes one"

        describeMasks startConfig masks

        /// the finished calibration goes into lidar.json; the reload below picks it up
        let saveCalibration () : Result<string, string> =
            match calibration.Session with
            | Some({ Phase = Calibration.Finished solution } as session) ->
                match Config.saveSession configPath (lock gate (fun () -> current)).Calibration session with
                | Ok saved ->
                    calibration.Cancel()
                    lock gate (fun () -> masks <- saved.Masks)
                    // the pose the calibration was made in is the pose to watch from now on
                    reference.RequestCapture "a calibration was saved"
                    Log.info $"calibration of {session.Surface} saved: rms {solution.RmsMm:F1} mm, max {solution.MaxMm:F1} mm, picture {solution.WidthMm:F0} x {solution.HeightMm:F0} mm, rotation {solution.RotationDeg:F1} deg (previous file: {saved.Backup})"

                    match saved.MaskError with
                    | Some message -> Log.error $"mask: not written, it holds until the service stops: {message}"
                    | None -> Log.info $"mask: {session.Surface} now leaves out {session.Mask.Count} cells (what returned by itself in the hands-off phase)"

                    Ok saved.Backup
                | Error message ->
                    Log.error $"calibration not saved: {message}"
                    Error message
            | _ -> Error "there is no finished calibration to save"

        let view =
            if startConfig.ViewPort > 0 then
                let v = new LiveView(startConfig.ViewPort, (fun () -> lock gate (fun () -> current)), (fun () -> source.Status), calibration, saveCalibration, reference, trial)

                try
                    v.Start()
                    Some v
                with ex ->
                    Log.warn $"live view off: port {startConfig.ViewPort}: {ex.Message}"
                    None
            else
                None

        /// `interval` = the revolution time in seconds (the stream reads its line that far behind)
        let send (config: Config) (interval: float) (events: PointerEvent list) =
            // a surface being calibrated or under a reach trial stays quiet: its taps are for the targets, not for the Explorer
            let muted = [ calibration.ActiveSurface; trial.ActiveSurface ] |> List.choose id
            let heard = events |> List.filter (fun e -> not (List.contains e.Surface muted))

            for e in heard do
                if e.Phase = Down then downs <- downs + 1L

                if oscLog && e.Phase <> Move then
                    Log.info $"pointer {e.Phase} #{e.Id} {e.Surface} u {e.U:F3} v {e.V:F3} (x {e.X:F0} y {e.Y:F0} mm)"

            stream.Measure(config.Stream, config.Tracker, config.Surfaces, interval, heard)

        let onScan (scan: Scan) =
            let now = clock.Elapsed.TotalSeconds
            let config, monitor, speaker, kept = lock gate (fun () -> current, alignment, announcer, masks)

            // during a calibration the surface also accepts touches a little outside its roi:
            // the roi is one of the things being found
            let surfaces =
                match calibration.ActiveSurface with
                | Some name ->
                    let m = config.Calibration.MarginMm

                    config.Surfaces
                    |> List.map (fun s ->
                        if s.Name = name then
                            // the widened box, not the old picture: the old calibration is what is being replaced
                            { s with
                                Roi = { XMin = s.Roi.XMin - m; XMax = s.Roi.XMax + m; YMin = s.Roi.YMin - m; YMax = s.Roi.YMax + m }
                                Calibration = None }
                        else
                            s)
                | None -> config.Surfaces

            // without what is known to return by itself (the mask kept from the last calibration);
            // the surface under calibration is measuring a fresh one and sees everything
            let foreground, masked = Masks.split kept surfaces calibration.ActiveSurface (Blobs.foreground config.Mount surfaces config.Tracker scan)
            // during a calibration: without what returns by itself (the session's mask)
            let stepDeg = if scan.Nodes.Length > 0 then 360.0 / float scan.Nodes.Length else 0.0
            let detection = Blobs.detect config.Tracker stepDeg (calibration.Filter(config.Calibration, foreground))
            let blobs, large = detection.Blobs, detection.Large

            // is the plane free? one verdict per window; speak on the first and on a change
            match monitor.Add(now, foreground) with
            | Some reports ->
                lock gate (fun () -> lastAlignment <- reports)
                view |> Option.iter (fun v -> v.PublishAlignment reports)

                for r in reports do
                    let speak, alarm = speaker.Note(now, r)

                    if speak then
                        if r.State = Clear then Log.info $"alignment: {Alignment.describe r}" else Log.warn $"alignment: {Alignment.describe r}"

                    if alarm then
                        Log.warn $"alignment: {r.Surface} has been blocked for {config.Alignment.AlarmAfterSeconds:F0} s: alarm lidar_blocked"

                        telemetry.Alarm(
                            "lidar_blocked",
                            [ "instance", box config.Instance
                              "surface", box r.Surface
                              "what", box (AlignmentState.name r.State)
                              "returns", box (Math.Round r.StaticPerTurn) ]
                        )
            | None -> ()

            // has the sensor moved? the static world outside the surfaces against the reference
            match reference.Add(now, scan, config.Mount, config.Surfaces) with
            | Some(report, captured) ->
                lock gate (fun () -> lastReference <- Some report)
                view |> Option.iter (fun v -> v.PublishReference report)

                match captured with
                | Some reason -> Log.info $"reference captured ({reason}): {report.Points} static points in {Path.GetFileName reference.Path}"
                | None -> ()

                let speak, alarm = referenceAnnouncer.Note(now, "sensor", report.State)

                if speak && captured.IsNone then
                    if report.State = Moved || report.State = Unrecognised then Log.warn $"reference: {Reference.describe report}" else Log.info $"reference: {Reference.describe report}"

                if alarm then
                    Log.warn "reference: the sensor is still out of place: alarm lidar_moved"

                    telemetry.Alarm(
                        "lidar_moved",
                        [ "instance", box config.Instance
                          "what", box (ReferenceState.name report.State)
                          "touch_mm", box (Math.Round report.TouchErrorMm)
                          "rot_deg", box (Math.Round(report.RotationDeg, 2))
                          "dx_mm", box (Math.Round report.DxMm)
                          "dy_mm", box (Math.Round report.DyMm) ]
                    )
            | None -> ()

            let events, tracks =
                lock gate (fun () ->
                    let next, events = Tracker.step config.Tracker surfaces now blobs tracker
                    tracker <- next
                    lastScan <- now
                    lastRate <- scan.RateHz
                    lastNodes <- scan.Nodes.Length
                    events, next.Tracks)

            calibration.OnScan(config.Calibration, now, foreground, tracks)
            trial.OnScan(surfaces, events)
            send config (if scan.RateHz > 1.0 then 1.0 / scan.RateHz else 0.1) events

            view
            |> Option.iter (fun v ->
                v.Publish
                    { Seq = scan.Seq
                      RateHz = scan.RateHz
                      Nodes = scan.Nodes.Length
                      Points = viewPoints config.Mount scan
                      Foreground = foreground
                      Blobs = blobs
                      Large = large
                      Rejected = detection.Rejected
                      Shadowed = detection.Shadowed
                      Masked = masked
                      Tracks = tracks })

            // the scan channel: only when the config asks for it (scan.osc), read on every reload
            match config.ScanOsc with
            | Some(host, port) -> osc.Scan(host, port, scan.Seq, scan.RateHz, planePoints config.Mount scan)
            | None -> ()

        /// lidar.json changed on disk (an edit, a saved calibration): take it over without a restart.
        /// A file that does not load is refused and the running values stay.
        let reload () =
            match Config.load configPath Log.info with
            | Error errors ->
                for e in errors do
                    Log.error $"config reload refused, the running values stay: {e}"
            | Ok loaded ->
                let next, needRestart = pinned (lock gate (fun () -> current)) (overrides loaded)

                lock gate (fun () ->
                    current <- next
                    alignment <- AlignmentMonitor(next.Alignment, next.Surfaces)
                    announcer <- AlignmentAnnouncer(next.Alignment)
                    lastAlignment <- [])

                reference.UpdateSettings next.Reference

                view |> Option.iter (fun v -> v.PublishAlignment [])
                let surfaces = next.Surfaces |> List.map (fun s -> (if s.Calibration.IsSome then s.Name + " (calibrated)" else s.Name)) |> String.concat ", "
                Log.info $"config reloaded: {surfaces}"
                describeMasks next (lock gate (fun () -> masks))

                if not needRestart.IsEmpty then
                    let names = String.concat ", " needRestart
                    Log.warn $"changed but only read at a start, so not applied yet: {names}"

        let stop = new ManualResetEventSlim(false)

        Console.CancelKeyPress.Add(fun e ->
            e.Cancel <- true
            stop.Set())

        AppDomain.CurrentDomain.ProcessExit.Add(fun _ -> stop.Set())

        view
        |> Option.iter (fun v ->
            v.OnQuit <-
                fun () ->
                    Log.info "stop asked on the live view (POST /quit)"
                    stop.Set())
        let sourceName = match replay with Some f -> Path.GetFileName f | None -> startConfig.Port
        Log.info $"CollectionKit.Lidar: {startConfig.Surfaces.Length} surface(s), source {sourceName}"
        source.Start onScan
        let started = DateTime.UtcNow
        let mutable lastHeartbeat = DateTime.MinValue
        let mutable deadSince: DateTime option = None
        let mutable deadReported = false
        let mutable finished = false
        let mutable configStamp = (try File.GetLastWriteTimeUtc configPath with _ -> DateTime.MinValue)
        let runFor = arg args "--seconds" |> Option.map float

        while not finished && not (stop.Wait 500) do
            let status = source.Status
            let now = clock.Elapsed.TotalSeconds
            let config = lock gate (fun () -> current)

            // the scans stopped coming: whoever was pressing is let go, once
            let orphaned =
                lock gate (fun () ->
                    if now - lastScan > 0.5 && not tracker.Tracks.IsEmpty then
                        let next, ups = Tracker.releaseAll tracker
                        tracker <- next
                        ups
                    else
                        [])

            send config 0.1 orphaned

            let stamp = (try File.GetLastWriteTimeUtc configPath with _ -> configStamp)

            if stamp <> configStamp then
                configStamp <- stamp
                Thread.Sleep 150 // let the writer finish
                reload ()

            // a sensor that is not streaming for a minute is an alarm, once per episode
            if status.State = Streaming then
                deadSince <- None
                deadReported <- false
            elif status.State <> Stopped then
                match deadSince with
                | None -> deadSince <- Some DateTime.UtcNow
                | Some since when not deadReported && (DateTime.UtcNow - since).TotalSeconds > 60.0 ->
                    telemetry.Alarm("sensor_dead", [ "instance", box config.Instance; "what", box $"lidar {SourceState.name status.State}" ])
                    deadReported <- true
                | _ -> ()

            if (DateTime.UtcNow - lastHeartbeat).TotalSeconds >= 60.0 then
                lastHeartbeat <- DateTime.UtcNow
                let proc = Process.GetCurrentProcess()
                let reports, pointers, rate, nodes = lock gate (fun () -> lastAlignment, Tracker.active tracker, lastRate, lastNodes)
                let moved = lock gate (fun () -> lastReference)

                telemetry.Heartbeat
                    [ "status", box (SourceState.name status.State)
                      "scan_hz", box (Math.Round(rate, 1))
                      "points", box nodes
                      "crc_err", box status.ChecksumErrors
                      "reconnects", box status.Reconnects
                      "pointers", box pointers
                      "touches", box downs
                      "align",
                      box (
                          if reports.IsEmpty then "unknown"
                          elif reports |> List.exists (fun r -> r.State = TouchesSurface) then "surface"
                          elif reports |> List.exists (fun r -> r.State = Objects) then "objects"
                          else "clear"
                      )
                      "roi_static", box (Math.Round(reports |> List.sumBy (fun r -> r.StaticPerTurn)))
                      "ref", box (match moved with Some r -> ReferenceState.name r.State | None -> "unknown")
                      "ref_mm", box (match moved with Some r -> Math.Round r.TouchErrorMm | None -> 0.0)
                      "uptime_s", box (int (DateTime.UtcNow - started).TotalSeconds)
                      "mem_mb", box (Math.Round(float proc.WorkingSet64 / 1048576.0))
                      "handles", box proc.HandleCount ]

            if replay.IsSome && status.State = Stopped then
                finished <- true

            match runFor with
            | Some seconds when now >= seconds -> finished <- true
            | _ -> ()

        Log.info "stopping"
        source.Dispose()
        let ups = lock gate (fun () -> snd (Tracker.releaseAll tracker))
        send (lock gate (fun () -> current)) 0.1 ups
        view |> Option.iter (fun v -> (v :> IDisposable).Dispose())
        recorder |> Option.iter (fun r -> (r :> IDisposable).Dispose())
        Log.info $"stopped after {source.Status.Scans} scans, {downs} touches, {stream.Moves} moves between the revolutions, {source.Status.ChecksumErrors} checksum errors, {source.Status.Reconnects} reconnects"
        0

    [<EntryPoint>]
    let main args =
        if QuickEdit.disable () then
            Log.info "console: quick edit off (a click in this window no longer freezes the service)"

        if flag args "--help" || flag args "-h" then
            usage ()
            0
        elif flag args "--probe" then
            let baud = arg args "--baud" |> Option.map int |> Option.defaultValue 1_000_000

            match arg args "--port" with
            | Some port when not (port.Equals("auto", StringComparison.OrdinalIgnoreCase)) -> probe port baud
            | _ ->
                // every port gets its turn, so the answer also says what is NOT a lidar
                let ports = Ports.present ()
                printfn "%d serial port(s): %s" ports.Length (Ports.names ports)

                for p in ports do
                    if (p.Vid, p.Pid) = Ports.ch340 then
                        printfn "  %s: CH340 adapter (a radar), not tried" (Ports.describe p)

                let found =
                    Ports.rank ports
                    |> List.tryPick (fun p ->
                        match Discovery.probe p.Name baud 3000 with
                        | Ok info ->
                            printfn "  %s: %s serial %s" (Ports.describe p) info.ModelName info.Serial
                            Some p
                        | Error reason ->
                            printfn "  %s: %s" (Ports.describe p) (if reason = "silent" then "no lidar (opens, nothing answers)" elif reason = "in use" then "in use by another program" else reason)
                            None)

                match found with
                | Some p -> probe p.Name baud
                | None ->
                    eprintfn "no lidar found at %d baud" baud
                    2
        else
            let chosen =
                match arg args "--config", arg args "--profile" with
                | Some path, _ -> Ok path
                | None, Some profileDir ->
                    match Install.resolve profileDir (arg args "--install") with
                    | Ok choice ->
                        Log.info $"installation {choice.Name} ({choice.Why}): {choice.Path}"
                        choice.Warning |> Option.iter Log.warn
                        Ok choice.Path
                    | Error message -> Error message
                | None, None -> Error ""

            match chosen with
            | Error "" ->
                usage ()
                2
            | Error message ->
                Log.error message
                2
            | Ok configPath ->
                match Config.load configPath Log.info with
                | Error errors ->
                    for e in errors do
                        Log.error $"config {configPath}: {e}"

                    2
                | Ok config -> run args configPath config
