namespace CollectionKit.Lidar

open System
open System.IO
open System.Text.Json
open System.Text.Json.Nodes

/// lidar.json. Two rules from the TU Delft wall: the file carries a schema version that must
/// match the code, and nothing falls back silently — every default that is used gets a log line,
/// every unknown key a warning, every wrong type an error that stops the service.
type Config =
    { /// "COM7"
      Port: string
      /// 1 000 000 for the S series; the C1 talks at 460 800
      Baud: int
      /// a scan mode by name ("UltraDense", "DenseBoost") or "typical" for the device's own choice
      ScanMode: string
      /// 600 = 10 Hz … 1200 = 20 Hz; 0 leaves the device at its default
      Rpm: int
      Mount: Mount
      Surfaces: Surface list
      Tracker: TrackerSettings
      Alignment: AlignmentSettings
      Calibration: CalibrationSettings
      Reference: ReferenceSettings
      Stream: StreamSettings
      /// the points of every revolution over UDP (/scan/points), for a consumer that wants the plane
      /// itself; None = off (the default, and what every profile has)
      ScanOsc: (string * int) option
      /// live view on http://localhost:<port>/ ; 0 = off
      ViewPort: int
      /// monitoring contract JSONL directory; "" = off
      TelemetryDir: string
      Instance: string }

/// One lidar config per INSTALLATION of a profile, like the env.<name>.json files of the TU Delft
/// wall: profiles/<profile>/lidar.<installation>.json is tracked (42 = the desk set-up, etalage = the
/// shop window), with its mask and reference beside it (lidar.<installation>.mask.json, ...). Which
/// installation THIS machine is, says one line in active.install, which is not tracked.
module Install =
    /// sidecar files that look like an installation but are none
    let private reserved = set [ "mask"; "reference" ]

    /// "lidar.42.json" -> Some "42"; a sidecar, a backup or anything else -> None
    let nameOf (file: string) : string option =
        let name = Path.GetFileName file

        if name.StartsWith("lidar.", StringComparison.OrdinalIgnoreCase) && name.EndsWith(".json", StringComparison.OrdinalIgnoreCase) && name.Length > 11 then
            let middle = name.Substring(6, name.Length - 11)
            if middle.Length > 0 && middle |> Seq.forall (fun c -> Char.IsLetterOrDigit c || c = '-' || c = '_') && not (reserved.Contains(middle.ToLowerInvariant())) then Some middle else None
        else
            None

    let available (profileDir: string) : string list =
        if Directory.Exists profileDir then
            Directory.GetFiles(profileDir, "lidar.*.json") |> Array.choose nameOf |> Array.sort |> List.ofArray
        else
            []

    let configPath (profileDir: string) (name: string) = Path.Combine(profileDir, $"lidar.{name}.json")
    let markerPath (profileDir: string) = Path.Combine(profileDir, "active.install")

    type Choice =
        { Name: string
          Path: string
          /// how the installation was chosen, for the log
          Why: string
          Warning: string option }

    /// `asked` = the installation named on the command line, if any
    let resolve (profileDir: string) (asked: string option) : Result<Choice, string> =
        let names = available profileDir
        let listed = if names.IsEmpty then "none" else String.concat ", " names
        let pick (name: string) (why: string) (warning: string option) = Ok { Name = name; Path = configPath profileDir name; Why = why; Warning = warning }
        let has (name: string) = names |> List.exists (fun n -> String.Equals(n, name, StringComparison.OrdinalIgnoreCase))
        let exact (name: string) = names |> List.find (fun n -> String.Equals(n, name, StringComparison.OrdinalIgnoreCase))
        let marker = markerPath profileDir

        let marked =
            try
                if File.Exists marker then File.ReadAllLines marker |> Array.map (fun l -> l.Trim()) |> Array.tryFind (fun l -> l <> "" && not (l.StartsWith "#")) else None
            with _ ->
                None

        match asked, marked with
        | Some name, _ when has name -> pick (exact name) "named on the command line" None
        | Some name, _ -> Error $"there is no lidar.{name}.json in {profileDir} (installations here: {listed})"
        | None, Some name when has name -> pick (exact name) "active.install says so" None
        | None, Some name -> Error $"{marker} says \"{name}\" but there is no lidar.{name}.json (installations here: {listed})"
        | None, None ->
            match names with
            | [] -> Error $"no lidar.<installation>.json in {profileDir}"
            | [ only ] -> pick only "the only installation of this profile" None
            | _ when has "etalage" ->
                // the TU Delft wall took prod on a machine it did not know: safer than a desk set-up on a strange host
                pick (exact "etalage") "no active.install on this machine" (Some $"this machine does not say which installation it is: taking etalage, the production one. Write the name ({listed}) in {marker}")
            | _ -> Error $"this machine does not say which installation it is: write one of {listed} in {marker}"

module Config =
    [<Literal>]
    let Schema = 1

    type private Reader(log: string -> unit) =
        let errors = ResizeArray<string>()
        member _.Errors = List.ofSeq errors
        member _.Error(message: string) = errors.Add message

        member this.Number(el: JsonElement, path: string, key: string, fallback: float) =
            match el.TryGetProperty key with
            | true, v when v.ValueKind = JsonValueKind.Number -> v.GetDouble()
            | true, _ ->
                this.Error $"{path}.{key}: expected a number"
                fallback
            | _ ->
                log $"config: {path}.{key} absent, default {fallback}"
                fallback

        member this.Text(el: JsonElement, path: string, key: string, fallback: string) =
            match el.TryGetProperty key with
            | true, v when v.ValueKind = JsonValueKind.String -> v.GetString()
            | true, _ ->
                this.Error $"{path}.{key}: expected a string"
                fallback
            | _ ->
                log $"config: {path}.{key} absent, default \"{fallback}\""
                fallback

        member this.Bool(el: JsonElement, path: string, key: string, fallback: bool) =
            match el.TryGetProperty key with
            | true, v when v.ValueKind = JsonValueKind.True -> true
            | true, v when v.ValueKind = JsonValueKind.False -> false
            | true, _ ->
                this.Error $"{path}.{key}: expected true or false"
                fallback
            | _ ->
                log $"config: {path}.{key} absent, default {fallback}"
                fallback

        member this.Required(el: JsonElement, path: string, key: string) : float =
            match el.TryGetProperty key with
            | true, v when v.ValueKind = JsonValueKind.Number -> v.GetDouble()
            | _ ->
                this.Error $"{path}.{key}: required number is missing"
                0.0

        member _.Unknown(el: JsonElement, path: string, known: string list) =
            if el.ValueKind = JsonValueKind.Object then
                for p in el.EnumerateObject() do
                    if not (List.contains p.Name known) && not (p.Name.StartsWith "_") then
                        log $"config: WARNING unknown key {path}.{p.Name} is ignored"

    let private section (root: JsonElement) (key: string) =
        match root.TryGetProperty key with
        | true, v when v.ValueKind = JsonValueKind.Object -> Some v
        | _ -> None

    /// "127.0.0.1:7401" → host, port
    let parseTarget (s: string) : (string * int) option =
        match s.Split ':' with
        | [| host; port |] ->
            match Int32.TryParse port with
            | true, p when p > 0 && p < 65536 && host <> "" -> Some(host, p)
            | _ -> None
        | _ -> None

    let parse (json: string) (log: string -> unit) : Result<Config, string list> =
        let r = Reader log

        try
            use doc = JsonDocument.Parse(json, JsonDocumentOptions(CommentHandling = JsonCommentHandling.Skip, AllowTrailingCommas = true))
            let root = doc.RootElement

            match root.TryGetProperty "schema" with
            | true, v when v.ValueKind = JsonValueKind.Number && v.GetInt32() = Schema -> ()
            | true, v -> r.Error $"schema {v} does not match the service (schema {Schema}): update lidar.json, see lidar.example.json"
            | _ -> r.Error $"schema is missing (expected {Schema})"

            r.Unknown(root, "", [ "schema"; "port"; "baud"; "scanMode"; "rpm"; "mount"; "surfaces"; "tracker"; "alignment"; "calibration"; "reference"; "stream"; "scan"; "view"; "telemetry"; "instance" ])

            let mount =
                match section root "mount" with
                | Some m ->
                    r.Unknown(m, "mount", [ "zeroAngleDeg"; "clockwise" ])

                    { ZeroAngleDeg = r.Number(m, "mount", "zeroAngleDeg", 0.0)
                      Clockwise = r.Bool(m, "mount", "clockwise", true) }
                | None ->
                    r.Error "mount: required section is missing (zeroAngleDeg, clockwise)"
                    { ZeroAngleDeg = 0.0; Clockwise = true }

            let surfaces =
                match root.TryGetProperty "surfaces" with
                | true, arr when arr.ValueKind = JsonValueKind.Array && arr.GetArrayLength() > 0 ->
                    [ for i, s in arr.EnumerateArray() |> Seq.indexed do
                          let path = $"surfaces[{i}]"
                          r.Unknown(s, path, [ "name"; "roi"; "calibration"; "pictureMm"; "osc" ])

                          let roi =
                              match section s "roi" with
                              | Some e ->
                                  r.Unknown(e, path + ".roi", [ "xMin"; "xMax"; "yMin"; "yMax" ])

                                  { XMin = r.Required(e, path + ".roi", "xMin")
                                    XMax = r.Required(e, path + ".roi", "xMax")
                                    YMin = r.Required(e, path + ".roi", "yMin")
                                    YMax = r.Required(e, path + ".roi", "yMax") }
                              | None ->
                                  r.Error $"{path}.roi: required section is missing"
                                  { XMin = 0.0; XMax = 1.0; YMin = 0.0; YMax = 1.0 }

                          if roi.XMax <= roi.XMin || roi.YMax <= roi.YMin then
                              r.Error $"{path}.roi: xMax must exceed xMin and yMax must exceed yMin"

                          let calibration =
                              match s.TryGetProperty "calibration" with
                              | true, c when c.ValueKind = JsonValueKind.Array && c.GetArrayLength() = 6 -> Some [| for v in c.EnumerateArray() -> v.GetDouble() |]
                              | true, c when c.ValueKind = JsonValueKind.Null -> None
                              | true, _ ->
                                  r.Error $"{path}.calibration: expected six numbers [a,b,c,d,e,f] or null"
                                  None
                              | _ ->
                                  log $"config: {path}.calibration absent, positions map straight from the roi"
                                  None

                          let picture =
                              match s.TryGetProperty "pictureMm" with
                              | true, p when p.ValueKind = JsonValueKind.Array && p.GetArrayLength() = 2 ->
                                  let w, h = p[0].GetDouble(), p[1].GetDouble()

                                  if w > 0.0 && h > 0.0 then
                                      Some(w, h)
                                  else
                                      r.Error $"{path}.pictureMm: width and height must be positive"
                                      None
                              | true, p when p.ValueKind = JsonValueKind.Null -> None
                              | true, _ ->
                                  r.Error $"{path}.pictureMm: expected [width, height] in millimetres, or null"
                                  None
                              | _ ->
                                  log $"config: {path}.pictureMm absent, a calibration cannot say how far its measured size is off"
                                  None

                          // "osc": "host:port" (one consumer: the form every profile has) or
                          // ["host:port", ...] (several consumers of the same contacts, each gets every event)
                          let targets =
                              let one (text: string) =
                                  match parseTarget text with
                                  | Some t -> Some t
                                  | None ->
                                      r.Error $"{path}.osc: expected \"host:port\", not \"{text}\""
                                      None

                              match s.TryGetProperty "osc" with
                              | true, a when a.ValueKind = JsonValueKind.Array ->
                                  if a.GetArrayLength() = 0 then
                                      r.Error $"{path}.osc: at least one \"host:port\" target"

                                  [ for v in a.EnumerateArray() do
                                        if v.ValueKind = JsonValueKind.String then
                                            match one (v.GetString()) with
                                            | Some t -> t
                                            | None -> ()
                                        else
                                            r.Error $"{path}.osc: every target is a \"host:port\" string" ]
                              | _ ->
                                  match one (r.Text(s, path, "osc", "127.0.0.1:7401")) with
                                  | Some t -> [ t ]
                                  | None -> [ "127.0.0.1", 7401 ]

                          { Name = r.Text(s, path, "name", $"surface{i}")
                            Roi = roi
                            Calibration = calibration
                            PictureMm = picture
                            OscTargets = targets } ]
                | _ ->
                    r.Error "surfaces: at least one surface (name, roi, osc) is required"
                    []

            let tracker =
                let d = TrackerSettings.defaults

                match section root "tracker" with
                | None ->
                    log "config: tracker absent, all tracker defaults apply"
                    d
                | Some t ->
                    r.Unknown(
                        t,
                        "tracker",
                        [ "clusterGapMm"; "minPoints"; "minWidthMm"; "maxWidthMm"; "minQuality"; "minRangeMm"; "nearBandMm"; "shadowWidthMm"
                          "confirmScans"; "confirmPointsFast"; "releaseScans"; "maxJumpMm"; "smoothing"; "moveDeadbandMm"; "stuckSeconds" ]
                    )

                    { ClusterGapMm = r.Number(t, "tracker", "clusterGapMm", d.ClusterGapMm)
                      MinPoints = int (r.Number(t, "tracker", "minPoints", float d.MinPoints))
                      MinWidthMm = r.Number(t, "tracker", "minWidthMm", d.MinWidthMm)
                      MaxWidthMm = r.Number(t, "tracker", "maxWidthMm", d.MaxWidthMm)
                      MinQuality = int (r.Number(t, "tracker", "minQuality", float d.MinQuality))
                      MinRangeMm = r.Number(t, "tracker", "minRangeMm", d.MinRangeMm)
                      NearBandMm = r.Number(t, "tracker", "nearBandMm", d.NearBandMm)
                      ShadowWidthMm = r.Number(t, "tracker", "shadowWidthMm", d.ShadowWidthMm)
                      ConfirmScans = int (r.Number(t, "tracker", "confirmScans", float d.ConfirmScans))
                      ConfirmPointsFast = int (r.Number(t, "tracker", "confirmPointsFast", float d.ConfirmPointsFast))
                      ReleaseScans = int (r.Number(t, "tracker", "releaseScans", float d.ReleaseScans))
                      MaxJumpMm = r.Number(t, "tracker", "maxJumpMm", d.MaxJumpMm)
                      Smoothing = r.Number(t, "tracker", "smoothing", d.Smoothing)
                      MoveDeadbandMm = r.Number(t, "tracker", "moveDeadbandMm", d.MoveDeadbandMm)
                      StuckSeconds = r.Number(t, "tracker", "stuckSeconds", d.StuckSeconds) }

            if tracker.Smoothing <= 0.0 || tracker.Smoothing > 1.0 then
                r.Error "tracker.smoothing: must be above 0 and at most 1"

            let alignment =
                let d = AlignmentSettings.defaults

                match section root "alignment" with
                | None ->
                    log "config: alignment absent, all alignment defaults apply"
                    d
                | Some a ->
                    r.Unknown(a, "alignment", [ "cellMm"; "windowSeconds"; "staticShare"; "spreadSectors"; "clearBelow"; "alarmAfterSeconds" ])

                    { CellMm = r.Number(a, "alignment", "cellMm", d.CellMm)
                      WindowSeconds = r.Number(a, "alignment", "windowSeconds", d.WindowSeconds)
                      StaticShare = r.Number(a, "alignment", "staticShare", d.StaticShare)
                      SpreadSectors = int (r.Number(a, "alignment", "spreadSectors", float d.SpreadSectors))
                      ClearBelow = r.Number(a, "alignment", "clearBelow", d.ClearBelow)
                      AlarmAfterSeconds = r.Number(a, "alignment", "alarmAfterSeconds", d.AlarmAfterSeconds) }

            if alignment.CellMm < 5.0 || alignment.WindowSeconds < 1.0 then
                r.Error "alignment: cellMm must be at least 5 and windowSeconds at least 1"

            let calibration =
                let d = CalibrationSettings.defaults

                match section root "calibration" with
                | None ->
                    log "config: calibration absent, all calibration defaults apply"
                    d
                | Some c ->
                    r.Unknown(c, "calibration", [ "points"; "holdScans"; "settleScans"; "stableMm"; "steadyShare"; "marginMm"; "timeoutSeconds"; "maskSeconds"; "maskCellMm"; "maskShare"; "maxMaskedShare"; "armSeconds"; "minSeparationMm" ])

                    { Points = int (r.Number(c, "calibration", "points", float d.Points))
                      HoldScans = int (r.Number(c, "calibration", "holdScans", float d.HoldScans))
                      SettleScans = int (r.Number(c, "calibration", "settleScans", float d.SettleScans))
                      StableMm = r.Number(c, "calibration", "stableMm", d.StableMm)
                      SteadyShare = r.Number(c, "calibration", "steadyShare", d.SteadyShare)
                      MarginMm = r.Number(c, "calibration", "marginMm", d.MarginMm)
                      TimeoutSeconds = r.Number(c, "calibration", "timeoutSeconds", d.TimeoutSeconds)
                      MaskSeconds = r.Number(c, "calibration", "maskSeconds", d.MaskSeconds)
                      MaskCellMm = r.Number(c, "calibration", "maskCellMm", d.MaskCellMm)
                      MaskShare = r.Number(c, "calibration", "maskShare", d.MaskShare)
                      MaxMaskedShare = r.Number(c, "calibration", "maxMaskedShare", d.MaxMaskedShare)
                      ArmSeconds = r.Number(c, "calibration", "armSeconds", d.ArmSeconds)
                      MinSeparationMm = r.Number(c, "calibration", "minSeparationMm", d.MinSeparationMm) }

            if calibration.HoldScans < 3 || calibration.SettleScans < 0 || (calibration.Points <> 5 && calibration.Points <> 9) then
                r.Error "calibration: points must be 5 or 9, holdScans at least 3 and settleScans not negative"

            if calibration.MaskCellMm < 5.0 || calibration.MaskSeconds < 0.0 then
                r.Error "calibration: maskCellMm must be at least 5 and maskSeconds may not be negative (0 = no mask)"

            let reference =
                let d = ReferenceSettings.defaults

                match section root "reference" with
                | None ->
                    log "config: reference absent, all reference defaults apply"
                    d
                | Some e ->
                    r.Unknown(
                        e,
                        "reference",
                        [ "binDeg"; "windowSeconds"; "minRangeMm"; "maxRangeMm"; "maxSpreadMm"; "minShare"; "excludeMarginMm"; "toleranceMm"; "minMatch"; "alarmAfterSeconds" ]
                    )

                    { BinDeg = r.Number(e, "reference", "binDeg", d.BinDeg)
                      WindowSeconds = r.Number(e, "reference", "windowSeconds", d.WindowSeconds)
                      MinRangeMm = r.Number(e, "reference", "minRangeMm", d.MinRangeMm)
                      MaxRangeMm = r.Number(e, "reference", "maxRangeMm", d.MaxRangeMm)
                      MaxSpreadMm = r.Number(e, "reference", "maxSpreadMm", d.MaxSpreadMm)
                      MinShare = r.Number(e, "reference", "minShare", d.MinShare)
                      ExcludeMarginMm = r.Number(e, "reference", "excludeMarginMm", d.ExcludeMarginMm)
                      ToleranceMm = r.Number(e, "reference", "toleranceMm", d.ToleranceMm)
                      MinMatch = r.Number(e, "reference", "minMatch", d.MinMatch)
                      AlarmAfterSeconds = r.Number(e, "reference", "alarmAfterSeconds", d.AlarmAfterSeconds) }

            if reference.BinDeg < 0.1 || reference.BinDeg > 5.0 || reference.WindowSeconds < 1.0 then
                r.Error "reference: binDeg must lie between 0.1 and 5 and windowSeconds must be at least 1"

            let stream =
                let d = StreamSettings.defaults

                match section root "stream" with
                | None ->
                    log "config: stream absent, all stream defaults apply"
                    d
                | Some s ->
                    r.Unknown(s, "stream", [ "rateHz"; "delayScans"; "blendMs" ])

                    { RateHz = r.Number(s, "stream", "rateHz", d.RateHz)
                      DelayScans = r.Number(s, "stream", "delayScans", d.DelayScans)
                      BlendMs = r.Number(s, "stream", "blendMs", d.BlendMs) }

            if stream.RateHz <> 0.0 && (stream.RateHz < 20.0 || stream.RateHz > 240.0) then
                r.Error "stream.rateHz: 20 to 240 moves per second, or 0 for one move per revolution"

            if stream.DelayScans < 0.0 || stream.DelayScans > 1.0 || stream.BlendMs < 0.0 || stream.BlendMs > 500.0 then
                r.Error "stream: delayScans must lie between 0 and 1, blendMs between 0 and 500"

            // "scan": { "osc": "host:port" } sends the points of every revolution (/scan/points); "" or
            // an absent section = off
            let scanOsc =
                match section root "scan" with
                | Some sc ->
                    r.Unknown(sc, "scan", [ "osc" ])

                    match r.Text(sc, "scan", "osc", "") with
                    | "" -> None
                    | text ->
                        match parseTarget text with
                        | Some t -> Some t
                        | None ->
                            r.Error "scan.osc: expected \"host:port\" or \"\" for off"
                            None
                | None -> None // an optional channel nobody asked for: off, without a remark

            let viewPort =
                match section root "view" with
                | Some v ->
                    r.Unknown(v, "view", [ "port" ])
                    int (r.Number(v, "view", "port", 7410.0))
                | None ->
                    log "config: view absent, the live view is off"
                    0

            let config =
                { Port = r.Text(root, "", "port", "auto")
                  Baud = int (r.Number(root, "", "baud", 1000000.0))
                  ScanMode = r.Text(root, "", "scanMode", "UltraDense")
                  Rpm = int (r.Number(root, "", "rpm", 0.0))
                  Mount = mount
                  Surfaces = surfaces
                  Tracker = tracker
                  Alignment = alignment
                  Calibration = calibration
                  Reference = reference
                  Stream = stream
                  ScanOsc = scanOsc
                  ViewPort = viewPort
                  TelemetryDir = r.Text(root, "", "telemetry", "")
                  Instance = r.Text(root, "", "instance", "lidar") }

            if config.Rpm <> 0 && (config.Rpm < 480 || config.Rpm > 1200) then
                r.Error "rpm: the S3 turns at 480 to 1200 rpm (8 to 20 Hz); 0 keeps the device default"

            match r.Errors with
            | [] -> Ok config
            | errors -> Error errors
        with :? JsonException as ex ->
            Error [ $"not valid JSON: {ex.Message}" ]

    /// Writes the outcome of a tap calibration into lidar.json: the surface's `calibration` and the
    /// `roi` that follows from it, with a note of when and how well. The file keeps its other keys
    /// (the formatting is normalised); the previous version is kept next to it. Ok = the backup path.
    let saveCalibration (path: string) (surface: string) (solution: CalibrationSolution) : Result<string, string> =
        try
            let text = File.ReadAllText path
            let root = JsonNode.Parse(text, Nullable(), JsonDocumentOptions(CommentHandling = JsonCommentHandling.Skip, AllowTrailingCommas = true))

            let target =
                match root["surfaces"] with
                | :? JsonArray as surfaces ->
                    surfaces
                    |> Seq.tryFind (fun s ->
                        match s with
                        | :? JsonObject as o ->
                            match o["name"] with
                            | null -> false
                            | name -> name.GetValue<string>() = surface
                        | _ -> false)
                | _ -> None

            match target with
            | Some(:? JsonObject as o) ->
                let stamp = DateTime.Now.ToString "yyyyMMdd-HHmmss"
                let backup = $"{path}.bak-{stamp}"
                File.Copy(path, backup, true)
                o["calibration"] <- JsonArray(solution.Coefficients |> Array.map (fun c -> JsonValue.Create(Math.Round(c, 12)) :> JsonNode))
                let roi = JsonObject()
                roi["xMin"] <- JsonValue.Create solution.Roi.XMin
                roi["xMax"] <- JsonValue.Create solution.Roi.XMax
                roi["yMin"] <- JsonValue.Create solution.Roi.YMin
                roi["yMax"] <- JsonValue.Create solution.Roi.YMax
                o["roi"] <- roi
                let now = DateTime.Now.ToString "yyyy-MM-dd HH:mm"

                // invariant numbers whatever the machine's culture: this file is read by people and tools
                let note =
                    String.Format(
                        Globalization.CultureInfo.InvariantCulture,
                        "{0}: {1} taps, rms {2:F1} mm, max {3:F1} mm, picture {4:F0} x {5:F0} mm, rotation {6:F1} deg",
                        now,
                        solution.Points.Length,
                        solution.RmsMm,
                        solution.MaxMm,
                        solution.WidthMm,
                        solution.HeightMm,
                        solution.RotationDeg
                    )

                o["_calibrated"] <- JsonValue.Create note
                // the taps themselves: whoever wonders later why the size is a little off can look
                let taps = JsonArray()

                for p in solution.Points do
                    let tap = JsonObject()
                    tap["u"] <- JsonValue.Create p.Sample.U
                    tap["v"] <- JsonValue.Create p.Sample.V
                    tap["x"] <- JsonValue.Create(Math.Round(p.Sample.X, 1))
                    tap["y"] <- JsonValue.Create(Math.Round(p.Sample.Y, 1))
                    tap["errorMm"] <- JsonValue.Create(Math.Round(p.ErrorMm, 1))
                    tap["noiseMm"] <- JsonValue.Create(Math.Round(p.Sample.SpreadMm, 1))
                    tap["scans"] <- JsonValue.Create p.Sample.Scans
                    taps.Add tap

                o["_taps"] <- taps

                let options = JsonSerializerOptions(WriteIndented = true, Encoder = Text.Encodings.Web.JavaScriptEncoder.UnsafeRelaxedJsonEscaping)
                File.WriteAllText(path, root.ToJsonString options + "\n")
                Ok backup
            | _ -> Error $"surface \"{surface}\" is not in {path}"
        with ex ->
            Error $"could not write {path}: {ex.Message}"

    /// What a saved session left on disk
    type SavedSession =
        { /// name of the copy of the previous lidar.json
          Backup: string
          /// every surface's mask as it is now
          Masks: Map<string, SurfaceMask>
          /// the calibration is saved but the mask file could not be written
          MaskError: string option }

    /// A finished session goes to disk as a whole: the calibration into lidar.json, and what the
    /// session found to return by itself in its hands-off phase into the mask file beside it. The
    /// new mask replaces the surface's old one, also when it is empty.
    let saveSession (configPath: string) (settings: CalibrationSettings) (session: Calibration.Session) : Result<SavedSession, string> =
        match session.Phase with
        | Calibration.Finished solution ->
            match saveCalibration configPath session.Surface solution with
            | Error message -> Error message
            | Ok backup ->
                let path = MaskStore.pathFor configPath
                let kept = match MaskStore.load path with Ok masks -> masks | Error _ -> Map.empty

                let mask =
                    { CellMm = settings.MaskCellMm
                      Cells = session.Mask
                      Learnt = DateTime.Now.ToString("yyyy-MM-dd HH:mm", Globalization.CultureInfo.InvariantCulture) }

                let masks = kept.Add(session.Surface, mask)

                { Backup = Path.GetFileName backup
                  Masks = masks
                  MaskError = (match MaskStore.save path masks with Ok() -> None | Error message -> Some message) }
                |> Ok
        | _ -> Error "there is no finished calibration to save"

    /// A relative telemetry directory counts from the config file, like the reference file next to
    /// it and the uploader's dirs: where the service was started from must not decide where its
    /// heartbeats land.
    let load (path: string) (log: string -> unit) : Result<Config, string list> =
        if not (File.Exists path) then
            Error [ $"{path} does not exist (copy lidar.example.json)" ]
        else
            parse (File.ReadAllText path) log
            |> Result.map (fun config ->
                if String.IsNullOrWhiteSpace config.TelemetryDir || Path.IsPathRooted config.TelemetryDir then
                    config
                else
                    let folder = Path.GetDirectoryName(Path.GetFullPath path)
                    { config with TelemetryDir = Path.GetFullPath(Path.Combine(folder, config.TelemetryDir)) })
