module CollectionKit.Lidar.Tests.CalibrationHttpTests

open System
open System.IO
open System.Net
open System.Net.Http
open System.Net.Sockets
open System.Text.Json
open Xunit
open CollectionKit.Lidar

let private freePort () =
    let listener = new TcpListener(IPAddress.Loopback, 0)
    listener.Start()
    let port = (listener.LocalEndpoint :?> IPEndPoint).Port
    listener.Stop()
    port

/// The whole procedure over the real endpoints, with a finger that touches exactly where each
/// target is on a screen hanging 1350 mm under the sensor, turned by one degree.
[<Fact>]
let ``switching quick edit off never throws, with or without a console`` () =
    // under the test runner there is no console of our own: false, and no exception
    let r = QuickEdit.disable ()
    Assert.True(r || not r)

[<Fact>]
let ``start, tap the targets, read the result and save it, all over http`` () =
    let dir = Path.Combine(Path.GetTempPath(), "collectionkit-lidar-tests", Guid.NewGuid().ToString "N")
    Directory.CreateDirectory dir |> ignore
    let path = Path.Combine(dir, "lidar.json")
    File.Copy(Path.Combine(AppContext.BaseDirectory, "lidar.example.json"), path)
    let config = (Config.load path ignore) |> Result.defaultWith (fun e -> failwithf "%A" e)
    let controller = CalibrationController()

    let save () =
        match controller.Session with
        | Some session ->
            let result = Config.saveSession path config.Calibration session
            if Result.isOk result then controller.Cancel()
            result |> Result.map (fun saved -> saved.Backup)
        | None -> Error "there is no finished calibration to save"

    let port = freePort ()
    let reference = ReferenceMonitor(config.Reference, Path.Combine(dir, "lidar.reference.json"))
    let trial = TrialController(Path.Combine(dir, "trials"), (fun () -> 0.0))
    use view = new LiveView(port, (fun () -> config), (fun () -> SourceStatus()), controller, save, reference, trial)
    let mutable quitAsked = false
    view.OnQuit <- (fun () -> quitAsked <- true)
    view.Start()
    use http = new HttpClient(BaseAddress = Uri $"http://localhost:{port}/")
    let get (p: string) = JsonDocument.Parse(http.GetStringAsync(p).Result).RootElement
    let post (p: string) = JsonDocument.Parse(http.PostAsync(p, new StringContent "").Result.Content.ReadAsStringAsync().Result).RootElement

    Assert.Contains("Tik-kalibratie", http.GetStringAsync("calibrate").Result)
    // the live state carries the reference verdict, and the capture button has its endpoint
    Assert.Equal("measuring", (get "state.json").GetProperty("reference").GetProperty("state").GetString())
    Assert.True((post "reference/capture").GetProperty("ok").GetBoolean())
    Assert.True((get "state.json").GetProperty("reference").GetProperty("pending").GetBoolean())
    // the demo script stops the service through this, so that the motor comes to rest
    Assert.True((post "quit").GetProperty("ok").GetBoolean())
    Assert.True quitAsked
    Assert.Equal("idle", (get "calibrate/state.json").GetProperty("phase").GetString())
    Assert.False((post "calibrate/start?surface=bestaat-niet").GetProperty("ok").GetBoolean())
    Assert.False((post "calibrate/save").GetProperty("ok").GetBoolean())
    Assert.True((post "calibrate/start?surface=scherm&points=5").GetProperty("ok").GetBoolean())
    Assert.Equal(Some "scherm", controller.ActiveSurface)

    let place = CalibrationTests.screenAt -470.0 1350.0 1.0 false
    let surface = config.Surfaces.Head
    let mutable time = 0.0
    let mutable id = 0
    let mutable guard = 0

    // the foot of the monitor, just under the screen: there all the time, also in the hands-off phase
    let foot = CalibrationTests.returnsAt -300.0 1915.0

    let scan (tracks: Tracker.Track list) =
        time <- time + 1.0 / 15.0
        controller.OnScan(config.Calibration, time, foot, tracks)

    // the session opens with two seconds of hands off
    Assert.Equal("masking", (get "calibrate/state.json").GetProperty("phase").GetString())
    for _ in 1..35 do scan []
    Assert.Equal("waiting", (get "calibrate/state.json").GetProperty("phase").GetString())

    while (get "calibrate/state.json").GetProperty("phase").GetString() <> "done" && guard < 20 do
        guard <- guard + 1
        let state = get "calibrate/state.json"
        let target = state.GetProperty "target"
        let x, y = place (target[0].GetDouble()) (target[1].GetDouble())
        id <- id + 1
        let finger = { CalibrationTests.track id x y with Surface = surface }

        // the arming delay, then the hold
        for _ in 1 .. config.Calibration.HoldScans + config.Calibration.SettleScans + 12 do
            scan [ finger ]

        Assert.Equal("lifting", (get "calibrate/state.json").GetProperty("phase").GetString())
        scan []
        scan []

    let solved = (get "calibrate/state.json").GetProperty "solution"
    Assert.True(solved.GetProperty("good").GetBoolean())
    Assert.Equal(5, solved.GetProperty("points").GetArrayLength())
    Assert.Equal((930.0, 523.0, 1.0), (solved.GetProperty("widthMm").GetDouble(), solved.GetProperty("heightMm").GetDouble(), solved.GetProperty("rotationDeg").GetDouble()))
    Assert.Equal(None, controller.ActiveSurface) // finished: the surface sends pointers again

    Assert.True((post "calibrate/save").GetProperty("ok").GetBoolean())
    Assert.Equal("idle", (get "calibrate/state.json").GetProperty("phase").GetString())
    let saved = ((Config.load path ignore) |> Result.defaultWith (fun e -> failwithf "%A" e)).Surfaces.Head
    Assert.True saved.Calibration.IsSome
    let x, y = place 0.5 0.5
    let u, v = Geometry.toSurface saved x y
    Assert.Equal((0.5, 0.5), (Math.Round(u, 6), Math.Round(v, 6)))
    Assert.Single(Directory.GetFiles(dir, "lidar.json.bak-*")) |> ignore
    // what returned by itself in the hands-off phase is kept beside lidar.json, for ever after
    let masks = (MaskStore.load (MaskStore.pathFor path)) |> Result.defaultWith failwith
    let mask = masks["scherm"]
    Assert.Equal(config.Calibration.MaskCellMm, mask.CellMm)
    Assert.True(Masks.covers mask -300.0 1915.0)
    Assert.False(Masks.covers mask 0.0 1600.0)

/// While tapping, the page shows what the lidar sees: is the finger seen at all, and what else is
[<Fact>]
let ``the calibration page gets the live detection, laid over the screen as the surface is set today`` () =
    let config = (Config.load (Path.Combine(AppContext.BaseDirectory, "lidar.example.json")) ignore) |> Result.defaultWith (fun e -> failwithf "%A" e)
    let surface = config.Surfaces.Head // roi x -465..465, y 1360..1890
    let controller = CalibrationController()
    let port = freePort ()
    let reference = ReferenceMonitor(config.Reference, Path.Combine(Path.GetTempPath(), Guid.NewGuid().ToString "N" + ".reference.json"))
    let streaming = SourceStatus(State = Streaming)
    use view = new LiveView(port, (fun () -> config), (fun () -> streaming), controller, (fun () -> Error "not here"), reference, TrialController(Path.Combine(Path.GetTempPath(), "collectionkit-lidar-tests", "trials"), (fun () -> 0.0)))
    view.Start()
    use http = new HttpClient(BaseAddress = Uri $"http://localhost:{port}/")
    let get (p: string) = JsonDocument.Parse(http.GetStringAsync(p).Result).RootElement
    let point x y : PlanePoint = { X = x; Y = y; Theta = 0.0; Quality = 50uy }
    let blob x y n w : Blob = { X = x; Y = y; WidthMm = w; Points = n; Quality = 50.0 }
    let finger = { CalibrationTests.track 4 0.0 1625.0 with Surface = surface }
    let leaf = { CalibrationTests.track 3 -465.0 1360.0 with Surface = surface }

    let publish (tracks: Tracker.Track list) =
        view.Publish
            { Seq = 1L
              RateHz = 15.0
              Nodes = 2000
              Points = [||]
              // the middle of the screen, 47 mm right of it (inside the margin of a session), far away
              Foreground = [| point 0.0 1625.0; point 511.5 1625.0; point 3000.0 1625.0 |]
              Blobs = [ blob 0.0 1625.0 7 14.0 ]
              Large = []
              Rejected = [ blob 232.5 1757.5 1 0.0, TooFewPoints ]
              Shadowed = [| point 0.0 1757.5 |]
              Masked = [| point -232.5 1757.5 |]
              Tracks = tracks }

    // before a session: what lies on the surface itself
    publish [ finger ]
    let idle = (get "calibrate/state.json").GetProperty "live"
    Assert.Equal(2, idle.GetProperty("points").GetArrayLength())
    let first = idle.GetProperty "points"
    Assert.Equal((0.5, 0.5), (first[0].GetDouble(), first[1].GetDouble()))

    // in a session: the margin listens too, and what was there at the start does not count
    controller.OnScan(config.Calibration, 0.0, [||], [ leaf ])
    controller.Start(config.Calibration, "scherm", { XMin = -525.0; XMax = 525.0; YMin = 1300.0; YMax = 1950.0 })
    publish [ finger; leaf ]
    let live = (get "calibrate/state.json").GetProperty "live"
    let numbers (name: string) = [ for v in live.GetProperty(name).EnumerateArray() -> v.GetDouble() ]
    Assert.Equal<float list>([ 0.5; 0.5; 1.05; 0.5 ], numbers "points") // just off the right edge: above 1
    Assert.Equal<float list>([ 0.5; 0.75 ], numbers "ghosts")
    Assert.Equal<float list>([ 0.25; 0.75 ], numbers "masked") // the kept mask shows on the page too
    let rejected = (live.GetProperty "rejected")[0]
    Assert.Equal((0.75, 0.75, 1, "fewPoints"), (rejected[0].GetDouble(), rejected[1].GetDouble(), rejected[2].GetInt32(), rejected[4].GetString()))
    let seen = (live.GetProperty "blobs")[0]
    Assert.Equal((7, 14), (seen[2].GetInt32(), seen[3].GetInt32()))
    // tracks: u, v, id, confirmed, stuck, ignored, holding
    let tracks = [ for t in live.GetProperty("tracks").EnumerateArray() -> t[2].GetInt32(), t[5].GetInt32() ]
    Assert.Equal<(int * int) list>([ 4, 0; 3, 1 ], tracks)
    Assert.Equal(config.Calibration.HoldScans, live.GetProperty("holdScans").GetInt32())
    Assert.Equal(14, live.GetProperty("needed").GetInt32()) // 0.85 of 16

    // the live view names what was dropped as well
    let state = get "state.json"
    Assert.Equal(2, state.GetProperty("ghosts").GetArrayLength())
    Assert.Equal(2, state.GetProperty("masked").GetArrayLength())
    let dropped = (state.GetProperty "rejected")[0]
    Assert.Equal("fewPoints", dropped[4].GetString())
    // a source that does not stream shows no stale detection
    streaming.State <- Silent
    Assert.False((get "calibrate/state.json").TryGetProperty("live") |> fst)
