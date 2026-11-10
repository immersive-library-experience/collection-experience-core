module CollectionKit.Lidar.Tests.TrialTests

open System
open System.IO
open System.Net
open System.Net.Http
open System.Net.Sockets
open System.Text.Json
open Xunit
open CollectionKit.Lidar

let settings = TrialSettings.defaults

/// the picture of a 42 inch, 945 x 530 mm, hanging 1360 mm under the sensor
let plain =
    { Name = "scherm"
      Roi = { XMin = -472.5; XMax = 472.5; YMin = 1360.0; YMax = 1890.0 }
      Calibration = None
      PictureMm = Some(945.0, 530.0)
      OscTargets = [ "127.0.0.1", 7401 ] }

/// the same picture as a tap calibration has it, turned by 1.2 degrees
let turned =
    let rad = 1.2 * Math.PI / 180.0
    let ax, ay = cos rad / 945.0, sin rad / 945.0
    let bx, by = -sin rad / 530.0, cos rad / 530.0
    let ox, oy = -472.5, 1360.0

    { plain with
        PictureMm = None
        Calibration = Some [| ax; ay; -(ax * ox + ay * oy); bx; by; -(bx * ox + by * oy) |] }

let participant = { Code = "P01"; HeightCm = 167; Note = "" }
let utc = DateTime(2026, 9, 21, 12, 0, 0, DateTimeKind.Utc)
let down (x: float) (y: float) : PointerEvent = { Phase = Down; Id = 1; Surface = "scherm"; X = x; Y = y; U = 0.0; V = 0.0 }

[<Fact>]
let ``the grid covers the picture up to its edge share, in an order that depends on the seed only`` () =
    let a = Trial.targets settings 7
    Assert.Equal(20, a.Length)
    Assert.Equal(20, (a |> Array.distinct).Length)
    Assert.Equal(0.08, a |> Array.map fst |> Array.min, 9)
    Assert.Equal(0.92, a |> Array.map snd |> Array.max, 9)
    Assert.Equal<(float * float)[]>(a, Trial.targets settings 7)
    Assert.NotEqual<(float * float)[]>(a, Trial.targets settings 8)

[<Fact>]
let ``a place on the picture and its place in the plane are each other's inverse, also on a turned picture`` () =
    for surface in [ plain; turned ] do
        for u, v in [ 0.0, 0.0; 1.0, 1.0; 0.25, 0.8 ] do
            let x, y = Trial.planeOf surface u v
            let u', v' = Geometry.onSurface surface x y
            Assert.Equal(u, u', 9)
            Assert.Equal(v, v', 9)

    // without a measured size the height comes out of the calibration
    Assert.Equal(530.0, Trial.pictureHeightMm turned, 6)

[<Fact>]
let ``a tap is scored in millimetres and seconds, and the targets know their height above the floor`` () =
    let session = Trial.start settings plain participant 151.0 3 10.0 utc
    let u, v = session.Targets[0]
    let x, y = Trial.planeOf plain u v
    // the page draws the target 0.2 s later, the finger lands 1.5 s after that, 30 mm to the right
    let session = session |> Trial.shown 10.2 0 |> Trial.tap plain 11.7 (x + 30.0) y
    let result = session.Results.Head
    Assert.Equal(Hit, result.Outcome)
    Assert.Equal(30.0, result.ErrorMm.Value, 6)
    Assert.Equal(1.5, result.Seconds.Value, 6)
    Assert.Equal(151.0 + (1.0 - v) * 53.0, result.HeightCm, 6)
    Assert.Equal(Trial.Pausing(1, 11.7 + settings.PauseSeconds), session.Phase)
    // a finger that is still down during the pause does not answer the next target
    let session = Trial.tap plain 11.8 x y session
    Assert.Equal(1, session.Results.Length)
    let session = Trial.tick 12.5 session
    Assert.Equal(Trial.Showing(1, None, 12.5), session.Phase)

[<Fact>]
let ``far off is a miss with its error, no tap is a timeout, the space bar is out of reach`` () =
    let session = Trial.start { settings with Rows = 1; Cols = 3 } plain participant 151.0 3 0.0 utc
    let x, y = Trial.planeOf plain (fst session.Targets[0]) (snd session.Targets[0])
    let session = session |> Trial.shown 0.1 0 |> Trial.tap plain 1.0 (x + 200.0) y |> Trial.tick 2.0
    let session = session |> Trial.shown 2.1 1 |> Trial.tick 9.0 |> Trial.tick 10.2 |> Trial.tick 11.0
    let session = session |> Trial.shown 11.1 2 |> Trial.skip 12.0
    Assert.Equal<TrialOutcome list>([ Miss; TimedOut; Skipped ], session.Results |> List.map (fun r -> r.Outcome))
    Assert.Equal(200.0, session.Results.Head.ErrorMm.Value, 6)
    Assert.Equal(None, session.Results[1].Seconds)
    Assert.Equal(Trial.Finished, session.Phase)
    // per band of ten centimetres: how many were touched at all
    let bands = Trial.bands 10.0 session.Results
    Assert.Equal(3, bands |> List.sumBy (fun (_, _, total) -> total))
    Assert.Equal(1, bands |> List.sumBy (fun (_, touched, _) -> touched))

[<Fact>]
let ``a finished session is a file of json lines without a name in it`` () =
    let dir = Path.Combine(Path.GetTempPath(), "collectionkit-lidar-tests", Guid.NewGuid().ToString "N")
    let session = Trial.start { settings with Rows = 1; Cols = 2 } plain { participant with Code = "P 01/x"; Note = "kind" } 151.0 3 0.0 utc
    let x, y = Trial.planeOf plain (fst session.Targets[0]) (snd session.Targets[0])
    let session = session |> Trial.tap plain 1.0 x y |> Trial.tick 2.0 |> Trial.skip 3.0

    match TrialStore.save dir session with
    | Error message -> failwith message
    | Ok path ->
        Assert.EndsWith("-P_01_x.jsonl", path)
        let rows = File.ReadAllLines path |> Array.map (fun l -> JsonDocument.Parse(l).RootElement)
        Assert.Equal(3, rows.Length)
        Assert.Equal("session", rows[0].GetProperty("type").GetString())
        Assert.Equal(167, rows[0].GetProperty("height_cm").GetInt32())
        Assert.Equal("hit", rows[1].GetProperty("outcome").GetString())
        Assert.Equal(JsonValueKind.Null, rows[2].GetProperty("seconds").ValueKind)
        Assert.Equal("skipped", rows[2].GetProperty("outcome").GetString())

    Directory.Delete(dir, true)

[<Fact>]
let ``a running trial mutes its surface, and a page that went away gives it back`` () =
    let mutable now = 0.0
    let dir = Path.Combine(Path.GetTempPath(), "collectionkit-lidar-tests", Guid.NewGuid().ToString "N")
    let controller = TrialController(dir, (fun () -> now))
    Assert.Equal(None, controller.ActiveSurface)
    controller.Start({ settings with Rows = 1; Cols = 1 }, plain, participant, 151.0)
    Assert.Equal(Some "scherm", controller.ActiveSurface)
    // taps on another surface are not for this trial
    controller.OnScan([ plain ], [ { down 0.0 1600.0 with Surface = "ander" } ])
    Assert.Empty controller.Session.Value.Results
    now <- 11.0
    controller.OnScan([ plain ], [])
    Assert.Equal(None, controller.ActiveSurface)
    Assert.Equal(None, controller.Session)

    // and one that is tapped to the end saves itself
    controller.Start({ settings with Rows = 1; Cols = 1 }, plain, participant, 151.0)
    controller.Polled()
    controller.OnScan([ plain ], [ down 0.0 1625.0 ])
    Assert.Equal(None, controller.ActiveSurface)

    match controller.Saved with
    | Some(Ok path) -> Assert.True(File.Exists path)
    | other -> failwithf "%A" other

    Directory.Delete(dir, true)

let private freePort () =
    let listener = new TcpListener(IPAddress.Loopback, 0)
    listener.Start()
    let port = (listener.LocalEndpoint :?> IPEndPoint).Port
    listener.Stop()
    port

[<Fact>]
let ``a whole reach trial over http: start, targets, a tap, a skip, the table`` () =
    let dir = Path.Combine(Path.GetTempPath(), "collectionkit-lidar-tests", Guid.NewGuid().ToString "N")
    Directory.CreateDirectory dir |> ignore
    let path = Path.Combine(dir, "lidar.json")
    File.Copy(Path.Combine(AppContext.BaseDirectory, "lidar.example.json"), path)
    let config = (Config.load path ignore) |> Result.defaultWith (fun e -> failwithf "%A" e)
    let surface = config.Surfaces.Head
    let mutable now = 100.0
    let trial = TrialController(Path.Combine(dir, "trials"), (fun () -> now))
    let port = freePort ()
    let reference = ReferenceMonitor(config.Reference, Path.Combine(dir, "lidar.reference.json"))
    use view = new LiveView(port, (fun () -> config), (fun () -> SourceStatus()), CalibrationController(), (fun () -> Error "not here"), reference, trial)
    view.Start()
    use http = new HttpClient(BaseAddress = Uri $"http://localhost:{port}/")
    let get (p: string) = JsonDocument.Parse(http.GetStringAsync(p).Result).RootElement
    let post (p: string) = JsonDocument.Parse(http.PostAsync(p, new StringContent "").Result.Content.ReadAsStringAsync().Result).RootElement

    Assert.Contains("Bereikproef", http.GetStringAsync("trial").Result)
    Assert.Contains("/trial", http.GetStringAsync("").Result)
    Assert.Equal("idle", (get "trial/state.json").GetProperty("phase").GetString())
    Assert.False((post "trial/start?surface=scherm&code=&height=167&bottom=151").GetProperty("ok").GetBoolean())
    Assert.False((post "trial/start?surface=scherm&code=P01&height=167").GetProperty("ok").GetBoolean())
    Assert.False((post "trial/start?surface=bestaat-niet&code=P01&height=167&bottom=151").GetProperty("ok").GetBoolean())
    Assert.True((post "trial/start?surface=scherm&code=P01&height=167&bottom=151&rows=1&cols=2&note=test").GetProperty("ok").GetBoolean())
    Assert.Equal(Some surface.Name, trial.ActiveSurface)

    let state = get "trial/state.json"
    Assert.Equal("showing", state.GetProperty("phase").GetString())
    Assert.Equal(2, state.GetProperty("total").GetInt32())
    let target = state.GetProperty "target"
    let u, v = (target[0]).GetDouble(), (target[1]).GetDouble()
    Assert.True((post "trial/shown?index=0").GetProperty("ok").GetBoolean())
    now <- 101.2
    let x, y = Trial.planeOf surface u v
    trial.OnScan(config.Surfaces, [ { down (x + 12.0) y with Surface = surface.Name } ])
    Assert.Equal("pausing", (get "trial/state.json").GetProperty("phase").GetString())
    Assert.Equal("hit", (get "trial/state.json").GetProperty("last").GetProperty("outcome").GetString())
    now <- 102.5
    trial.OnScan(config.Surfaces, [])
    Assert.Equal(1, (get "trial/state.json").GetProperty("index").GetInt32())
    Assert.True((post "trial/skip").GetProperty("ok").GetBoolean())

    let finished = get "trial/state.json"
    Assert.Equal("done", finished.GetProperty("phase").GetString())
    Assert.Equal(1, finished.GetProperty("counts").GetProperty("hit").GetInt32())
    Assert.Equal(1, finished.GetProperty("counts").GetProperty("skipped").GetInt32())
    Assert.True(finished.GetProperty("saved").GetProperty("ok").GetBoolean())
    Assert.True(File.Exists(finished.GetProperty("saved").GetProperty("message").GetString()))
    Assert.Equal(None, trial.ActiveSurface)
    Assert.True((post "trial/cancel").GetProperty("ok").GetBoolean())
    Assert.Equal("idle", (get "trial/state.json").GetProperty("phase").GetString())
