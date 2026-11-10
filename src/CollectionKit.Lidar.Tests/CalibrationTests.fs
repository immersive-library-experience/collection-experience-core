module CollectionKit.Lidar.Tests.CalibrationTests

open System
open System.IO
open Xunit
open CollectionKit.Lidar

let settings = CalibrationSettings.defaults

/// A 930 × 523 mm picture whose top-left corner sits at (x0, y0) in the plane, turned by `deg`.
/// Returns where a finger on screen fraction (u, v) crosses the plane.
let screenAt (x0: float) (y0: float) (deg: float) (mirrored: bool) (u: float) (v: float) =
    let r = deg * Math.PI / 180.0
    let w, h = 930.0 * u * (if mirrored then -1.0 else 1.0), 523.0 * v
    x0 + w * Math.Cos r - h * Math.Sin r, y0 + w * Math.Sin r + h * Math.Cos r

let taps (place: float -> float -> float * float) (noise: int -> float * float) =
    Calibration.targets 9
    |> List.mapi (fun i (u, v) ->
        let x, y = place u v
        let nx, ny = noise i
        { U = u; V = v; X = x + nx; Y = y + ny; SpreadMm = 0.0; Scans = 16 })

[<Fact>]
let ``perfect taps give the mapping back exactly, with the picture size and the rotation`` () =
    let place = screenAt -470.0 25.0 1.5 false

    match Calibration.solve (taps place (fun _ -> 0.0, 0.0)) with
    | Error e -> failwith e
    | Ok s ->
        Assert.True(s.RmsMm < 1e-6 && s.MaxMm < 1e-6)
        Assert.Equal((930.0, 523.0, 1.5), (Math.Round(s.WidthMm, 3), Math.Round(s.HeightMm, 3), Math.Round(s.RotationDeg, 3)))
        Assert.False s.Mirrored
        Assert.True s.Good
        // any point of the screen maps back to its fraction
        let surface = { TouchTests.screen with Calibration = Some s.Coefficients }
        let x, y = place 0.3 0.7
        let u, v = Geometry.toSurface surface x y
        Assert.Equal((0.3, 0.7), (Math.Round(u, 9), Math.Round(v, 9)))
        // the roi is the box around the turned picture
        Assert.InRange(s.Roi.XMin, -485.0, -470.0)
        Assert.InRange(s.Roi.XMax, 455.0, 461.0)
        Assert.InRange(s.Roi.YMin, 24.0, 25.0)
        Assert.InRange(s.Roi.YMax, 570.0, 573.0)

[<Fact>]
let ``the misfit is reported in millimetres, and one careless tap spoils the verdict`` () =
    let place = screenAt -465.0 20.0 0.0 false
    let jitter i = [ 6.0, -4.0; -5.0, 7.0; 3.0, 3.0; -7.0, -2.0; 0.0, 8.0; 5.0, -6.0; -3.0, 4.0; 8.0, 1.0; -6.0, -5.0 ][i]
    let noisy = (Calibration.solve (taps place jitter)) |> Result.defaultWith failwith
    Assert.InRange(noisy.RmsMm, 3.0, 10.0)
    Assert.True noisy.Good
    Assert.InRange(noisy.WidthMm, 915.0, 945.0)
    let careless = (Calibration.solve (taps place (fun i -> if i = 4 then 90.0, 60.0 else jitter i))) |> Result.defaultWith failwith
    Assert.False careless.Good
    let worst = careless.Points |> List.maxBy (fun p -> p.ErrorMm)
    Assert.Equal((0.5, 0.5), (worst.Sample.U, worst.Sample.V)) // and it says which tap

[<Fact>]
let ``a mirrored mount is compensated and named`` () =
    let place = screenAt 465.0 20.0 0.0 true
    let s = (Calibration.solve (taps place (fun _ -> 0.0, 0.0))) |> Result.defaultWith failwith
    Assert.True s.Mirrored
    let x, y = place 0.25 0.5
    let u, v = Geometry.toSurface { TouchTests.screen with Calibration = Some s.Coefficients } x y
    Assert.Equal((0.25, 0.5), (Math.Round(u, 9), Math.Round(v, 9)))

[<Fact>]
let ``taps that do not span a plane are refused`` () =
    Assert.True((Calibration.solve [ { U = 0.1; V = 0.1; X = 0.0; Y = 0.0; SpreadMm = 0.0; Scans = 16 } ]) |> Result.isError)
    let line = [ for i in 0..4 -> { U = 0.1 * float i; V = 0.5; X = 100.0 * float i; Y = 300.0; SpreadMm = 0.0; Scans = 16 } ]
    Assert.True((Calibration.solve line) |> Result.isError)
    Assert.Equal(5, (Calibration.targets 5).Length)
    Assert.Equal(9, (Calibration.targets 9).Length)
    Assert.True(Calibration.targets 9 |> List.forall (fun (u, v) -> u > 0.05 && u < 0.95 && v > 0.05 && v < 0.95))

// ── the session: one scan at a time ───────────────────────────────────────────────────────

/// the surface of TouchTests.screen widened by the margin: where a session listens
let area = { XMin = -525.0; XMax = 525.0; YMin = 1300.0; YMax = 1950.0 }

/// the session logic on its own: no mask phase, no arming delay, a short hold that starts at once
let plain = { settings with MaskSeconds = 0.0; ArmSeconds = 0.0; HoldScans = 8; SettleScans = 0 }

let track id (x: float) (y: float) : Tracker.Track =
    { Id = id; Surface = TouchTests.screen; X = x; Y = y; HeldX = x; HeldY = y; Moving = false; Hits = 5; Missed = 0
      Confirmed = true; AnchorX = x; AnchorY = y; AnchorTime = 0.0; Stuck = false }

let returnsAt (x: float) (y: float) : PlanePoint[] = [| for dx in [ -4.0; 0.0; 4.0 ] -> { X = x + dx; Y = y; Theta = 0.0; Quality = 50uy } |]

/// feeds scans (returns and tracks) at 15 Hz from `time0`; the session and the time of the last scan
let feedWith (cfg: CalibrationSettings) (time0: float) (scans: (PlanePoint[] * Tracker.Track list) list) (session: Calibration.Session) =
    scans
    |> List.indexed
    |> List.fold (fun (s, _) (i, (points, tracks)) -> Calibration.step cfg (time0 + float i / 15.0) points tracks s, time0 + float i / 15.0) (session, time0)

let feed (time0: float) (scans: Tracker.Track list list) (session: Calibration.Session) =
    feedWith plain time0 (scans |> List.map (fun tracks -> [||], tracks)) session

[<Fact>]
let ``a finger that rests on the target is taken, and has to lift before the next target`` () =
    let s0 = Calibration.start plain "scherm" area 0.0 []
    Assert.Equal(Calibration.Waiting, s0.Phase)
    let s1, _ = feed 0.1 (List.replicate 7 [ track 1 -350.0 1425.0 ]) s0
    Assert.Equal(0, s1.Index)
    Assert.InRange(s1.Progress(plain, 0.6), 0.8, 0.9)
    let s2, _ = feed 0.6 [ [ track 1 -351.0 1426.0 ] ] s1
    Assert.Equal(Calibration.Lifting 1, s2.Phase)
    Assert.Equal(1, s2.Index)
    let sample = s2.Samples.Head
    Assert.Equal((0.12, 0.12), (sample.U, sample.V))
    Assert.InRange(sample.X, -351.0, -350.0)
    // still resting: the second target does not appear under the same finger
    let s3, _ = feed 0.7 (List.replicate 5 [ track 1 -350.0 1425.0 ]) s2
    Assert.Equal(Calibration.Lifting 1, s3.Phase)
    // something else shows up while the finger lifts: it does not hold the session up, and it is
    // not mistaken for the finger on the next target either
    let s4, _ = feed 1.1 [ [ track 2 300.0 1700.0 ] ] s3
    Assert.Equal(Calibration.Waiting, s4.Phase)
    let s5, _ = feed 1.2 (List.replicate 12 [ track 2 300.0 1700.0 ]) s4
    Assert.Equal(Calibration.Waiting, s5.Phase)
    Assert.Equal(1, s5.Samples.Length)

[<Fact>]
let ``what was there already, what is stuck and what belongs to another screen is not the finger`` () =
    let leaf = track 7 0.0 1600.0
    let s0 = Calibration.start plain "scherm" area 0.0 [ leaf ]
    let other = { track 9 100.0 1500.0 with Surface = { TouchTests.screen with Name = "rechts" } }
    let stuck = { track 8 50.0 1450.0 with Stuck = true }
    let s1, _ = feed 0.1 (List.replicate 12 [ leaf; other; stuck ]) s0
    Assert.Equal(Calibration.Waiting, s1.Phase)
    Assert.Empty s1.Samples

[<Fact>]
let ``a finger that is still moving is not taken until it settles, and lifting early starts the target again`` () =
    let s0 = Calibration.start plain "scherm" area 0.0 []
    let sliding = [ for i in 0..11 -> [ track 1 (-400.0 + float i * 12.0) 1425.0 ] ]
    let s1, _ = feed 0.1 sliding s0
    Assert.Empty s1.Samples
    let s2, _ = feed 1.0 (List.replicate 9 [ track 1 -268.0 1425.0 ]) s1
    Assert.Equal(1, s2.Samples.Length)
    Assert.InRange(s2.Samples.Head.X, -270.0, -266.0)
    let early, _ = feed 0.1 (List.replicate 4 [ track 1 -350.0 1425.0 ] @ [ [] ]) s0
    Assert.Equal(Calibration.Waiting, early.Phase)
    Assert.Empty early.Samples

[<Fact>]
let ``reported 28-09: on a laptop screen the rows are closer than 80 mm, and every target is still taken`` () =
    // a 13.5 inch Surface Book picture, 285 x 190 mm: the rows of the 3x3 grid are 72 mm apart
    let place (u: float) (v: float) = -140.0 + 285.0 * u, 1400.0 + 190.0 * v
    let run (cfg: CalibrationSettings) =
        let mutable session = Calibration.start cfg "scherm" area 0.0 []
        let mutable time = 0.0
        for i, (u, v) in List.indexed (Calibration.targets 9) do
            let x, y = place u v
            let s, t = feedWith cfg (time + 0.1) ((List.replicate 9 (returnsAt x y, [ track (i + 1) x y ])) @ [ [||], []; [||], [] ]) session
            session <- s
            time <- t
        session
    match (run plain).Phase with
    | Calibration.Finished solution -> Assert.True(solution.RmsMm < 1e-6)
    | phase -> failwithf "the laptop calibration stopped at %A" phase
    // a finger left lying on the first tap is still not taken for the next target
    let s0 = Calibration.start plain "scherm" area 0.0 []
    let x, y = place 0.12 0.12
    let first, t = feedWith plain 0.1 (List.replicate 9 (returnsAt x y, [ track 1 x y ])) s0
    let lying, _ = feedWith plain (t + 0.1) (List.replicate 20 (returnsAt x y, [ track 2 x y ])) first
    Assert.Equal(1, lying.Samples.Length)

[<Fact>]
let ``nine taps end in a solution, an untouched target ends the session`` () =
    let place = screenAt -465.0 1360.0 0.8 false
    let mutable session = Calibration.start plain "scherm" area 0.0 []
    let mutable time = 0.0

    for i, (u, v) in List.indexed (Calibration.targets 9) do
        let x, y = place u v
        let s, t = feed (time + 0.1) (List.replicate 9 [ track (i + 1) x y ] @ [ []; [] ]) session
        session <- s
        time <- t

    match session.Phase with
    | Calibration.Finished solution ->
        Assert.True(solution.RmsMm < 1e-6)
        Assert.Equal(0.8, Math.Round(solution.RotationDeg, 3))
    | phase -> failwithf "%A" phase

    Assert.False session.Active
    let idle, _ = feed 0.0 [ [] ] (Calibration.start plain "scherm" area 0.0 [])
    Assert.Equal(Calibration.Waiting, idle.Phase)
    let late = Calibration.step plain 61.0 [||] [] idle

    Assert.Equal(Calibration.Failed(Calibration.NobodyTouched(1, 60.0)), late.Phase)
    Assert.Contains("target 1", Calibration.describeFailure (Calibration.NobodyTouched(1, 60.0)))

// ── the mask: what returns by itself cannot take a target ─────────────────────────────────

/// A bezel corner just outside the screen but inside the listening margin. It flickers: the
/// tracker loses it now and then and finds it again under a NEW id, which is what a session
/// without a mask takes for "a finger that was not there before".
let flickering (scans: int) (firstId: int) =
    [ for i in 0 .. scans - 1 ->
          let visible = i % 14 < 11
          (if visible then returnsAt 490.0 1600.0 else [||]), (if visible then [ track (firstId + i / 14) 490.0 1600.0 ] else []) ]

[<Fact>]
let ``reported 17-09: an object outside the screen ran the whole calibration through by itself`` () =
    // without the mask phase: every reappearance of the bezel corner is "a new finger" ...
    let unmasked, _ = feedWith { plain with MinSeparationMm = 0.0 } 0.0 (flickering 140 1) (Calibration.start plain "scherm" area 0.0 [])
    Assert.True(unmasked.Samples.Length >= 5, $"{unmasked.Samples.Length} targets taken with nobody there")
    // ... with it: the first two seconds learn the corner, and after that it takes nothing
    let masked, _ = feedWith settings 0.0 (flickering 140 1) (Calibration.start settings "scherm" area 0.0 [])
    Assert.Equal(Calibration.Waiting, masked.Phase)
    Assert.Empty masked.Samples
    Assert.False masked.Mask.IsEmpty
    Assert.InRange(masked.MaskedShare, 0.001, 0.05)
    // and a real finger on the first target, next to all that, is still taken
    let x, y = screenAt -465.0 1360.0 0.0 false 0.12 0.12
    let withFinger = flickering 30 50 |> List.map (fun (points, tracks) -> Array.append points (returnsAt x y), track 99 x y :: tracks)
    let taken, _ = feedWith settings 10.0 withFinger masked
    Assert.Equal(1, taken.Samples.Length)
    Assert.InRange(taken.Samples.Head.X, x - 1.0, x + 1.0)

/// The demo screen of 28-09: a webcam hangs under the picture and may reach into the scan plane,
/// but only now and then (a cable that sways, the visitor's light). Here it is away for the first
/// 2.5 s and after that shows up in stretches of 24 scans, long enough to hold still like a finger.
let camera (scans: int) (firstId: int) =
    [ for i in 0 .. scans - 1 ->
          let visible = i >= 38 && (i - 38) % 45 < 24
          (if visible then returnsAt 60.0 1880.0 else [||]), (if visible then [ track (firstId + (i - 38) / 45) 60.0 1880.0 ] else []) ]

[<Fact>]
let ``a camera that only shows up now and then is missed by a 2 s mask and caught by a longer one`` () =
    // the default 2 s: the camera was not there while the mask was learnt, so it takes a target
    let short, _ = feedWith settings 0.0 (camera 200 1) (Calibration.start settings "scherm" area 0.0 [])
    Assert.NotEmpty short.Samples
    Assert.InRange(short.Samples.Head.X, 59.0, 61.0)
    // lidar.demo.json: 8 s at 5 %: its first stretch falls inside the mask phase, and after that it takes nothing
    let demo = { settings with MaskSeconds = 8.0; MaskShare = 0.05 }
    let long, _ = feedWith demo 0.0 (camera 300 1) (Calibration.start demo "scherm" area 0.0 [])
    Assert.Equal(Calibration.Waiting, long.Phase)
    Assert.Empty long.Samples
    Assert.True(Calibration.isMasked demo long 60.0 1880.0)

[<Fact>]
let ``the mask takes what flickers and its neighbours, not what passed once; too much of it stops the session`` () =
    let scans =
        [ for i in 0..31 ->
              Array.concat
                  [ returnsAt -500.0 1320.0 // always there
                    (if i % 6 = 0 then returnsAt 400.0 1900.0 else [||]) // there in one scan out of six
                    (if i = 3 then returnsAt 0.0 1600.0 else [||]) ], // a hand that was still leaving
              ([]: Tracker.Track list) ]

    let s, _ = feedWith settings 0.0 scans (Calibration.start settings "scherm" area 0.0 [])
    Assert.Equal(Calibration.Waiting, s.Phase)
    Assert.True(Calibration.isMasked settings s -500.0 1320.0)
    Assert.True(Calibration.isMasked settings s 400.0 1900.0)
    Assert.True(Calibration.isMasked settings s -470.0 1345.0) // a neighbouring cell: returns jitter
    Assert.False(Calibration.isMasked settings s 0.0 1600.0)
    Assert.False(Calibration.isMasked settings s 200.0 1500.0)
    // a finger that comes down ON a masked place is not a finger for the session
    let onMask, _ = feedWith settings 5.0 (List.replicate 12 (returnsAt -500.0 1320.0, [ track 5 -500.0 1320.0 ])) s
    Assert.Equal(Calibration.Waiting, onMask.Phase)
    // a plane that is not free: most of the surface returns by itself
    let cluttered = [ for _ in 0..31 -> [| for x in -500.0 .. 20.0 .. 500.0 do for y in 1500.0 .. 20.0 .. 1940.0 -> { X = x; Y = y; Theta = 0.0; Quality = 50uy } |], ([]: Tracker.Track list) ]
    let failed, _ = feedWith settings 0.0 cluttered (Calibration.start settings "scherm" area 0.0 [])

    match failed.Phase with
    | Calibration.Failed(Calibration.PlaneNotFree share) ->
        Assert.InRange(share, 0.5, 1.0)
        Assert.Contains("the scan plane is not free", Calibration.describeFailure (Calibration.PlaneNotFree share))
    | phase -> failwithf "%A" phase

[<Fact>]
let ``a finger that comes down again where the last target was taken is not the next target`` () =
    let x1, y1 = screenAt -465.0 1360.0 0.0 false 0.12 0.12
    let x2, y2 = screenAt -465.0 1360.0 0.0 false 0.5 0.12
    let s0 = Calibration.start plain "scherm" area 0.0 []
    let s1, t1 = feed 0.1 (List.replicate 9 [ track 1 x1 y1 ] @ [ []; [] ]) s0
    Assert.Equal((Calibration.Waiting, 1), (s1.Phase, s1.Samples.Length))
    // lifted, and rests again in the same place while looking for the second target
    let s2, t2 = feed (t1 + 0.1) (List.replicate 12 [ track 2 (x1 + 10.0) (y1 - 5.0) ]) s1
    Assert.Equal((Calibration.Waiting, 1, true), (s2.Phase, s2.Samples.Length, s2.NearPrevious))
    let s3, _ = feed (t2 + 0.1) (List.replicate 9 [ track 3 x2 y2 ]) s2
    Assert.Equal(2, s3.Samples.Length)
    Assert.False s3.NearPrevious

[<Fact>]
let ``a new target takes no finger for the arming delay, then the one that is there`` () =
    let armed = { plain with ArmSeconds = 0.6 }
    let s0 = Calibration.start armed "scherm" area 0.0 []
    let early, _ = feedWith armed 0.0 (List.replicate 8 ([||], [ track 1 -350.0 1425.0 ])) s0
    Assert.Equal(Calibration.Waiting, early.Phase) // 0,5 s in: not yet
    let later, _ = feedWith armed 0.6 (List.replicate 9 ([||], [ track 1 -350.0 1425.0 ])) early
    Assert.Equal(1, later.Samples.Length)

[<Fact>]
let ``the controller hides masked returns from the tracker only while a session has a mask`` () =
    let controller = CalibrationController()
    let points = Array.append (returnsAt 490.0 1600.0) (returnsAt 0.0 1600.0)
    Assert.Equal(6, (controller.Filter(settings, points)).Length)
    controller.Start(settings, "scherm", area)
    for i in 0..35 do controller.OnScan(settings, float i / 15.0, returnsAt 490.0 1600.0, [])
    Assert.Equal(Some Calibration.Waiting, controller.Session |> Option.map (fun s -> s.Phase))
    let kept = controller.Filter(settings, points)
    Assert.Equal(3, kept.Length)
    Assert.True(kept |> Array.forall (fun p -> abs p.X < 10.0))
    controller.Cancel()
    Assert.Equal(6, (controller.Filter(settings, points)).Length)

[<Fact>]
let ``saving writes calibration and roi into the right surface, keeps the rest, and leaves a backup`` () =
    let dir = Path.Combine(Path.GetTempPath(), "collectionkit-lidar-tests", Guid.NewGuid().ToString "N")
    Directory.CreateDirectory dir |> ignore
    let path = Path.Combine(dir, "lidar.json")
    File.Copy(Path.Combine(AppContext.BaseDirectory, "lidar.example.json"), path)
    let solution = (Calibration.solve (taps (screenAt -470.0 1350.0 0.5 false) (fun _ -> 0.0, 0.0))) |> Result.defaultWith failwith

    match Config.saveCalibration path "scherm" solution with
    | Error e -> failwith e
    | Ok backup ->
        Assert.True(File.Exists backup)
        Assert.Contains("\"calibration\": null", File.ReadAllText backup)

    let log = ResizeArray<string>()

    match Config.load path log.Add with
    | Error errors -> failwithf "%A" errors
    | Ok config ->
        let surface = Assert.Single config.Surfaces
        Assert.Equal<float[]>(solution.Coefficients |> Array.map (fun c -> Math.Round(c, 12)), surface.Calibration.Value)
        Assert.Equal(solution.Roi, surface.Roi)
        Assert.Equal(900, config.Rpm) // the rest of the file is still there
        Assert.Equal(TrackerSettings.defaults, config.Tracker)
        Assert.Empty log // and `_calibrated` is a comment key, not an unknown one

    Assert.Contains("taps, rms 0.0 mm", File.ReadAllText path)
    Assert.True((Config.saveCalibration path "bestaat-niet" solution) |> Result.isError)

// ── a hold that survives the noise of the sensor ─────────────────────────────────────────

[<Fact>]
let ``one wild return does not start the hold over, and does not pull the place that is kept`` () =
    let s0 = Calibration.start plain "scherm" area 0.0 []
    let rest = [ for i in 0..7 -> [ track 1 (if i = 3 then -290.0 else -350.0 + float (i % 3)) 1425.0 ] ]
    let s1, _ = feed 0.1 rest s0
    Assert.Equal(Calibration.Lifting 1, s1.Phase)
    Assert.InRange(s1.Samples.Head.X, -351.0, -348.0)
    // counter-check: demanding every scan within the radius, the same finger is still waiting
    let strict, _ = feedWith { plain with SteadyShare = 1.0 } 0.1 (rest |> List.map (fun t -> [||], t)) s0
    Assert.Empty strict.Samples

[<Fact>]
let ``a finger the tracker loses and finds again under a new id keeps its hold`` () =
    let s0 = Calibration.start plain "scherm" area 0.0 []
    let scans = List.replicate 4 [ track 1 -350.0 1425.0 ] @ List.replicate 4 [ track 2 -346.0 1428.0 ]
    let s1, _ = feed 0.1 scans s0
    Assert.Equal(Calibration.Lifting 2, s1.Phase)
    Assert.Equal(1, s1.Samples.Length)
    // but a track somewhere else is a different finger: the hold starts again there
    let elsewhere, _ = feed 0.1 (List.replicate 4 [ track 1 -350.0 1425.0 ] @ List.replicate 4 [ track 2 0.0 1600.0 ]) s0
    Assert.Empty elsewhere.Samples

// ── a calibrated surface is the picture, not the box around it ────────────────────────────

/// a picture turned 1.5 degrees, as measured on the desk on 17-09-2026, with the roi the calibration gives it
let turned =
    let solution = (Calibration.solve (taps (screenAt -470.0 1350.0 1.5 false) (fun _ -> 0.0, 0.0))) |> Result.defaultWith failwith
    { TouchTests.screen with Roi = solution.Roi; Calibration = Some solution.Coefficients }

[<Fact>]
let ``reported 17-09: the foot of the monitor under a turned picture was taken for a finger`` () =
    // 15 mm under the bottom edge of the picture, yet inside the upright box around it
    let footX, footY = -400.0, 1890.0
    Assert.True(turned.Roi.Contains(footX, footY))
    Assert.False(Geometry.covers turned footX footY)
    Assert.True(Geometry.covers turned -400.0 1860.0)
    // without a calibration the roi is all there is
    Assert.True(Geometry.covers { turned with Calibration = None } footX footY)

    // the returns of the foot are no foreground ...
    let foot = TouchTests.scanOf 0.1125 [ footX, footY + 6.0, 6.0 ]
    Assert.Empty(Blobs.foreground TouchTests.mount [ turned ] TouchTests.settings foot)
    Assert.NotEmpty(Blobs.foreground TouchTests.mount [ { turned with Calibration = None } ] TouchTests.settings foot)
    // ... and a blob there starts no pointer, a finger on the picture does
    let _, none = Tracker.step TouchTests.settings [ turned ] 0.0 [ TouchTests.blob footX footY 7 ] Tracker.initial
    Assert.Empty none
    let _, down = Tracker.step TouchTests.settings [ turned ] 0.0 [ TouchTests.blob -400.0 1860.0 7 ] Tracker.initial
    Assert.Equal(Down, (Assert.Single down).Phase)

[<Fact>]
let ``a finger that is down when the calibration changes is reported on the new picture`` () =
    let before = { turned with Calibration = None }
    let state, _ = Tracker.step TouchTests.settings [ before ] 0.0 [ TouchTests.blob 0.0 1600.0 7 ] Tracker.initial
    let _, events = Tracker.step TouchTests.settings [ turned ] 0.1 [ TouchTests.blob 0.0 1600.0 7 ] state
    let move = Assert.Single events
    Assert.Equal(Geometry.toSurface turned 0.0 1600.0, (move.U, move.V))
    Assert.NotEqual(Geometry.toSurface before 0.0 1600.0, (move.U, move.V))

// ── the mask that is kept: what returns by itself stays out of the pipeline ────────────────

[<Fact>]
let ``the kept mask takes out what returns by itself, on its own surface only, and not while that surface is calibrated`` () =
    let mask = { CellMm = 25.0; Cells = Set.ofList [ Masks.cellOf 25.0 -300.0 1880.0 ]; Learnt = "test" }
    let foot: PlanePoint = { X = -300.0; Y = 1880.0; Theta = 0.0; Quality = 50uy }
    let finger: PlanePoint = { X = 100.0; Y = 1600.0; Theta = 0.0; Quality = 50uy }
    let masks = Map.ofList [ "scherm", mask ]
    let kept, out = Masks.split masks [ TouchTests.screen ] None [| foot; finger |]
    Assert.Equal<PlanePoint[]>([| finger |], kept)
    Assert.Equal<PlanePoint[]>([| foot |], out)
    // the surface that is being calibrated measures a fresh mask: it sees everything
    Assert.Equal(2, (Masks.split masks [ TouchTests.screen ] (Some "scherm") [| foot; finger |] |> fst).Length)
    // another surface's mask is not this surface's business
    Assert.Equal(2, (Masks.split (Map.ofList [ "rechts", mask ]) [ TouchTests.screen ] None [| foot; finger |] |> fst).Length)
    Assert.Equal(2, (Masks.split Map.empty [ TouchTests.screen ] None [| foot; finger |] |> fst).Length)
    // one cell of 25 mm on a picture of 930 x 530
    Assert.InRange(Masks.share TouchTests.screen mask, 0.001, 0.002)

[<Fact>]
let ``the mask file reads back as it was written, and a broken one is an error, not an empty mask`` () =
    let path = Path.Combine(Path.GetTempPath(), "lidar-mask-" + Guid.NewGuid().ToString "N" + ".json")

    try
        Assert.Equal(Ok Map.empty, MaskStore.load path) // no file: no masks
        let masks = Map.ofList [ "scherm", { CellMm = 25.0; Cells = Set.ofList [ -12, 75; -11, 75; 3, -1 ]; Learnt = "2026-09-17 22:02" } ]
        Assert.Equal(Ok(), MaskStore.save path masks)
        Assert.Equal(Ok masks, MaskStore.load path)
        File.WriteAllText(path, "{ nope")
        Assert.True((MaskStore.load path) |> Result.isError)
        Assert.EndsWith("lidar.mask.json", MaskStore.pathFor @"C:\x\lidar.json")
    finally
        File.Delete path

// ── the hold: twice as long, the approach not measured, what strays left out ──────────────

[<Fact>]
let ``the first scans of a finger are not measured: it is still finding its place`` () =
    let cfg = { plain with HoldScans = 16; SettleScans = 4 }
    Assert.Equal((16, 4), (settings.HoldScans, settings.SettleScans)) // the defaults: a good second at 15 Hz
    let s0 = Calibration.start cfg "scherm" area 0.0 []
    // the finger comes down 45 mm beside the target and slides into place during the first four scans
    let approach = [ for i in 0..3 -> [ track 1 (-305.0 - float i * 12.0) 1425.0 ] ]
    let resting = List.replicate 16 [ track 1 -350.0 1425.0 ]
    let settling, _ = feedWith cfg 0.1 (approach |> List.map (fun t -> [||], t)) s0
    Assert.Equal(0.0, settling.Progress(cfg, 0.4)) // seen, the ring has not started
    let almost, _ = feedWith cfg 0.1 ((approach @ List.truncate 15 resting) |> List.map (fun t -> [||], t)) s0
    Assert.Empty almost.Samples
    let taken, _ = feedWith cfg 0.1 ((approach @ resting) |> List.map (fun t -> [||], t)) s0
    let sample = Assert.Single taken.Samples
    Assert.Equal((-350.0, 1425.0, 0.0, 16), (sample.X, sample.Y, sample.SpreadMm, sample.Scans))
    // counter-check: measured from the first scan on, the place is taken after twelve scans of rest
    // already, from a window that still holds the slide (two of its fourteen scans are approach)
    let twelve = (approach @ List.truncate 12 resting) |> List.map (fun t -> [||], t)
    Assert.Equal(14, (Assert.Single (feedWith { cfg with SettleScans = 0 } 0.1 twelve s0 |> fst).Samples).Scans)
    Assert.Empty((feedWith cfg 0.1 twelve s0 |> fst).Samples)

[<Fact>]
let ``what strays during the hold is left out of the place, and the spread says how noisy it was`` () =
    let cfg = { plain with HoldScans = 16; SettleScans = 0 }
    let s0 = Calibration.start cfg "scherm" area 0.0 []
    // fourteen scans within a few millimetres, two wild ones (a reflection, a twitch)
    let wander = [ 3.0; -2.0; 4.0; 0.0; -3.0; 2.0; -4.0; 1.0 ]
    let scans = [ for i in 0..15 -> [ (if i = 5 || i = 11 then track 1 -270.0 1500.0 else track 1 (-350.0 + wander[i % 8]) (1425.0 - wander[(i + 3) % 8])) ] ]
    let taken, _ = feedWith cfg 0.1 (scans |> List.map (fun t -> [||], t)) s0
    let sample = Assert.Single taken.Samples
    Assert.Equal(14, sample.Scans)
    Assert.InRange(sample.X, -352.0, -348.0)
    Assert.InRange(sample.Y, 1423.0, 1427.0)
    Assert.InRange(sample.SpreadMm, 2.0, 5.0)
    // three wild ones in sixteen is a finger that does not rest: not taken
    let restless = scans |> List.mapi (fun i t -> if i = 8 then [ track 1 -270.0 1500.0 ] else t)
    Assert.Empty((feedWith cfg 0.1 (restless |> List.map (fun t -> [||], t)) s0 |> fst).Samples)

[<Fact>]
let ``the ring shrinks again under a finger that moves`` () =
    let cfg = { plain with HoldScans = 16; SettleScans = 0 }
    let s0 = Calibration.start cfg "scherm" area 0.0 []
    let still, t = feedWith cfg 0.1 (List.replicate 12 ([||], [ track 1 -350.0 1425.0 ])) s0
    Assert.InRange(still.Progress(cfg, t), 0.7, 0.8)
    let moved, t2 = feedWith cfg (t + 0.07) ([ for i in 1..6 -> [||], [ track 1 (-350.0 + float i * 40.0) 1425.0 ] ]) still
    Assert.True(moved.Progress(cfg, t2) < still.Progress(cfg, t))

[<Fact>]
let ``a finger that slides along slowly lies together but is on its way: not taken`` () =
    let cfg = { plain with HoldScans = 16; SettleScans = 0 }
    let s0 = Calibration.start cfg "scherm" area 0.0 []
    // 3 mm per scan: sixteen scans span 45 mm, all within 30 mm of their median
    let slide = [ for i in 0..23 -> [||], [ track 1 (-400.0 + float i * 3.0) 1425.0 ] ]
    let sliding, _ = feedWith cfg 0.1 slide s0
    Assert.Empty sliding.Samples
    Assert.True(Calibration.drifting cfg [ for i in 0..15 -> -300.0 - float i * 3.0, 1425.0 ])
    Assert.False(Calibration.drifting cfg [ for i in 0..15 -> -300.0 + float (i % 3), 1425.0 ])
    // it comes to rest: taken once the slide has left the newer half and most of the window
    let rested, _ = feedWith cfg 2.0 (List.replicate 16 ([||], [ track 1 -331.0 1425.0 ])) sliding
    Assert.InRange((Assert.Single rested.Samples).X, -333.0, -329.0)

// ── how the rotation is found, and the size against a picture that was measured ────────────

[<Fact>]
let ``the rotation comes from both edges of the fitted picture, each with what the taps can know`` () =
    let s = (Calibration.solve (taps (screenAt -470.0 1350.0 1.5 false) (fun _ -> 0.0, 0.0))) |> Result.defaultWith failwith
    // a picture that is only turned: both edges say the same, and perfect taps leave no doubt
    Assert.Equal((1.5, 1.5), (Math.Round(s.RotationDeg, 6), Math.Round(s.RotationVDeg, 6)))
    Assert.True(s.RotationSigmaDeg < 1e-6 && s.RotationVSigmaDeg < 1e-6)
    let jitter i = [ 6.0, -4.0; -5.0, 7.0; 3.0, 3.0; -7.0, -2.0; 0.0, 8.0; 5.0, -6.0; -3.0, 4.0; 8.0, 1.0; -6.0, -5.0 ][i]
    let noisy = (Calibration.solve (taps (screenAt -470.0 1350.0 1.5 false) jitter)) |> Result.defaultWith failwith
    // a few millimetres of misfit over 0.7 m of taps is some tenths of a degree, more over the short side
    Assert.InRange(noisy.RotationSigmaDeg, 0.2, 0.8)
    Assert.True(noisy.RotationVSigmaDeg > noisy.RotationSigmaDeg)
    Assert.InRange(abs (noisy.RotationDeg - 1.5), 0.0, 3.0 * noisy.RotationSigmaDeg)
    Assert.InRange(abs (noisy.RotationVDeg - 1.5), 0.0, 3.0 * noisy.RotationVSigmaDeg)
    // mirrored mount: both edges still read the same turn
    let mirrored = (Calibration.solve (taps (screenAt 470.0 1350.0 2.0 true) (fun _ -> 0.0, 0.0))) |> Result.defaultWith failwith
    Assert.True mirrored.Mirrored
    Assert.Equal(Math.Round(mirrored.RotationDeg, 6), Math.Round(mirrored.RotationVDeg, 6))
    Assert.Equal(2.0, abs (Math.Round(mirrored.RotationVDeg, 6)))

[<Fact>]
let ``a lidar that reads its range too far shows as a picture too wide, wider at the top, and is named`` () =
    // the desk: a picture of 945 x 530 right under the sensor, every tap 12 mm further out than it is
    let place = screenAt -472.0 40.0 0.0 false
    let far (x: float, y: float) = let r = sqrt (x * x + y * y) in x * (r + 12.0) / r, y * (r + 12.0) / r
    let tapsAt (warp: float * float -> float * float) =
        Calibration.targets 9
        |> List.map (fun (u, v) ->
            let wx, wy = place u v |> fun (x, y) -> warp (x * 945.0 / 930.0, 40.0 + (y - 40.0) * 530.0 / 523.0)
            { U = u; V = v; X = wx; Y = wy; SpreadMm = 0.0; Scans = 16 })

    let check warp =
        let solution = (Calibration.solve (tapsAt warp)) |> Result.defaultWith failwith
        (Calibration.sizeCheck (945.0, 530.0) solution).Value

    let honest = check id
    Assert.Equal((0.0, 0.0, 0.0), (Math.Round(honest.WidthPct, 6), Math.Round(honest.HeightPct, 6), honest.RangeOffsetMm))
    Assert.True(honest.RigidRmsMm < 1e-6)
    let off = check far
    Assert.InRange(off.WidthPct, 1.5, 3.5)
    Assert.InRange(off.HeightPct, 0.3, 2.0)
    Assert.Equal(12.0, off.RangeOffsetMm)
    Assert.True(off.OffsetRmsMm < 0.2 && off.RigidRmsMm > 3.0, sprintf "%A" off)
    Assert.True(off.TopWidthMm.Value > off.BottomWidthMm.Value + 8.0)
    // no real size known, or too few taps: nothing to say
    Assert.True((Calibration.sizeCheck (0.0, 530.0) ((Calibration.solve (tapsAt id)) |> Result.defaultWith failwith)).IsNone)
