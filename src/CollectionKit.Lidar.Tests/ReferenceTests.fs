module CollectionKit.Lidar.Tests.ReferenceTests

open System
open System.IO
open Xunit
open CollectionKit.Lidar

let settings = ReferenceSettings.defaults

/// lidar angles counter-clockwise as the visitor sees them, zero pointing down: plane angle = lidar angle
let mount = { ZeroAngleDeg = 0.0; Clockwise = false }

/// the screen of the shop window, 1,4 to 1,9 m under the sensor
let surfaces = [ TouchTests.screen ]

/// A room as the scan plane cuts it: walls at x = -2000 and 2500, a lintel at y = -400, the
/// pavement at y = 3200, and optionally a box standing on the pavement.
let roomDistance (box: bool) (sx: float, sy: float) (dirX: float, dirY: float) =
    let hits =
        [ if dirX > 1e-9 then (2500.0 - sx) / dirX
          if dirX < -1e-9 then (-2000.0 - sx) / dirX
          if dirY > 1e-9 then (3200.0 - sy) / dirY
          if dirY < -1e-9 then (-400.0 - sy) / dirY
          // the box: its top at y = 2600, between x = 600 and 1500
          if box && dirY > 1e-9 then
              let t = (2600.0 - sy) / dirY
              let x = sx + t * dirX
              if x >= 600.0 && x <= 1500.0 then t ]

    hits |> List.filter (fun t -> t > 0.0) |> List.min

/// Scans of that room from a sensor at (sx, sy), turned `rho` degrees clockwise as the visitor sees it
let scansOf (box: bool) (sx: float, sy: float) (rho: float) (count: int) : Scan list =
    let step = 0.169 // 900 rpm

    [ for k in 0 .. count - 1 ->
          { Seq = int64 k
            RateHz = 15.0
            Nodes =
              [| for i in 0 .. int (360.0 / step) - 1 do
                     let angle = float i * step
                     // turning the sensor clockwise swings its beams clockwise: the plane angle drops
                     let theta = (angle - rho) * Math.PI / 180.0
                     let d = roomDistance box (sx, sy) (Math.Sin theta, Math.Cos theta)
                     let noise = float ((i * 7919 + k * 104729) % 11) - 5.0 // +/- 5 mm, repeatable
                     { AngleDeg = float32 angle; DistMm = float32 (d + noise); Quality = 50uy } |] } ]

let profileOf (m: Mount) (scans: Scan list) : Profile =
    let builder = ProfileBuilder settings
    for s in scans do builder.Add(s, m, surfaces)
    builder.Complete()

let reference = profileOf mount (scansOf false (0.0, 0.0) 0.0 20)
let compare current = Reference.compare settings mount surfaces reference current

[<Fact>]
let ``the same room a little later: the sensor is where it was`` () =
    let r = compare (profileOf mount (scansOf false (0.0, 0.0) 0.0 20 |> List.map (fun s -> { s with Seq = s.Seq + 50L })))
    Assert.Equal(InPlace, r.State)
    Assert.True(r.TouchErrorMm < 3.0, $"{r.TouchErrorMm} mm")
    Assert.True(r.Matched > 0.95)
    Assert.Contains("is where it was", Reference.describe r)

[<Fact>]
let ``a sensor that turned is measured in degrees and in what it does to a touch`` () =
    let r = compare (profileOf mount (scansOf false (0.0, 0.0) 1.5 20))
    Assert.Equal(Moved, r.State)
    Assert.InRange(r.RotationDeg, 1.4, 1.6)
    Assert.True(sqrt (r.DxMm ** 2.0 + r.DyMm ** 2.0) < 6.0, $"shift {r.DxMm} {r.DyMm}")
    // 1,5 degrees at the far corner of the screen, 1,95 m away: about 5 cm beside the target
    Assert.InRange(r.TouchErrorMm, 42.0, 60.0)
    Assert.Contains("THE SENSOR HAS MOVED", Reference.describe r)
    Assert.Contains("clockwise", Reference.describe r)
    Assert.InRange((compare (profileOf mount (scansOf false (0.0, 0.0) -1.5 20))).RotationDeg, -1.6, -1.4)

[<Fact>]
let ``a sensor that slid along its bracket is measured in millimetres`` () =
    let r = compare (profileOf mount (scansOf false (25.0, -12.0) 0.0 20))
    Assert.Equal(Moved, r.State)
    Assert.InRange(r.DxMm, 22.0, 28.0)
    Assert.InRange(r.DyMm, -15.0, -9.0)
    Assert.InRange(r.RotationDeg, -0.1, 0.1)
    Assert.InRange(r.TouchErrorMm, 24.0, 32.0)

[<Fact>]
let ``a nudge inside the tolerance is no alarm, a hard knock is still recognised`` () =
    let nudge = compare (profileOf mount (scansOf false (3.0, 1.0) 0.2 20))
    Assert.Equal(InPlace, nudge.State)
    Assert.InRange(nudge.TouchErrorMm, 3.0, 14.0)
    let knock = compare (profileOf mount (scansOf false (10.0, 0.0) 10.0 20))
    Assert.Equal(Moved, knock.State)
    Assert.InRange(knock.RotationDeg, 9.7, 10.3)
    Assert.True(knock.Matched > 0.8)

[<Fact>]
let ``something new in the room does not move the sensor, another room is not recognised`` () =
    let withBox = compare (profileOf mount (scansOf true (0.0, 0.0) 0.0 20))
    Assert.Equal(InPlace, withBox.State)
    Assert.InRange(withBox.Matched, 0.7, 0.97) // the box is not in the reference, the rest is
    Assert.True(withBox.TouchErrorMm < 4.0)
    // a corridor instead of the room
    let corridor : Profile = [| for i in 0..1439 -> (float i + 0.5) * 0.25, 700.0 + 300.0 * Math.Sin(float i / 40.0) |]
    let lost = compare corridor
    Assert.Equal(Unrecognised, lost.State)
    Assert.Contains("DO NOT MATCH THE REFERENCE", Reference.describe lost)

[<Fact>]
let ``the profile keeps what stands still and leaves the screen out`` () =
    let scans = scansOf false (0.0, 0.0) 0.0 20
    let profile = profileOf mount scans
    Assert.InRange(profile.Length, 1300, 1440)
    // nothing of it lies inside the surface or its margin
    Assert.True(profile |> Array.forall (fun p -> let x, y = Reference.toPlane mount p in not (TouchTests.screen.Roi.Contains(x, y))))
    // a hand in the plane: inside the surface, so not in the profile
    let hand = scans |> List.map (fun s -> { s with Nodes = s.Nodes |> Array.map (fun n -> if abs (n.AngleDeg - 2f) < 1f then { n with DistMm = 1600f } else n) })
    Assert.Equal(profile.Length, (profileOf mount hand).Length + (profile |> Array.filter (fun (a, _) -> abs (a - 2.0) < 1.0) |> Array.length))
    // a direction that jumps about (a door, a curtain) is not static
    let flapping = scans |> List.mapi (fun k s -> { s with Nodes = s.Nodes |> Array.map (fun n -> if abs (n.AngleDeg - 90f) < 3f && k % 2 = 0 then { n with DistMm = n.DistMm - 400f } else n) })
    Assert.Empty(profileOf mount flapping |> Array.filter (fun (a, _) -> abs (a - 90.0) < 2.9))

// ── the real sensor: two recordings of the same desk, seconds apart ───────────────────────

let recorded (name: string) (turn: float32) =
    snd (CapsuleTests.decode (CapsuleTests.fixture name) 4096)
    |> List.map (fun s -> { s with Nodes = s.Nodes |> Array.map (fun n -> { n with AngleDeg = (n.AngleDeg - turn + 360f) % 360f }) })

[<Theory>]
[<InlineData(true)>]
[<InlineData(false)>]
let ``real noise is not a move, and a real profile turned by a known angle is`` (clockwise: bool) =
    let desk = { ZeroAngleDeg = 0.0; Clockwise = clockwise }
    let real m scans = let b = ProfileBuilder settings in (for s in scans do b.Add(s, m, [])); b.Complete()
    let stored = real desk (recorded "s3_ultradense_600rpm.bin" 0f)
    Assert.True(stored.Length > 300, $"{stored.Length} stable bins")
    let later = Reference.compare settings desk [] stored (real desk (recorded "s3_denseboost_600rpm.bin" 0f))
    Assert.Equal(InPlace, later.State)
    Assert.True(later.TouchErrorMm < 6.0, $"{later.TouchErrorMm} mm from noise alone")
    Assert.True(later.Matched > 0.8, $"{later.Matched} matched")
    // every feature shows up 1,5 degrees earlier in lidar angle: the sensor turned 1,5 degrees in its
    // own positive direction, which is clockwise for the visitor only when the mount says so
    let turned = Reference.compare settings desk [] stored (real desk (recorded "s3_denseboost_600rpm.bin" 1.5f))
    Assert.InRange(turned.RotationDeg * (if clockwise then 1.0 else -1.0), 1.35, 1.65)
    Assert.True(turned.Matched > 0.8)

// ── the file and the monitor ──────────────────────────────────────────────────────────────

let tempPath () =
    let dir = Path.Combine(Path.GetTempPath(), "collectionkit-lidar-tests", Guid.NewGuid().ToString "N")
    Directory.CreateDirectory dir |> ignore
    Path.Combine(dir, "lidar.reference.json")

[<Fact>]
let ``a reference survives the disk, and a broken file says so instead of passing for none`` () =
    let path = tempPath ()
    Assert.Equal(Ok None, ReferenceStore.load path)
    Assert.Equal(Ok(), ReferenceStore.save path reference)

    match ReferenceStore.load path with
    | Ok(Some(profile, captured)) ->
        Assert.Equal(reference.Length, profile.Length)
        Assert.True(Array.forall2 (fun (a: float, d: float) (b, e) -> abs (a - b) < 0.001 && abs (d - e) < 0.06) reference profile)
        Assert.StartsWith("20", captured)
    | other -> failwithf "%A" other

    File.WriteAllText(path, "{ not json")
    Assert.True((ReferenceStore.load path) |> Result.isError)
    Assert.Equal("lidar.reference.json", Path.GetFileName(ReferenceStore.pathFor @"C:\x\lidar.json"))

[<Fact>]
let ``no reference, capture one, then notice the sensor turning`` () =
    let path = tempPath ()
    let quick = { settings with WindowSeconds = 1.0 }
    let monitor = ReferenceMonitor(quick, path)

    let feed (start: float) (scans: Scan list) =
        scans |> List.mapi (fun i s -> monitor.Add(start + float i / 15.0, s, mount, surfaces)) |> List.choose id

    let first = feed 0.0 (scansOf false (0.0, 0.0) 0.0 20)
    Assert.Equal(NoReference, (fst first.Head).State)
    Assert.Contains("no reference yet", Reference.describe (fst first.Head))
    monitor.RequestCapture "asked on the live view"
    Assert.True monitor.CapturePending
    let captured = feed 10.0 (scansOf false (0.0, 0.0) 0.0 20)
    Assert.Single captured |> ignore
    Assert.Equal(Some "asked on the live view", snd captured.Head)
    Assert.True(File.Exists path)
    Assert.False monitor.CapturePending
    let still, _ = List.last (feed 11.4 (scansOf false (0.0, 0.0) 0.0 20))
    Assert.Equal(InPlace, still.State)
    // the window in which it happens mixes before and after; the one after that is clear about it
    let after = feed 12.8 (scansOf false (0.0, 0.0) 2.0 40)
    let turned, _ = List.last after
    Assert.Equal(Moved, turned.State)
    Assert.InRange(turned.RotationDeg, 1.9, 2.1)
    // a new process finds the reference on disk
    let again = ReferenceMonitor(quick, path)
    Assert.True again.Reference.IsSome
    Assert.Equal(None, again.LoadError)
