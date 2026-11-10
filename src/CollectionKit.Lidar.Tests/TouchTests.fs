module CollectionKit.Lidar.Tests.TouchTests

open System
open Xunit
open CollectionKit.Lidar

let settings = TrackerSettings.defaults

/// a 42 inch screen centred under the sensor, as in lidar.example.json
let screen =
    { Name = "scherm"
      Roi = { XMin = -465.0; XMax = 465.0; YMin = 1360.0; YMax = 1890.0 }
      Calibration = None
      PictureMm = None
      OscTargets = [ "127.0.0.1", 7401 ] }

let mount = { ZeroAngleDeg = 180.0; Clockwise = false }

/// One revolution at `stepDeg` over empty air, except for round objects (x, y, radius in plane mm):
/// every beam that hits a disc returns the distance to its near side, like a finger in the plane.
let scanOf (stepDeg: float) (discs: (float * float * float) list) : Scan =
    let nodes =
        [| for i in 0 .. int (360.0 / stepDeg) - 1 do
               let angle = float i * stepDeg
               let theta = (angle - mount.ZeroAngleDeg) * Math.PI / 180.0
               let dx, dy = Math.Sin theta, Math.Cos theta

               let hit =
                   discs
                   |> List.choose (fun (cx, cy, r) ->
                       let along = cx * dx + cy * dy
                       let off2 = cx * cx + cy * cy - along * along
                       if along > 0.0 && off2 <= r * r then Some(along - sqrt (r * r - off2)) else None)
                   |> List.sort
                   |> List.tryHead

               { AngleDeg = float32 angle
                 DistMm = float32 (defaultArg hit 0.0)
                 Quality = 60uy } |]

    { Seq = 1L; Nodes = nodes; RateHz = 10.0 }

let stepOf (scan: Scan) = 360.0 / float scan.Nodes.Length

let blobsOf (scan: Scan) =
    Blobs.cluster settings (stepOf scan) (Blobs.foreground mount [ screen ] settings scan)

/// the same scan with some beams answering from somewhere else: `shift` gets the index of the
/// beam among those that hit something and its distance, and gives the distance to report
let withReturns (shift: int -> float32 -> float32) (scan: Scan) : Scan =
    let mutable hit = -1

    { scan with
        Nodes =
            scan.Nodes
            |> Array.map (fun n ->
                if n.DistMm > 0f then
                    hit <- hit + 1
                    { n with DistMm = shift hit n.DistMm }
                else
                    n) }

let detect (s: TrackerSettings) (scan: Scan) = Blobs.detect s (stepOf scan) (Blobs.foreground mount [ screen ] s scan)

let blob x y points = { X = x; Y = y; WidthMm = 12.0; Points = points; Quality = 60.0 }

/// feed a list of blob lists, one scan every 100 ms; all events with their scan number
let run (s: TrackerSettings) (surfaces: Surface list) (scans: Blob list list) =
    let mutable state = Tracker.initial
    let events = ResizeArray<int * PointerEvent>()

    scans
    |> List.iteri (fun i blobs ->
        let next, es = Tracker.step s surfaces (float i * 0.1) blobs state
        state <- next
        for e in es do events.Add((i, e)))

    state, List.ofSeq events

[<Fact>]
let ``the mount turns lidar angles into the visitor's millimetres`` () =
    let node angle dist = { AngleDeg = angle; DistMm = dist; Quality = 50uy }
    let at m n = match Geometry.toPlane m n with ValueSome p -> Math.Round(p.X, 1), Math.Round(p.Y, 1) | ValueNone -> nan, nan
    let down = { ZeroAngleDeg = 0.0; Clockwise = true }
    Assert.Equal((0.0, 1000.0), at down (node 0f 1000f))
    // clockwise as the visitor sees it: from "down" the beam swings to the visitor's LEFT
    Assert.Equal((-173.6, 984.8), at down (node 10f 1000f))
    Assert.Equal((173.6, 984.8), at { down with Clockwise = false } (node 10f 1000f))
    Assert.Equal((173.6, 984.8), at down (node 350f 1000f))
    Assert.Equal((-173.6, 984.8), at { ZeroAngleDeg = 180.0; Clockwise = true } (node 190f 1000f))
    Assert.True((Geometry.toPlane down (node 10f 0f)).IsNone) // no return

[<Fact>]
let ``surface coordinates come from the roi, or from the calibration, and are clamped`` () =
    Assert.Equal((0.5, 0.5), Geometry.toSurface screen 0.0 1625.0)
    Assert.Equal((0.0, 1.0), Geometry.toSurface screen -900.0 2500.0)
    let calibrated = { screen with Calibration = Some [| 0.001; 0.0; 0.5; 0.0; 0.002; -2.75 |] }
    let u, v = Geometry.toSurface calibrated 100.0 1625.0
    Assert.Equal((0.6, 0.5), (Math.Round(u, 6), Math.Round(v, 6)))

[<Fact>]
let ``a fingertip at two metres is one blob, close to where the finger is`` () =
    // 15 mm finger, 1,7 m under the sensor, at the S3's 10 Hz resolution
    let blobs, large = blobsOf (scanOf 0.1125 [ 200.0, 1700.0, 7.5 ])
    Assert.Empty large
    let b = Assert.Single blobs
    Assert.InRange(b.Points, 3, 6)
    Assert.InRange(b.WidthMm, 5.0, 16.0)
    Assert.InRange(b.X, 192.0, 208.0)
    Assert.InRange(b.Y, 1685.0, 1702.0) // the lidar sees the near side of the finger

[<Fact>]
let ``at 20 Hz the same fingertip still gives two returns`` () =
    let blobs, _ = blobsOf (scanOf 0.225 [ 200.0, 1700.0, 7.5 ])
    Assert.InRange((Assert.Single blobs).Points, 2, 3)

[<Fact>]
let ``raindrops, arms and everything outside the screen are not pointers`` () =
    let drop, _ = blobsOf (scanOf 0.1125 [ 0.0, 1500.0, 0.8 ]) // a single return
    Assert.Empty drop
    let arm, large = blobsOf (scanOf 0.1125 [ -100.0, 1600.0, 150.0 ])
    Assert.Empty arm
    Assert.Single large |> ignore
    let outside, _ = blobsOf (scanOf 0.1125 [ 900.0, 1600.0, 10.0; 0.0, 900.0, 10.0; 0.0, 2500.0, 10.0 ])
    Assert.Empty outside
    let two, _ = blobsOf (scanOf 0.1125 [ -60.0, 1600.0, 8.0; 60.0, 1600.0, 8.0 ])
    Assert.Equal(2, two.Length)

[<Fact>]
let ``a pointer needs two scans to come down, moves every scan, and goes up after three missed`` () =
    let finger = [ blob 100.0 1600.0 3 ]
    let _, events = run settings [ screen ] [ finger; finger; finger; []; []; []; [] ]
    Assert.Equal<(int * Phase) list>([ 1, Down; 2, Move; 5, Up ], events |> List.map (fun (i, e) -> i, e.Phase))
    Assert.True(events |> List.forall (fun (_, e) -> e.Id = 1 && e.Surface = "scherm"))
    let _, down = events.Head
    Assert.Equal((0.608, 0.453), (Math.Round(down.U, 3), Math.Round(down.V, 3)))

[<Fact>]
let ``a hand comes down at once, a one-scan flicker never does`` () =
    let _, hand = run settings [ screen ] [ [ blob 0.0 1600.0 8 ] ]
    Assert.Equal<Phase list>([ Down ], hand |> List.map (fun (_, e) -> e.Phase))
    let _, flicker = run settings [ screen ] [ [ blob 0.0 1600.0 2 ]; []; []; []; [] ]
    Assert.Empty flicker

[<Fact>]
let ``range noise stays inside the deadband, a real movement is followed`` () =
    let jitter = [ for dy in [ 0.0; 8.0; -7.0; 9.0; -8.0; 6.0 ] -> [ blob 100.0 (1600.0 + dy) 3 ] ]
    let _, held = run settings [ screen ] jitter
    Assert.Single(held |> List.map (fun (_, e) -> Math.Round(e.X), Math.Round(e.Y)) |> List.distinct) |> ignore
    let drag = [ for i in 0..8 -> [ blob (100.0 + float i * 20.0) 1600.0 3 ] ]
    let _, moved = run settings [ screen ] drag
    let xs = moved |> List.map (fun (_, e) -> e.X)
    Assert.True(List.last xs > 230.0, $"followed to {List.last xs}")
    Assert.True(xs |> List.pairwise |> List.forall (fun (a, b) -> b >= a))

[<Fact>]
let ``two fingers keep their ids, and a jump across the screen is a new pointer`` () =
    let scans = [ for i in 0..5 -> [ blob (-200.0 + float i * 10.0) 1500.0 3; blob (200.0 - float i * 10.0) 1700.0 3 ] ]
    let _, events = run settings [ screen ] scans
    let byId = events |> List.groupBy (fun (_, e) -> e.Id)
    Assert.Equal(2, byId.Length)
    for _, es in byId do
        Assert.True(es |> List.forall (fun (_, e) -> (e.Y < 1600.0) = ((snd es.Head).Y < 1600.0)))
    let _, jumped = run settings [ screen ] [ [ blob -300.0 1500.0 3 ]; [ blob -300.0 1500.0 3 ]; [ blob 300.0 1800.0 3 ]; [ blob 300.0 1800.0 3 ]; [ blob 300.0 1800.0 3 ] ]
    Assert.Equal<(int * Phase) list>([ 1, Down; 2, Down; 1, Up ], jumped |> List.filter (fun (_, e) -> e.Phase <> Move) |> List.map (fun (_, e) -> e.Id, e.Phase))

[<Fact>]
let ``something that never moves is an object: released once, then ignored until it leaves`` () =
    let quick = { settings with StuckSeconds = 1.0 }
    let leaf = [ blob 50.0 1800.0 3 ]
    let scans = List.replicate 30 leaf @ [ []; []; []; [] ] @ List.replicate 3 [ blob -100.0 1500.0 3 ]
    let state, events = run quick [ screen ] scans
    let marks = events |> List.filter (fun (_, e) -> e.Phase <> Move) |> List.map (fun (i, e) -> i, e.Id, e.Phase)
    Assert.Equal<(int * int * Phase) list>([ 1, 1, Down; 11, 1, Up; 35, 2, Down ], marks)
    Assert.Empty(events |> List.filter (fun (i, e) -> e.Id = 1 && i > 11))
    Assert.Equal(1, Tracker.active state)

[<Fact>]
let ``each screen gets its own pointers in its own coordinates, and releaseAll lets go`` () =
    let left = { screen with Name = "links"; Roi = { XMin = -1005.0; XMax = -75.0; YMin = 1360.0; YMax = 1890.0 } }
    let right = { screen with Name = "rechts"; Roi = { XMin = 75.0; XMax = 1005.0; YMin = 1360.0; YMax = 1890.0 }; OscTargets = [ "127.0.0.1", 7403 ] }
    let scans = List.replicate 2 [ blob -540.0 1625.0 3; blob 540.0 1625.0 3; blob 0.0 1625.0 3 ] // the third is on the mullion
    let state, events = run settings [ left; right ] scans
    let downs = events |> List.filter (fun (_, e) -> e.Phase = Down) |> List.map (fun (_, e) -> e.Surface, Math.Round(e.U, 2), Math.Round(e.V, 2)) |> List.sort
    Assert.Equal<(string * float * float) list>([ "links", 0.5, 0.5; "rechts", 0.5, 0.5 ], downs)
    let cleared, ups = Tracker.releaseAll state
    Assert.Equal(2, ups.Length)
    Assert.True(ups |> List.forall (fun e -> e.Phase = Up))
    Assert.Empty cleared.Tracks

// ── the nearest surface wins (lesson of the TU Delft wall) ────────────────────────────────

[<Fact>]
let ``a reflection behind a finger is dropped and does not cut the finger in two`` () =
    // a finger of 16 mm at 1.6 m: five beams at 0.1125 degrees. The middle one answers from 90 mm
    // further away, like a reflection in the glass
    let finger = scanOf 0.1125 [ 200.0, 1600.0, 8.0 ]
    let hits = finger.Nodes |> Array.filter (fun n -> n.DistMm > 0f) |> Array.length
    Assert.InRange(hits, 4, 6)
    let ghosted = finger |> withReturns (fun i d -> if i = hits / 2 then d + 90f else d)
    let d = detect settings ghosted
    Assert.Equal(1, d.Shadowed.Length)
    let blob = Assert.Single d.Blobs
    Assert.Equal(hits - 1, blob.Points)
    Assert.InRange(blob.X, 190.0, 210.0)
    Assert.InRange(blob.Y, 1585.0, 1600.0)
    Assert.Empty d.Rejected
    // counter-check: without the rule the ghost sits between the returns of the finger and cuts it up
    let off = detect { settings with ShadowWidthMm = 0.0 } ghosted
    Assert.Empty off.Shadowed
    Assert.True(off.Blobs.Length + off.Rejected.Length >= 3, sprintf "%A" off)

[<Fact>]
let ``a lone glint in front of a finger does not wipe the finger out`` () =
    let finger = scanOf 0.1125 [ 200.0, 1600.0, 8.0 ]
    // one beam answers from 150 mm nearer (still on the screen): a single return is not an object
    let d = detect settings (finger |> withReturns (fun i d -> if i = 0 then d - 150f else d))
    Assert.Empty d.Shadowed
    Assert.Single d.Blobs |> ignore
    let glint, reason = Assert.Single d.Rejected
    Assert.Equal(TooFewPoints, reason)
    Assert.Equal(1, glint.Points)

[<Fact>]
let ``two fingers side by side stay two fingers, however deep they are`` () =
    let d = detect settings (scanOf 0.1125 [ -100.0, 1450.0, 8.0; 100.0, 1800.0, 8.0 ])
    Assert.Equal(2, d.Blobs.Length)
    Assert.Empty d.Shadowed

[<Fact>]
let ``a hand is one pointer, at its fingertip: the knuckles that follow it through the plane are not a second one`` () =
    // a fingertip, and beside and below it the knuckles of the same hand crossing the plane too
    let hand = scanOf 0.1125 [ 0.0, 1500.0, 8.0; 22.0, 1572.0, 30.0 ]
    let d = detect settings hand
    let tip = Assert.Single d.Blobs
    Assert.InRange(tip.Y, 1490.0, 1500.0)
    Assert.InRange(tip.X, -8.0, 8.0)
    Assert.NotEmpty d.Shadowed
    // counter-check: without the rule the knuckles are a pointer of their own
    Assert.Equal(2, (detect { settings with ShadowWidthMm = 0.0 } hand).Blobs.Length)

[<Fact>]
let ``a finger that slants through the plane is where it is nearest to the sensor, not in its middle`` () =
    // one unbroken shape from the tip down along the finger, 70 mm deep as the sensor sees it
    let slanted = scanOf 0.1125 [ 0.0, 1500.0, 8.0; 9.0, 1517.0, 10.0; 20.0, 1538.0, 12.0; 33.0, 1562.0, 14.0 ]
    let tip = Assert.Single (detect settings slanted).Blobs
    Assert.InRange(tip.Y, 1490.0, 1512.0)
    // counter-check: the middle of everything that crosses the plane lies well down the finger
    let middle = Assert.Single (detect { settings with NearBandMm = 1000.0 } slanted).Blobs
    Assert.True(middle.Y > tip.Y + 12.0, sprintf "tip %A middle %A" tip middle)

[<Fact>]
let ``what answers from inside the sensor's own housing is not a finger`` () =
    // the S3 is 55.6 mm wide: 27.8 mm from its axis. It has no blind range (the S2 has: 50 mm), so
    // a finger 45 mm under it is still a finger
    Assert.Equal(30.0, settings.MinRangeMm)
    let desk = { screen with Roi = { XMin = -465.0; XMax = 465.0; YMin = 20.0; YMax = 550.0 } }
    let scan = scanOf 0.5 [ 0.0, 30.0, 8.0; 60.0, 45.0, 8.0; 100.0, 300.0, 8.0 ]
    let seen = Blobs.foreground mount [ desk ] settings scan
    Assert.True(seen |> Array.forall (fun p -> sqrt (p.X * p.X + p.Y * p.Y) >= 30.0), sprintf "%A" seen)
    Assert.True(seen |> Array.exists (fun p -> p.Y < 60.0 && p.X > 40.0)) // the finger at 45 mm under the sensor
    Assert.True(seen |> Array.exists (fun p -> p.Y > 200.0))
    let all = Blobs.foreground mount [ desk ] { settings with MinRangeMm = 0.0 } scan
    Assert.True(all |> Array.exists (fun p -> sqrt (p.X * p.X + p.Y * p.Y) < 28.0))

[<Fact>]
let ``off the surface the live views still know where a return lies`` () =
    Assert.Equal((0.5, 0.5), Geometry.onSurface screen 0.0 1625.0)
    let u, v = Geometry.onSurface screen 558.0 1307.0
    Assert.Equal((1.1, -0.1), (Math.Round(u, 3), Math.Round(v, 3)))
    Assert.Equal((1.0, 0.0), Geometry.toSurface screen 558.0 1307.0)

// ── the width of a finger does not shrink with the distance ───────────────────────────────

[<Fact>]
let ``the same finger measures the same width nearby and far away, whatever the sweep`` () =
    let room = { screen with Roi = { XMin = -600.0; XMax = 600.0; YMin = 100.0; YMax = 2500.0 } }
    let mutable single = []

    // a finger of 16 mm: 0.17 degrees per return is the S3 at 900 rpm, 0.225 at 1200
    for stepDeg in [ 0.1125; 0.17; 0.225 ] do
        for y in [ 250.0; 750.0; 1400.0; 2100.0 ] do
            let scan = scanOf stepDeg [ 0.0, y, 8.0 ]
            let d = Blobs.detect settings stepDeg (Blobs.foreground mount [ room ] settings scan)
            let step = Blobs.spacing stepDeg y

            if 16.0 / step >= 2.0 then
                // the sweep is fine enough for two returns at least: known to within one step at
                // that range, and never systematically too small
                let blob = Assert.Single d.Blobs
                Assert.InRange(blob.WidthMm, 16.0 - step - 1.0, 16.0 + step + 1.0)
            else
                // the price of a fast sweep far away: the finger may come back as ONE return, and one
                // return is no object. The finer sweep (600 rpm) is what a far corner wants
                single <- (stepDeg, y) :: single
                Assert.True(d.Blobs.Length = 1 || (d.Rejected |> List.exactlyOne |> snd) = TooFewPoints)

    Assert.Equal<(float * float) list>([ 0.225, 2100.0 ], single)

[<Fact>]
let ``reported 17-09: a finger in the far corner, seen in two returns, was refused as too narrow`` () =
    // 0.75 m from the sensor at 0.17 degrees per return: the returns lie 2.2 mm apart
    let corner = { screen with Roi = { XMin = -600.0; XMax = 600.0; YMin = 100.0; YMax = 900.0 } }
    let finger = scanOf 0.17 [ -480.0, 590.0, 8.0 ]
    // only the two returns in the middle of the finger come back (its flanks graze the beam)
    let hits = finger.Nodes |> Array.filter (fun n -> n.DistMm > 0f) |> Array.length
    let two = finger |> withReturns (fun i d -> if i = hits / 2 - 1 || i = hits / 2 then d else 0f)
    let d = Blobs.detect settings 0.17 (Blobs.foreground mount [ corner ] settings two)
    let blob = Assert.Single d.Blobs
    Assert.Equal(2, blob.Points)
    Assert.InRange(blob.WidthMm, 4.0, 5.0) // 2.2 between them, 2.2 for the step they stand for
    Assert.Empty d.Rejected
    // counter-check: measured from the first return to the last only, it is 2.2 mm and too narrow
    let bare = Blobs.detect settings 0.0 (Blobs.foreground mount [ corner ] settings two)
    Assert.Empty bare.Blobs
    Assert.Equal(TooNarrow, bare.Rejected |> List.exactlyOne |> snd)
    // one return stays no object, at any range
    let one = finger |> withReturns (fun i d -> if i = hits / 2 then d else 0f)
    Assert.Equal(TooFewPoints, (Blobs.detect settings 0.17 (Blobs.foreground mount [ corner ] settings one)).Rejected |> List.exactlyOne |> snd)
