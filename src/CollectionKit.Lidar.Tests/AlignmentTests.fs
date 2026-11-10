module CollectionKit.Lidar.Tests.AlignmentTests

open System
open Xunit
open CollectionKit.Lidar

let settings = { AlignmentSettings.defaults with WindowSeconds = 2.0 }

/// 42 inch picture, the sensor sitting on top of the screen (the desk set-up of 17-09-2026)
let desk = { TouchTests.screen with Roi = { XMin = -465.0; XMax = 465.0; YMin = 20.0; YMax = 550.0 } }
let deskMount = { ZeroAngleDeg = 0.0; Clockwise = true }

let point x y : PlanePoint = { X = x; Y = y; Theta = 0.0; Quality = 50uy }

/// one verdict from a list of scans (each a list of points), fifteen scans a second
let verdict (surfaces: Surface list) (scans: PlanePoint list list) =
    let monitor = AlignmentMonitor(settings, surfaces)
    scans |> List.mapi (fun i points -> monitor.Add(float i / 15.0, Array.ofList points)) |> List.choose id |> List.concat

[<Fact>]
let ``the recording of the tilted sensor is recognised: static returns spread over the screen, from y 300 down`` () =
    // fixtures/s3_tilted_plane_900rpm.bin: the scan plane ran into the front of the screen. The real
    // pattern is patchy, not a dense band; what gives it away is the spread over the whole width.
    let _, scans = CapsuleTests.decode (CapsuleTests.fixture "s3_tilted_plane_900rpm.bin") 4096
    let reports = verdict [ desk ] (scans |> List.map (fun s -> List.ofArray (Blobs.foreground deskMount [ desk ] TrackerSettings.defaults s)))
    let r = reports.Head
    Assert.Equal(TouchesSurface, r.State)
    Assert.True(r.StaticPerTurn > 100.0, $"{r.StaticPerTurn} static returns per turn")
    Assert.InRange(r.SectorsX, 7, 8)
    Assert.InRange(r.Extent.YMin, 270.0, 340.0) // "from which height": the plane met the screen about 300 mm down
    Assert.InRange(r.Extent.YMax, 520.0, 575.0)
    Assert.Contains("SPREAD OVER THE SCREEN", Alignment.describe r)
    Assert.Contains("tilted", Alignment.describe r)

[<Fact>]
let ``the part of that same recording the plane did not touch is clear`` () =
    let upperHalf = { desk with Roi = { desk.Roi with YMin = 100.0; YMax = 290.0 } }
    let _, scans = CapsuleTests.decode (CapsuleTests.fixture "s3_tilted_plane_900rpm.bin") 4096
    let reports = verdict [ upperHalf ] (scans |> List.map (fun s -> List.ofArray (Blobs.foreground deskMount [ upperHalf ] TrackerSettings.defaults s)))
    Assert.Equal(Clear, reports.Head.State)
    Assert.Equal(0.0, reports.Head.StaticPerTurn)

[<Fact>]
let ``an object is a patch in one place, with its position`` () =
    let cup = [ for dx in 0.0 .. 5.0 .. 60.0 -> point (200.0 + dx) 480.0 ]
    let r = (verdict [ desk ] (List.replicate 40 cup)).Head
    Assert.Equal(Objects, r.State)
    Assert.InRange(r.SectorsX, 1, 2)
    Assert.InRange(r.Extent.XMin, 185.0, 200.0)
    Assert.InRange(r.Extent.XMax, 260.0, 290.0)
    Assert.Contains("something stands in the scan plane", Alignment.describe r)

[<Fact>]
let ``a finger that moves is not static, a hand that rests for the whole window is an object`` () =
    let moving = [ for i in 0..39 -> [ point (-300.0 + float i * 15.0) 300.0; point (-296.0 + float i * 15.0) 300.0 ] ]
    Assert.Equal(Clear, (verdict [ desk ] moving).Head.State)
    let resting = List.replicate 40 [ for dx in 0.0 .. 4.0 .. 40.0 -> point dx 300.0 ]
    Assert.Equal(Objects, (verdict [ desk ] resting).Head.State)
    // returns that come and go (rain, a flicker) stay under the static share
    let flicker = [ for i in 0..39 -> if i % 3 = 0 then [ point 0.0 300.0; point 4.0 300.0; point 8.0 300.0 ] else [] ]
    Assert.Equal(Clear, (verdict [ desk ] flicker).Head.State)

[<Fact>]
let ``a sensor turned sideways fills one side from top to bottom`` () =
    let side = [ for y in 40.0 .. 30.0 .. 540.0 do for x in [ -440.0; -400.0 ] -> point x y ]
    let r = (verdict [ desk ] (List.replicate 40 side)).Head
    Assert.Equal(TouchesSurface, r.State)
    Assert.InRange(r.SectorsY, 7, 8)
    Assert.InRange(r.SectorsX, 1, 1)

[<Fact>]
let ``each surface gets its own verdict, and a window needs its time`` () =
    let left = { desk with Name = "links"; Roi = { XMin = -1005.0; XMax = -75.0; YMin = 20.0; YMax = 550.0 } }
    let right = { desk with Name = "rechts"; Roi = { XMin = 75.0; XMax = 1005.0; YMin = 20.0; YMax = 550.0 } }
    let scan = [ for x in -1000.0 .. 20.0 .. -80.0 -> point x 500.0 ]
    let monitor = AlignmentMonitor(settings, [ left; right ])
    Assert.True((monitor.Add(0.0, Array.ofList scan)).IsNone)
    Assert.True((monitor.Add(1.0, Array.ofList scan)).IsNone)
    let reports = verdict [ left; right ] (List.replicate 40 scan)
    Assert.Equal<(string * AlignmentState) list>([ "links", TouchesSurface; "rechts", Clear ], reports |> List.take 2 |> List.map (fun r -> r.Surface, r.State))

[<Fact>]
let ``the first verdict is always spoken, a change only when it holds, the alarm once per episode`` () =
    let announcer = AlignmentAnnouncer { settings with AlarmAfterSeconds = 25.0 }
    let report state = { Surface = "scherm"; State = state; StaticPerTurn = 50.0; Extent = desk.Roi; SectorsX = 8; SectorsY = 4; Cells = []; CellMm = 25.0 }
    let note time state = announcer.Note(time, report state)
    Assert.Equal((true, false), note 0.0 Clear) // say it when all is well too: silence would mean "did not run"
    Assert.Equal((false, false), note 10.0 Clear)
    Assert.Equal((false, false), note 20.0 Objects) // a hand resting on the glass for one window
    Assert.Equal((false, false), note 30.0 Clear)
    Assert.Equal((false, false), note 40.0 TouchesSurface)
    Assert.Equal((true, false), note 50.0 TouchesSurface) // held for two windows: now it is news
    Assert.Equal((false, false), note 60.0 TouchesSurface)
    Assert.Equal((false, true), note 70.0 TouchesSurface) // blocked since 40: 25 s have passed, the alarm goes out
    Assert.Equal((false, false), note 80.0 TouchesSurface) // ... once
    Assert.Equal((false, false), note 90.0 Clear)
    Assert.Equal((true, false), note 100.0 Clear) // recovered, and that is news again
    Assert.Equal((false, false), note 110.0 Objects)
    Assert.Equal((true, false), note 120.0 Objects)
    Assert.Equal((false, true), note 140.0 Objects) // a new episode gets its own alarm
