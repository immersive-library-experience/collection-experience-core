module CollectionKit.Lidar.Tests.StreamTests

open System
open System.IO
open Xunit
open CollectionKit.Lidar

let screen =
    { Name = "scherm"
      Roi = { XMin = -500.0; XMax = 500.0; YMin = 1000.0; YMax = 1500.0 }
      Calibration = None
      PictureMm = None
      OscTargets = [ "127.0.0.1", 7401 ] }

let surfaces = [ screen ]
let settings = StreamSettings.defaults
let coast = Glide.coastScans TrackerSettings.defaults

let event (phase: Phase) (id: int) (x: float) (y: float) : PointerEvent =
    let u, v = Geometry.toSurface screen x y
    { Phase = phase; Id = id; Surface = "scherm"; X = x; Y = y; U = u; V = v }

/// A finger as the tracker reports it, once per revolution, and the stream's moves at 60 Hz in
/// between. `finger time` = Some position while it is on the glass; the tracker's up comes
/// `releaseScans + 1` revolutions after the last measurement, like the real one.
let run (streamSettings: StreamSettings) (scanHz: float) (seconds: float) (finger: float -> (float * float) option) : (float * PointerEvent) list =
    let interval = 1.0 / scanHz
    let tick = 1.0 / 60.0
    let out = ResizeArray<float * PointerEvent>()
    let mutable state = Glide.empty
    let mutable down = false
    let mutable missed = 0
    let mutable last = 0.0, 0.0
    let mutable nextScan = 0.0
    let mutable time = 0.0

    while time <= seconds do
        if time >= nextScan - 1e-9 then
            let events =
                match finger nextScan with
                | Some(x, y) ->
                    missed <- 0
                    last <- x, y

                    if down then [ event Move 1 x y ]
                    else
                        down <- true
                        [ event Down 1 x y ]
                | None when down ->
                    missed <- missed + 1

                    if missed > TrackerSettings.defaults.ReleaseScans then
                        down <- false
                        [ event Up 1 (fst last) (snd last) ]
                    else
                        []
                | None -> []

            let next, sent = Glide.measure streamSettings coast surfaces nextScan interval events state
            state <- next
            for e in sent do out.Add(nextScan, e)
            nextScan <- nextScan + interval

        let next, sent = Glide.tick streamSettings coast surfaces time state
        state <- next
        for e in sent do out.Add(time, e)
        time <- time + tick

    List.ofSeq out

let moves (log: (float * PointerEvent) list) = log |> List.filter (fun (_, e) -> e.Phase = Move)

[<Fact>]
let ``a steady drag at ten revolutions a second comes out as even steps, not as a staircase`` () =
    let speed = 300.0 // mm/s
    let log = run settings 10.0 2.0 (fun t -> Some(-400.0 + speed * t, 1250.0))
    let steady = moves log |> List.filter (fun (t, _) -> t > 0.4)
    let steps = steady |> List.pairwise |> List.map (fun ((_, a), (_, b)) -> b.X - a.X)
    // the finger travels 5 mm per sixtieth of a second, and 30 mm per revolution
    Assert.True(steps.Length > 80, $"{steps.Length} moves")
    Assert.True(List.max steps < 7.0, $"largest step {List.max steps:F1} mm")
    Assert.True(List.min steps > 3.0, $"smallest step {List.min steps:F1} mm")
    // half a revolution behind the clock: about 15 mm behind the finger
    let t, e = List.last steady
    let behind = (-400.0 + speed * t) - e.X
    Assert.InRange(behind, 8.0, 22.0)

[<Fact>]
let ``reading a full revolution behind never overshoots a finger that stops`` () =
    let stopAt = 1.0
    let rest = -400.0 + 300.0 * stopAt
    let log = run { settings with DelayScans = 1.0 } 10.0 2.0 (fun t -> Some(-400.0 + 300.0 * min t stopAt, 1250.0))
    let furthest = moves log |> List.map (fun (_, e) -> e.X) |> List.max
    Assert.True(furthest <= rest + 0.5, $"went {furthest - rest:F1} mm past the finger")
    let _, final = moves log |> List.last
    Assert.InRange(final.X, rest - 1.0, rest + 1.0)

[<Fact>]
let ``running ahead overshoots a stop by at most what it was ahead, and comes back`` () =
    let stopAt = 1.0
    let rest = -400.0 + 300.0 * stopAt
    let log = run { settings with DelayScans = 0.0 } 10.0 2.0 (fun t -> Some(-400.0 + 300.0 * min t stopAt, 1250.0))
    let furthest = moves log |> List.map (fun (_, e) -> e.X) |> List.max
    // one revolution of travel is 30 mm
    Assert.True(furthest <= rest + 31.0, $"went {furthest - rest:F1} mm past the finger")
    let _, final = moves log |> List.last
    Assert.InRange(final.X, rest - 1.0, rest + 1.0)

[<Fact>]
let ``a finger that lifts while moving is still moving just before its up, so the consumer can flick`` () =
    let speed = 300.0
    let liftAt = 1.0
    let log = run settings 10.0 2.0 (fun t -> if t <= liftAt + 1e-9 then Some(-400.0 + speed * t, 1250.0) else None)
    let upTime, up = log |> List.find (fun (_, e) -> e.Phase = Up)
    let lastTime, lastMove = moves log |> List.filter (fun (t, _) -> t <= upTime) |> List.last
    // the Explorer only flicks when the last move is less than 0.1 s before the up
    Assert.True(upTime - lastTime < 0.05, $"the last move came {upTime - lastTime:F3} s before the up")
    // and takes the speed from the moves before it
    let recent = moves log |> List.filter (fun (t, _) -> t > upTime - 0.1 && t <= upTime)
    let (t0, a), (t1, b) = List.head recent, List.last recent
    Assert.InRange((b.X - a.X) / (t1 - t0), speed * 0.8, speed * 1.2)
    // nothing jumps at the release
    Assert.Equal(lastMove.X, up.X, 3)
    Assert.Equal(lastMove.U, up.U, 5)

[<Fact>]
let ``the tracker alone gives the consumer no move in the last tenth of a second before the up`` () =
    // the reason for the coasting above, pinned down: at 10 revolutions a second the up follows
    // the last measurement by three revolutions
    let interval = 0.1
    let lastMeasurement = 1.0
    let up = lastMeasurement + float (TrackerSettings.defaults.ReleaseScans + 1) * interval
    Assert.True(up - lastMeasurement > 0.1)

[<Fact>]
let ``a tap stays a tap: no moves, and the up where the down was`` () =
    let log = run settings 10.0 1.0 (fun t -> if t < 0.25 then Some(120.0, 1300.0) else None)
    Assert.Empty(moves log)
    let _, down = log |> List.find (fun (_, e) -> e.Phase = Down)
    let _, up = log |> List.find (fun (_, e) -> e.Phase = Up)
    Assert.Equal(down.X, up.X, 6)
    Assert.Equal(down.V, up.V, 6)

[<Fact>]
let ``a pointer nobody measures any more is let go`` () =
    let state, _ = Glide.measure settings coast surfaces 0.0 0.1 [ event Down 7 0.0 1200.0 ] Glide.empty
    let state, early = Glide.tick settings coast surfaces 0.5 state
    Assert.Empty early
    Assert.False state.Pointers.IsEmpty
    let state, late = Glide.tick settings coast surfaces 2.0 state
    Assert.Equal<Phase list>([ Up ], late |> List.map (fun e -> e.Phase))
    Assert.True state.Pointers.IsEmpty

[<Fact>]
let ``two fingers each keep their own course`` () =
    let mutable state = Glide.empty
    let out = ResizeArray<PointerEvent>()

    for k in 0..10 do
        let t = float k * 0.1
        let phase = if k = 0 then Down else Move
        let next, sent = Glide.measure settings coast surfaces t 0.1 [ event phase 1 (-300.0 + 200.0 * t) 1100.0; event phase 2 (300.0 - 200.0 * t) 1400.0 ] state
        state <- next
        out.AddRange sent

        for j in 0..5 do
            let next, sent = Glide.tick settings coast surfaces (t + float j / 60.0) state
            state <- next
            out.AddRange sent

    let xs id = out |> Seq.filter (fun e -> e.Id = id && e.Phase = Move) |> Seq.map (fun e -> e.X) |> List.ofSeq
    Assert.True(xs 1 |> List.pairwise |> List.forall (fun (a, b) -> b >= a), "finger 1 goes right")
    Assert.True(xs 2 |> List.pairwise |> List.forall (fun (a, b) -> b <= a), "finger 2 goes left")
    Assert.True(out |> Seq.filter (fun e -> e.Id = 2) |> Seq.forall (fun e -> abs (e.Y - 1400.0) < 0.01))

[<Fact>]
let ``moves carry the surface coordinates of where the pointer is shown`` () =
    let log = run settings 10.0 1.0 (fun t -> Some(-400.0 + 300.0 * t, 1250.0))
    let _, e = moves log |> List.last
    Assert.Equal((e.X - screen.Roi.XMin) / (screen.Roi.XMax - screen.Roi.XMin), e.U, 6)
    Assert.Equal(0.5, e.V, 6)

[<Fact>]
let ``the stream section is read, and says so when it is absent or wrong`` () =
    let example = File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "lidar.example.json"))
    let log = ResizeArray<string>()

    match Config.parse example log.Add with
    | Ok c ->
        Assert.Equal(60.0, c.Stream.RateHz)
        Assert.Equal(0.5, c.Stream.DelayScans)
        Assert.Empty log
    | Error errors -> failwithf "%A" errors

    let without = Text.Json.Nodes.JsonNode.Parse(example).AsObject()
    without.Remove "stream" |> ignore

    match Config.parse (without.ToJsonString()) log.Add with
    | Ok c ->
        Assert.Equal(StreamSettings.defaults, c.Stream)
        Assert.Contains(log, fun line -> line.Contains "stream absent")
    | Error errors -> failwithf "%A" errors

    without["stream"] <- Text.Json.Nodes.JsonNode.Parse """{ "rateHz": 5, "delayScans": 0.5, "blendMs": 60 }"""

    match Config.parse (without.ToJsonString()) ignore with
    | Ok _ -> failwith "5 moves per second is slower than the lidar itself"
    | Error errors -> Assert.Contains(errors, fun e -> e.Contains "stream.rateHz")

[<Fact>]
let ``the stream thread fills the time between the revolutions with moves, in order`` () =
    use listener = new Net.Sockets.UdpClient(Net.IPEndPoint(Net.IPAddress.Loopback, 0))
    let port = (listener.Client.LocalEndPoint :?> Net.IPEndPoint).Port
    let target = { screen with OscTargets = [ "127.0.0.1", port ] }
    use osc = new OscSender()
    let clock = Diagnostics.Stopwatch.StartNew()
    let stream = new PointerStream(osc, (fun () -> clock.Elapsed.TotalSeconds))

    // a finger at 300 mm/s, measured ten times a second for a second, then the tracker's up
    for k in 0..10 do
        let x = -400.0 + 30.0 * float k
        stream.Measure(settings, TrackerSettings.defaults, [ target ], 0.1, [ event (if k = 0 then Down else Move) 1 x 1250.0 ])
        Threading.Thread.Sleep 100

    Threading.Thread.Sleep 300
    stream.Measure(settings, TrackerSettings.defaults, [ target ], 0.1, [ event Up 1 -100.0 1250.0 ])
    Threading.Thread.Sleep 50
    (stream :> IDisposable).Dispose()

    let addresses = ResizeArray<string>()

    while listener.Available > 0 do
        let mutable from = Net.IPEndPoint(Net.IPAddress.Any, 0)
        let datagram = listener.Receive &from
        addresses.Add(Text.Encoding.ASCII.GetString(datagram, 0, Array.IndexOf(datagram, 0uy)))

    Assert.Equal("/pointer/down", addresses[0])
    Assert.Equal("/pointer/up", addresses[addresses.Count - 1])
    let moveCount = addresses |> Seq.filter (fun a -> a = "/pointer/move") |> Seq.length
    // 1.3 s of travel at 60 moves a second; a busy machine may drop some, the lidar alone gives 10
    Assert.True(moveCount > 40, $"{moveCount} moves")
    Assert.Equal(int64 moveCount, stream.Moves)

[<Fact>]
let ``a surface with two targets sends every event to both, so a second consumer can share the lidar`` () =
    use first = new Net.Sockets.UdpClient(Net.IPEndPoint(Net.IPAddress.Loopback, 0))
    use second = new Net.Sockets.UdpClient(Net.IPEndPoint(Net.IPAddress.Loopback, 0))
    let portOf (l: Net.Sockets.UdpClient) = (l.Client.LocalEndPoint :?> Net.IPEndPoint).Port
    let target = { screen with OscTargets = [ "127.0.0.1", portOf first; "127.0.0.1", portOf second ] }
    use osc = new OscSender()
    let clock = Diagnostics.Stopwatch.StartNew()
    let stream = new PointerStream(osc, (fun () -> clock.Elapsed.TotalSeconds))

    stream.Measure(settings, TrackerSettings.defaults, [ target ], 0.1, [ event Down 1 0.0 1250.0 ])
    Threading.Thread.Sleep 50
    stream.Measure(settings, TrackerSettings.defaults, [ target ], 0.1, [ event Up 1 0.0 1250.0 ])
    Threading.Thread.Sleep 50
    (stream :> IDisposable).Dispose()

    let addresses (l: Net.Sockets.UdpClient) =
        [ while l.Available > 0 do
              let mutable from = Net.IPEndPoint(Net.IPAddress.Any, 0)
              let datagram = l.Receive &from
              Text.Encoding.ASCII.GetString(datagram, 0, Array.IndexOf(datagram, 0uy)) ]

    for listener in [ first; second ] do
        let seen = addresses listener
        Assert.Contains("/pointer/down", seen)
        Assert.Contains("/pointer/up", seen)
