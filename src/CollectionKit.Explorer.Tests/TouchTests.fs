module TouchTests

open Xunit
open CollectionKit.Explorer
open CollectionKit.Explorer.Touch

let private close (a: float32) (b: float32) = abs (a - b) < 1e-3f

/// Runs a script of (phase, id, x, y, time) through the engine, returning the final state
/// and every output in order.
let private run (script: (Phase * uint32 * float32 * float32 * float) list) =
    script
    |> List.fold (fun (state, outputs) (phase, id, x, y, t) ->
        let next, produced = step phase id x y t state
        next, outputs @ produced) (initial, [])

[<Fact>]
let ``a short still press is a tap`` () =
    let _, outputs = run [ Down, 1u, 100f, 100f, 0.0; Up, 1u, 100f, 100f, 0.2 ]
    Assert.Equal<Output list>([ Fingers 1; Tap(100f, 100f); Fingers 0 ], outputs)

[<Fact>]
let ``a slow drag pans and ends without tap or flick`` () =
    let moves = [ for i in 1 .. 10 -> Move, 1u, 100f + 5f * float32 i, 100f, 0.05 * float i ]
    let _, outputs = run ([ Down, 1u, 100f, 100f, 0.0 ] @ moves @ [ Up, 1u, 150f, 100f, 0.65 ])
    let pans = outputs |> List.filter (function Pan _ -> true | _ -> false)
    Assert.Equal(10, pans.Length)
    Assert.DoesNotContain(outputs, fun o -> match o with Tap _ | Flick _ | LongPress _ -> true | _ -> false)
    Assert.Equal(Fingers 0, List.last outputs)

[<Fact>]
let ``a fast release flicks with the last velocity`` () =
    let moves = [ for i in 1 .. 10 -> Move, 1u, 100f + 30f * float32 i, 100f, 0.01 * float i ]
    let _, outputs = run ([ Down, 1u, 100f, 100f, 0.0 ] @ moves @ [ Up, 1u, 400f, 100f, 0.105 ])
    let flick = outputs |> List.tryPick (function Flick(vx, vy) -> Some(vx, vy) | _ -> None)
    match flick with
    | Some(vx, vy) ->
        Assert.True(vx > flickMinSpeed, $"vx {vx} should exceed {flickMinSpeed}")
        Assert.True(close vy 0f)
    | None -> Assert.Fail "expected a Flick"
    Assert.DoesNotContain(outputs, fun o -> match o with Tap _ -> true | _ -> false)

[<Fact>]
let ``a still finger becomes a long press on the clock, and then no tap`` () =
    let s1, _ = step Down 1u 100f 100f 0.0 initial
    let s2, early = tick 0.3 s1
    Assert.Empty early
    let s3, late = tick 0.7 s2
    Assert.Equal<Output list>([ LongPress(100f, 100f) ], late)
    let _, again = tick 0.9 s3
    Assert.Empty again // fires once
    let _, up = step Up 1u 100f 100f 1.0 s3
    Assert.Equal<Output list>([ Fingers 0 ], up)

[<Fact>]
let ``a finger that moved does not long press`` () =
    let s1, _ = step Down 1u 100f 100f 0.0 initial
    let s2, _ = step Move 1u 130f 100f 0.1 s1
    let _, outputs = tick 0.8 s2
    Assert.Empty outputs

[<Fact>]
let ``pinch waits for both fingers of a frame, then zooms once`` () =
    let s, o = run [ Down, 1u, 100f, 100f, 0.0; Down, 2u, 200f, 100f, 0.0 ]
    Assert.Equal<Output list>([ Fingers 1; Fingers 2 ], o)
    // first finger of the frame: the other one reported 20 ms ago — neither same frame nor at rest
    let s1, first = step Move 1u 90f 100f 0.020 s
    Assert.Empty first
    // second finger, 1 ms later: the frame is complete — one symmetric zoom, no midpoint wobble
    let _, second = step Move 2u 210f 100f 0.021 s1
    match second with
    | [ Zoom(factor, cx, cy) ] ->
        Assert.True(close factor 1.2f, $"factor {factor}")
        Assert.True(close cx 150f && close cy 100f)
    | other -> Assert.Fail $"expected a single Zoom, got %A{other}"

[<Fact>]
let ``pinch against a resting finger acts immediately`` () =
    let s, _ = run [ Down, 1u, 100f, 100f, 0.0; Down, 2u, 200f, 100f, 0.0 ]
    // the other finger has been still for 50 ms: it is at rest, act on this one alone
    let _, outputs = step Move 1u 90f 100f 0.05 s
    let pan = outputs |> List.tryPick (function Pan(dx, dy) -> Some(dx, dy) | _ -> None)
    let zoom = outputs |> List.tryPick (function Zoom(f, _, _) -> Some f | _ -> None)
    Assert.True(pan.IsSome && close (fst pan.Value) -5f, "midpoint moved 5 px left")
    Assert.True(zoom.IsSome && close zoom.Value 1.1f, "distance grew 100 -> 110")

[<Fact>]
let ``lifting after a pinch never taps`` () =
    let s, _ = run [ Down, 1u, 100f, 100f, 0.0; Down, 2u, 200f, 100f, 0.0; Move, 1u, 90f, 100f, 0.05 ]
    let s1, upA = step Up 1u 90f 100f 0.1 s
    Assert.Equal<Output list>([ Fingers 1 ], upA)
    let _, upB = step Up 2u 200f 100f 0.15 s1   // never moved, held briefly — still not a tap
    Assert.Equal<Output list>([ Fingers 0 ], upB)


// ── /pointer/* from the lidar touch service (contract v0.3) ──────────────────────────────

let private msg address args = { Address = address; Args = args }

[<Fact>]
let ``pointer messages parse to a phase, an id above the touch ids and clamped coordinates`` () =
    Assert.Equal(Some(Down, 0x10003u, 0.25f, 0.5f), PointerInput.tryParse (msg "/pointer/down" [ OscInt 3; OscFloat 0.25f; OscFloat 0.5f ]))
    Assert.Equal(Some(Move, 0x10003u, 0f, 1f), PointerInput.tryParse (msg "/pointer/move" [ OscInt 3; OscFloat -0.2f; OscFloat 1.4f ]))
    Assert.Equal(Some(Up, 0x10003u, 1f, 0f), PointerInput.tryParse (msg "/pointer/up" [ OscFloat 3f; OscInt 1; OscInt 0 ]))
    Assert.Equal(None, PointerInput.tryParse (msg "/pointer/down" [ OscInt 3 ]))
    Assert.Equal(None, PointerInput.tryParse (msg "/intent/select" [ OscInt 3; OscFloat 0f; OscFloat 0f ]))

[<Fact>]
let ``a lidar tap through the glass is a tap, a drag pans`` () =
    let feed (script: (string * float32 * float32 * float) list) =
        script
        |> List.fold (fun (state, outputs) (address, u, v, t) ->
            match PointerInput.tryParse (msg address [ OscInt 1; OscFloat u; OscFloat v ]) with
            | Some(phase, id, u, v) ->
                let next, produced = step phase id (u * 1920f) (v * 1080f) t state
                next, outputs @ produced
            | None -> state, outputs) (initial, [])
    let _, tap = feed [ "/pointer/down", 0.5f, 0.5f, 0.0; "/pointer/move", 0.5f, 0.5f, 0.07; "/pointer/move", 0.5f, 0.5f, 0.14; "/pointer/up", 0.5f, 0.5f, 0.2 ]
    Assert.Equal<Output list>([ Fingers 1; Tap(960f, 540f); Fingers 0 ], tap)
    let _, drag = feed ([ "/pointer/down", 0.2f, 0.5f, 0.0 ] @ [ for i in 1..8 -> "/pointer/move", 0.2f + 0.02f * float32 i, 0.5f, 0.07 * float i ] @ [ "/pointer/up", 0.36f, 0.5f, 1.0 ])
    Assert.Equal(8, drag |> List.filter (function Pan _ -> true | _ -> false) |> List.length)
    Assert.DoesNotContain(drag, fun o -> match o with Tap _ -> true | _ -> false)

/// The lidar's finger, under its own rules: the stream jitters and the finger enters at a slant.
let private feedLidar (script: (Phase * float32 * float32 * float) list) =
    script
    |> List.fold (fun (state, outputs) (phase, x, y, t) ->
        let next, produced = stepWith lidar phase 0x10001u x y t state
        next, outputs @ produced) (initial, [])

[<Fact>]
let ``a lidar finger may wander a little and still tap, a finger on the glass may not`` () =
    // 60 Hz stream, 20 px of wobble around the landing point, back at the start on lift
    let wobble = [ for i in 1 .. 20 -> Move, 100f + 20f * sin (float32 i), 100f + 20f * cos (float32 i), 0.016 * float i ]
    let _, viaLidar = feedLidar ([ Down, 100f, 100f, 0.0 ] @ wobble @ [ Up, 104f, 98f, 0.4 ])
    Assert.Contains(viaLidar, fun o -> match o with Tap _ -> true | _ -> false)
    let asScreen = run ([ Down, 1u, 100f, 100f, 0.0 ] @ (wobble |> List.map (fun (p, x, y, t) -> p, 1u, x, y, t)) @ [ Up, 1u, 104f, 98f, 0.4 ]) |> snd
    Assert.DoesNotContain(asScreen, fun o -> match o with Tap _ -> true | _ -> false)

[<Fact>]
let ``a lidar finger that strays further is a drag, not a tap`` () =
    let _, outputs = feedLidar [ Down, 100f, 100f, 0.0; Move, 130f, 100f, 0.1; Move, 150f, 100f, 0.2; Up, 150f, 100f, 0.3 ]
    Assert.DoesNotContain(outputs, fun o -> match o with Tap _ -> true | _ -> false)

[<Fact>]
let ``a lidar finger held longer than a screen tap still taps, and a still one dwells`` () =
    let _, held = feedLidar [ Down, 100f, 100f, 0.0; Move, 102f, 101f, 0.3; Up, 102f, 101f, 0.55 ]
    Assert.Contains(held, fun o -> match o with Tap _ -> true | _ -> false)
    let s, _ = feedLidar [ Down, 100f, 100f, 0.0; Move, 110f, 100f, 0.3 ]   // 10 px: still within the lidar's slop
    let _, dwell = tick 0.65 s
    Assert.Equal<Output list>([ LongPress(110f, 100f) ], dwell)

[<Fact>]
let ``when a lidar finger leaves its slop the wall catches up with it, then follows`` () =
    let s, early = feedLidar [ Down, 100f, 100f, 0.0; Move, 110f, 100f, 0.05; Move, 120f, 100f, 0.1 ]
    Assert.DoesNotContain(early, fun o -> match o with Pan _ -> true | _ -> false)
    let s1, crossing = stepWith lidar Move 0x10001u 140f 100f 0.15 s
    Assert.Equal<Output list>([ Pan(40f, 0f) ], crossing)   // the whole way from the landing
    let _, after = stepWith lidar Move 0x10001u 150f 100f 0.2 s1
    Assert.Equal<Output list>([ Pan(10f, 0f) ], after)

[<Fact>]
let ``a still second lidar point does not turn a drag into a pinch, a moving one does`` () =
    let s, _ = feedLidar [ Down, 100f, 100f, 0.0; Move, 150f, 100f, 0.1 ]
    let s1, _ = stepWith lidar Down 0x10002u 400f 100f 0.15 s          // a speck beside the hand
    let s2, drag = stepWith lidar Move 0x10001u 160f 100f 0.2 s1
    Assert.Equal<Output list>([ Pan(10f, 0f) ], drag)                     // the finger pans alone, no zoom
    Assert.False(s2.Multi)
    // the speck lifts: no tap from it, and the finger still taps nothing (it dragged), but a
    // still finger under a lifted speck keeps its tap
    let _, speckUp = stepWith lidar Up 0x10002u 400f 100f 0.25 s2
    Assert.DoesNotContain(speckUp, fun o -> match o with Tap _ -> true | _ -> false)
    let t, _ = feedLidar [ Down, 100f, 100f, 0.0 ]
    let t1, _ = stepWith lidar Down 0x10002u 400f 100f 0.05 t
    let t2, _ = stepWith lidar Up 0x10002u 400f 100f 0.1 t1
    let _, fingerUp = stepWith lidar Up 0x10001u 100f 100f 0.3 t2
    Assert.Contains(fingerUp, fun o -> match o with Tap(100f, 100f) -> true | _ -> false)
    // the second point moves too: a pinch from where both started moving
    let p, _ = feedLidar [ Down, 100f, 100f, 0.0; Move, 150f, 100f, 0.1 ]
    let p1, _ = stepWith lidar Down 0x10002u 400f 100f 0.15 p
    let p2, _ = stepWith lidar Move 0x10002u 440f 100f 0.2 p1            // leaves its slop: baseline 150..440
    let p3, _ = stepWith lidar Move 0x10001u 140f 100f 0.5 p2            // the other at rest: act at once
    Assert.True(p3.Multi)
    let _, out = stepWith lidar Move 0x10002u 460f 100f 0.8 p3
    Assert.Contains(out, fun o -> match o with Zoom _ -> true | _ -> false)

[<Fact>]
let ``a lidar dwell still fires with a still speck beside it, and only once`` () =
    let s, _ = feedLidar [ Down, 100f, 100f, 0.0 ]
    let s1, _ = stepWith lidar Down 0x10002u 400f 100f 0.1 s
    let s2, out = tick 0.7 s1
    Assert.Equal<Output list>([ LongPress(100f, 100f) ], out)
    // the speck lifts and another lands: the dwell does not fire again
    let s3, _ = stepWith lidar Up 0x10002u 400f 100f 0.8 s2
    let s4, _ = stepWith lidar Down 0x10003u 420f 100f 0.9 s3
    let _, again = tick 1.6 s4
    Assert.Empty again

[<Fact>]
let ``a place that keeps lighting up becomes a spot, and is forgotten again`` () =
    let mutable spots = []
    let mutable suspect = false
    for i in 0 .. 4 do
        let s, flag = LidarGate.landing (float i) (30f + float32 i) 1438f spots
        spots <- s
        suspect <- flag
    Assert.True(suspect)                       // the fifth landing within a minute
    Assert.False(snd (LidarGate.landing 5.0 800f 600f spots))   // elsewhere is clean
    Assert.Equal(1, (LidarGate.forget 100.0 spots).Length)
    Assert.Empty(LidarGate.forget 500.0 spots)
    Assert.False(snd (LidarGate.landing 100.0 30f 1438f spots)) // a minute of quiet resets the count

[<Fact>]
let ``a pointer that goes quiet is released, one that keeps reporting is not`` () =
    let watch =
        PointerInput.empty
        |> PointerInput.note 0.0 Down 0x10001u 100f 200f
        |> PointerInput.note 0.0 Down 0x10002u 300f 400f
        |> PointerInput.note 0.4 Move 0x10002u 310f 400f
    let gone, alive = PointerInput.expired 0.6 0.5 watch
    Assert.Equal<(uint32 * float32 * float32) list>([ 0x10001u, 100f, 200f ], gone)
    Assert.True(alive.ContainsKey 0x10002u)
    Assert.Empty(fst (PointerInput.expired 0.6 0.5 (PointerInput.note 0.5 Up 0x10002u 0f 0f alive)))
