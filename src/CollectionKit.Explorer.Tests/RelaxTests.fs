module RelaxTests

open Xunit
open SkiaSharp
open CollectionKit.Explorer

let private settings = Relax.Settings.defaults

/// square items of `size` screen pixels at zoom 1, so world = screen
let private rectOf (current: float32[][]) (size: float32) (i: int) =
    SKRect(current[i][0] - size / 2f, current[i][1] - size / 2f, current[i][0] + size / 2f, current[i][1] + size / 2f)

let private still (current: float32[][]) = current |> Array.map (fun _ -> [| 0f; 0f |])

let private settle (steps: int) (baked: float32[][]) (current: float32[][]) (size: float32) (mass: int -> float32) =
    let velocity = still current
    let mutable largest = 0f
    for _ in 1..steps do
        largest <- Relax.step settings 1f baked current velocity (rectOf current size) mass (fun _ -> true)
    largest

let private overlapX (current: float32[][]) (size: float32) (a: int) (b: int) =
    let ra, rb = rectOf current size a, rectOf current size b
    min ra.Right rb.Right - max ra.Left rb.Left

[<Fact>]
let ``two items that cover each other push apart until only the allowed overlap is left`` () =
    let baked = [| [| 0f; 0f |]; [| 20f; 0f |] |]
    let current = baked |> Array.map Array.copy
    let largest = settle 300 baked current 100f (fun _ -> 1f)
    let ox = overlapX current 100f 0 1
    // the spring wants 20 px, the collision allows 15 px overlap: they settle just past the allowance
    Assert.InRange(ox, 15f, 40f)
    Assert.True(largest < 0.3f, $"still moving {largest} px per step")

[<Fact>]
let ``an item alone returns to its baked place`` () =
    let baked = [| [| 100f; 50f |] |]
    let current = [| [| 130f; 20f |] |]
    settle 200 baked current 40f (fun _ -> 1f) |> ignore
    Assert.InRange(current[0][0], 99f, 101f)
    Assert.InRange(current[0][1], 49f, 51f)

[<Fact>]
let ``a card yields to a cover, and x gives less than y`` () =
    // a cover and a card baked on the same spot: the card must do the moving
    let baked = [| [| 0f; 0f |]; [| 0f; 5f |] |]
    let current = baked |> Array.map Array.copy
    settle 300 baked current 100f (fun i -> if i = 1 then 0.25f else 1f) |> ignore
    let coverMoved = abs (current[0][1]) + abs (current[0][0])
    let cardMoved = abs (current[1][1] - 5f) + abs (current[1][0])
    Assert.True(cardMoved > 2.5f * coverMoved, $"cover {coverMoved:F1}, card {cardMoved:F1}")
    // the cheaper axis was y (identical x): nothing moved sideways
    Assert.Equal(0f, current[0][0])

[<Fact>]
let ``a hidden item stays at its baked place and pushes nobody`` () =
    let baked = [| [| 0f; 0f |]; [| 10f; 0f |] |]
    let current = [| [| 0f; 0f |]; [| 60f; 60f |] |]
    let velocity = still current
    for _ in 1..50 do
        Relax.step settings 1f baked current velocity (rectOf current 100f) (fun _ -> 1f) (fun i -> i = 0) |> ignore
    Assert.Equal(10f, current[1][0])
    Assert.Equal(0f, current[1][1])
    Assert.Equal(0f, current[0][0])

[<Fact>]
let ``no step is larger than the cap, and the wall of many items settles`` () =
    let n = 200
    let rnd = System.Random 5
    let baked = Array.init n (fun _ -> [| float32 (rnd.NextDouble() * 400.0); float32 (rnd.NextDouble() * 400.0) |])
    let current = baked |> Array.map Array.copy
    let first = Relax.step { settings with Damping = 0f } 1f baked current (still current) (rectOf current 40f) (fun _ -> 1f) (fun _ -> true)
    Assert.True(first <= settings.MaxStepPx + 1e-3f)
    let last = settle 600 baked current 40f (fun _ -> 1f)
    Assert.True(last < 0.5f, $"still moving {last} px per step after 600 steps")

[<Fact>]
let ``with damping a push builds up over a few steps instead of landing at once`` () =
    // two covers baked a little too close (well under the step cap): without damping the first
    // step is the full push, with it the first step is a fraction and the steps grow from there
    let baked = [| [| 0f; 0f |]; [| 80f; 0f |] |]
    let snap = baked |> Array.map Array.copy
    let glide = baked |> Array.map Array.copy
    let firstSnap = Relax.step { settings with Damping = 0f } 1f baked snap (still snap) (rectOf snap 100f) (fun _ -> 1f) (fun _ -> true)
    let v = still glide
    let s1 = Relax.step { settings with Damping = 0.7f } 1f baked glide v (rectOf glide 100f) (fun _ -> 1f) (fun _ -> true)
    let s2 = Relax.step { settings with Damping = 0.7f } 1f baked glide v (rectOf glide 100f) (fun _ -> 1f) (fun _ -> true)
    Assert.True(s1 < firstSnap * 0.5f, $"damped first step {s1}, undamped {firstSnap}")
    Assert.True(s2 > s1, $"second step {s2} should be larger than the first {s1}")
