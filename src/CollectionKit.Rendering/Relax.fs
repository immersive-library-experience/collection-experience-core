module CollectionKit.Explorer.Relax

open System
open SkiaSharp

/// The wall settles itself on the screen. The baked layout says where every item belongs; on
/// screen, at this zoom, items overlap more or less than the bake assumed (sizes grow with the
/// square root of the zoom, positions with the zoom itself; cards get parked). So every item is
/// on a spring to its baked place, and any two that overlap on screen push each other apart -
/// the lighter one (a card) more than the heavier one (a cover). A few dozen steps and it is
/// still; a zoom, a resize or a change in what is shown warms it up again. Pure: the host owns
/// the arrays and decides when to step (never while a finger is down: the target must not slide
/// away under it).
type Settings =
    { /// pull towards the baked position, per step (share of the distance)
      Spring: float32
      /// the x spring is this many times stronger: x is time and may only give a little
      XStiffness: float32
      /// how much of the smaller item may stay covered (0.15 = a cover may lose 15 % of its
      /// width or height under a neighbour)
      Overlap: float32
      /// the largest move of an item in one step, screen pixels
      MaxStepPx: float32
      /// how much of last step's velocity carries over (0 = none: a push moves the item at once,
      /// which reads as a snap; 0.7 = the move builds up and dies down over a few steps)
      Damping: float32 }

module Settings =
    let defaults =
        { Spring = 0.06f
          XStiffness = 3f
          Overlap = 0.15f
          MaxStepPx = 6f
          Damping = 0.7f }

/// One step. `current` is moved in place (world units) and `velocity` (screen pixels per step,
/// owned by the host like `current`, zero to begin with) with it; `rectOf i` is item i's rect on
/// screen at its CURRENT position; `mass i` decides who yields; items that are not `shown` snap
/// back to their baked place. Returns the largest move of the step in screen pixels.
let step (settings: Settings) (zoom: float32) (baked: float32[][]) (current: float32[][]) (velocity: float32[][]) (rectOf: int -> SKRect) (mass: int -> float32) (shown: int -> bool) : float32 =
    let n = min baked.Length (min current.Length velocity.Length)
    let dx = Array.zeroCreate<float32> n
    let dy = Array.zeroCreate<float32> n
    let contacts = Array.zeroCreate<int> n
    let live = [| for i in 0 .. n - 1 do if shown i then i |]
    let rects = live |> Array.map rectOf

    // neighbours through a grid of the largest item, so that the wall stays O(n)
    let cell = max 1f (rects |> Array.fold (fun m r -> max m (max r.Width r.Height)) 1f)
    let buckets = Collections.Generic.Dictionary<struct (int * int), ResizeArray<int>>()

    for k in 0 .. live.Length - 1 do
        let r = rects[k]
        let key = struct (int (floor (r.MidX / cell)), int (floor (r.MidY / cell)))

        match buckets.TryGetValue key with
        | true, list -> list.Add k
        | _ -> buckets[key] <- ResizeArray [ k ]

    for k in 0 .. live.Length - 1 do
        let a = rects[k]
        let ia = live[k]
        let cx, cy = int (floor (a.MidX / cell)), int (floor (a.MidY / cell))

        for gx in cx - 1 .. cx + 1 do
            for gy in cy - 1 .. cy + 1 do
                match buckets.TryGetValue(struct (gx, gy)) with
                | true, list ->
                    for m in list do
                        if m > k then
                            let b = rects[m]
                            let ib = live[m]
                            let ox = min a.Right b.Right - max a.Left b.Left
                            let oy = min a.Bottom b.Bottom - max a.Top b.Top

                            if ox > 0f && oy > 0f then
                                let allowX = settings.Overlap * min a.Width b.Width
                                let allowY = settings.Overlap * min a.Height b.Height
                                let excessX, excessY = ox - allowX, oy - allowY

                                // covered more than allowed on BOTH axes: give way along the cheaper one
                                if excessX > 0f && excessY > 0f then
                                    contacts[ia] <- contacts[ia] + 1
                                    contacts[ib] <- contacts[ib] + 1
                                    let ma, mb = max 0.01f (mass ia), max 0.01f (mass ib)
                                    let shareA = mb / (ma + mb)

                                    if excessX <= excessY then
                                        let dir = if a.MidX <= b.MidX then -1f else 1f
                                        dx[ia] <- dx[ia] + dir * excessX * shareA
                                        dx[ib] <- dx[ib] - dir * excessX * (1f - shareA)
                                    else
                                        let dir = if a.MidY <= b.MidY then -1f else 1f
                                        dy[ia] <- dy[ia] + dir * excessY * shareA
                                        dy[ib] <- dy[ib] - dir * excessY * (1f - shareA)
                | _ -> ()

    let mutable largest = 0f

    for i in 0 .. n - 1 do
        if shown i then
            // the pushes averaged over the neighbours that touch (summed, a crowded item would
            // overshoot and the wall would keep jittering), plus the spring home, in screen pixels
            let share = 0.6f / float32 (max 1 contacts[i])
            let sx = (baked[i][0] - current[i][0]) * zoom * settings.Spring * settings.XStiffness
            let sy = (baked[i][1] - current[i][1]) * zoom * settings.Spring
            let fx = share * dx[i] + sx
            let fy = share * dy[i] + sy
            // the velocity follows the push with a lag (a first-order filter), so a neighbour
            // that is suddenly covered starts moving gently and comes to rest gently too
            let d = settings.Damping
            let mx = velocity[i][0] * d + fx * (1f - d)
            let my = velocity[i][1] * d + fy * (1f - d)
            let len = sqrt (mx * mx + my * my)
            let scale = if len > settings.MaxStepPx then settings.MaxStepPx / len else 1f
            velocity[i][0] <- mx * scale
            velocity[i][1] <- my * scale
            current[i][0] <- current[i][0] + mx * scale / zoom
            current[i][1] <- current[i][1] + my * scale / zoom
            largest <- max largest (len * scale)
        else
            current[i][0] <- baked[i][0]
            current[i][1] <- baked[i][1]
            velocity[i][0] <- 0f
            velocity[i][1] <- 0f

    largest

/// A cover's mass is 1; a text card yields to it
let massOf (cardMass: float32) (kind: string) = if kind = "news" || kind = "movement" then cardMass else 1f
