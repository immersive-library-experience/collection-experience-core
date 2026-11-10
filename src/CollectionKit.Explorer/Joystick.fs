namespace CollectionKit.Explorer

open System

/// The radar as a human joystick (docs/beeldengeluid-human-joystick.md): where the visitor
/// stands in front of the window moves the wall through time. Pure: the host feeds the smoothed
/// lateral position (0..1 across the window) and proximity (0 far .. 1 at the glass) and gets
/// back zone weights and a pan for this frame. Three mappings, switchable live:
///  - Walk: your step is the wall's step, amplified (literal, understood at once, bounded by
///    the window's width)
///  - Stick: out of the middle the time runs, faster towards the edges, still in a dead band
///    (reaches the whole timeline, less literal)
///  - Hybrid: walk inside the middle band, and past it the time rolls on
module Joystick =

    type Mode =
        | Lean    // the old behaviour: the view leans a little towards the visitor
        | Walk
        | Stick
        | Hybrid

    let modeOf (v: float) =
        match int (Math.Round v) with
        | 1 -> Walk
        | 2 -> Stick
        | 3 -> Hybrid
        | _ -> Lean

    let describe (m: Mode) =
        match m with
        | Lean -> "lean: de wand leunt mee (geen reis)"
        | Walk -> "walk: jouw stap is de stap van de wand"
        | Stick -> "joystick: uit het midden loopt de tijd"
        | Hybrid -> "hybride: lopen schuift, aan de randen rolt de tijd door"

    /// 0 below `a`, 1 above `b`, smooth in between
    let smooth (a: float32) (b: float32) (v: float32) =
        let t = max 0f (min 1f ((v - a) / max 1e-4f (b - a)))
        t * t * (3f - 2f * t)

    /// The zones, as weights that overlap by 0.1 of proximity so nothing ever clicks:
    /// near (from the edge of the radar's zone up), joystick (between `zoneNear` and the glass
    /// hand-over `glass`), glass (from the hand-over on)
    let zoneWeights (zoneNear: float32) (glass: float32) (proximity: float32) =
        let near = smooth 0.03f (min 0.2f zoneNear) proximity
        let intoJoy = smooth (zoneNear - 0.05f) (zoneNear + 0.05f) proximity
        let intoGlass = smooth (glass - 0.05f) (glass + 0.05f) proximity
        near, intoJoy * (1f - intoGlass), intoGlass

    /// the rolling part of a stick: 0 inside `dead`, rising to 1 at the edge (|x| = 0.5)
    let private roll (dead: float32) (x: float32) =
        let r = (abs x - dead) / max 1e-4f (0.5f - dead)
        if r <= 0f then 0f else ((min 1f r) ** 1.5f) * float32 (sign x)

    /// The wall's move for this frame, screen pixels, positive = the wall moves right (the
    /// visitor sees earlier years). `x` and `xPrev` are the visitor's position minus 0.5
    /// (-0.5 left .. 0.5 right); walking right must bring later years, so the wall moves left.
    ///  - gain: wall widths per window width walked (Walk / Hybrid)
    ///  - rollPx: pixels per second at the edge (Stick / Hybrid)
    ///  - band: the share of the window (centred) where Hybrid walks; outside it rolls
    ///  - dead: the Stick's dead band, as a share of the window (each side of the middle)
    let pan (mode: Mode) (gain: float32) (rollPx: float32) (band: float32) (dead: float32)
            (width: float32) (x: float32) (xPrev: float32) (dt: float32) : float32 =
        match mode with
        | Lean -> 0f
        | Walk -> -(x - xPrev) * gain * width
        | Stick -> -(roll dead x) * rollPx * dt
        | Hybrid ->
            let half = max 0.05f (band / 2f)
            let clampBand (v: float32) = max -half (min half v)
            let walk = -(clampBand x - clampBand xPrev) * gain * width
            let past = (abs x - half) / max 1e-4f (0.5f - half)
            let rolling = if past <= 0f then 0f else -((min 1f past) ** 1.5f) * float32 (sign x) * rollPx * dt
            walk + rolling
