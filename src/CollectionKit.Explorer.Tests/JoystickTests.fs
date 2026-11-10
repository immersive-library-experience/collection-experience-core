module JoystickTests

open Xunit
open CollectionKit.Explorer

let private w = 1600f

[<Fact>]
let ``walk: a step to the right moves the wall left by the amplified step`` () =
    let px = Joystick.pan Joystick.Walk 1.5f 400f 0.7f 0.06f w 0.10f 0.05f 0.016f
    Assert.Equal(-0.05f * 1.5f * w, px, 2)

[<Fact>]
let ``stick: still in the dead band, full roll at the edge, towards later years on the right`` () =
    Assert.Equal(0f, Joystick.pan Joystick.Stick 1.5f 400f 0.7f 0.06f w 0.03f 0.03f 0.016f)
    let edge = Joystick.pan Joystick.Stick 1.5f 400f 0.7f 0.06f w 0.5f 0.5f 0.5f
    Assert.Equal(-200f, edge, 1)
    Assert.True(Joystick.pan Joystick.Stick 1.5f 400f 0.7f 0.06f w -0.5f -0.5f 0.5f > 0f)

[<Fact>]
let ``hybrid: walks like Walk inside the band and starts rolling only past it`` () =
    let inside = Joystick.pan Joystick.Hybrid 1.5f 400f 0.7f 0.06f w 0.2f 0.15f 0.016f
    let walk = Joystick.pan Joystick.Walk 1.5f 400f 0.7f 0.06f w 0.2f 0.15f 0.016f
    Assert.Equal(walk, inside, 2)
    // standing still at the band's edge: nothing; standing still past it: it rolls
    Assert.Equal(0f, Joystick.pan Joystick.Hybrid 1.5f 400f 0.7f 0.06f w 0.35f 0.35f 0.1f, 3)
    Assert.True(Joystick.pan Joystick.Hybrid 1.5f 400f 0.7f 0.06f w 0.45f 0.45f 0.1f < 0f)

[<Fact>]
let ``zones: far is nothing, the middle distance is the joystick, the glass is the glass`` () =
    let near, joy, glass = Joystick.zoneWeights 0.45f 0.85f 0.0f
    Assert.Equal(0f, near); Assert.Equal(0f, joy); Assert.Equal(0f, glass)
    let near, joy, glass = Joystick.zoneWeights 0.45f 0.85f 0.65f
    Assert.Equal(1f, near); Assert.Equal(1f, joy); Assert.Equal(0f, glass)
    let _, joy, glass = Joystick.zoneWeights 0.45f 0.85f 0.95f
    Assert.Equal(0f, joy); Assert.Equal(1f, glass)

[<Fact>]
let ``modes cycle from the theme number`` () =
    Assert.Equal(Joystick.Lean, Joystick.modeOf 0.0)
    Assert.Equal(Joystick.Walk, Joystick.modeOf 1.0)
    Assert.Equal(Joystick.Stick, Joystick.modeOf 2.0)
    Assert.Equal(Joystick.Hybrid, Joystick.modeOf 3.0)
