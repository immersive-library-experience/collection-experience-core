module OscTests

open System
open System.Text
open Xunit
open CollectionKit.Explorer

// A tiny OSC encoder so the tests speak the wire format, not the decoder's own vocabulary
let private pad (b: byte[]) =
    let n = (b.Length + 3) / 4 * 4
    Array.append b (Array.zeroCreate (n - b.Length))

let private str (s: string) = pad (Array.append (Encoding.UTF8.GetBytes s) [| 0uy |])
let private be (b: byte[]) = if BitConverter.IsLittleEndian then Array.rev b else b
let private i32 (i: int) = be (BitConverter.GetBytes i)
let private f32 (f: float32) = be (BitConverter.GetBytes f)
let private msg (address: string) (tags: string) (args: byte[] list) = Array.concat ([ str address; str tags ] @ args)
let private bundle (elements: byte[] list) =
    Array.concat ([ str "#bundle"; Array.zeroCreate 8 ] @ (elements |> List.collect (fun e -> [ i32 e.Length; e ])))

[<Fact>]
let ``select message decodes floats and a string`` () =
    let decoded = Osc.decode (msg "/intent/select" ",ffs" [ f32 0.6f; f32 0.5f; str "dwell" ])
    let m = Assert.Single decoded
    Assert.Equal("/intent/select", m.Address)
    Assert.Equal<OscArg list>([ OscFloat 0.6f; OscFloat 0.5f; OscString "dwell" ], m.Args)
    Assert.Equal(0.5f, Osc.floatAt 1 m)
    Assert.Equal("dwell", Osc.stringAt 2 m)

[<Fact>]
let ``int and flag type tags decode and read leniently`` () =
    let m = Assert.Single(Osc.decode (msg "/intent/grab" ",iTFN" [ i32 7 ]))
    Assert.Equal<OscArg list>([ OscInt 7; OscBool true; OscBool false; OscNil ], m.Args)
    Assert.Equal(7f, Osc.floatAt 0 m)   // int read as float: Python sends ints for 0/1 flags
    Assert.Equal(1, Osc.intAt 1 m)      // T reads as 1
    Assert.Equal(0, Osc.intAt 9 m)      // absent argument reads as 0, never throws

[<Fact>]
let ``bundles yield their messages in order`` () =
    let a = msg "/engage/state" ",s" [ str "active" ]
    let b = msg "/hand/0/cursor" ",ff" [ f32 0.25f; f32 0.75f ]
    let decoded = Osc.decode (bundle [ a; b ])
    Assert.Equal(2, decoded.Length)
    Assert.Equal("/engage/state", decoded[0].Address)
    Assert.Equal("active", Osc.stringAt 0 decoded[0])
    Assert.Equal("/hand/0/cursor", decoded[1].Address)
    Assert.Equal(0.75f, Osc.floatAt 1 decoded[1])

[<Fact>]
let ``garbage and truncated datagrams never throw`` () =
    Assert.Empty(Osc.decode [| 1uy; 2uy; 3uy |])
    Assert.Empty(Osc.decode [||])
    // type tags promise a float that is not there: the message survives with the args it has
    let truncated = Array.concat [ str "/x"; [| byte ','; byte 'f'; 0uy; 0uy |]; [| 0uy; 1uy |] ]
    let m = Assert.Single(Osc.decode truncated)
    Assert.Equal("/x", m.Address)
    Assert.Empty m.Args

[<Fact>]
let ``format renders a readable line`` () =
    let m = Assert.Single(Osc.decode (msg "/intent/drag" ",ffffi" [ f32 0.01f; f32 -0.02f; f32 0.1f; f32 0f; i32 0 ]))
    Assert.Equal("/intent/drag 0.01 -0.02 0.1 0 0", Osc.format m)
