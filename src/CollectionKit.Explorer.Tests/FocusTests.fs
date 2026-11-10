module FocusTests

open Xunit
open CollectionKit.Explorer

let private work index x y h : Focus.Candidate =
    { Index = index; CenterX = x; CenterY = y; Width = h * 0.9f; Height = h }

[<Fact>]
let ``the work hanging in front of the visitor is picked`` () =
    let works = [ work 1 300f 500f 160f; work 2 820f 480f 160f; work 3 1400f 520f 160f ]
    Assert.Equal(Some 2, Focus.pick None 800f 1600f 1000f works)

[<Fact>]
let ``nothing within reach of the line picks nothing`` () =
    let works = [ work 1 200f 500f 160f; work 2 1500f 500f 160f ]
    Assert.Equal(None, Focus.pick None 800f 1600f 1000f works)

[<Fact>]
let ``a sleeve wins from a thumbnail beside it`` () =
    // both within reach of the line; the small one even a little nearer
    let works = [ work 1 790f 500f 60f; work 2 840f 500f 220f ]
    Assert.Equal(Some 2, Focus.pick None 800f 1600f 1000f works)

[<Fact>]
let ``what is too small to point out or hugs the edge is left alone`` () =
    let works = [ work 1 800f 500f 30f; work 2 805f 40f 160f ]
    Assert.Equal(None, Focus.pick None 800f 1600f 1000f works)

[<Fact>]
let ``a wide card under the line counts even when its centre is further than the reach`` () =
    let card : Focus.Candidate = { Index = 7; CenterX = 1050f; CenterY = 500f; Width = 600f; Height = 200f }
    Assert.Equal(Some 7, Focus.pick None 800f 1600f 1000f [ card ])

[<Fact>]
let ``the work it holds stays while another is only a little nearer`` () =
    let works = [ work 1 760f 500f 160f; work 2 830f 500f 160f ]
    Assert.Equal(Some 2, Focus.pick None 810f 1600f 1000f works)
    // the visitor sways towards the other work: the caption must not start to flip
    Assert.Equal(Some 2, Focus.pick (Some 2) 785f 1600f 1000f works)
    // but a real step aside lets go
    Assert.Equal(Some 1, Focus.pick (Some 2) 700f 1600f 1000f works)

[<Fact>]
let ``radar jitter does not restart standing still`` () =
    let s0 = Focus.start 10.0 0.40f
    let s1 = Focus.step 10.5 0.42f s0
    let s2 = Focus.step 11.0 0.385f s1
    Assert.Equal(1.0, Focus.heldFor 11.0 s2, 3)

[<Fact>]
let ``a step aside restarts it at the new place`` () =
    let s0 = Focus.start 10.0 0.40f
    let s1 = Focus.step 12.0 0.55f s0
    Assert.Equal(0.55f, s1.Anchor)
    Assert.Equal(0.0, Focus.heldFor 12.0 s1, 3)

[<Fact>]
let ``a caption wraps on words and ends what does not fit in an ellipsis`` () =
    let measure (s: string) = float32 s.Length * 10f
    let lines = Focus.wrap measure 120f 2 "Ska en Nederlandstalige angst verovert het land"
    Assert.Equal(2, lines.Length)
    Assert.Equal("Ska en", lines[0])
    Assert.EndsWith("…", lines[1])
    Assert.True(measure lines[1] <= 120f)

[<Fact>]
let ``a short caption stays one line`` () =
    let measure (s: string) = float32 s.Length * 10f
    Assert.Equal<string list>([ "Doe Maar" ], Focus.wrap measure 200f 3 "Doe Maar")
