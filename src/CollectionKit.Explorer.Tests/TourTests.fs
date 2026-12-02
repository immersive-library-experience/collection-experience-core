module TourTests

open System
open Xunit
open CollectionKit.Core
open CollectionKit.Journey
open CollectionKit.Explorer

let private item (id: string) (kind: string) (line: string) (year: int) =
    let it = CollectionItem(Id = id, Title = id, Kind = kind)
    it.Date <- DateOnly(year, 6, 1)
    if line <> "" then it.Fields["themalijn"] <- line
    it

let private settings: Streams.Settings =
    { SigmaYears = 2.2; Threshold = 0.35; SwellYears = 0.9; Order = Streams.DominantFirst
      RiverHeight = 1000f; Centre = 0f; CoverWorld = 100f; CardWorld = (170f, 100f); PerYear = 4; Gap = 10f; Takeover = 1.3; Hidden = Set.empty }

/// a wall of two streams - pop 1960-1995 with two albums a year, jazz 1955-1975 - and news;
/// 50 world units per year. A new model each time, so the tour starts over (Tour.bind).
let private wall () =
    let items = Collections.Generic.List<CollectionItem>()
    for y in 1960..1995 do
        items.Add(item $"p{y}" "album" "Pop" y)
        items.Add(item $"q{y}" "album" "Pop" y)
    for y in 1955..1975 do items.Add(item $"j{y}" "album" "Jazz" y)
    for y in 1960..1990 do items.Add(item $"n{y}" "news" "" y)
    let baked = items |> Seq.map (fun it -> [| float32 (it.Date.Value.Year - 1950) * 50f; 0f |]) |> Array.ofSeq
    let model = Streams.build settings items baked
    let ranks = Array.create items.Count 1.0
    Tour.bind items ranks ranks model
    items, model

/// a 1000 x 600 screen whose opening view shows 80 years; a cover 40 px high there
let private homeZoom = 0.25f
let private viewOf (items: Collections.Generic.List<CollectionItem>) (model: Streams.Model) (cam: Camera) : Tour.View =
    { Model = model; Items = items; Positions = model.Targets
      Shown = (fun _ -> true); Width = 1000f; Height = 600f; HomeZoom = homeZoom; Camera = cam
      Height0 = (fun c _ -> 40f * sqrt (c.Zoom / homeZoom)) }

let private centred (x: float32) (zoom: float32) = { Zoom = zoom; OffsetX = 500f - x * zoom; OffsetY = 300f }

let private runOfLine (model: Streams.Model) (line: string) = model.Runs |> Array.findIndex (fun r -> r.Line = line)

/// the tour's state is global: every test leaves it off
let private off () =
    Tour.active <- false
    Tour.engagement <- 1f

[<Fact>]
let ``off, the tour changes nothing`` () =
    let items, _ = wall ()
    off ()
    for i in 0 .. items.Count - 1 do
        Assert.Equal(1f, Tour.alpha i)
        Assert.Equal(1f, Tour.grow i)
    Assert.Equal(1f, Tour.streamLight 0)
    Assert.Equal(1f, Tour.spotlightShare ())
    Assert.Equal(0f, Tour.titleAlpha ())

[<Fact>]
let ``being detected brings tourDetect, the glass all of it, and closer is never less`` () =
    Assert.Equal(float32 Theme.tourDetect, Tour.engagementFor 0f 0.85f, 3)
    Assert.Equal(1f, Tour.engagementFor 0.85f 0.85f, 3)
    let sweep = [ for p in 0 .. 20 -> Tour.engagementFor (float32 p / 20f) 0.85f ]
    Assert.True(sweep |> List.pairwise |> List.forall (fun (a, b) -> b >= a))

[<Fact>]
let ``the tour shows one stream: its large covers, the rest of it faint, nothing else`` () =
    let items, model = wall ()
    try
        Tour.active <- true
        Tour.engagement <- 0f
        let pop = runOfLine model "Pop"
        let cam = Tour.still (viewOf items model (centred 1500f homeZoom)) pop 0.5f
        Assert.Equal(homeZoom * float32 Theme.tourZoom, cam.Zoom, 4)
        let large = Tour.featured |> Seq.map (fun f -> f.Item) |> List.ofSeq
        Assert.True(large.Length >= 2, $"{large.Length} large covers")
        for i in large do
            Assert.Equal("Pop", items[i].Fields["themalijn"])
            Assert.Equal(1f, Tour.alpha i)
            Assert.Equal(float32 Theme.tourGrow, Tour.grow i, 3)
        let other = [ 0 .. items.Count - 1 ] |> List.find (fun i -> (match items[i].Fields.TryGetValue "themalijn" with | true, l -> l | _ -> "") = "Pop" && not (List.contains i large))
        Assert.Equal(float32 Theme.tourRunAlpha, Tour.alpha other, 3)
        Assert.Equal(1f, Tour.grow other)
        let jazz = [ 0 .. items.Count - 1 ] |> List.find (fun i -> (match items[i].Fields.TryGetValue "themalijn" with | true, l -> l | _ -> "") = "Jazz")
        Assert.Equal(0f, Tour.alpha jazz)
        let news = [ 0 .. items.Count - 1 ] |> List.find (fun i -> items[i].Kind = "news")
        Assert.Equal(0f, Tour.alpha news)
        // the tour's stream lit, the other dim; the spotlight waits
        Assert.True(Tour.streamLight pop > 1f)
        Assert.Equal(float32 Theme.tourStreamDim, Tour.streamLight (runOfLine model "Jazz"), 3)
        Assert.Equal(0f, Tour.spotlightShare ())
    finally off ()

[<Fact>]
let ``someone detected: nothing large disappears, it comes down as they come closer and keeps a little`` () =
    let items, model = wall ()
    try
        Tour.active <- true
        Tour.engagement <- 0f
        Tour.still (viewOf items model (centred 1500f homeZoom)) (runOfLine model "Pop") 0.5f |> ignore
        let large = Tour.featured |> Seq.map (fun f -> f.Item) |> List.ofSeq
        Tour.keepFeatured ()
        Tour.engagement <- float32 Theme.tourDetect
        for i in large do
            Assert.Equal(1f, Tour.alpha i)
            Assert.Equal(float32 Theme.tourGrow, Tour.grow i, 3)
        Tour.engagement <- 1f
        for i in large do
            Assert.Equal(1f, Tour.alpha i)
            Assert.Equal(float32 Theme.tourKeepGrow, Tour.grow i, 3)
        // and everything else is back
        for i in 0 .. items.Count - 1 do Assert.Equal(1f, Tour.alpha i)
    finally off ()

[<Fact>]
let ``what was seen: six at most, the oldest goes first, and it fades once nobody is there`` () =
    wall () |> ignore
    for i in 0 .. 7 do Tour.keep i
    Assert.Equal(6, Tour.kept.Count)
    Assert.False(Tour.kept.ContainsKey 0)
    Assert.False(Tour.kept.ContainsKey 1)
    Assert.True(Tour.kept.ContainsKey 7)
    Tour.fadeKept (float32 Theme.tourKeepSeconds * 0.5f)
    Assert.Equal(0.5f, Tour.keptOf 7, 3)
    Tour.fadeKept (float32 Theme.tourKeepSeconds)
    Assert.Equal(0, Tour.kept.Count)

[<Fact>]
let ``the tour flies to a stream, glides along it one way, the covers take turns, then another stream`` () =
    let items, model = wall ()
    try
        Tour.active <- true
        Tour.engagement <- 0f
        let mutable cam = centred 2000f homeZoom
        let lines = Collections.Generic.List<string>()
        let largeSeen = Collections.Generic.HashSet<int>()
        let mutable glideXs = []
        let mutable lastRun = -1
        for _ in 1 .. 1200 do // two minutes at 0.1 s
            cam <- Tour.advance (viewOf items model cam) 0.1
            if Tour.run >= 0 && Tour.run <> lastRun then
                lastRun <- Tour.run
                lines.Add model.Runs[Tour.run].Line
                glideXs <- []
            if Tour.phase = Tour.Glide then
                let x = (500f - cam.OffsetX) / cam.Zoom
                glideXs <- x :: glideXs
                // along the stream one way: never back against the direction
                match glideXs with
                | a :: b :: _ -> Assert.True((a - b) * Tour.direction >= -0.01f, $"glide went back: {b} -> {a}")
                | _ -> ()
            for f in Tour.featured do largeSeen.Add f.Item |> ignore
            let growing = Tour.featured |> Seq.filter (fun f -> Tour.weightOf f > 0f) |> Seq.length
            Assert.True(growing <= int Theme.tourFeatured + 1, $"{growing} large at once")
        Assert.True(lines.Count >= 2, String.Join(", ", lines))
        Assert.Contains("Pop", lines)
        Assert.Contains("Jazz", lines)
        Assert.True(largeSeen.Count >= 4, $"{largeSeen.Count} covers took a turn")
    finally off ()

[<Fact>]
let ``coming closer, what they saw stays on the screen`` () =
    let items, model = wall ()
    try
        Tour.active <- true
        Tour.engagement <- 0f
        let cam = Tour.still (viewOf items model (centred 1500f homeZoom)) (runOfLine model "Pop") 0.5f
        Tour.keepFeatured ()
        Tour.engagement <- 1f
        let v = viewOf items model cam
        let goal = Tour.engagedCamera v 500f (homeZoom * 2.5f)
        Assert.Equal(homeZoom * 2.5f, goal.Zoom, 4)
        let nearest =
            Tour.kept.Keys |> Seq.minBy (fun i -> abs (fst (Camera.worldToScreen cam (model.Targets[i][0], model.Targets[i][1])) - 500f))
        let _, sy = Camera.worldToScreen goal (model.Targets[nearest][0], model.Targets[nearest][1])
        Assert.InRange(sy, 0.18f * 600f - 0.5f, 0.82f * 600f + 0.5f)
    finally off ()
