module StreamsTests

open System
open Xunit
open CollectionKit.Core
open CollectionKit.Explorer

let private item (id: string) (kind: string) (line: string) (year: int) =
    let it = CollectionItem(Id = id, Title = id, Kind = kind)
    it.Date <- DateOnly(year, 6, 1)
    if line <> "" then it.Fields["themalijn"] <- line
    it

let private settings: Streams.Settings =
    { SigmaYears = 2.2; Threshold = 0.35; SwellYears = 0.9; Order = Streams.DominantFirst
      RiverHeight = 1000f; Centre = 0f; CoverWorld = 100f; CardWorld = (170f, 100f); PerYear = 4; Gap = 10f; Takeover = 1.3; Hidden = Set.empty }

/// a linear axis: 50 world units per year
let private bakedFor (items: Collections.Generic.List<CollectionItem>) =
    items |> Seq.map (fun it -> [| float32 (it.Date.Value.Year - 1950) * 50f; 0f |]) |> Array.ofSeq

let private sample (m: Streams.Model) (year: float) = m.Years |> Array.findIndex (fun y -> abs (y - year) < 0.13)

[<Fact>]
let ``a line with content in two separate periods becomes two runs, and returns at another height`` () =
    let items = Collections.Generic.List<CollectionItem>()
    // jazz: 1955-1960 and again 1990-1995; pop: 1960-1995 throughout, heavier
    for y in 1955..1960 do items.Add(item $"j{y}" "album" "Jazz" y)
    for y in 1990..1995 do items.Add(item $"k{y}" "album" "Jazz" y)
    for y in 1960..1995 do items.Add(item $"p{y}" "album" "Pop" y); items.Add(item $"q{y}" "album" "Pop" y)
    let m = Streams.build settings items (bakedFor items)
    let jazz = m.Runs |> Array.filter (fun r -> r.Line = "Jazz")
    Assert.Equal(2, jazz.Length)
    Assert.Equal(1, m.Runs |> Array.filter (fun r -> r.Line = "Pop") |> Array.length)
    // in 1958 jazz is alone in the middle; in 1992 pop is heavier and takes the middle, jazz sits beside it
    let k92 = sample m 1992.0
    let pop = m.Runs |> Array.findIndex (fun r -> r.Line = "Pop")
    let jazz2 = m.Runs |> Array.findIndex (fun r -> r.Line = "Jazz" && r.K0 <= k92 && k92 <= r.K1)
    let pt, pb = m.Edges[pop][k92]
    let jt, jb = m.Edges[jazz2][k92]
    Assert.True(abs (float32 (pt + pb) / 2f) < abs (float32 (jt + jb) / 2f), "pop is nearer the centre than jazz")
    // outside its runs jazz has no band
    Assert.True(Single.IsNaN(fst (m.Edges[jazz2][sample m 1975.0])))

[<Fact>]
let ``longest first puts the river in the middle even when another line is heavier`` () =
    let items = Collections.Generic.List<CollectionItem>()
    for y in 1955..2000 do items.Add(item $"n{y}" "album" "Nederlandstalig" y)
    for y in 1965..1975 do for j in 1..4 do items.Add(item $"p{y}{j}" "album" "Pop" y)
    let dominant = Streams.build settings items (bakedFor items)
    let longest = Streams.build { settings with Order = Streams.LongestFirst } items (bakedFor items)
    let mid (m: Streams.Model) (line: string) (year: float) =
        let k = sample m year
        let r = m.Runs |> Array.findIndex (fun r -> r.Line = line && r.K0 <= k && k <= r.K1)
        let t, b = m.Edges[r][k]
        abs (float32 (t + b) / 2f)
    Assert.True(mid dominant "Pop" 1970.0 < mid dominant "Nederlandstalig" 1970.0)
    Assert.True(mid longest "Nederlandstalig" 1970.0 < mid longest "Pop" 1970.0)

[<Fact>]
let ``every album aims inside its own band, and the band is at least a cover wide there`` () =
    let items = Collections.Generic.List<CollectionItem>()
    for y in 1955..1990 do items.Add(item $"a{y}" "album" "Jazz" y); items.Add(item $"b{y}" "album" "Pop" y)
    items.Add(item "lone" "album" "Experimenteel" 1972)   // a single album in an otherwise empty line
    let m = Streams.build settings items (bakedFor items)
    for i in 0 .. items.Count - 1 do
        let r = m.RunOf[i]
        Assert.True(r >= 0, $"{items[i].Id} has no run")
        let k = sample m (float items[i].Date.Value.Year + 5.0 / 12.0)
        let t, b = m.Edges[r][k]
        Assert.True(m.Targets[i][1] >= t && m.Targets[i][1] <= b, $"{items[i].Id} aims outside its band")
        Assert.True(b - t >= 100f, $"{items[i].Id}: band only {b - t} wide")
    // the target x is the baked x: time stays honest
    Assert.Equal<float32 list>(bakedFor items |> Array.map (fun p -> p[0]) |> List.ofArray, m.Targets |> Array.map (fun p -> p[0]) |> List.ofArray)

[<Fact>]
let ``headlines go along the top in rows that do not overlap in x`` () =
    let items = Collections.Generic.List<CollectionItem>()
    for y in 1955..1990 do items.Add(item $"a{y}" "album" "Jazz" y)
    for y in [ 1960; 1961; 1962; 1963 ] do items.Add(item $"n{y}" "news" "" y)
    let m = Streams.build settings items (bakedFor items)
    let river = m.Edges |> Array.collect id |> Array.filter (fun (t, _) -> not (Single.IsNaN t)) |> Array.map fst |> Array.min
    let news = [ for i in 0 .. items.Count - 1 do if items[i].Kind = "news" then m.Targets[i] ]
    for p in news do Assert.True(p[1] < river, "a headline sits above the river")
    // four headlines 50 units apart with cards 170 wide: they cannot share a row
    Assert.True((news |> List.map (fun p -> p[1]) |> List.distinct |> List.length) >= 3)
