module TimeAxisTests

open System
open Xunit
open CollectionKit.Core
open CollectionKit.Journey
open CollectionKit.Explorer

/// The importer's own sum (CollectionKit.Import.Tijdbeeld, X): 120 units at the first year, then
/// every piece (from this year, so many units a year) up to the year asked for; a year before the
/// first piece goes on with the first piece's scale
let private importerX (axis: (int * float) list) (year: int) =
    let firstYear, firstScale = axis.Head
    axis
    |> List.indexed
    |> List.fold (fun x (i, (from, scale)) ->
        let upTo = if i + 1 < axis.Length then fst axis[i + 1] else Int32.MaxValue
        if year > from then x + float (min year upTo - from) * scale else x) (120.0 + float (min 0 (year - firstYear)) * firstScale)

let private tijdbeeld = [ 1500, 16.0 ]
let private woordenbeeld = [ 950, 5.0; 1500, 14.0 ]

/// the years Woord & beeld hangs something on (19-11-2026): nothing between 1477 and 1511
let private woordenbeeldYears =
    [ 975; 1080; 1185; 1296; 1325; 1330; 1350; 1374; 1400; 1402; 1405; 1410; 1430; 1433; 1453; 1455; 1456; 1462; 1470; 1477
      1511; 1517; 1523; 1571; 1578; 1579; 1585; 1590; 1604; 1609; 1618; 1634; 1637; 1642; 1658; 1661; 1665; 1672; 1678; 1682
      1696; 1698; 1705; 1707; 1718; 1770; 1778; 1782; 1798; 1800; 1839; 1844; 1850; 1860; 1869; 1885; 1887; 1889; 1894; 1903
      1915; 1916; 1940; 1941; 1942; 1945 ]

/// (year, true-year x) of items on those years, as a bundle of the importer gives them
let private pointsOn (axis: (int * float) list) (years: int list) =
    years |> List.map (fun year -> float year, importerX axis year) |> Array.ofList

/// the straight fit as the decade markers had it inline before TimeAxis (Rendering.fs at 8f8a5ef)
let private fitBefore (pts: (float * float)[]) =
    let n = float pts.Length
    let sx = pts |> Array.sumBy fst
    let sy = pts |> Array.sumBy snd
    let sxx = pts |> Array.sumBy (fun (x, _) -> x * x)
    let sxy = pts |> Array.sumBy (fun (x, y) -> x * y)
    let b = (n * sxy - sx * sy) / (n * sxx - sx * sx)
    let a = (sy - b * sx) / n
    a, b

[<Fact>]
let ``an axis in one piece is the straight line the wall always fitted`` () =
    // Tijdbeeld: 16 units a year from 1500, and more than one item on some years
    let pts = pointsOn tijdbeeld ([ 1511..7..1975 ] @ [ 1642; 1642; 1648; 1900 ])
    Assert.True((TimeAxis.pieces pts).IsNone, "one straight line: no pieces")
    let a, b = TimeAxis.fit pts
    Assert.Equal(16.0, b)
    Assert.Equal(120.0 - 16.0 * 1500.0, a)
    for decade in 1500..10..1990 do
        Assert.Equal(importerX tijdbeeld decade, a + b * float decade)

[<Fact>]
let ``the straight fit is to the last bit what it was, also through scattered positions`` () =
    // a wall without true-year x: positions scattered around 50 units a year (a stable scatter)
    let scatter (i: int) = float ((i * 7919) % 601 - 300)
    let pts = [| for i in 0..399 -> float (1955 + i % 55), float (i % 55) * 50.0 + scatter i |]
    Assert.Equal(fitBefore pts, TimeAxis.fit pts)
    let exact = pointsOn tijdbeeld [ 1511..1975 ]
    Assert.Equal(fitBefore exact, TimeAxis.fit exact)

[<Fact>]
let ``a bend too slight to show in whole units is no bend`` () =
    // 16 units a year and 15.995 from 1700: nowhere a unit off one straight line
    let pts = pointsOn [ 1500, 16.0; 1700, 15.995 ] [ 1511..3..1975 ]
    Assert.True((TimeAxis.pieces pts).IsNone)

[<Fact>]
let ``two pieces: the bend is found where the lines cross, with no item hanging there`` () =
    let axis = (TimeAxis.pieces (pointsOn woordenbeeld woordenbeeldYears)).Value
    // a piece from the first year, and one from the bend at 1500
    Assert.Equal(2, axis.From.Length)
    Assert.Equal(975.0, axis.From[0], 9)
    Assert.Equal(1500.0, axis.From[1], 9)
    Assert.Equal(importerX woordenbeeld 975, axis.X0, 6)
    Assert.Equal(5.0, axis.PerYear[0], 9)
    Assert.Equal(14.0, axis.PerYear[1], 9)
    Assert.Equal(importerX woordenbeeld 1500, TimeAxis.xOf axis 1500.0, 6)
    // every decade the wall marks stands where the importer hangs that year
    for decade in 960..10..1960 do
        Assert.Equal(importerX woordenbeeld decade, TimeAxis.xOf axis (float decade), 6)

[<Fact>]
let ``the straight line the wall used to draw is decades off on an axis in two pieces`` () =
    let pts = pointsOn woordenbeeld woordenbeeldYears
    let a, b = TimeAxis.fit pts
    let off (year: int) = abs (a + b * float year - importerX woordenbeeld year)
    Assert.True(off 1000 > 50.0 * 5.0, $"1000 is {off 1000:F0} units off, more than fifty of its years")
    Assert.True(off 1500 > 50.0 * 5.0, $"1500 is {off 1500:F0} units off")

[<Fact>]
let ``the scale is that of the piece a year lies in, and a bend belongs to the piece that begins there`` () =
    let axis = (TimeAxis.pieces (pointsOn woordenbeeld woordenbeeldYears)).Value
    Assert.Equal(5.0, TimeAxis.unitsPerYear axis 1000.0, 9)
    Assert.Equal(5.0, TimeAxis.unitsPerYear axis 1499.0, 9)
    Assert.Equal(14.0, TimeAxis.unitsPerYear axis 1500.0, 9)
    Assert.Equal(14.0, TimeAxis.unitsPerYear axis 1900.0, 9)

[<Fact>]
let ``before the first and after the last item the outer pieces run on`` () =
    let axis = (TimeAxis.pieces (pointsOn woordenbeeld woordenbeeldYears)).Value
    // the first item hangs at 975 and the last at 1945; the wall itself runs from 950 to 1975
    for year in [ 900; 950; 960; 1950; 1975; 2000 ] do
        Assert.Equal(importerX woordenbeeld year, TimeAxis.xOf axis (float year), 6)
    Assert.Equal(5.0, TimeAxis.unitsPerYear axis 900.0, 9)
    Assert.Equal(14.0, TimeAxis.unitsPerYear axis 2000.0, 9)

[<Fact>]
let ``the year at an x is the inverse, in every piece and beyond the items`` () =
    let axis = (TimeAxis.pieces (pointsOn woordenbeeld woordenbeeldYears)).Value
    for year in 900..2000 do
        Assert.Equal(float year, TimeAxis.yearAt axis (importerX woordenbeeld year), 9)
    // between two years, on either side of the bend
    Assert.Equal(1499.5, TimeAxis.yearAt axis (importerX woordenbeeld 1500 - 2.5), 9)
    Assert.Equal(1500.5, TimeAxis.yearAt axis (importerX woordenbeeld 1500 + 7.0), 9)
    // and on a wall that runs the other way
    let mirrored = (TimeAxis.pieces (pointsOn woordenbeeld woordenbeeldYears |> Array.map (fun (year, x) -> year, -x))).Value
    for year in [ 960; 1250; 1500; 1650; 1960 ] do
        Assert.Equal(float year, TimeAxis.yearAt mirrored (TimeAxis.xOf mirrored (float year)), 9)
        Assert.Equal(-(importerX woordenbeeld year), TimeAxis.xOf mirrored (float year), 6)

[<Fact>]
let ``three pieces, with items hanging on the bends themselves`` () =
    let three = [ 1000, 2.0; 1400, 8.0; 1800, 20.0 ]
    let axis = (TimeAxis.pieces (pointsOn three [ 1000..25..2000 ])).Value
    for decade in 990..10..2010 do
        Assert.Equal(importerX three decade, TimeAxis.xOf axis (float decade), 6)
    Assert.Equal(2.0, TimeAxis.unitsPerYear axis 1390.0, 9)
    Assert.Equal(8.0, TimeAxis.unitsPerYear axis 1410.0, 9)
    Assert.Equal(20.0, TimeAxis.unitsPerYear axis 1810.0, 9)

[<Fact>]
let ``a piece shows its line by two years of its own, also between pieces that differ little`` () =
    // 18 and 19 units a year with two years each: the first year at 19 would still fit a line through
    // the two at 18, and then nothing would be left to say where the piece at 19 ends
    let four = [ 820, 13.5; 1131, 18.0; 1294, 19.0; 1446, 4.5 ]
    let years = [ 853; 861; 953; 1059; 1069; 1206; 1208; 1364; 1369; 1473; 1487; 1546; 1567; 1678; 1749; 1754 ]
    let axis = (TimeAxis.pieces (pointsOn four years)).Value
    for decade in 850..10..1760 do
        Assert.Equal(importerX four decade, TimeAxis.xOf axis (float decade), 6)

[<Fact>]
let ``two years side by side and a third far off are not a line`` () =
    // 1258 and 1259 hang at 22 units a year, 1560 beyond the bend of 1476 at 3 units a year
    let four = [ 1164, 9.0; 1242, 22.0; 1476, 3.0; 1583, 5.5 ]
    let years = [ 1168; 1172; 1203; 1206; 1220; 1223; 1232; 1236; 1258; 1259; 1560; 1568; 1580; 1609; 1611; 1616; 1625; 1657; 1679; 1743; 1751; 1777 ]
    let axis = (TimeAxis.pieces (pointsOn four years)).Value
    for decade in 1160..10..1780 do
        Assert.Equal(importerX four decade, TimeAxis.xOf axis (float decade), 6)

[<Fact>]
let ``any axis in two to four pieces is read back when every piece has two years of its own`` () =
    let rng = Random 20261119
    for _ in 1..300 do
        let count = rng.Next(2, 5)
        let starts = List.scan (fun from _ -> from + rng.Next(60, 400)) (rng.Next(800, 1500)) [ 2..count ]
        let ends = starts.Tail @ [ List.last starts + rng.Next(60, 400) ]
        // whole and half units a year, a piece at least one unit a year off the piece before it
        let scales =
            (-100.0, [ 1..count ])
            ||> List.mapFold (fun previous _ ->
                let mutable scale = previous
                while abs (scale - previous) < 1.0 do
                    scale <- float (rng.Next(4, 49)) / 2.0
                scale, scale)
            |> fst
        let axis = List.zip starts scales
        // two years inside every piece, and up to five more anywhere in it (its first year too: a bend)
        let years =
            [ for from, until in List.zip starts ends do
                let one = rng.Next(from + 1, until - 1)
                yield one
                yield rng.Next(one + 1, until)
                yield! List.init (rng.Next(0, 6)) (fun _ -> rng.Next(from, until)) ]
            |> List.distinct
            |> List.sort
        let found = TimeAxis.pieces (pointsOn axis years)
        Assert.True(found.IsSome, $"no pieces for {axis} with years {years}")
        for decade in years.Head / 10 * 10 .. 10 .. List.last years / 10 * 10 + 10 do
            let off = abs (TimeAxis.xOf found.Value (float decade) - importerX axis decade)
            Assert.True(off < 1e-6, $"{decade} stands {off} units off on {axis} with years {years}")

[<Fact>]
let ``x written in whole units: the pieces are found through the rounding`` () =
    // 4.5 and 13.5 units a year: x_jaar is the place rounded to a whole unit
    let fractional = [ 950, 4.5; 1500, 13.5 ]
    let pts = pointsOn fractional woordenbeeldYears |> Array.map (fun (year, x) -> year, Math.Round(x, MidpointRounding.AwayFromZero))
    let axis = (TimeAxis.pieces pts).Value
    // every decade within one unit of its true place: less than a quarter of a year here
    for decade in 960..10..1960 do
        let off = abs (TimeAxis.xOf axis (float decade) - importerX fractional decade)
        Assert.True(off <= 1.0, $"{decade} stands {off:F2} units from its place")

[<Fact>]
let ``a single year past a bend: the axis passes through it`` () =
    // nothing says where the second piece begins; every item still hangs on the axis
    let pts = pointsOn woordenbeeld [ 975; 1080; 1185; 1296; 1600 ]
    let axis = (TimeAxis.pieces pts).Value
    for year, x in pts do
        Assert.Equal(x, TimeAxis.xOf axis year, 6)

[<Fact>]
let ``the decades run from before the first item to after the last, and on over the period bands`` () =
    // no bands (the stream wall, any wall without lanes): a decade to spare on either side, as it was
    Assert.Equal((1940, 2040), TimeAxis.decades 1955.0 2023.0 [||])
    Assert.Equal((1940, 2030), TimeAxis.decades 1950.0 2020.0 [||])
    // Tijdbeeld: its bands (1500 to 1975) lie within what its items (1511 to 1975) gave already
    Assert.Equal((1500, 1990), TimeAxis.decades 1511.0 1975.0 [| 1500.0; 1568.0; 1568.0; 1609.0; 1945.0; 1975.0 |])
    // Woord & beeld: bands from 950 to 1975 around items from 975 to 1945
    Assert.Equal((950, 1980), TimeAxis.decades 975.0 1945.0 [| 950.0; 1250.0; 1945.0; 1975.0 |])
    // without the bands it stopped at 960 and 1960
    Assert.Equal((960, 1960), TimeAxis.decades 975.0 1945.0 [||])

[<Fact>]
let ``points that are no axis give no pieces`` () =
    Assert.True((TimeAxis.pieces [||]).IsNone)
    // two years: one line by definition
    Assert.True((TimeAxis.pieces (pointsOn woordenbeeld [ 1400; 1400; 1600 ])).IsNone)
    // x that turns back: a year further is not a place further
    let turning = [| for year in 1000..10..1100 -> float year, abs (float year - 1050.0) * 10.0 |]
    Assert.True((TimeAxis.pieces turning).IsNone)

/// A wall as the Tijdbeeld importer bundles it, as far as its axis goes: works with their true-year
/// x, period bands with their first year and its x, and the layout "timeline" in which every work
/// hangs `aside` units to the right of its year
let private wall (axis: (int * float) list) (years: int list) (bands: (int * int) list) (aside: float32) =
    let whole (x: float) = x.ToString("0", Globalization.CultureInfo.InvariantCulture)
    let bundle = CollectionBundle()
    for from, until in bands do
        let band = CollectionItem(Id = $"periode:{from}", Title = "", Kind = "period")
        for key, value in [ "laag", "periode"; "van", string from; "tot", string until; "x_van", whole (importerX axis from) ] do
            band.Fields[key] <- value
        bundle.Items.Add band
    for year in years do
        let work = CollectionItem(Id = $"werk:{year}", Title = "", Kind = "artwork")
        work.Date <- DateOnly(year, 1, 1)
        for key, value in [ "laag", "werk"; "x_jaar", whole (importerX axis year) ] do
            work.Fields[key] <- value
        bundle.Items.Add work
    bundle.Layouts["timeline"] <-
        [| for item in bundle.Items ->
             if item.Date.HasValue then [| float32 (importerX axis item.Date.Value.Year) + aside; -450f |] else [| 0f; -1000f |] |]
    Scene.load bundle

[<Fact>]
let ``the wall reads the year at a place off its axis in pieces, and a band's first year is a point of it`` () =
    // one work before 1500: the works alone do not say how the years before 1500 run, the bands
    // from 950 and from 1250 do
    let scene = wall woordenbeeld [ 975; 1511; 1517; 1523; 1571; 1590 ] [ 950, 1250; 1250, 1500; 1500, 1700 ] 48f
    let model = Journey.init [ "timeline" ] "timeline" Camera.initial
    for year in [ 960; 1000; 1100; 1400; 1490; 1500; 1510; 1600 ] do
        Assert.Equal(Some year, Rendering.yearAtScreenX model scene (float32 (importerX woordenbeeld year)))

[<Fact>]
let ``a wall on one straight axis reads its year as it always did`` () =
    // through where its works hang: 48 units, three of its years, to the right of their year
    let scene = wall tijdbeeld [ 1511..7..1975 ] [ 1500, 1700; 1700, 1975 ] 48f
    let model = Journey.init [ "timeline" ] "timeline" Camera.initial
    Assert.Equal(Some 1597, Rendering.yearAtScreenX model scene (float32 (importerX tijdbeeld 1600)))

// ── The axis as the bundle states it: field "tijdas", written by the Tijdbeeld importer ───────────

/// the axis a field value states; refusing a value that should be one fails the test with the reason
let private stated (text: string) =
    match TimeAxis.parse text with
    | Ok axis -> axis
    | Error why -> failwith $"'{text}' refused: {why}"

/// X in demos/tijdbeeld/template.html as the page computes it, without its own screen scale: X0 (the
/// page's 120), then piece after piece up to the year; before the first piece the first one runs on
let private pageX (x0: float) (stukken: (float * float) list) (j: float) =
    let stukken = Array.ofList stukken
    let mutable x = x0
    let mutable k = 0
    // for (k...) { if (k > 0 && j <= van) break; x += (Math.min(j, tot) - van) * px }
    while k < stukken.Length && not (k > 0 && j <= fst stukken[k]) do
        let van = fst stukken[k]
        let tot = if k + 1 < stukken.Length then fst stukken[k + 1] else infinity
        x <- x + (min j tot - van) * snd stukken[k]
        k <- k + 1
    x

/// field values and the theme's AS they come from: Woord & beeld, one piece, decimals and years
/// before the common era, three pieces
let private statedAxes =
    [ "120|950:5|1500:14", 120.0, [ 950.0, 5.0; 1500.0, 14.0 ]
      "120|1500:16", 120.0, [ 1500.0, 16.0 ]
      "120.5|-500:2.25|950:4.5|1500:13.333", 120.5, [ -500.0, 2.25; 950.0, 4.5; 1500.0, 13.333 ]
      "120|1000:2|1400:8|1800:20", 120.0, [ 1000.0, 2.0; 1400.0, 8.0; 1800.0, 20.0 ] ]

/// one year in four from 1000 before the common era to 2250: every piece, every bend, both ends
let private quarterYears = [ for quarter in -4000 .. 9000 -> float quarter / 4.0 ]

/// the same wall, every item also stating its axis as the importer writes it
let private stating (tijdas: string) (scene: Scene.Scene) =
    for item in scene.Bundle.Items do
        item.Fields["tijdas"] <- tijdas
    scene

[<Fact>]
let ``the field states X0, then the year each piece begins and its units a year`` () =
    let axis = stated "120|950:5|1500:14"
    Assert.Equal(120.0, axis.X0)
    Assert.Equal<float list>([ 950.0; 1500.0 ], List.ofArray axis.From)
    Assert.Equal<float list>([ 5.0; 14.0 ], List.ofArray axis.PerYear)
    // one piece: a straight axis, before its first year too
    let one = stated "120|1500:16"
    Assert.Equal<float list>([ 1500.0 ], List.ofArray one.From)
    Assert.Equal(1720.0, TimeAxis.xOf one 1600.0)
    Assert.Equal(-1480.0, TimeAxis.xOf one 1400.0)
    // decimals with a point, as "0.###" writes them, and years before the common era
    let decimals = stated "120.5|-500:2.25|950:4.5|1500:13.333"
    Assert.Equal(120.5, decimals.X0)
    Assert.Equal<float list>([ -500.0; 950.0; 1500.0 ], List.ofArray decimals.From)
    Assert.Equal<float list>([ 2.25; 4.5; 13.333 ], List.ofArray decimals.PerYear)

[<Fact>]
let ``a field that is not exactly that form, or no axis, is refused with its reason`` () =
    let refused =
        [ null; ""; "120"; "120|"; "|950:5"; "120|950"; "120|950:"; "120|:5"; "120|950:5|"; "120|950:5:7"
          // another separator, a decimal comma, a year with a fraction, words
          "120|950:5,1500:14"; "120;950:5"; "120,5|950:4,5"; "120|950.5:5"; "120|950:x"; "abc|950:5"
          // spaces, an exponent, numbers that are none
          " 120|950:5"; "120|950:5 "; "120 | 950:5"; "1.2e2|950:5"; "NaN|950:5"; "120|950:Infinity"
          // no axis: a piece without units a year, running back, pieces out of order or on one year
          "120|950:0"; "120|950:-5"; "120|1500:14|950:5"; "120|950:5|950:14" ]
    for text in refused do
        match TimeAxis.parse text with
        | Ok axis -> failwith $"'{text}' was taken for an axis: {axis}"
        | Error why -> Assert.False(String.IsNullOrWhiteSpace why, $"'{text}' refused without a reason")

[<Fact>]
let ``x of a year on the stated axis is the sum of the web page, to the last bit, in every piece and beyond`` () =
    for text, x0, stukken in statedAxes do
        let axis = stated text
        for year in quarterYears do
            Assert.Equal(pageX x0 stukken year, TimeAxis.xOf axis year)
    // and the importer's own sum, whose x_jaar the works hang on
    let axis = stated "120|950:5|1500:14"
    for year in 900..2000 do
        Assert.Equal(importerX woordenbeeld year, TimeAxis.xOf axis (float year))

[<Fact>]
let ``the year at an x of the stated axis is the inverse, in every piece and beyond`` () =
    for text, _, _ in statedAxes do
        let axis = stated text
        for year in quarterYears do
            Assert.Equal(year, TimeAxis.yearAt axis (TimeAxis.xOf axis year), 9)
    // Woord & beeld's numbers are whole: there it is exact
    let axis = stated "120|950:5|1500:14"
    for year in 900..2000 do
        Assert.Equal(float year, TimeAxis.yearAt axis (importerX woordenbeeld year))
    Assert.Equal(5.0, TimeAxis.unitsPerYear axis 1499.0)
    Assert.Equal(14.0, TimeAxis.unitsPerYear axis 1500.0)
    Assert.Equal(5.0, TimeAxis.unitsPerYear axis 900.0)

[<Fact>]
let ``for Woord & beeld the field and the axis read back from its works are the same axis`` () =
    let field = stated "120|950:5|1500:14"
    let readBack = (TimeAxis.pieces (pointsOn woordenbeeld woordenbeeldYears)).Value
    for year in 900..2000 do
        Assert.Equal(TimeAxis.xOf field (float year), TimeAxis.xOf readBack (float year))
        Assert.Equal(TimeAxis.unitsPerYear field (float year), TimeAxis.unitsPerYear readBack (float year))
    for x in -200.0 .. 0.5 .. 9500.0 do
        Assert.Equal(TimeAxis.yearAt field x, TimeAxis.yearAt readBack x, 9)

[<Fact>]
let ``a wall that states its axis reads its years off it, also where its works do not show the bend`` () =
    // one work before 1500 and no bands: read back from the works, the axis runs straight from 975 to 1511
    let works = [ 975; 1511; 1517; 1523; 1571; 1590 ]
    let model = Journey.init [ "timeline" ] "timeline" Camera.initial
    let readBack = wall woordenbeeld works [] 48f
    Assert.Equal(Some 1385, Rendering.yearAtScreenX model readBack (float32 (importerX woordenbeeld 1400)))
    let scene = wall woordenbeeld works [] 48f |> stating "120|950:5|1500:14"
    for year in [ 960; 1000; 1100; 1400; 1490; 1500; 1510; 1600; 1950 ] do
        Assert.Equal(Some year, Rendering.yearAtScreenX model scene (float32 (importerX woordenbeeld year)))
    // a wall in one piece that states it reads the year of its axis, not of where its works hang
    let straight = wall tijdbeeld [ 1511..7..1975 ] [ 1500, 1700; 1700, 1975 ] 48f |> stating "120|1500:16"
    Assert.Equal(Some 1600, Rendering.yearAtScreenX model straight (float32 (importerX tijdbeeld 1600)))

[<Fact>]
let ``a field that is no axis is passed over: the wall reads its axis from its works and bands as before`` () =
    let works = [ 975; 1511; 1517; 1523; 1571; 1590 ]
    let bands = [ 950, 1250; 1250, 1500; 1500, 1700 ]
    let model = Journey.init [ "timeline" ] "timeline" Camera.initial
    let plain = wall woordenbeeld works bands 48f
    let garbled = wall woordenbeeld works bands 48f |> stating "120|950:5,1500:14"
    for year in [ 960; 1000; 1100; 1400; 1490; 1500; 1510; 1600 ] do
        let at = float32 (importerX woordenbeeld year)
        Assert.Equal(Some year, Rendering.yearAtScreenX model garbled at)
        Assert.Equal(Rendering.yearAtScreenX model plain at, Rendering.yearAtScreenX model garbled at)

[<Fact>]
let ``the time axis is never listed in an item's panel`` () =
    Assert.True(Rendering.isHiddenField "tijdas")
    Assert.True(Rendering.isHiddenField "x_jaar")
    Assert.False(Rendering.isHiddenField "uitgever")

// ── The decade markers as the cloud draws them (Rendering.decadeMarks) ───────────────────────────────

/// a camera at a zoom with the year 900 of the axis (at world x `x900`) 40 px in from the left
let private viewAt (zoom: float32) (x900: float) = { Camera.initial with Zoom = zoom; OffsetX = 40f - float32 x900 * zoom }

/// the decade markers of a wall at a zoom, in a view wide enough for all of them
let private marksOf (scene: Scene.Scene) (x900: float) (zoom: float32) =
    let model = { Journey.init [ "timeline" ] "timeline" Camera.initial with Camera = viewAt zoom x900 }
    (Rendering.decadeMarks model scene (Scene.positionsFor scene model.LayoutName model.Stage) 20000).Value

[<Fact>]
let ``the decades stand where the page hangs their years, labelled by the scale of their own piece`` () =
    let bands = [ 950, 1250; 1250, 1500; 1500, 1700; 1700, 1975 ]
    let stukken = [ 950.0, 5.0; 1500.0, 14.0 ]
    let x900 = pageX 120.0 stukken 900.0
    // the axis stated in the field, and the same axis read back from the works and bands
    for scene in [ wall woordenbeeld woordenbeeldYears bands 48f |> stating "120|950:5|1500:14"; wall woordenbeeld woordenbeeldYears bands 48f ] do
        for zoom, labelled in
            [ 1.0f, (fun decade -> decade >= 1500 || decade % 50 = 0)                                 // 50 px a decade, then 140
              0.3f, (fun decade -> decade % 50 = 0)                                                   // 15 and 42 px
              0.1f, (fun decade -> if decade < 1500 then decade % 100 = 0 else decade % 50 = 0) ] do // 5 and 14 px
            let marks = marksOf scene x900 zoom
            // every decade from the first band's start to the last one's end
            Assert.Equal<int list>([ 950..10..1980 ], marks |> List.map (fun mark -> mark.Decade))
            for mark in marks do
                let x = fst (Camera.worldToScreen (viewAt zoom x900) (float32 (pageX 120.0 stukken (float mark.Decade)), 0f))
                Assert.Equal(x, mark.ScreenX)
                Assert.True((labelled mark.Decade = mark.Labelled), $"{mark.Decade} at zoom {zoom}: labelled {mark.Labelled}")

[<Fact>]
let ``no two years run into each other where two pieces meet, wherever the bend`` () =
    // a bend at 1510: the thin piece labels 1500 (every 50 years), the wide one would label 1510 (every 10)
    let bend1510 = [ 950, 5.0; 1510, 14.0 ]
    let scene = wall bend1510 woordenbeeldYears [ 950, 1250; 1250, 1510; 1510, 1700; 1700, 1975 ] 48f |> stating "120|950:5|1510:14"
    let x900 = importerX bend1510 900
    for zoom in [ 0.45f; 0.6f; 0.75f; 0.8f ] do
        let labels = marksOf scene x900 zoom |> List.filter (fun mark -> mark.Labelled)
        for left, right in List.pairwise labels do
            let apart = abs (right.ScreenX - left.ScreenX)
            Assert.True(apart >= 48f, $"{left.Decade} and {right.Decade} stand {apart} px apart at zoom {zoom}")
        let years = labels |> List.map (fun mark -> mark.Decade)
        Assert.Contains(1500, years)
        Assert.DoesNotContain(1510, years)
        Assert.Contains(1550, years)
    // with room for both, both stay: ten thin years are 50 px at zoom 1
    let years = marksOf scene x900 1.0f |> List.filter (fun mark -> mark.Labelled) |> List.map (fun mark -> mark.Decade)
    Assert.Contains(1500, years)
    Assert.Contains(1510, years)

[<Fact>]
let ``a year does not come or go as the wall pans`` () =
    let bend1510 = [ 950, 5.0; 1510, 14.0 ]
    let scene = wall bend1510 woordenbeeldYears [ 950, 1250; 1250, 1510; 1510, 1700; 1700, 1975 ] 48f |> stating "120|950:5|1510:14"
    let x900 = importerX bend1510 900
    let zoom = 0.6f
    let whole = marksOf scene x900 zoom |> List.map (fun mark -> mark.Decade, mark.Labelled) |> Map.ofList
    let model = Journey.init [ "timeline" ] "timeline" Camera.initial
    let positions = Scene.positionsFor scene model.LayoutName model.Stage
    // a view 1600 px wide sliding along the whole axis, 25 px at a time: 1500 leaves it at the left while 1510 is still in it
    for left in 0.0 .. 25.0 .. (importerX bend1510 1990 - x900) * float zoom do
        let view = { viewAt zoom x900 with OffsetX = 40f - float32 x900 * zoom - float32 left }
        for mark in (Rendering.decadeMarks { model with Camera = view } scene positions 1600).Value do
            Assert.True((whole[mark.Decade] = mark.Labelled), $"{mark.Decade} labelled {mark.Labelled} with the view {left} px along")
