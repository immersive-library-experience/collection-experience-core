module DwaalTests

open System
open Xunit
open SkiaSharp
open CollectionKit.Core
open CollectionKit.Explorer

/// A small Fonos wall: album 0 (1969) in two stromingen (A with four more albums, B with one), three articles
/// about it (two papers that printed the same piece), three neighbours (the first of them stroming A), and two more
/// albums of 1969
let private wall () =
    let bundle = CollectionBundle()
    let add (id: string) (kind: string) (title: string) (year: int) (links: (string * string) list) =
        let item = CollectionItem(Id = id, Title = title, Kind = kind)
        item.Date <- DateOnly(year, 1, 1)
        for target, relation in links do
            item.Links.Add(ItemLink(TargetId = target, Relation = relation))
        bundle.Items.Add item
    add "album:0" "album" "At Home" 1969 [ "stroming:a", "part-of"; "stroming:b", "part-of" ]
    for i in 1..4 do add $"album:{i}" "album" $"A{i}" 1970 [ "stroming:a", "part-of" ]
    add "album:5" "album" "B1" 1970 [ "stroming:b", "part-of" ]
    add "krant:6" "news" "Kassa rinkelt voor Shocking Blue" 1969 [ "album:0", "context-of" ]
    add "krant:7" "news" "Kassa rinkelt voor Shocking Blue" 1969 [ "album:0", "context-of" ]
    add "krant:8" "news" "Venus op één" 1970 [ "album:0", "context-of" ]
    for i in 9..11 do add $"album:{i}" "album" $"Buur {i}" 1980 []
    for i in 12..13 do add $"album:{i}" "album" $"Ook 1969 {i}" 1969 []
    add "stroming:a" "movement" "Beat-golf" 1965 []
    add "stroming:b" "movement" "Van Haag naar de wereld" 1966 []
    bundle.Neighbors <- [| for i in 0 .. bundle.Items.Count - 1 -> if i = 0 then [| 14; 9; 10; 11 |] else [||] |]
    Scene.load bundle

let private words (sats: Rendering.Dwaal.Satellite[]) = sats |> Array.map (fun s -> s.Item, s.Why) |> List.ofArray

/// The grounds an article can have to hang at an album (content session, 27-11-2026): album 0 by Shocking Blue (1969)
/// with an article about it, one about the band, one chosen by hand for a moment, one only of its year; album 5 by
/// John Coltrane with an article that discusses him but not this album; two neighbours
let private groundsWall () =
    let bundle = CollectionBundle()
    let add (id: string) (kind: string) (title: string) (creator: string) (year: int) (links: (string * string) list) =
        let item = CollectionItem(Id = id, Title = title, Kind = kind, Creator = creator)
        item.Date <- DateOnly(year, 1, 1)
        for target, relation in links do
            item.Links.Add(ItemLink(TargetId = target, Relation = relation))
        bundle.Items.Add item
    add "album:0" "album" "At Home" "Shocking Blue" 1969 []
    add "krant:1" "news" "Kassa rinkelt voor At Home" "" 1969 [ "album:0", "about" ]
    add "krant:2" "news" "Shocking Blue in Japan" "" 1969 [ "album:0", "about-artist" ]
    add "krant:3" "news" "De maanlanding" "" 1969 [ "album:0", "same-moment" ]
    add "krant:4" "news" "Beatles blijven optreden" "" 1969 [ "album:0", "same-year" ]
    add "album:5" "album" "A Love Supreme" "John Coltrane" 1965 []
    add "krant:6" "news" "Sarah Vaughan: onverwoestbaar" "" 1965 [ "album:5", "about-artist" ]
    add "album:7" "album" "Buur" "Iemand" 1980 []
    add "album:8" "album" "Buur twee" "Iemand" 1981 []
    // a stroming of the year the importer still links an article to (context-of): no "gaat over"
    add "stroming:9" "movement" "Hippiedromen" "" 1969 []
    add "krant:10" "news" "Een zomer in het park" "" 1969 [ "stroming:9", "context-of" ]
    bundle.Neighbors <- [| for i in 0 .. bundle.Items.Count - 1 -> if i = 0 then [| 7; 8 |] else [||] |]
    Scene.load bundle

/// A theme with its press (fields as the importer writes them from receptie.json): a gothic album with agenda dates,
/// four pieces with a tone (one checked by hand, one from a national paper), one without a tone, one listing
let private pressWall (toned: int) =
    let bundle = CollectionBundle()
    let add (id: string) (kind: string) (date: DateOnly) (fields: (string * string) list) =
        let item = CollectionItem(Id = id, Title = id, Kind = kind)
        item.Date <- date
        for k, v in fields do
            item.Fields[k] <- v
        bundle.Items.Add item
    add "album:0" "album" (DateOnly(1985, 1, 1)) [ "thema", "gothic"; "agenda_data", "1985-04-18;1985-04-25;1985-04-18" ]
    let tones = [ "-2", "nee", "model"; "-1", "ja", "model"; "1", "nee", "hand"; "2", "ja", "model" ]
    tones |> List.truncate toned |> List.iteri (fun k (tone, national, by) ->
        add $"krant:{k + 1}" "news" (DateOnly(1983 + 2 * k, 6, 1)) [ "thema", "gothic"; "toon", tone; "landelijk", national; "toon_door", by ])
    add "krant:9" "news" (DateOnly(1986, 3, 1)) [ "thema", "gothic" ]
    add "krant:10" "news" (DateOnly(1987, 5, 1)) [ "thema", "gothic"; "agenda", "ja" ]
    add "krant:11" "news" (DateOnly(1986, 3, 1)) [ "thema", "punk"; "toon", "2" ]
    Scene.load bundle

[<Fact>]
let ``the press on the centre's theme: its pieces in order, their tone and paper, and the listings once per date`` () =
    let scene = pressWall 4
    Rendering.Dwaal.update scene None 0.0
    Rendering.Dwaal.update scene (Some 0) 0.0
    let press = Rendering.Dwaal.pressFor scene
    // the four toned pieces (items 1-4: 1983, 1985, 1987-06, 1989), the one without a tone (5: 1986) and the listing
    // (6: 1987-05), in order of date; not the piece of another theme (7)
    Assert.Equal<int list>([ 1; 2; 5; 6; 3; 4 ], press |> Array.map (fun p -> p.Item) |> List.ofArray)
    Assert.Equal<int option list>([ Some -2; Some -1; None; None; Some 1; Some 2 ], press |> Array.map (fun p -> p.Tone) |> List.ofArray)
    Assert.True(press[1].National && not press[0].National)
    Assert.True(press[4].ByHand && not press[0].ByHand)
    Assert.True(press[3].Listing)
    // agenda dates of the album (one twice) and the listing item, once per date, with what says so
    Assert.Equal<int list list>([ [ 0 ]; [ 0 ]; [ 6 ] ], Rendering.Dwaal.listed () |> Array.map (fun day -> List.ofArray day.Sources) |> List.ofArray)
    // fewer than three pieces with a tone: no course to show
    let thin = pressWall 2
    Rendering.Dwaal.update thin (Some 0) 0.0
    Assert.Empty(Rendering.Dwaal.pressFor thin)

/// Two bands of one theme: album 0 by The Sisters of Mercy with a piece about it and one about the band, album 1 by
/// Dead Can Dance with a piece about the band, and a piece of an event of the time (same-moment) at album 0
let private ownWall () =
    let bundle = CollectionBundle()
    let add (id: string) (kind: string) (creator: string) (links: (string * string) list) =
        let item = CollectionItem(Id = id, Title = id, Kind = kind, Creator = creator)
        item.Date <- DateOnly(1985, 4, 16)
        item.Fields["thema"] <- "gothic"
        if kind = "news" then item.Fields["toon"] <- "-1"
        for target, relation in links do
            item.Links.Add(ItemLink(TargetId = target, Relation = relation))
        bundle.Items.Add item
    add "album:0" "album" "The Sisters of Mercy" []
    add "album:1" "album" "Dead Can Dance" []
    add "krant:2" "news" "" [ "album:0", "about" ]
    add "krant:3" "news" "" [ "album:0", "about-artist" ]
    add "krant:4" "news" "" [ "album:1", "about-artist" ]
    add "krant:5" "news" "" [ "album:0", "same-moment" ]
    Scene.load bundle

[<Fact>]
let ``the centre's own press: the pieces about its album or its maker, not those of its moment`` () =
    let scene = ownWall ()
    Rendering.Dwaal.update scene None 0.0
    Rendering.Dwaal.update scene (Some 0) 0.0
    Assert.Equal<int list>([ 2; 3 ], Rendering.Dwaal.ownPress scene |> Seq.sort |> List.ofSeq)
    Assert.Equal("The Sisters of Mercy", Rendering.Dwaal.ownMakerName ())
    // an article: itself and the other pieces about the same album
    Rendering.Dwaal.update scene (Some 3) 0.0
    Assert.Equal<int list>([ 2; 3 ], Rendering.Dwaal.ownPress scene |> Seq.sort |> List.ofSeq)
    Rendering.Dwaal.update scene (Some 4) 0.0
    Assert.Equal<int list>([ 4 ], Rendering.Dwaal.ownPress scene |> Seq.sort |> List.ofSeq)
    Assert.Equal("Dead Can Dance", Rendering.Dwaal.ownMakerName ())

/// Titus 28-11-2026: tips as agenda. Two bands with agenda dates (one day both), three pieces with a tone, and a tip
/// on The Sisters of Mercy as a listing (agenda "ja", no tone)
[<Fact>]
let ``the agendas' own days: the centre album's dates and the tips on its band, not another band's`` () =
    let bundle = CollectionBundle()
    let add (id: string) (kind: string) (creator: string) (fields: (string * string) list) (links: (string * string) list) =
        let item = CollectionItem(Id = id, Title = id, Kind = kind, Creator = creator)
        item.Date <- DateOnly(1985, 4, 16)
        item.Fields["thema"] <- "gothic"
        for k, v in fields do
            item.Fields[k] <- v
        for target, relation in links do
            item.Links.Add(ItemLink(TargetId = target, Relation = relation))
        bundle.Items.Add item
    add "album:0" "album" "The Sisters of Mercy" [ "agenda_data", "1985-04-18" ] []
    add "album:1" "album" "Dead Can Dance" [ "agenda_data", "1986-05-07;1985-04-18" ] []
    for k in 2 .. 4 do
        add $"krant:{k}" "news" "" [ "toon", "1" ] [ "album:1", "about-artist" ]
    add "krant:5" "news" "" [ "agenda", "ja" ] [ "album:0", "about-artist" ]
    let scene = Scene.load bundle
    Rendering.Dwaal.update scene None 0.0
    Rendering.Dwaal.update scene (Some 0) 0.0
    Assert.Equal(3, (Rendering.Dwaal.pressFor scene |> Array.filter (fun p -> p.Tone.IsSome)).Length)
    // the tip's day (16-04), the day of both bands (18-04, once), Dead Can Dance's (1986)
    let days = Rendering.Dwaal.listed ()
    Assert.Equal<int list list>([ [ 5 ]; [ 0; 1 ]; [ 1 ] ], days |> Array.map (fun day -> List.ofArray day.Sources) |> List.ofArray)
    Assert.Equal<bool list>([ true; true; false ], days |> Array.map (Rendering.Dwaal.ownListed scene) |> List.ofArray)
    // Dead Can Dance's album: its days, not the tip on the Sisters
    Rendering.Dwaal.update scene (Some 1) 0.0
    Assert.Equal<bool list>([ false; true; true ], days |> Array.map (Rendering.Dwaal.ownListed scene) |> List.ofArray)
    // a stroming of the theme has nothing of its own: the whole band, none of it bright
    let stroming = CollectionItem(Id = "stroming:6", Title = "Gothic & darkwave", Kind = "movement")
    stroming.Fields["thema"] <- "gothic"
    bundle.Items.Add stroming
    let withStroming = Scene.load bundle
    Rendering.Dwaal.update withStroming (Some 6) 0.0
    Assert.Equal(3, (Rendering.Dwaal.pressFor withStroming |> Array.filter (fun p -> p.Tone.IsSome)).Length)
    Assert.Empty(Rendering.Dwaal.ownPress withStroming)
    Assert.DoesNotContain(true, Rendering.Dwaal.listed () |> Array.map (Rendering.Dwaal.ownListed withStroming))

/// Titus' route (27-11-2026): Gewoon André ↔ Cees Bergman ↔ Catapult ↔ Rubberen Robbie, as schakels (content session's
/// relations: album → schakel tekst/muziek/productie/lid/label, schakel → schakel lid-van/kwam-voort-uit)
let private schakelWall () =
    let bundle = CollectionBundle()
    let add (id: string) (kind: string) (title: string) (links: (string * string) list) =
        let item = CollectionItem(Id = id, Title = title, Kind = kind)
        item.Date <- DateOnly(1981, 1, 1)
        for target, relation in links do
            item.Links.Add(ItemLink(TargetId = target, Relation = relation))
        bundle.Items.Add item
    add "album:0" "album" "Gewoon André" [ "schakel:bergman", "tekst" ]
    add "schakel:bergman" "schakel" "Cees Bergman" [ "schakel:catapult", "lid-van"; "schakel:robbie", "lid-van" ]
    add "schakel:catapult" "schakel" "Catapult" []
    add "schakel:robbie" "schakel" "Rubberen Robbie" [ "schakel:catapult", "kwam-voort-uit" ]
    add "album:4" "album" "Een ander album" [ "schakel:bergman", "productie" ]
    bundle.Neighbors <- [| for _ in 0 .. bundle.Items.Count - 1 -> [||] |]
    Scene.load bundle

[<Fact>]
let ``schakels: a person between the works, the groups he was in, and the way from one to the other`` () =
    let scene = schakelWall ()
    Rendering.Dwaal.update scene None 0.0
    let at c = words (Rendering.Dwaal.satellitesFor scene c)
    // the album: who wrote its words, and his other album
    Assert.Equal<(int * string) list>([ 1, "tekst"; 4, "via Cees Bergman" ], at 0)
    // the person: what he did on our albums, and the groups he was in
    Assert.Equal<(int * string) list>([ 0, "schreef de tekst"; 4, "produceerde"; 2, "lid van"; 3, "lid van" ], at 1)
    // the group: the albums its member worked on (the way back to the work), its member, the group that came from it
    Assert.Equal<(int * string) list>([ 0, "via Cees Bergman"; 4, "via Cees Bergman"; 1, "lid"; 3, "ging verder als" ], at 2)
    // and from the later group back
    Assert.Equal<(int * string) list>([ 0, "via Cees Bergman"; 4, "via Cees Bergman"; 2, "kwam voort uit"; 1, "lid" ], at 3)

[<Fact>]
let ``three who did the same on an album and were in one group come as that group`` () =
    let bundle = CollectionBundle()
    let add (id: string) (kind: string) (title: string) (links: (string * string) list) =
        let item = CollectionItem(Id = id, Title = title, Kind = kind)
        item.Date <- DateOnly(1981, 1, 1)
        for target, relation in links do
            item.Links.Add(ItemLink(TargetId = target, Relation = relation))
        bundle.Items.Add item
    add "album:0" "album" "Gewoon André" [ "schakel:a", "muziek"; "schakel:b", "muziek"; "schakel:c", "muziek"; "schakel:d", "tekst" ]
    for p in [ "a"; "b"; "c" ] do add $"schakel:{p}" "schakel" $"Lid {p}" [ "schakel:catapult", "lid-van" ]
    add "schakel:d" "schakel" "Tekstschrijver" []
    add "schakel:catapult" "schakel" "Catapult" []
    bundle.Neighbors <- [| for _ in 0 .. bundle.Items.Count - 1 -> [||] |]
    let scene = Scene.load bundle
    Rendering.Dwaal.update scene None 0.0
    // one card for the three, worded by what they did and how many; the one outside the group as himself
    Assert.Equal<(int * string) list>([ 4, "tekst"; 5, "muziek: drie leden" ], words (Rendering.Dwaal.satellitesFor scene 0))
    // and the group back to the album: they wrote its music together
    Assert.Contains((0, "schreven de muziek"), words (Rendering.Dwaal.satellitesFor scene 5))

[<Fact>]
let ``an article's ground gives its word: about, about the artist, the moment, only the year`` () =
    let scene = groundsWall ()
    Rendering.Dwaal.update scene None 0.0
    let album = words (Rendering.Dwaal.satellitesFor scene 0)
    Assert.Equal<(int * string) list>(
        [ 1, "in de krant"; 3, "rond dit moment"; 2, "over Shocking Blue"; 7, "lijkt op"; 8, "lijkt op"; 4, "nieuws uit 1969" ], album)
    // from the article's side: the album of the artist it discusses, worded by that artist
    Assert.Equal<(int * string) list>([ 5, "over John Coltrane" ], words (Rendering.Dwaal.satellitesFor scene 6))
    // an article linked only to a stroming of its year: that stroming is not what it "gaat over"
    Assert.DoesNotContain((9, "gaat over"), words (Rendering.Dwaal.satellitesFor scene 10))

[<Fact>]
let ``an album gathers a few of each kind, the most particular stroming first, and room for the chance find`` () =
    let scene = wall ()
    Rendering.Dwaal.update scene None 0.0 // a new wall: no way back left over from another test
    let sats = Rendering.Dwaal.satellitesFor scene 0
    Assert.Equal(8, sats.Length)
    let got = words sats
    // two articles (the second paper's copy of the same piece is not a second find), the stroming with the fewest
    // albums and two of its albums and the other's, two that are like it, one of its year
    Assert.Equal<(int * string) list>([ 6, "in de krant"; 8, "in de krant"; 15, "stroming"; 5, "zelfde stroming"; 1, "zelfde stroming"; 9, "lijkt op"; 10, "lijkt op" ], List.take 7 got)
    let last, why = got[7]
    Assert.True((last = 12 || last = 13) && why = "ook uit 1969", $"{got[7]}")
    // stroming A is a neighbour too, but it is a stroming of the album: it does not take a chance find's place
    Assert.DoesNotContain(14, sats |> Array.map (fun s -> s.Item))
    Assert.DoesNotContain(7, sats |> Array.map (fun s -> s.Item))

[<Fact>]
let ``of its stroming an album brings the albums nearest in time first, not the stroming's first one`` () =
    let bundle = CollectionBundle()
    let add (id: string) (kind: string) (title: string) (year: int) (links: (string * string) list) =
        let item = CollectionItem(Id = id, Title = title, Kind = kind)
        item.Date <- DateOnly(year, 1, 1)
        for target, relation in links do
            item.Links.Add(ItemLink(TargetId = target, Relation = relation))
        bundle.Items.Add item
    add "album:0" "album" "First and Last and Always" 1985 [ "stroming:5", "part-of" ]
    add "album:1" "album" "Juju" 1981 [ "stroming:5", "part-of" ]
    add "album:2" "album" "In the Flat Field" 1980 [ "stroming:5", "part-of" ]
    add "album:3" "album" "Medusa" 1986 [ "stroming:5", "part-of" ]
    add "album:4" "album" "Clan of Xymox" 1985 [ "stroming:5", "part-of" ]
    add "stroming:5" "movement" "Gothic & darkwave" 1982 []
    bundle.Neighbors <- [| for _ in 0 .. bundle.Items.Count - 1 -> [||] |]
    let scene = Scene.load bundle
    Rendering.Dwaal.update scene None 0.0 // a new wall: no way back left over from another test
    let same (c: int) = [ for s in Rendering.Dwaal.satellitesFor scene c do if s.Why = "zelfde stroming" then yield s.Item ]
    // the Sisters (1985): Clan of Xymox of the same year, Medusa a year on, then Juju and In the Flat Field
    Assert.Equal<int list>([ 4; 3; 1; 2 ], same 0)
    // Juju (1981): In the Flat Field of 1980 first; of the two four years away the bundle's order
    Assert.Equal<int list>([ 2; 0; 4; 3 ], same 1)

[<Fact>]
let ``an album's stroming is the one about its maker, then one that names them, then the nearest in time`` () =
    let bundle = CollectionBundle()
    let add (id: string) (kind: string) (title: string) (creator: string) (year: int) (artiesten: string) (links: string list) =
        let item = CollectionItem(Id = id, Title = title, Kind = kind, Creator = creator)
        item.Date <- DateOnly(year, 1, 1)
        if artiesten <> "" then item.Fields["artiesten"] <- artiesten
        for target in links do
            item.Links.Add(ItemLink(TargetId = target, Relation = "part-of"))
        bundle.Items.Add item
    add "album:0" "album" "Waar ik woon en wie ik ben" "Boudewijn de Groot" 1996 "" [ "s:hb"; "s:u2"; "s:kk" ]
    add "album:1" "album" "Shpritsz" "Herman Brood & His Wild Romance" 1978 "" [ "s:hb" ]
    add "album:2" "album" "Herman van Veen I" "Herman van Veen" 1968 "" [ "s:kk" ]
    add "album:3" "album" "Ramses" "Ramses Shaffy" 1967 "" [ "s:kk" ]
    add "album:4" "album" "Liesbeth" "Liesbeth List" 1966 "" [ "s:kk" ]
    add "album:5" "album" "War" "U2" 1983 "" [ "s:u2" ]
    add "album:6" "album" "Pornography" "The Cure" 1982 "" [ "s:u2"; "s:goth" ]
    add "album:7" "album" "Juju" "Siouxsie and the Banshees" 1981 "" [ "s:goth" ]
    add "album:8" "album" "In the Flat Field" "Bauhaus" 1980 "" [ "s:goth" ]
    add "album:9" "album" "First and Last and Always" "The Sisters of Mercy" 1985 "" [ "s:goth" ]
    add "album:10" "album" "At Home" "Shocking Blue" 1969 "" [ "s:beat"; "s:sb" ]
    add "album:11" "album" "Eight Miles High" "Golden Earring" 1969 "" [ "s:sb" ]
    add "album:12" "album" "Moontan" "Golden Earring" 1973 "" [ "s:sb" ]
    add "album:13" "album" "Motions LP" "The Motions" 1968 "" [ "s:beat" ]
    add "s:hb" "movement" "Herman Brood & His Wild Romance" "" 1976 "Herman Brood, Henny Vrienten, Nits, Boudewijn de Groot" []
    add "s:kk" "movement" "Kleinkunst & chansons" "" 1965 "Boudewijn de Groot, Herman van Veen, Ramses Shaffy, Liesbeth List" []
    add "s:u2" "movement" "U2 — War & politiek engagement" "" 1983 "U2, R.E.M., The Cure, The Police" []
    add "s:goth" "movement" "Gothic & darkwave" "" 1982 "Siouxsie and the Banshees, Bauhaus, The Cure, The Sisters of Mercy" []
    add "s:beat" "movement" "Beat" "" 1968 "The Motions, Golden Earring" []
    add "s:sb" "movement" "Shocking Blue — van Haag naar de wereld" "" 1966 "The Shocking Blue (vroeg), Golden Earring" []
    bundle.Neighbors <- [| for _ in 0 .. bundle.Items.Count - 1 -> [||] |]
    let scene = Scene.load bundle
    Rendering.Dwaal.update scene None 0.0 // a new wall: no way back left over from another test
    let stromingen (c: int) = [ for s in Rendering.Dwaal.satellitesFor scene c do if s.Why = "stroming" then yield s.Item ]
    // Boudewijn de Groot: Kleinkunst names him first, though it is the biggest and the furthest in time; Herman Brood
    // names him fourth; the U2 stroming took the album by number and does not name him
    Assert.Equal<int list>([ 15; 14; 16 ], stromingen 0)
    // The Cure is named third in both: the stroming of its own year first, not the one with fewer albums
    Assert.Equal<int list>([ 17; 16 ], stromingen 6)
    // "The Shocking Blue (vroeg)" is Shocking Blue: its stroming before Beat, though Beat is smaller and nearer in time
    Assert.Equal<int list>([ 19; 18 ], stromingen 10)

[<Fact>]
let ``a lifted stroming is its albums: they fill all but one place, which is for the chance find`` () =
    let bundle = CollectionBundle()
    let add (id: string) (kind: string) (title: string) (year: int) (links: (string * string) list) =
        let item = CollectionItem(Id = id, Title = title, Kind = kind)
        item.Date <- DateOnly(year, 1, 1)
        for target, relation in links do
            item.Links.Add(ItemLink(TargetId = target, Relation = relation))
        bundle.Items.Add item
    // the U2 stroming of 30-11-2026 (eleven albums, two more of its year); one of fourteen albums with a neighbour and
    // an album of its year (Kind of Blue); a small one of three albums with the same
    for i in 0 .. 10 do add $"album:{i}" "album" $"U2 {i}" (1973 + i) [ "s:u2", "part-of" ]
    for i in 11 .. 12 do add $"album:{i}" "album" $"Ook 1983 {i}" 1983 []
    for i in 13 .. 26 do add $"album:{i}" "album" $"Blue {i}" 1959 [ "s:blue", "part-of" ]
    for i in 27 .. 29 do add $"album:{i}" "album" $"Chanson {i}" (1966 + i - 27) [ "s:kk", "part-of" ]
    add "album:30" "album" "Ook 1965" 1965 []
    add "album:31" "album" "Ook 1959" 1959 []
    add "album:32" "album" "Buur" 1990 []
    add "s:u2" "movement" "U2 — War & politiek engagement" 1983 []
    add "s:blue" "movement" "Miles Davis — Kind of Blue" 1959 []
    add "s:kk" "movement" "Kleinkunst & chansons" 1965 []
    bundle.Neighbors <- [| for i in 0 .. bundle.Items.Count - 1 -> if i = 34 || i = 35 then [| 32 |] else [||] |]
    let scene = Scene.load bundle
    Rendering.Dwaal.update scene None 0.0 // a new wall: no way back left over from another test
    let whys (c: int) = [ for s in Rendering.Dwaal.satellitesFor scene c -> s.Why ] |> List.countBy id |> List.sort
    // seven of its eleven albums and one of its year (until 30-11-2026 six, and two of 1983)
    Assert.Equal<(string * int) list>([ "ook uit 1983", 1; "uit deze stroming", 7 ], whys 33)
    // the one place goes to what is like it before its year
    Assert.Equal<(string * int) list>([ "lijkt op", 1; "uit deze stroming", 7 ], whys 34)
    // a small stroming shows all its albums and still has room for both
    Assert.Equal<(string * int) list>([ "lijkt op", 1; "ook uit 1965", 1; "uit deze stroming", 3 ], whys 35)

[<Fact>]
let ``wandering on keeps the way back first, and going back turns it round`` () =
    let scene = wall ()
    Rendering.Dwaal.animate <- false
    Rendering.Dwaal.update scene (Some 0) 0.0
    Rendering.Dwaal.update scene (Some 9) 0.0
    let first () = let s = (Rendering.Dwaal.current ()).[0] in s.Item, s.Why
    Assert.Equal(9, Rendering.Dwaal.centreItem ())
    Assert.Equal((0, "vorige"), first ())
    // a neighbour without links of its own: its year (two more albums of 1980) fills the rest
    Assert.Equal<(int * string) list>([ 0, "vorige"; 10, "ook uit 1980"; 11, "ook uit 1980" ] |> List.sort, words (Rendering.Dwaal.current ()) |> List.sort)
    Rendering.Dwaal.update scene (Some 0) 0.0
    Assert.Equal((9, "vorige"), first ())
    // let go: no swarm, no way back the next time
    Rendering.Dwaal.update scene None 0.0
    Assert.False(Rendering.Dwaal.active ())
    Assert.False(Rendering.Dwaal.shown ())
    Rendering.Dwaal.update scene (Some 0) 0.0
    Assert.DoesNotContain("vorige", Rendering.Dwaal.current () |> Array.map (fun s -> s.Why))

[<Fact>]
let ``the satellites hang round the centre inside the free wall, clear of it, and are hit there`` () =
    let scene = wall ()
    Rendering.Dwaal.animate <- false
    Rendering.Dwaal.update scene (Some 0) 0.0
    let free = SKRect(24f, 70f, 1376f, 1044f)
    // the centre hangs near the left edge: the ring moves inward, the centre with it
    let own = SKRect(30f, 500f, 96f, 566f)
    Rendering.Dwaal.layout own free 140f (fun _ -> 1f) (fun i -> scene.Bundle.Items[i].Kind <> "album")
    let rectOf i = Rendering.Dwaal.place i (SKRect(0f, 0f, 10f, 10f))
    let centre = rectOf 0
    Assert.True(centre.Height >= 140f * 1.25f - 0.5f, $"{centre}")
    for s in Rendering.Dwaal.current () do
        let r = rectOf s.Item
        Assert.True(Rendering.Dwaal.isPlaced s.Item)
        Assert.True(free.Contains r, $"{s.Item} {r} outside {free}")
        Assert.False(r.IntersectsWith centre, $"{s.Item} {r} covers the centre {centre}")
        Assert.Equal(Some s.Item, Rendering.Dwaal.hit rectOf (r.MidX, r.MidY))
    Assert.Equal(Some 0, Rendering.Dwaal.hit rectOf (centre.MidX, centre.MidY))
    Assert.Equal(None, Rendering.Dwaal.hit rectOf (1370f, 75f))
    Assert.False(Rendering.Dwaal.isPlaced 14)
