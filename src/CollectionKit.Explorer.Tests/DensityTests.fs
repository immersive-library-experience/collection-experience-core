module DensityTests

open Xunit
open CollectionKit.Core
open CollectionKit.Explorer

let private news (id: string) (bron: string) (tag: string) (album: bool) =
    let item = CollectionItem(Id = id, Title = id, Kind = "news")
    item.Fields["bron"] <- bron
    if tag <> "" then item.Fields["tag"] <- tag
    if album then item.Links.Add(ItemLink(TargetId = "album:1", Relation = "context-of"))
    item

let private publicEvent = news "n1" "Publieke gebeurtenis — redactionele samenvatting (tijdlijn)" "⚔️ Oorlog" false
let private delpherEvent = news "n2" "Leeuwarder courant (Delpher, Koninklijke Bibliotheek)" "watersnood" false
let private editorialMusic = news "n3" "Redactionele samenvatting in krantenstijl" "🎶 Muziek" true
let private nationalClip = news "n4" "Dagblad De Telegraaf (Delpher, Koninklijke Bibliotheek)" "muziek" true
let private regionalClip = news "n5" "Nieuwsblad van het Noorden (Delpher, Koninklijke Bibliotheek — originele kop)" "" true

[<Fact>]
let ``big events come before national clippings, which come before regional ones`` () =
    let w = Density.newsWeight
    Assert.True(w publicEvent > w delpherEvent)
    Assert.True(w delpherEvent > w editorialMusic)
    Assert.True(w editorialMusic > w nationalClip)
    Assert.True(w nationalClip > w regionalClip)

[<Fact>]
let ``a bundle that says how much an item matters is believed`` () =
    let item = news "n6" "whatever" "" false
    item.Fields["belang"] <- "0.99"
    Assert.True(Density.newsWeight item > Density.newsWeight publicEvent)

[<Fact>]
let ``the share grows with the zoom, between the two settings, and no further`` () =
    let share = Density.shareAt 0.10 0.25 3.0
    Assert.Equal(0.10, share 0.5, 6)
    Assert.Equal(0.10, share 1.0, 6)
    Assert.True(share 1.7 > 0.13 && share 1.7 < 0.22)
    Assert.Equal(0.25, share 3.0, 6)
    Assert.Equal(0.25, share 8.0, 6)

[<Fact>]
let ``at ten percent only the most important card of ten shows; covers and era markers always do`` () =
    let items = System.Collections.Generic.List<CollectionItem>()
    items.Add(CollectionItem(Id = "a", Title = "a", Kind = "album"))
    items.Add(CollectionItem(Id = "m", Title = "m", Kind = "movement"))
    for k in 1..9 do items.Add(news $"clip{k}" "Delpher" "" false)
    items.Add publicEvent
    let q = Density.quantiles items
    let shown = [ for i in 0 .. items.Count - 1 do if Density.shown q 0.10 i then i ]
    Assert.Equal<int list>([ 0; 1; items.Count - 1 ], shown)
    Assert.Equal(9, [ for i in 0 .. items.Count - 1 do if Density.shown q 0.75 i then i ] |> List.length)

[<Fact>]
let ``every decade keeps its top cards, and one event puts one card on the wall`` () =
    let items = System.Collections.Generic.List<CollectionItem>()
    let dated (id: string) (year: int) (bron: string) (tag: string) =
        let n = news id bron tag false
        n.Date <- System.DateOnly(year, 6, 1)
        items.Add n
    // the sixties: three clippings of one event plus seven regional ones
    for k in 1..3 do dated $"beatles{k}" 1964 (if k = 1 then "De Telegraaf (Delpher)" else "Leeuwarder courant (Delpher)") "beatles"
    for k in 1..7 do dated $"sixties{k}" 1965 "Delpher" ""
    // the nineties: ten public events
    for k in 1..10 do dated $"nineties{k}" 1995 "Publieke gebeurtenis" "💥 Nieuws"
    let q = Density.quantiles items
    let shown = [ for i in 0 .. items.Count - 1 do if Density.shown q 0.10 i then items[i].Id ]
    // not ten nineties cards: one card from each decade, and the sixties' card is the best Beatles clipping
    Assert.Equal(2, shown.Length)
    Assert.Contains("beatles1", shown)
    Assert.Contains(shown, fun id -> id.StartsWith "nineties")

[<Fact>]
let ``albums thin by their own importance, and the events can be switched off`` () =
    let album (id: string) (belang: string) =
        let item = CollectionItem(Id = id, Title = id, Kind = "album")
        if belang <> "" then item.Fields["belang"] <- belang
        item
    let items = System.Collections.Generic.List<CollectionItem>()
    items.Add(album "a1" "0.9")
    items.Add(album "a2" "0.2")
    items.Add(album "a3" "")
    items.Add publicEvent
    items.Add nationalClip
    let newsQ = Density.quantiles items
    let albumQ = Density.albumQuantiles items
    let shown newsShare albumShare events =
        [ for i in 0 .. items.Count - 1 do if Density.shownWith items newsQ albumQ newsShare albumShare events true i then items[i].Id ]
    Assert.Equal<string list>([ "a1"; "a2"; "a3"; "n1"; "n4" ], shown 1.0 1.0 true)
    // the top third of the albums: the one that says it matters most
    Assert.Contains("a1", shown 1.0 0.34 true)
    Assert.DoesNotContain("a2", shown 1.0 0.34 true)
    Assert.DoesNotContain("a3", shown 1.0 0.34 true)
    // events off: the public event goes, the clipping around an album stays
    Assert.DoesNotContain("n1", shown 1.0 1.0 false)
    Assert.Contains("n4", shown 1.0 1.0 false)
    Assert.True(Density.isEvent publicEvent)
    Assert.True(Density.isEvent delpherEvent)
    Assert.False(Density.isEvent nationalClip)
