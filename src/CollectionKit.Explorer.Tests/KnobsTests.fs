module KnobsTests

open Xunit
open CollectionKit.Explorer

[<Fact>]
let ``every number knob in Theme has words in Knobs`` () =
    let missing = [ for (key, _, _, _, _) in Theme.numberKnobs () do if (Knobs.find key).IsNone then key ]
    Assert.True(missing.IsEmpty, "zonder beschrijving in Knobs.fs: " + String.concat ", " missing)

[<Fact>]
let ``no words for a knob that no longer exists`` () =
    let keys = Theme.numberKnobs () |> List.map (fun (k, _, _, _, _) -> k) |> set
    let stale = Knobs.infos |> List.filter (fun i -> not (keys.Contains i.Key)) |> List.map (fun i -> i.Key)
    Assert.True(stale.IsEmpty, "niet meer in Theme.fs: " + String.concat ", " stale)

[<Fact>]
let ``every knob names a known group and every example a known scene inside the range`` () =
    let groups = Knobs.groups |> List.map fst |> set
    let ranges = Theme.numberKnobs () |> List.map (fun (k, lo, hi, _, _) -> k, (lo, hi)) |> dict
    for info in Knobs.infos do
        Assert.True(groups.Contains info.Group, $"{info.Key}: onbekende groep {info.Group}")
        Assert.False(System.String.IsNullOrWhiteSpace info.Help, $"{info.Key}: geen beschrijving")
        match info.Example with
        | Some ex ->
            Assert.Contains(ex.Scene, Knobs.scenes)
            let lo, hi = ranges[info.Key]
            Assert.True(ex.Lo >= lo && ex.Lo <= hi && ex.Hi >= lo && ex.Hi <= hi, $"{info.Key}: voorbeeld buiten bereik")
        | None -> ()

[<Fact>]
let ``setNumber clamps to the range and numberOf reads it back`` () =
    let before = Theme.numberOf "overlayStrength"
    Theme.setNumber "overlayStrength" 7.0
    Assert.Equal(Some 1.0, Theme.numberOf "overlayStrength")
    before |> Option.iter (Theme.setNumber "overlayStrength")

[<Fact>]
let ``a hidden section in the theme switches values of a field off`` () =
    let path = System.IO.Path.GetTempFileName()
    try
        System.IO.File.WriteAllText(path, """{ "hidden": { "themalijn": ["Experimenteel", "Nacht en dance"] } }""")
        Assert.True(Theme.loadFrom path)
        Assert.True((Theme.hiddenOf "themalijn").Contains "Experimenteel")
        Assert.False((Theme.hiddenOf "genre").Contains "Experimenteel")
        Assert.Equal("themalijn:Experimenteel|Nacht en dance", Theme.hiddenKey ())
        // a theme without the section switches everything back on
        System.IO.File.WriteAllText(path, "{}")
        Assert.True(Theme.loadFrom path)
        Assert.True(Theme.hidden.IsEmpty)
    finally
        System.IO.File.Delete path
