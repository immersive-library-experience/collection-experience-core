module ThemeFileTests

open System.Text.Json
open Xunit
open CollectionKit.Explorer

let private sample =
    """// Styling van de wand. Commentaar en komma's aan het eind mogen.
{
  "fonts": { "serif": "Geist", "sans": "Geist" },
  "layout": {
    "echo": 1,
    "echoLife": 1.6,          // s per ring: uitdijen, verdunnen, vervagen
    "overlayStrength": 0.85,  // dekking van het randje (0..1)
    "relax": 1,
  },
  "colors": {
    "echo": "#05C8F0",            // de selectie-echo-ringen: lichtblauw
    "overlayTints": ["#05C8F0", "#FF00BC"],
    "pill": "#071349"
  }
}
"""

let private parse (text: string) =
    JsonDocument.Parse(text, JsonDocumentOptions(CommentHandling = JsonCommentHandling.Skip, AllowTrailingCommas = true))

[<Fact>]
let ``a number is replaced in place and its comment stays`` () =
    let out = ThemeFile.setValue sample "layout" "echoLife" "2.5"
    Assert.Contains("\"echoLife\": 2.5,          // s per ring", out)
    Assert.Contains("\"overlayStrength\": 0.85,", out)
    use doc = parse out
    Assert.Equal(2.5, doc.RootElement.GetProperty("layout").GetProperty("echoLife").GetDouble())

[<Fact>]
let ``the same key in two sections: only the asked section changes`` () =
    let out = ThemeFile.setValue sample "colors" "echo" "\"#FF00BC\""
    use doc = parse out
    Assert.Equal(1.0, doc.RootElement.GetProperty("layout").GetProperty("echo").GetDouble())
    Assert.Equal("#FF00BC", doc.RootElement.GetProperty("colors").GetProperty("echo").GetString())
    Assert.Contains("// de selectie-echo-ringen", out)

[<Fact>]
let ``a missing key is added to its section`` () =
    let out = ThemeFile.setValue sample "layout" "albumShare" "0.5"
    use doc = parse out
    Assert.Equal(0.5, doc.RootElement.GetProperty("layout").GetProperty("albumShare").GetDouble())
    Assert.Equal(1.6, doc.RootElement.GetProperty("layout").GetProperty("echoLife").GetDouble())

[<Fact>]
let ``a missing section is added to the root`` () =
    let out = ThemeFile.setValue sample "assets" "digits" "\"assets/cijfers\""
    use doc = parse out
    Assert.Equal("assets/cijfers", doc.RootElement.GetProperty("assets").GetProperty("digits").GetString())
    Assert.Equal("#071349", doc.RootElement.GetProperty("colors").GetProperty("pill").GetString())

[<Fact>]
let ``an array value is replaced whole`` () =
    let out = ThemeFile.setValue sample "colors" "overlayTints" "[\"#000000\"]"
    use doc = parse out
    Assert.Equal(1, doc.RootElement.GetProperty("colors").GetProperty("overlayTints").GetArrayLength())
    Assert.Equal("#071349", doc.RootElement.GetProperty("colors").GetProperty("pill").GetString())

[<Fact>]
let ``the last entry of a section, without a trailing comma, is replaced too`` () =
    let out = ThemeFile.setValue sample "colors" "pill" "\"#000000\""
    use doc = parse out
    Assert.Equal("#000000", doc.RootElement.GetProperty("colors").GetProperty("pill").GetString())

[<Fact>]
let ``numbers are written short and with a dot`` () =
    Assert.Equal("0.85", ThemeFile.formatNumber 0.85)
    Assert.Equal("1", ThemeFile.formatNumber 1.0)
    Assert.Equal("0.1235", ThemeFile.formatNumber 0.123456)
    Assert.Equal("120", ThemeFile.formatNumber 120.0)
