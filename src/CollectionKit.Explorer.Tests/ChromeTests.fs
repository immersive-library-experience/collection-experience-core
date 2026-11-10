module ChromeTests

open Xunit
open SkiaSharp
open CollectionKit.Explorer.Rendering

// The regression behind these: the tijdsnede registered its panel surface first and its close
// ring second; a first-match hit test handed every tap on the ring to the panel, so the panel
// could not be closed. Chrome drawn later lies on top and must win.

let private panel = ChromePanel, SKRect(0f, 550f, 1600f, 1000f)
let private ring = ChromeBack, SKRect(1540f, 558f, 1588f, 606f)
let private image = ChromeImmerse, SKRect(30f, 580f, 450f, 940f)

[<Fact>]
let ``a close ring registered after the panel wins on the ring`` () =
    Assert.Equal(Some ChromeBack, hitTestChromeIn [ panel; ring ] (1564f, 582f))

[<Fact>]
let ``the panel still catches taps beside the ring`` () =
    Assert.Equal(Some ChromePanel, hitTestChromeIn [ panel; ring ] (800f, 700f))

[<Fact>]
let ``a panel image registered after the panel is tappable`` () =
    Assert.Equal(Some ChromeImmerse, hitTestChromeIn [ panel; image; ring ] (200f, 700f))

[<Fact>]
let ``nothing registered under the point falls through to the wall`` () =
    Assert.Equal(None, hitTestChromeIn [ panel; ring ] (800f, 100f))

[<Fact>]
let ``registration order matters only where rects overlap`` () =
    // ring first, panel second: the panel would swallow the ring — the renderer must not do this
    Assert.Equal(Some ChromePanel, hitTestChromeIn [ ring; panel ] (1564f, 582f))
