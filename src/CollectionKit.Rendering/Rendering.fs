module CollectionKit.Explorer.Rendering

open System
open CollectionKit.Journey
open CollectionKit.Explorer.Scene
open SkiaSharp
open CollectionKit.Explorer.Theme

/// Pure-ish rendering of a Journey Model + Scene onto an SKCanvas. No state lives here; the same
/// function paints the interactive window and the headless --screenshot frame, so what you verify
/// headlessly is exactly what visitors see.
///
/// The fullscreen stages (Immersed/Reading) recreate the original Rijksmuseum installation's
/// FullScreenViewDialog: black behind the work, translucent #4C000000 strips for title and story,
/// white Arial text, a molecule icon for "find related" and a QR code in the details column.
///
/// Colours and font families come from Theme (theme.json) and are read at draw time, so the host
/// can restyle a running wall without a restart.

/// The spotlight: every item rises once per `spotlightPeriod`, staggered by the golden ratio so
/// neighbours never sync up; a rise lasts `spotlightSeconds` and follows a raised cosine (grow,
/// peak, shrink, easing in and out). Its weight sets both the cross-fade alpha and, through `itemRect`, the size:
/// a rising item grows `spotlightGrow` times and pushes its neighbours away (the relaxation
/// sees the bigger rect), and they flow back as it shrinks. `now` is the wall clock in seconds
/// as read at the start of the frame (and by the relaxation between frames).
module Spotlight =
    let clock () = float (DateTime.UtcNow.Ticks % (86400L * TimeSpan.TicksPerSecond)) / float TimeSpan.TicksPerSecond
    /// the spotlight's own time: it advances with the wall clock, `pace` times as fast (the
    /// host raises the pace while someone stands near), so the rhythm quickens without a jump
    let mutable now = clock ()
    let mutable pace = 1.0
    let mutable private lastWall = clock ()
    let advance () =
        let wall = clock ()
        let dt = max 0.0 (min 0.5 (wall - lastWall))
        lastWall <- wall
        now <- now + dt * pace

    let weight (i: int) : float32 =
        let period = max 1.0 spotlightPeriod
        let share = min 1.0 (spotlightSeconds / period)
        let phase = float i * 0.6180339887
        let t = (now / period + phase) % 1.0
        // a raised cosine: it starts and ends with zero slope, so the growth eases in and out
        // (a half sine would begin at full speed - a visible kick)
        // (during the tour the large covers take turns instead: Tour.spotlightShare)
        if t < share then float32 (0.5 * (1.0 - cos (2.0 * Math.PI * t / share))) * Tour.spotlightShare () else 0f

    /// the size factor of item i at this moment
    let grow (i: int) : float32 = 1f + (float32 spotlightGrow - 1f) * weight i

/// The lift: the selected item (a lidar dwell, or any tap when the profile says so) grows in
/// place, fast, until the album's title, artist, year and description fit inside its square -
/// or a card's whole text is readable - and the relaxation pushes its neighbours aside. The
/// next interaction elsewhere lets it shrink back. Presentation state, like the spotlight: the
/// journey model does not know it.
module Lift =
    let mutable private item = -1
    let mutable private target = 0f       // the lifted height, screen pixels
    let mutable private since = 0.0       // when the growth, or the shrink, started
    let mutable private releasing = false
    let mutable private fromFactor = 1f   // the size factor the growth started from, or the shrink
    let mutable private lastFactor = 1f   // the lifted item's factor as last computed
    // the dwell: the item under a still finger, and how far the dwell has come (0..1)
    let mutable private dwellItem = -1
    let mutable private dwellProgress = 0f
    let mutable private dwellFactor = 1f
    let mutable private guided = false    // lifted by the radar's guide, not by a finger: a pan does not end it
    /// The wall operated by lift and dwell (kiosk): the fullscreen story carries no small
    /// controls — no back arrow, no network icon — a tap anywhere closes it (the host's rule)
    let mutable minimalChrome = false

    let private ease (t: float) =
        let t = max 0.0 (min 1.0 t)
        float32 (t * t * (3.0 - 2.0 * t))

    let private progress () = ease ((Spotlight.clock () - since) / max 0.05 liftSeconds)

    /// the item lifted, or still shrinking back
    let current () = if item >= 0 then Some item else None
    /// lifted and staying up
    let isLifted (i: int) = i = item && not releasing
    /// lifted by a visitor's own choice and staying up (not by the guide or attract mode): de dwaal gathers round it
    let chosen () = if item >= 0 && not releasing && not guided then Some item else None
    /// seconds since the standing lift began (negative while shrinking back, or none): the
    /// selection echo reads this to time its rings
    let age () = if item >= 0 && not releasing then Spotlight.clock () - since else -1.0
    /// the item under a still finger and the dwell's progress, while there is one
    let dwelling () = if dwellItem >= 0 && dwellProgress > 0f then Some(dwellItem, dwellProgress) else None
    /// held by a finger or lifted: the relaxation moves the neighbours, not this one
    let holds (i: int) = (i = item && not releasing) || i = dwellItem

    /// every frame from the host: the item under a still finger and how far its dwell has come
    /// (-1 when there is none); it grows to liftDwellGrow as the dwell completes
    let dwell (i: int) (p: float32) =
        if i <> dwellItem then dwellFactor <- 1f
        dwellItem <- i
        dwellProgress <- max 0f (min 1f p)

    let set (i: int) (heightPx: float32) =
        // the lift carries on from the dwell's size, no jump
        fromFactor <- (if i = dwellItem then dwellFactor elif i = item then lastFactor else 1f)
        item <- i
        target <- heightPx
        since <- Spotlight.clock ()
        releasing <- false
        guided <- false
        dwellItem <- -1
        dwellProgress <- 0f

    /// the guide's lift: the same, but a pan of the wall (the visitor walking) does not end it
    let setGuided (i: int) (heightPx: float32) =
        set i heightPx
        guided <- true
    let isGuided () = item >= 0 && guided && not releasing

    /// the growth done at once (the headless frame)
    let complete () = since <- Spotlight.clock () - liftSeconds - 1.0
    /// everything let go at once, no shrink (between headless frames)
    let clear () =
        item <- -1
        releasing <- false
        guided <- false
        dwellItem <- -1
        dwellProgress <- 0f

    let release () =
        if item >= 0 && not releasing then
            fromFactor <- lastFactor
            releasing <- true
            since <- Spotlight.clock ()

    /// once a frame: a shrink that has finished lets go of the item
    let tick () =
        if item >= 0 && releasing && progress () >= 1f then item <- -1

    /// a real move of the wall ends a chosen lift, not the guide's
    let releaseUnlessGuided () = if not guided then release ()

    /// how far the panel was shifted to stay on screen in the last frame (the hit test
    /// follows it); the shift fades with the growth so the panel glides in from its item
    let mutable offset = (0f, 0f)

    /// the panel's rect: the item's, shifted into the screen with a margin
    let panelRect (rect: SKRect) (width: int) (height: int) =
        let m = 12f
        let dx =
            if rect.Width >= float32 width - 2f * m then (float32 width - rect.Width) / 2f - rect.Left
            elif rect.Left < m then m - rect.Left
            elif rect.Right > float32 width - m then float32 width - m - rect.Right
            else 0f
        let dy =
            if rect.Height >= float32 height - 2f * m then (float32 height - rect.Height) / 2f - rect.Top
            elif rect.Top < m then m - rect.Top
            elif rect.Bottom > float32 height - m then float32 height - m - rect.Bottom
            else 0f
        let p = if releasing then 1f - progress () else progress ()
        offset <- (dx * p, dy * p)
        SKRect(rect.Left + dx * p, rect.Top + dy * p, rect.Right + dx * p, rect.Bottom + dy * p)

    /// the size factor of item i, given its unlifted height on screen
    let factor (i: int) (h0: float32) : float32 =
        if i = item && h0 > 0f then
            let full = max 1f (target / h0)
            let f =
                if releasing then 1f + (fromFactor - 1f) * (1f - progress ())
                else fromFactor + (full - fromFactor) * progress ()
            lastFactor <- f
            f
        elif i = dwellItem then
            // fast from the first moment: the finger should see at once that it is heard
            dwellFactor <- 1f + (float32 liftDwellGrow - 1f) * sqrt (max 0f dwellProgress)
            dwellFactor
        else 1f

/// The radar's visitor as the wall draws them (docs/beeldengeluid-human-joystick.md), fed every
/// tick by the host. Screen space. The lens, the wave, the column, the trail, the guide and the
/// invitation all read this; nothing here talks back to the sensor.
module Presence =
    let mutable x = -1f              // screen x of the visitor as the column shows them; < 0 = nobody
    let mutable lensX = -1f          // where the lens, the guide and the stream light are: follows damped
    let mutable proximity = 0f       // 0 far .. 1 at the glass (smoothed)
    let mutable near = 0f            // zone weights 0..1
    let mutable joystick = 0f
    let mutable glass = 0f
    let mutable level = 1f           // how much the body steers right now (the host's hand-over)
    let mutable speed = 0f           // window widths per second, sideways
    let mutable year: int option = None
    let mutable arrivedAt = -100.0   // Spotlight.clock of the last arrival: the wave runs from it
    let mutable inviteSince = -100.0 // when the visitor reached the glass; < 0 = not there
    let mutable gestured = false     // they have made a gesture: no invitation needed
    /// where they walked: (screen x, year, clock), sampled by the host, fading over trailSeconds
    let trail = ResizeArray<struct (float32 * int * float)>()
    let mutable leftAt = -100.0
    let mutable lastYear = 0
    /// the other persons the radar sees: (screen x, proximity, near weight); they get a thinner
    /// column and steer nothing
    let mutable others: (float32 * float32 * float32) list = []
    /// how strongly the lens works right now: from the near zone on, fully in the joystick zone
    let strength () = if x < 0f then 0f else level * max joystick (0.6f * near)

/// The lens: around the visitor's line everything is a little larger, most in the heart and
/// falling off to `lensWidth`; the relaxation pushes the neighbours aside like it does for the
/// spotlight and the lift. A visitor walking along sees the wall swell under them.
/// The wall's attract mode as the host reports it: the renderer fades the logo shapes in and out
module Attract =
    let mutable active = false
    let mutable private since = -100.0
    let set (on: bool) =
        if on <> active then
            active <- on
            since <- Spotlight.clock ()
    /// a headless screenshot pins the level (--attract); < 0 = live
    let mutable forced = -1f
    /// 0..1: in over three seconds, out over one
    let level () =
        let t = Spotlight.clock () - since
        if forced >= 0f then forced
        elif active then float32 (min 1.0 (t / 3.0)) else float32 (max 0.0 (1.0 - t / 1.0))

/// Lava's digits and icons (PNG tiles with the light baked in), loaded once per path and
/// trimmed to their drawn pixels so they set like type. theme.json "assets" names the folders.
module Glyphs =
    let private cache = Collections.Generic.Dictionary<string, (SKBitmap * SKRect) option>()
    let private load (path: string) =
        match cache.TryGetValue path with
        | true, hit -> hit
        | _ ->
            let hit =
                if path <> "" && IO.File.Exists path then
                    let bmp = SKBitmap.Decode path
                    if isNull bmp then None
                    else
                        let px = bmp.Pixels
                        let mutable x0, y0, x1, y1 = bmp.Width, bmp.Height, -1, -1
                        for y in 0 .. bmp.Height - 1 do
                            for x in 0 .. bmp.Width - 1 do
                                if px[y * bmp.Width + x].Alpha > 8uy then
                                    if x < x0 then x0 <- x
                                    if x > x1 then x1 <- x
                                    if y < y0 then y0 <- y
                                    if y > y1 then y1 <- y
                        if x1 < 0 then None
                        else Some(bmp, SKRect(float32 x0, float32 y0, float32 (x1 + 1), float32 (y1 + 1)))
                else None
            cache[path] <- hit
            hit
    let digit (c: char) = if digitsDir = "" then None else load (IO.Path.Combine(digitsDir, string c + ".png"))
    let icon (name: string) = if iconsDir = "" then None else load (IO.Path.Combine(iconsDir, name + ".png"))

module Lens =
    let factor (sx: float32) =
        let s = Presence.strength ()
        if s <= 0.001f then 1f
        else
            let d = abs (sx - Presence.lensX) / max 1f (float32 lensWidth)
            if d >= 1f then 1f else 1f + (float32 lensGrow - 1f) * s * (1f - d * d)

/// The wave: when someone enters the radar's zone, one ripple runs out from their place through
/// the wall (0.8 s): the wall noticed them. Once, not again while they linger at the edge.
module Wave =
    let factor (sx: float32) =
        let t = Spotlight.clock () - Presence.arrivedAt
        if t < 0.0 || t > 0.8 || Presence.x < 0f then 1f
        else
            let front = float32 t * 1600f
            let d = abs (abs (sx - Presence.x) - front)
            if d > 180f then 1f else 1f + 0.16f * (1f - float32 t / 0.8f) * (0.5f + 0.5f * cos (float32 Math.PI * d / 180f))

/// The guide: in the lens the most important items light up the way a lidar dwell lights them,
/// and the most important one gets a short lift - a foretaste of the selection before anything
/// is touched. The host picks them each tick; this only draws.
module Guide =
    /// (item, strength 0..1) of the rings drawn this frame
    let mutable rings: (int * float32) list = []

    /// how important an item is to point out while passing: news by the Density ranking,
    /// albums by the bundle's `belang` or, lacking that, by having a story to tell
    let importance (scene: Scene) (i: int) : float32 =
        let item = scene.Bundle.Items[i]
        match item.Kind with
        | "news" -> float32 (Density.newsWeight item)
        | "movement" -> 0.7f
        | "album" ->
            let belang =
                match item.Fields.TryGetValue "belang" with
                | true, v ->
                    match Double.TryParse(v, Globalization.NumberStyles.Float, Globalization.CultureInfo.InvariantCulture) with
                    | true, b -> float32 b
                    | _ -> 0f
                | _ -> 0f
            if belang > 0f then belang else 0.55f + 0.15f * min 1f (float32 item.Summary.Length / 200f)
        | _ -> 0f

/// time since the previous cloud frame, for the COLLECTIONKIT_DEBUG frame line
let private frameClock = Diagnostics.Stopwatch.StartNew()
let mutable private debugParts = ""

/// The stream light, drawn small. The bands and the glow around the threads are wide blurs, and
/// a blur of a quarter-size picture scaled back up looks the same for a sixteenth of the work
/// (at full size the blurs took two thirds of a frame and the wall dropped to 15 fps, which made
/// every movement stutter). Both are light: they add up on the wall (additive blending), so
/// where bands or threads cross it gets brighter instead of muddier.
module private StreamLayers =
    let scale = 0.2f
    let mutable private surface: SKSurface = null
    let mutable private surfaceSize = (0, 0)

    let private small (width: int) (height: int) =
        let lw, lh = max 1 (int (ceil (float32 width * scale))), max 1 (int (ceil (float32 height * scale)))
        if isNull surface || surfaceSize <> (lw, lh) then
            if not (isNull surface) then surface.Dispose()
            // the window's own pixel format: a different one would send every scaled-up draw
            // down Skia's slow, converting path
            surface <- SKSurface.Create(SKImageInfo(lw, lh, SKImageInfo.PlatformColorType, SKAlphaType.Premul))
            surfaceSize <- (lw, lh)
        surface

    /// runs `draw` (in screen coordinates) on the small surface, then lays the picture over
    /// the wall, scaled up with plain bilinear filtering (bicubic cost four times as much and
    /// a blur cannot tell the difference). One layer for bands and threads together: the
    /// scaled-up draw is the expensive part, so it happens once
    let light (canvas: SKCanvas) (width: int) (height: int) (draw: SKCanvas -> unit) =
        let c = (small width height).Canvas
        c.Clear SKColors.Transparent
        c.Save() |> ignore
        c.Scale scale
        draw c
        c.Restore()
        use image = surface.Snapshot()
        // the layer is laid over the wall the ordinary way (Skia's fast path); the light
        // inside it added up already, and the wall under it is dark
        use paint = new SKPaint(FilterQuality = SKFilterQuality.Low)
        canvas.DrawImage(image, SKRect(0f, 0f, float32 width, float32 height), paint)

/// Card kinds render as text tiles instead of covers: "news" as newspaper clippings,
/// "movement" as era/genre markers (slightly larger, dark blue).
let private isCard (kind: string) = kind = "news" || kind = "movement" || kind = "schakel"

/// What the KB allows for a newspaper article (field "rechten", CollectionKit.Import.MusicNews):
/// "vrij" = the whole page may be shown; anything else = a thumbnail of the page within 200 x 200
/// device pixels and a snippet, with a link through to Delpher.
module Rights =
    /// 200 device pixels in the canvas's logical pixels: the host divides by its ui scale
    let mutable thumbMax = 200f
    /// device pixels per logical pixel (the host's ui scale): the page background's blur and
    /// maximum height are set in device pixels, because readability depends on the size on the glass
    let mutable deviceScale = 1f

let private freeOfRights (item: CollectionKit.Core.CollectionItem) =
    match item.Fields.TryGetValue "rechten" with
    | true, v -> v = "vrij"
    | _ -> true   // not a newspaper article: no such limit

/// The page thumbnail of a protected article at its own size, never past Rights.thumbMax, in the
/// top-left corner of `area`; returns the rect it took.
let private drawPageThumb (canvas: SKCanvas) (bitmap: SKBitmap) (area: SKRect) (alpha: byte) =
    let s = min 1f (min (Rights.thumbMax / float32 bitmap.Width) (Rights.thumbMax / float32 bitmap.Height))
    let w, h = float32 bitmap.Width * s, float32 bitmap.Height * s
    let dst = SKRect(area.Left, area.Top, area.Left + w, area.Top + h)
    use paint = new SKPaint(FilterQuality = SKFilterQuality.High, Color = SKColors.White.WithAlpha alpha)
    use shadow = new SKPaint(Color = SKColors.Black.WithAlpha(byte (float32 alpha * 0.5f)), MaskFilter = SKMaskFilter.CreateBlur(SKBlurStyle.Normal, 6f))
    canvas.DrawRect(SKRect(dst.Left + 2f, dst.Top + 4f, dst.Right + 2f, dst.Bottom + 4f), shadow)
    canvas.DrawBitmap(bitmap, dst, paint)
    dst

/// The article's own zones on its printed page (field "zones": "x y w h;x y w h", fractions of
/// the page, as Delpher's viewer outlines them), set only for an article free of rights.
let private zonesOf (item: CollectionKit.Core.CollectionItem) =
    match item.Fields.TryGetValue "zones" with
    | true, v ->
        v.Split(';', StringSplitOptions.RemoveEmptyEntries)
        |> Array.choose (fun zone ->
            let p =
                zone.Split(' ', StringSplitOptions.RemoveEmptyEntries)
                |> Array.choose (fun s ->
                    match Single.TryParse(s, Globalization.NumberStyles.Float, Globalization.CultureInfo.InvariantCulture) with
                    | true, f -> Some f
                    | _ -> None)
            if p.Length = 4 then Some(SKRect(p[0], p[1], p[0] + p[2], p[1] + p[3])) else None)
        |> List.ofArray
    | _ -> []

/// The duotone of the printed pages (pageDuotone): luminance mapped onto ink → paper, mixed
/// with the original by the strength. Built once per setting, not per page.
let mutable private duotoneKey = struct (SKColors.Empty, SKColors.Empty, -1.0)
let mutable private duotoneFilter : SKColorFilter = null
let private pageFilter () =
    let key = struct (pageDuotoneDarkColor, pageDuotoneLightColor, pageDuotone)
    if key <> duotoneKey then
        duotoneKey <- key
        if not (isNull duotoneFilter) then duotoneFilter.Dispose()
        duotoneFilter <-
            if pageDuotone < 0.01 then null
            else
                let t = float32 pageDuotone
                let d, l = pageDuotoneDarkColor, pageDuotoneLightColor
                // a row of the 4x5 colour matrix: luminance weights scaled onto ink..paper, the
                // ink as translation (Skia takes the translation column in 0..1)
                let row (dc: byte) (lc: byte) (identity: float32[]) =
                    let span = (float32 lc - float32 dc) / 255f
                    let duo = [| span * 0.2126f; span * 0.7152f; span * 0.0722f; 0f; float32 dc / 255f |]
                    Array.map2 (fun a b -> t * a + (1f - t) * b) duo identity
                SKColorFilter.CreateColorMatrix(Array.concat [
                    row d.Red l.Red [| 1f; 0f; 0f; 0f; 0f |]
                    row d.Green l.Green [| 0f; 1f; 0f; 0f; 0f |]
                    row d.Blue l.Blue [| 0f; 0f; 1f; 0f; 0f |]
                    [| 0f; 0f; 0f; 1f; 0f |] ])
    duotoneFilter

/// The page background blurred once at its own resolution (the blur is set in device pixels on
/// the glass and converted to the background's pixels), kept for the frames that follow.
let mutable private backdropKey = struct (0, -1)
let mutable private backdropImage : SKImage = null
let private blurredBackdrop (bitmap: SKBitmap) (sigma: float32) =
    let key = struct (Runtime.CompilerServices.RuntimeHelpers.GetHashCode bitmap, int (round (sigma * 20f)))
    if key <> backdropKey || isNull backdropImage then
        if not (isNull backdropImage) then backdropImage.Dispose()
        backdropImage <-
            if sigma < 0.05f then SKImage.FromBitmap bitmap
            else
                use surface = SKSurface.Create(SKImageInfo(bitmap.Width, bitmap.Height))
                use blur = SKImageFilter.CreateBlur(sigma, sigma, SKShaderTileMode.Clamp)
                use paint = new SKPaint(ImageFilter = blur)
                surface.Canvas.Clear SKColors.Black
                surface.Canvas.DrawBitmap(bitmap, 0f, 0f, paint)
                surface.Snapshot()
        backdropKey <- key
    backdropImage

/// A newspaper article's printed page in `area` (overleg KB 12-11-2026): the bundle's small
/// rendition blurred and dimmed (pageBackdropBlur, pageBackdropDim) so the running text cannot be
/// read, never taller than pageBackdropMax device pixels, centred; and for an article free of
/// rights its own zones on top, sharp and in place, from the hi-res page that carries nothing but
/// those zones. Returns the page's rectangle and whether the article itself is readable.
let private drawNewsPage (canvas: SKCanvas) (scene: Scene) (item: int) (backdrop: SKBitmap) (area: SKRect) =
    let info = scene.Bundle.Items[item]
    let bw, bh = float32 backdrop.Width, float32 backdrop.Height
    let maxH = float32 pageBackdropMax / Rights.deviceScale
    let s = min (area.Width / bw) (min area.Height maxH / bh)
    let w, h = bw * s, bh * s
    let page = SKRect(area.MidX - w / 2f, area.MidY - h / 2f, area.MidX + w / 2f, area.MidY + h / 2f)
    let sigma = float32 pageBackdropBlur * bh / max 1f (h * Rights.deviceScale)
    use paint = new SKPaint(FilterQuality = SKFilterQuality.High, ColorFilter = pageFilter ())
    canvas.DrawImage(blurredBackdrop backdrop sigma, page, paint)
    if pageBackdropDim > 0.0 then
        use veil = new SKPaint(Color = SKColors.Black.WithAlpha(byte (255.0 * min 1.0 pageBackdropDim)))
        canvas.DrawRect(page, veil)
    let zones = if freeOfRights info then zonesOf info else []
    let readable =
        match zones, Scene.fullImageFor scene item with
        | _ :: _, Some zonesOnly when Scene.hasHiRes scene item ->
            let zw, zh = float32 zonesOnly.Width, float32 zonesOnly.Height
            for z in zones do
                let src = SKRect(z.Left * zw, z.Top * zh, z.Right * zw, z.Bottom * zh)
                let dst = SKRect(page.Left + z.Left * w, page.Top + z.Top * h, page.Left + z.Right * w, page.Top + z.Bottom * h)
                canvas.DrawBitmap(zonesOnly, src, dst, paint)
            true
        | _ -> false
    page, readable

/// De dwaal, the fourth step of Fonos ("Sta stil / Beweeg / Kies / Dwaal verder"; "herkenning als ingang, verdwalen
/// als route, de toevalstreffer als bestemming"). A visitor selects an album, an article or a stroming, and what is
/// related gathers round it on the wall: the articles about it, its stroming and two more albums of that stroming,
/// what is like it, what is of the same year, each with a word for why. A tap on one of them makes it the new centre:
/// the visitor wanders on. The previous centre stays in the swarm as "vorige", the way back. The rest of the wall
/// steps back under a veil; a tap on it closes the swarm. On a time-pinned wall of a swarm journey whose profile asks
/// for it (renderer "dwaal": "true"), round the work in the side panel (the mouse) or the work a visitor lifted (the
/// kiosk); the satellites are drawn and hit where they hang in the swarm (itemRect asks `place`).
module Dwaal =
    let mutable enabled = false
    /// false: the swarm stands at once (a still, the screenshot mode, has no time to gather)
    let mutable animate = true
    /// at most this many satellites round a centre (the way back included)
    let maxSatellites = 8
    /// how long the swarm takes to gather, in seconds
    let gatherSeconds = 0.55

    /// A satellite: the item, its word for why, and whether the bond is the bundle's own (a link) or a likeness
    type Satellite = { Item: int; Why: string; Linked: bool }

    let mutable private centre = -1
    let mutable private previous = -1
    let mutable private since = DateTime.MinValue
    let mutable private satellites: Satellite[] = [||]
    let private slots = Collections.Generic.Dictionary<int, SKRect>()
    let mutable private progress = 1f
    let mutable private scene0: Scene option = None
    /// where each item of the swarm was drawn last; a new swarm starts its items from there (a tapped satellite flies
    /// from its place in the old swarm to the middle of the new one), and what leaves the swarm flies home from there
    let private drawn = Collections.Generic.Dictionary<int, SKRect>()
    let private from = Collections.Generic.Dictionary<int, SKRect>()
    let mutable private veilFrom = 0f
    /// per scene: item index by id, and per item the links that point to it (source, relation)
    let mutable private links: (Scene * Collections.Generic.Dictionary<string, int> * (int * string) list array) option = None

    let private linksOf (scene: Scene) =
        match links with
        | Some(s, ids, incoming) when LanguagePrimitives.PhysicalEquality s scene -> ids, incoming
        | _ ->
            let items = scene.Bundle.Items
            let ids = Collections.Generic.Dictionary<string, int>()
            items |> Seq.iteri (fun i item -> ids[item.Id] <- i)
            let incoming = Array.create items.Count []
            items |> Seq.iteri (fun i item ->
                for link in item.Links do
                    match ids.TryGetValue link.TargetId with
                    | true, target -> incoming[target] <- (i, link.Relation) :: incoming[target]
                    | _ -> ())
            links <- Some(scene, ids, incoming)
            ids, incoming

    let private yearOf (item: CollectionKit.Core.CollectionItem) = if item.Date.HasValue then item.Date.Value.Year else 0

    /// A name as the importer compares an album's maker with a stroming's artiesten (MatchesArtist in the MusicNews
    /// importer): its words (lower case, without what stands in parentheses, without a leading "the"), and the words of
    /// each credit part of two words or more ("Ronnie Flex" of "Lil' Kleine & Ronnie Flex")
    let private nameWords (name: string) =
        let words (n: string) =
            let t = n.ToLowerInvariant()
            let t = match t.IndexOf '(' with p when p > 0 -> t.Substring(0, p) | _ -> t
            let w = Text.RegularExpressions.Regex.Replace(t, @"[^\w\s']", " ").Split(' ', StringSplitOptions.RemoveEmptyEntries)
            if w.Length > 0 && w[0] = "the" then w[1..] else w
        let parts =
            Text.RegularExpressions.Regex.Split(name, @"\s*(?:&|\+|/|,|\band\b|\ben\b|\bwith\b|\bmet\b|\bfeaturing\b|\bfeat\.)\s*",
                                                Text.RegularExpressions.RegexOptions.IgnoreCase)
        [ yield words name
          if parts.Length > 1 then
              for p in parts do
                  let w = words p
                  if w.Length >= 2 then yield w ]
        |> List.filter (fun w -> w.Length > 0)

    /// Two names are one maker when they are the same, or the shorter, of two words or more, begins the longer ("Bill
    /// Evans" and "Bill Evans Trio"); a first name alone never
    let private sameMaker (a: string[]) (b: string[]) =
        a = b || (let shorter, longer = if a.Length < b.Length then a, b else b, a
                  shorter.Length >= 2 && longer[.. shorter.Length - 1] = shorter)

    /// How much stroming `s` is about the maker of album `a`, by the artiesten it names: 0 it names the maker first (it is
    /// about them: "Kleinkunst & chansons" for Boudewijn de Groot), 1 it names them further on ("Herman Brood & His Wild
    /// Romance" names him fourth), 2 not at all (an album it took by number, or a bundle without artiesten)
    let private bondOf (stroming: CollectionKit.Core.CollectionItem) (album: CollectionKit.Core.CollectionItem) =
        match album.Creator, stroming.Fields.TryGetValue "artiesten" with
        | maker, (true, named) when not (String.IsNullOrWhiteSpace maker) && not (String.IsNullOrWhiteSpace named) ->
            let ours = nameWords maker
            let names = named.Split(',', StringSplitOptions.RemoveEmptyEntries ||| StringSplitOptions.TrimEntries)
            match names |> Array.tryFindIndex (fun n -> nameWords n |> List.exists (fun x -> ours |> List.exists (sameMaker x))) with
            | Some 0 -> 0
            | Some _ -> 1
            | None -> 2
        | _ -> 2

    /// The satellites of centre `c`. First the way back ("vorige"), then the bundle's own links, a few of each kind
    /// (an album: two articles about it, its stroming and two more albums of that stroming; an article: the album it
    /// is about and two more articles about that album; a stroming: four of its albums); then always room for the
    /// chance find: two that are like it (the kNN neighbours) and one of the same year. What is left fills from the
    /// same sources, in the same order. Two satellites never carry the same title (two papers that printed the same
    /// piece on the same day are one find), and an item that several sources name is counted, and worded, by the
    /// strongest bond: a second stroming of the album that is also its neighbour is a "stroming", and does not take
    /// the place of a chance find.
    let satellitesFor (scene: Scene) (c: int) : Satellite[] =
        let items = scene.Bundle.Items
        let ids, incoming = linksOf scene
        let picked = Collections.Generic.List<Satellite>()
        let seen = Collections.Generic.HashSet<int>([ c ])
        let titleOf (i: int) = (match items[i].Title with null -> "" | t -> t.Trim().ToLowerInvariant())
        let titles = Collections.Generic.HashSet<string>([ titleOf c ])
        let addable (i: int) = i >= 0 && i < items.Count && not (seen.Contains i) && not (titles.Contains(titleOf i))
        let add (i: int) (why: string) (linked: bool) =
            if picked.Count < maxSatellites && addable i then
                seen.Add i |> ignore
                titles.Add(titleOf i) |> ignore
                picked.Add { Item = i; Why = why; Linked = linked }
        let outgoing (relation: string) =
            [ for link in items[c].Links do
                if link.Relation = relation then
                    match ids.TryGetValue link.TargetId with
                    | true, target -> yield target
                    | _ -> () ]
        let towards (target: int) (relation: string) =
            incoming[target] |> List.filter (fun (_, r) -> r = relation) |> List.map fst |> List.rev
        // the sources, each (how many in the first round, [ item, word, linked ]), best first
        let year = yearOf items[c]
        // what an article has to do with an album, on the importer's grounds (content session, 27-11-2026): "about"
        // the album itself (its title in the piece, or confirmed by hand), "about-artist" its maker (named, the title
        // not), "same-moment" chosen by hand for an event, "same-year" only the year; "context-of" is what older
        // bundles say for the first of these
        let about = [ "about"; "context-of" ]
        let towardsAny (target: int) (relations: string list) = relations |> List.collect (towards target)
        let outgoingAny (relations: string list) = relations |> List.collect outgoing
        let artistOf (i: int) =
            match items[i].Creator with
            | null -> "de artiest"
            | s when s.Trim() = "" -> "de artiest"
            | s -> let s = s.Trim() in if s.Length > 24 then s.Substring(0, 23).TrimEnd() + "…" else s
        // the schakels (content session, 27-11-2026): an album → a person or a group by what they did on it, a schakel →
        // the group it was in or came from
        let roles = [ "tekst"; "muziek"; "productie"; "lid"; "label" ]
        let isSchakel (i: int) = items[i].Kind = "schakel"
        let albumsOf (s: int) = [ for r in roles do for a in towards s r do if items[a].Kind = "album" then yield a, r ]
        let groupsOf (s: int) = [ for link in items[s].Links do
                                    if link.Relation = "lid-van" then
                                        match ids.TryGetValue link.TargetId with
                                        | true, g -> yield g
                                        | _ -> () ]
        let counted (n: int) =
            match n with
            | 2 -> "twee" | 3 -> "drie" | 4 -> "vier" | 5 -> "vijf" | 6 -> "zes" | 7 -> "zeven"
            | n -> string n
        let linkedSources =
            match items[c].Kind with
            | "album" ->
                // of a stroming's albums the nearest in time first, or each album of it brings the same first one (on
                // the gothic wall of 28-11-2026 every swarm brought Juju); an equal distance keeps the bundle's order
                let near (a: int) =
                    let y = yearOf items[a]
                    if year <= 0 || y <= 0 then Int32.MaxValue else abs (y - year)
                // the stroming that is about the maker first (it names them first), then one that names them, then the
                // rest; of equals the nearest in time, then the one with the fewest albums. Its albums are the first
                // "zelfde stroming" too. The fewest albums alone (until 28-11-2026) gave Voor de overlevenden "Herman
                // Brood & His Wild Romance" (three albums, Boudewijn de Groot named fourth) before "Kleinkunst &
                // chansons", and At Home "Beat-golf rolt door Nederland" before "Shocking Blue — van Haag naar de wereld"
                let strominge = outgoing "part-of" |> List.sortBy (fun s -> bondOf items[s] items[c], near s, (towards s "part-of").Length)
                // three or more who did the same on it and were in one group come as that group: "muziek: vijf leden"
                // of Catapult, not five nearly equal cards (the people are one tap further)
                let schakels =
                    [ for r in roles do
                        let people = [ for s in outgoing r do if isSchakel s then yield s ]
                        let shared =
                            people |> List.collect groupsOf |> List.countBy id
                            |> List.filter (fun (_, n) -> n >= 3) |> List.sortByDescending snd |> List.tryHead
                        match shared with
                        | Some(g, n) ->
                            yield g, sprintf "%s: %s leden" r (counted n)
                            for s in people do if not (List.contains g (groupsOf s)) then yield s, r
                        | None -> for s in people -> s, r ]
                [ 2, [ for n in towardsAny c about -> n, "in de krant", true ]
                  1, [ for n in towards c "same-moment" -> n, "rond dit moment", true ]
                  2, [ for s, r in schakels -> s, r, true ]
                  1, [ for s in strominge -> s, "stroming", true ]
                  1, [ for n in towards c "about-artist" -> n, "over " + artistOf c, true ]
                  2, [ for s in strominge do for a in towards s "part-of" |> List.sortBy near do if a <> c then yield a, "zelfde stroming", true ]
                  1, [ for s, _ in schakels do for a, _ in albumsOf s do if a <> c then yield a, "via " + items[s].Title, true ] ]
            | "schakel" ->
                let did = function
                    | "tekst" -> "schreef de tekst"
                    | "muziek" -> "schreef de muziek"
                    | "productie" -> "produceerde"
                    | "lid" -> "speelde mee"
                    | "label" -> "op dit label"
                    | r -> r
                let didTogether = function
                    | "tekst" -> "schreven de tekst"
                    | "muziek" -> "schreven de muziek"
                    | "productie" -> "produceerden"
                    | "lid" -> "speelden mee"
                    | r -> r
                // a group: the albums its members worked on, "schreven de muziek" when two or more of them did
                let membersAlbums =
                    [ for m in towards c "lid-van" do for a, r in albumsOf m -> a, r, m ]
                    |> List.groupBy (fun (a, r, _) -> a, r)
                    |> List.map (fun ((a, r), hands) ->
                        a, (match hands with
                            | [ _, _, m ] -> "via " + items[m].Title
                            | _ -> didTogether r), true)
                [ 4, [ for a, r in albumsOf c -> a, did r, true ]
                  2, membersAlbums
                  2, [ for g in outgoing "lid-van" -> g, "lid van", true ]
                  2, [ for g in outgoing "kwam-voort-uit" -> g, "kwam voort uit", true ]
                  2, [ for m in towards c "lid-van" -> m, "lid", true ]
                  2, [ for m in towards c "kwam-voort-uit" -> m, "ging verder als", true ] ]
            | "news" ->
                // only an album is what an article "gaat over": its context-of to the stromingen of its year (the
                // importer still links those, 27-11-2026) says nothing about what the piece is about
                let isAlbum (i: int) = items[i].Kind = "album"
                let albums = outgoingAny about |> List.filter isAlbum
                let artists = outgoing "about-artist" |> List.filter isAlbum
                [ 1, [ for a in albums -> a, "gaat over", true ]
                  1, [ for a in artists -> a, "over " + artistOf a, true ]
                  1, [ for a in outgoing "same-moment" -> a, "rond dit moment", true ]
                  2, [ for a in albums @ artists do
                         for n in towardsAny a (about @ [ "about-artist" ]) do if n <> c then yield n, "ook in de krant", true ] ]
            // a stroming is its albums: they fill all but one place (see linkedRoom)
            | "movement" -> [ maxSatellites - 1, [ for a in towards c "part-of" -> a, "uit deze stroming", true ] ]
            | _ -> []
        let likeness =
            match scene.Bundle.Neighbors with
            | null -> []
            // a schakel comes by a link only, never as "like it" (it has a vector for its place, not for the chance find)
            | neighbours when c < neighbours.Length -> [ for j in neighbours[c] do if j < items.Count && not (isSchakel j) then yield j, "lijkt op", false ]
            | _ -> []
        let sameYear =
            if year <= 0 then []
            else
                // in an order of its own per centre (fixed, so a work always brings the same company): two works of
                // one year do not bring the same albums. An album's "same-year" articles are of its time, not about
                // it: "nieuws uit 1969"
                [ for j in 0 .. items.Count - 1 do if items[j].Kind = "album" && yearOf items[j] = year then yield j, sprintf "ook uit %d" year, false
                  if items[c].Kind = "album" then
                      for n in towards c "same-year" do yield n, sprintf "nieuws uit %d" year, false ]
                |> List.sortBy (fun (j, _, _) -> hash (c, j))
        // a schakel is a person or a group: its own links are all there is (no neighbours, no year of its own)
        let sources = if isSchakel c then linkedSources else linkedSources @ [ 2, likeness; 1, sameYear ]
        // the bundle's own links take at most this many of the first round, so that there is always room for the chance
        // find (two that are like it and one of its year); what they leave out comes back while there is room
        // A stroming leaves one place, for one chance find. Until 30-11-2026 it left three, so the lifted U2 stroming
        // showed 6 of its 11 albums and two "ook uit 1983".
        let linkedRoom =
            match items[c].Kind with
            | "schakel" -> maxSatellites
            | "movement" -> maxSatellites - 1
            | _ -> maxSatellites - 3
        // an item that several sources name belongs to the first (the strongest bond): its word, and its turn
        let owner = Collections.Generic.Dictionary<int, string * bool>()
        let own =
            [ for take, source in sources ->
                take, Collections.Generic.Queue<int>([ for i, why, linked in source do if owner.TryAdd(i, (why, linked)) then yield i ]) ]
        // the next of a source that can still join (false: none left)
        let next (queue: Collections.Generic.Queue<int>) =
            let mutable joined = false
            while not joined && queue.Count > 0 do
                let i = queue.Dequeue()
                if addable i then
                    let why, linked = owner[i]
                    add i why linked
                    joined <- true
            joined
        if previous >= 0 && previous <> c then add previous "vorige" true
        // the first round: a few of each source (the links within their room); then a turn each, in order, while there
        // is room
        own |> List.iteri (fun k (take, queue) ->
            for _ in 1 .. take do
                if k >= linkedSources.Length || picked.Count < linkedRoom then next queue |> ignore)
        let mutable more = true
        while more && picked.Count < maxSatellites do
            more <- false
            for _, queue in own do
                if next queue then more <- true
        picked.ToArray()

    /// The centre of this frame (-1 for none). A new centre starts a new swarm; leaving one keeps it as the way back.
    let active () = centre >= 0 && satellites.Length > 0
    let centreItem () = centre
    let current () = satellites
    /// seconds since this swarm (or the end of the last one) began; a still has had all the time it needs
    let private elapsed () = if animate then (DateTime.UtcNow - since).TotalSeconds else 1e6
    /// 0..1, eased: how far what moves has moved: the centre to the middle of the ring, what carries over from the
    /// last swarm to its new place, what was let go to where it hangs, and the veil
    let gathered () = 1f - (1f - progress) * (1f - progress) * (1f - progress)
    /// 0..1: how far the wall has stepped back; it stays back from one swarm to the next, and comes forward again
    /// when the last one goes
    let veil () = veilFrom + ((if active () then 1f else 0f) - veilFrom) * gathered ()
    /// whether anything of de dwaal is to be drawn this frame (a swarm, or the veil still lifting)
    let shown () = active () || veil () > 0.004f

    /// How the satellites come: after `popDelay` (the lift's echo rings go out first; set per swarm by `update`) they
    /// pop out of the centre one after another, `popStagger` apart, each in `popSeconds` with a little overshoot
    let mutable private popDelay = 0.0
    let popSeconds = 0.45
    let popStagger = 0.07
    let private order = Collections.Generic.Dictionary<int, int>()
    /// 0..1, not eased: how far satellite `i` has popped out (its word and thread come with it)
    let popped (i: int) =
        match order.TryGetValue i with
        | true, k -> float32 (max 0.0 (min 1.0 ((elapsed () - popDelay - float k * popStagger) / popSeconds)))
        | _ -> 1f
    /// ease out with an overshoot: past 1 a little, then back (the pop)
    let private backOut (t: float32) =
        let c1 = 1.70158f
        let u = t - 1f
        1f + (c1 + 1f) * u * u * u + c1 * u * u

    /// Every frame, with the work the swarm is round (None: no swarm) and, for a new swarm, how long its satellites
    /// wait before they pop out. A new centre starts a new swarm, from where everything was drawn; going from one
    /// centre to the next keeps the old one as the way back.
    let update (scene: Scene) (focus: int option) (delay: float) =
        let c = match focus with Some i when i >= 0 && i < scene.Bundle.Items.Count -> i | _ -> -1
        // another wall: nothing of the last one's swarm carries over
        if (match scene0 with Some s -> not (LanguagePrimitives.PhysicalEquality s scene) | None -> true) then
            scene0 <- Some scene
            centre <- -1
            previous <- -1
            satellites <- [||]
            slots.Clear()
            drawn.Clear()
            from.Clear()
            veilFrom <- 0f
            progress <- 1f
        if c <> centre then
            veilFrom <- veil ()
            // what is in the swarm now, or still on its way: from where it was drawn last (an item that reached home
            // long ago starts from home again, wherever the wall has moved it since)
            from.Clear()
            for KeyValue(i, r) in drawn do
                if slots.ContainsKey i || progress < 1f then from[i] <- r
            drawn.Clear()
            previous <- (if c >= 0 && centre >= 0 then centre else -1)
            centre <- c
            since <- DateTime.UtcNow
            satellites <- (if c >= 0 then satellitesFor scene c else [||])
            slots.Clear()
            order.Clear()
            satellites |> Array.iteri (fun k s -> order[s.Item] <- k)
            popDelay <- max 0.0 delay
            progress <- 0f
        progress <- min 1f (float32 (elapsed () / gatherSeconds))

    /// Where the satellites go this frame: a ring round the centre (its own rect `centreRect`), kept inside `free`
    /// (the wall left of the side panel, or all of it); a satellite `satH` high (a card lower and wider). The centre
    /// goes to the middle of the ring (where it hangs, unless the ring had to move inward), at least a little larger
    /// than a satellite, a lifted work at its lifted size.
    let layout (centreRect: SKRect) (free: SKRect) (satH: float32) (aspectOf: int -> float32) (isCardItem: int -> bool) =
        slots.Clear()
        let n = satellites.Length
        if centre >= 0 && n > 0 then
            // a card (an article, a stroming) shows its text fitted, as in the side panel: a little lower than a
            // cover and half as wide again
            let sizeOf i =
                if isCardItem i then (let h = satH * 0.8f in h * 1.45f, h) else (satH * max 0.5f (min 1.6f (aspectOf i)), satH)
            // the centre: at least a little larger than a satellite, a lifted work at its lifted size
            let cw, ch =
                let w0, h0 = sizeOf centre
                if centreRect.Height > h0 * 1.25f then centreRect.Width, centreRect.Height else w0 * 1.25f, h0 * 1.25f
            let sizes = satellites |> Array.map (fun s -> sizeOf s.Item)
            let sw, sh = (sizes |> Array.map fst |> Array.max), (sizes |> Array.map snd |> Array.max)
            // the ring: an ellipse through the corners of the centre's rect grown by half a satellite (and the word
            // under it), so that no satellite covers the centre at any angle; as far as the free wall allows
            let word, gap = 28f, 14f
            let a, b = cw / 2f + sw / 2f + gap, ch / 2f + sh / 2f + word + gap
            let rx = min (a * 1.414f) (free.Width / 2f - sw / 2f)
            let ry = min (b * 1.414f) (free.Height / 2f - sh / 2f - word)
            let clampTo (lo: float32) (hi: float32) (v: float32) = if lo > hi then (lo + hi) / 2f else max lo (min hi v)
            let cx = clampTo (free.Left + rx + sw / 2f) (free.Right - rx - sw / 2f) centreRect.MidX
            let cy = clampTo (free.Top + ry + sh / 2f) (free.Bottom - ry - sh / 2f - word) centreRect.MidY
            for k in 0 .. n - 1 do
                let angle = -Math.PI / 2.0 + 2.0 * Math.PI * float k / float n
                let sx, sy = cx + rx * float32 (cos angle), cy + ry * float32 (sin angle)
                let w, h = sizes[k]
                slots[satellites[k].Item] <- SKRect(sx - w / 2f, sy - h / 2f, sx + w / 2f, sy + h / 2f)
            slots[centre] <- SKRect(cx - cw / 2f, cy - ch / 2f, cx + cw / 2f, cy + ch / 2f)

    /// Whether item `i` is drawn by the swarm (a satellite, or the centre), not where it hangs
    let isPlaced (i: int) = centre >= 0 && slots.ContainsKey i

    let private lerp (a: SKRect) (b: SKRect) (t: float32) =
        SKRect(a.Left + (b.Left - a.Left) * t, a.Top + (b.Top - a.Top) * t, a.Right + (b.Right - a.Right) * t, a.Bottom + (b.Bottom - a.Bottom) * t)

    /// The rect item `i` is drawn and hit at (`own`: where it hangs): the centre, or what carries over from the last
    /// swarm, on its way from where it was to its slot; a new satellite popping out of the middle of the centre's
    /// slot (hidden under the centre until it pops); an item the last swarm let go on its way home
    let place (i: int) (own: SKRect) =
        match slots.TryGetValue i with
        | true, slot when centre >= 0 ->
            let r =
                match from.TryGetValue i with
                | true, r0 -> lerp r0 slot (gathered ())
                | _ when i = centre -> lerp own slot (gathered ())
                | _ ->
                    let c = match slots.TryGetValue centre with | true, cs -> cs | _ -> slot
                    let seed = SKRect(c.MidX - slot.Width * 0.06f, c.MidY - slot.Height * 0.06f, c.MidX + slot.Width * 0.06f, c.MidY + slot.Height * 0.06f)
                    lerp seed slot (backOut (popped i))
            drawn[i] <- r
            r
        | _ ->
            match from.TryGetValue i with
            | true, r0 when progress < 1f ->
                let r = lerp r0 own (gathered ())
                drawn[i] <- r
                r
            | _ -> own

    /// A piece of the press on a theme (receptie.json, via the importer's fields on a news item: thema, toon "-2".."2",
    /// toon_door "model" or "hand", landelijk "ja", agenda "ja"): when, how it spoke (none for a listing or a piece
    /// without a tone), from a national paper or not, its tone checked by hand or still the model's
    type Press = { Item: int; Year: float32; Tone: int option; National: bool; ByHand: bool; Listing: bool }

    let private fieldOf (item: CollectionKit.Core.CollectionItem) (key: string) =
        match item.Fields.TryGetValue key with
        | true, v when not (isNull v) -> v.Trim()
        | _ -> ""

    /// the theme of an item ("" for none)
    let themeOf (scene: Scene) (i: int) = fieldOf scene.Bundle.Items[i] "thema"

    let mutable private pressTheme = ""
    let mutable private pressScene: Scene option = None
    let mutable private press: Press[] = [||]
    /// A day the papers only listed the theme's bands (pop agendas), as a year, and what says so: the albums whose
    /// agenda_data names it ("1985-04-18;1985-04-25") and the news items marked agenda (a tip, Titus 28-11-2026)
    type Listed = { At: float32; Sources: int[] }
    /// the theme's listings, once per day, in order
    let mutable private listings: Listed[] = [||]
    let listed () = listings
    /// where the press's dots were drawn this frame, for the tap (set by the renderer)
    let private dots = Collections.Generic.List<int * SKRect>()
    let setDots (drawnDots: (int * SKRect) seq) =
        dots.Clear()
        dots.AddRange drawnDots

    /// The press on the centre's theme, in order of date; empty when the centre has no theme, or fewer than three
    /// of its pieces have a tone (too little to show a course)
    let pressFor (scene: Scene) =
        let theme = if centre >= 0 then themeOf scene centre else ""
        let otherWall = match pressScene with Some s -> not (LanguagePrimitives.PhysicalEquality s scene) | None -> true
        if theme <> pressTheme || otherWall then
            pressTheme <- theme
            pressScene <- Some scene
            let items = scene.Bundle.Items
            press <-
                if theme = "" then [||]
                else
                    [| for i in 0 .. items.Count - 1 do
                         let it = items[i]
                         if it.Kind = "news" && it.Date.HasValue && fieldOf it "thema" = theme then
                             let tone =
                                 match Int32.TryParse(fieldOf it "toon") with
                                 | true, v when v >= -2 && v <= 2 -> Some v
                                 | _ -> None
                             yield { Item = i
                                     Year = float32 it.Date.Value.Year + float32 (it.Date.Value.DayOfYear - 1) / 366f
                                     Tone = tone
                                     National = fieldOf it "landelijk" = "ja"
                                     ByHand = fieldOf it "toon_door" = "hand"
                                     Listing = fieldOf it "agenda" = "ja" } |]
                    |> Array.sortBy (fun p -> p.Year)
            let asYear (d: DateOnly) = float32 d.Year + float32 (d.DayOfYear - 1) / 366f
            listings <-
                if theme = "" then [||]
                else
                    [| for i in 0 .. items.Count - 1 do
                         let it = items[i]
                         if fieldOf it "thema" = theme then
                             if it.Kind = "news" && it.Date.HasValue && fieldOf it "agenda" = "ja" then yield it.Date.Value, i
                             for part in (fieldOf it "agenda_data").Split([| ';' |], StringSplitOptions.RemoveEmptyEntries) do
                                 match DateOnly.TryParseExact(part.Trim(), "yyyy-MM-dd", Globalization.CultureInfo.InvariantCulture, Globalization.DateTimeStyles.None) with
                                 | true, d -> yield d, i
                                 | _ -> () |]
                    |> Array.groupBy fst
                    |> Array.sortBy fst
                    |> Array.map (fun (d, sources) -> { At = asYear d; Sources = sources |> Array.map snd |> Array.distinct })
        if (press |> Array.filter (fun p -> p.Tone.IsSome)).Length >= 3 then press else [||]

    let mutable private ownKey: int * Scene option = (-1, None)
    let private own = Collections.Generic.HashSet<int>()
    /// the albums the centre's own press is about: the centre itself, or the albums its article is about
    let private ownAlbums = Collections.Generic.HashSet<int>()
    let mutable private ownMaker = ""

    /// The press of the centre itself among its theme's: for an album the pieces about it or about its maker, for an
    /// article itself and the pieces about the same albums or maker. A visitor who lifted First and Last and Always sees
    /// the papers on The Sisters of Mercy bright in the band, and the rest of gothic dimmed behind them
    let ownPress (scene: Scene) =
        let stale =
            fst ownKey <> centre
            || (match snd ownKey with Some s -> not (LanguagePrimitives.PhysicalEquality s scene) | None -> true)
        if stale then
            ownKey <- (centre, Some scene)
            own.Clear()
            ownAlbums.Clear()
            ownMaker <- ""
            if centre >= 0 && centre < scene.Bundle.Items.Count then
                let items = scene.Bundle.Items
                let ids, incoming = linksOf scene
                // what makes a piece the centre's: not "same-moment" (an event of its time) nor "same-year"
                let bonds = [ "about"; "context-of"; "about-artist" ]
                let albums =
                    match items[centre].Kind with
                    | "album" -> [ centre ]
                    | "news" ->
                        own.Add centre |> ignore
                        [ for link in items[centre].Links do
                            if List.contains link.Relation bonds then
                                match ids.TryGetValue link.TargetId with
                                | true, a when items[a].Kind = "album" -> yield a
                                | _ -> () ]
                    | _ -> []
                for a in albums do
                    ownAlbums.Add a |> ignore
                    for n, r in incoming[a] do
                        if List.contains r bonds && items[n].Kind = "news" then own.Add n |> ignore
                match albums |> List.tryFind (fun a -> not (String.IsNullOrWhiteSpace items[a].Creator)) with
                | Some a -> ownMaker <- items[a].Creator.Trim()
                | None -> ()
        own

    /// whose the centre's own press is (the maker of its album), for the band's legend; "" for none
    let ownMakerName () = ownMaker

    /// Whether a day of the agendas is the centre's own, bright in the band like its pieces: its album's agenda_data
    /// names it (an article's: the albums it is about), or one of its own pieces is the listing (a tip on its band)
    let ownListed (scene: Scene) (day: Listed) =
        let own = ownPress scene
        day.Sources |> Array.exists (fun i -> own.Contains i || ownAlbums.Contains i)

    /// The placed item under a point, the centre first (it is drawn last), then the satellites, then a dot of the press
    /// (the last drawn first: the centre's own pieces lie on top)
    let hit (rectOf: int -> SKRect) (px: float32, py: float32) =
        if centre < 0 then None
        elif (rectOf centre).Contains(px, py) then Some centre
        else
            match satellites |> Array.rev |> Array.tryFind (fun s -> (rectOf s.Item).Contains(px, py)) with
            | Some s -> Some s.Item
            | None -> dots |> Seq.rev |> Seq.tryFind (fun (_, r) -> r.Contains(px, py)) |> Option.map fst

/// Screen rectangle of an item. Card kinds render as landscape text cards; everything else as a
/// portrait cover with the item's real aspect ratio. depthScale (3D layouts) shrinks items with
/// distance — pass [||] for 2D layouts. Sizes follow `Camera.sizeZoom` (√zoom anchored at
/// `homeZoom`), not the camera zoom itself: positions spread 1:1, sizes half as fast, so
/// zooming in opens space between overlapping items. Where it hangs: `itemRectAt`; `itemRect` adds
/// de dwaal, which draws (and hits) its satellites round the selected work.
let itemRectAt (cam: Camera) (homeZoom: float32) (baseSize: float32) (scene: Scene) (positions: float32[][])
               (depthScale: float32[]) (i: int) =
    let sx, sy = Camera.worldToScreen cam (positions[i][0], positions[i][1])
    let kind = scene.Bundle.Items[i].Kind
    let depth = if depthScale.Length > i then depthScale[i] else 1f
    let ownW, ownH = scene.Sizes[i]
    let w, h =
        if ownW > 0f || ownH > 0f then
            // Explicit size (bundle fields w/h, layout units): scales 1:1 with the positions, so a
            // baked hanging keeps its gaps at every zoom
            let z = cam.Zoom * depth
            let h = (if ownH > 0f then ownH else ownW / (if isCard kind then 1.7f else scene.Aspects[i])) * z
            let w = if ownW > 0f then ownW * z else h * scene.Aspects[i]
            w, h
        else
            let h0 = baseSize * Camera.sizeZoom homeZoom cam * depth * (if kind = "news" then newsScale elif kind = "movement" then movementScale else albumScale)
            let h = h0 * Spotlight.grow i * Lift.factor i h0 * Lens.factor sx * Wave.factor sx * Tour.grow i
            let w = if isCard kind then h * 1.7f else h * scene.Aspects[i]
            w, h
    SKRect(sx - w / 2f, sy - h / 2f, sx + w / 2f, sy + h / 2f)

/// Where an item is drawn and hit: where it hangs (itemRectAt), or, for the satellites of de dwaal and a centre that
/// moved, on its way to (or in) its place in the swarm
let itemRect (cam: Camera) (homeZoom: float32) (baseSize: float32) (scene: Scene) (positions: float32[][])
             (depthScale: float32[]) (i: int) =
    Dwaal.place i (itemRectAt cam homeZoom baseSize scene positions depthScale i)

/// An item's height on screen before the spotlight and the lift scale it: the lift's
/// starting point
let unliftedHeight (cam: Camera) (homeZoom: float32) (baseSize: float32) (scene: Scene) (depthScale: float32[]) (i: int) =
    let kind = scene.Bundle.Items[i].Kind
    let depth = if depthScale.Length > i then depthScale[i] else 1f
    baseSize * Camera.sizeZoom homeZoom cam * depth * (if kind = "news" then newsScale elif kind = "movement" then movementScale else albumScale)

/// Frontmost VISIBLE item under a screen point: the draw order walked backwards, so what is on
/// top (a card over a cover, the nearest item of a 3D layout) is what the tap hits.
let hitTest (model: Model) (scene: Scene) (baseSize: float32) (positions: float32[][])
            (depthScale: float32[]) (visible: Collections.Generic.HashSet<int> option)
            (px: float32, py: float32) =
    let shown i = scene.Bundle.Items[i].Kind <> "schakel" && (match visible with Some set -> set.Contains i | None -> true)
    let rectOf i = itemRect model.Camera model.HomeCamera.Zoom baseSize scene positions depthScale i
    // the item under a still finger keeps the finger while its rect holds the point (a neighbour
    // it pushes must not take it over); the lifted item is drawn on top of everything (shifted
    // into the screen), so it is hit before the rest. De dwaal's swarm lies over the wall: it is hit first of all.
    match Dwaal.hit rectOf (px, py), Lift.dwelling (), Lift.current () with
    | Some i, _, _ -> Some i
    // the wall under de dwaal's veil is not for choosing: a tap there closes the swarm
    | None, _, _ when Dwaal.active () -> None
    | _, Some(i, _), _ when i < positions.Length && (rectOf i).Contains(px, py) -> Some i
    | _, _, Some i when i < positions.Length && (let r = rectOf i in let ox, oy = Lift.offset in r.Contains(px - ox, py - oy)) -> Some i
    | _ ->
        let mutable hit = None
        let order = Scene.drawOrderFor scene model.LayoutName
        for k in order.Length - 1 .. -1 .. 0 do
            let i = order[k]
            if hit.IsNone && shown i && Tour.hittable i && (rectOf i).Contains(px, py) then
                hit <- Some i
        hit

/// Actions of the Reading stage's chrome (icons, QR, source link).
type ChromeAction =
    | ChromeBack
    | ChromeNetwork
    | ChromeOpenUrl
    /// A panel surface: taps inside it must not fall through to the wall behind it
    | ChromePanel
    /// A panel's image: a tap shows the work fullscreen
    | ChromeImmerse
    /// A portal item's button: opens the wall its "portal" field names
    | ChromePortal

/// Clickable chrome of the last-rendered Reading stage: (action, screen rect).
/// Module state written during render, read by the host's click handler — single-UI-thread use.
let private chromeRects = Collections.Generic.List<ChromeAction * SKRect>()

/// Hit test for the Reading stage's chrome; check this BEFORE the tap fallthrough.
/// Pure hit test over registered chrome, LAST registered first: what is drawn later lies on top,
/// so a close ring or link inside a panel beats the panel surface it sits on.
let hitTestChromeIn (rects: seq<ChromeAction * SKRect>) (px: float32, py: float32) : ChromeAction option =
    rects |> Seq.rev |> Seq.tryPick (fun (action, rect) -> if rect.Contains(px, py) then Some action else None)

let hitTestChrome (point: float32 * float32) : ChromeAction option = hitTestChromeIn chromeRects point

/// Clickable facet rows of the last-rendered browse panel: (search value, screen rect).
let private facetRects = Collections.Generic.List<string * SKRect>()
/// the facet panel (the themalijn list, top left) is development chrome: the kiosk hides it,
/// the styling room switches lines on and off instead
let mutable showFacets = true

/// Hit test for the facet browse panel; a hit returns the value to put in the search box.
let hitTestFacets (px: float32, py: float32) : string option =
    facetRects |> Seq.tryPick (fun (value, rect) -> if rect.Contains(px, py) then Some value else None)

/// QR bitmaps per URL (item URLs are stable — cache lives for the process).
let private qrCache = Collections.Generic.Dictionary<string, SKBitmap>()

let private qrFor (url: string) =
    if url = "" then None
    else
        match qrCache.TryGetValue url with
        | true, bitmap -> Some bitmap
        | _ ->
            use generator = new QRCoder.QRCodeGenerator()
            use data = generator.CreateQrCode(url, QRCoder.QRCodeGenerator.ECCLevel.M)
            use png = new QRCoder.PngByteQRCode(data)
            let bitmap = SKBitmap.Decode(png.GetGraphic(4))
            qrCache[url] <- bitmap
            Some bitmap

let private dutchCulture = System.Globalization.CultureInfo.GetCultureInfo "nl-NL"

let private wrapWords (paint: SKPaint) (text: string) (maxWidth: float32) (maxLines: int) =
    let words = text.Split(' ', StringSplitOptions.RemoveEmptyEntries)
    let lines = ResizeArray<string>()
    let mutable current = ""
    for word in words do
        if lines.Count < maxLines then
            let candidate = if current = "" then word else current + " " + word
            if paint.MeasureText candidate <= maxWidth || current = "" then
                current <- candidate
            else
                lines.Add current
                current <- word
    if current <> "" && lines.Count < maxLines then lines.Add current
    elif lines.Count = maxLines && lines.Count > 0 then lines[lines.Count - 1] <- lines[lines.Count - 1] + "…"
    List.ofSeq lines

/// Typefaces by family and style, looked up once: `SKTypeface.FromFamilyName` asks the font
/// manager every time, and with hundreds of cards per frame that was a measurable share of
/// the frame. Never dispose what this returns
let private typefaces = Collections.Generic.Dictionary<struct (string * int * SKFontStyleSlant), SKTypeface>()
let private typefaceOf (family: string) (style: SKFontStyle) =
    let key = struct (family, style.Weight, style.Slant)
    match typefaces.TryGetValue key with
    | true, t -> t
    | _ ->
        let t = SKTypeface.FromFamilyName(family, style)
        typefaces[key] <- t
        t

/// A typeface that has `codepoint` when the chosen family lacks it (Geist has no music symbols,
/// no Cyrillic, no kana), found once per character and weight through the font manager
let private fallbackTypefaces = Collections.Generic.Dictionary<struct (int * int * SKFontStyleSlant), SKTypeface>()
let private fallbackFor (typeface: SKTypeface) (codepoint: int) =
    let key = struct (codepoint, typeface.FontWeight, typeface.FontSlant)
    match fallbackTypefaces.TryGetValue key with
    | true, t -> t
    | _ ->
        use style = new SKFontStyle(typeface.FontWeight, typeface.FontWidth, typeface.FontSlant)
        // the brand manual (Fonos, p. 17) names Arial as the stand-in; the font manager takes
        // it when Arial has the character and finds another face that does when not
        let found = SKFontManager.Default.MatchCharacter("Arial", style, null, codepoint)
        let t = if isNull found then typeface else found
        fallbackTypefaces[key] <- t
        t

/// Every text on the wall goes through here. A paint without a typeface gets the theme's sans
/// (so `fonts.sans` is the voice of everything that has no other role), and a character the
/// family lacks is drawn in a borrowed typeface: the text is split into runs, each run drawn in
/// its own face and laid end to end, so a title with one odd symbol keeps its family for the rest
let private drawText (canvas: SKCanvas) (text: string, x: float32, y: float32, paint: SKPaint) =
    if isNull paint.Typeface then paint.Typeface <- typefaceOf sansFamily SKFontStyle.Normal
    let typeface = paint.Typeface
    if String.IsNullOrEmpty text || typeface.ContainsGlyphs text then canvas.DrawText(text, x, y, paint)
    else
        let runs = Collections.Generic.List<struct (string * SKTypeface)>()
        let run = Text.StringBuilder()
        let mutable face = typeface
        for rune in text.EnumerateRunes() do
            let wanted = if typeface.ContainsGlyph rune.Value then typeface else fallbackFor typeface rune.Value
            if not (obj.ReferenceEquals(wanted, face)) && run.Length > 0 then
                runs.Add(struct (run.ToString(), face))
                run.Clear() |> ignore
            face <- wanted
            run.Append(rune.ToString()) |> ignore
        if run.Length > 0 then runs.Add(struct (run.ToString(), face))
        let align = paint.TextAlign
        paint.TextAlign <- SKTextAlign.Left
        let widths = Array.zeroCreate runs.Count
        for k in 0 .. runs.Count - 1 do
            let struct (text, face) = runs[k]
            paint.Typeface <- face
            widths[k] <- paint.MeasureText text
        let total = Array.sum widths
        let mutable cx =
            match align with
            | SKTextAlign.Center -> x - total / 2f
            | SKTextAlign.Right -> x - total
            | _ -> x
        for k in 0 .. runs.Count - 1 do
            let struct (text, face) = runs[k]
            paint.Typeface <- face
            canvas.DrawText(text, cx, y, paint)
            cx <- cx + widths[k]
        paint.Typeface <- typeface
        paint.TextAlign <- align

/// `text` set in the house style's digits when the folder is configured and every character
/// has a tile: each digit scaled to `size` high, a small gap between, bottom on `baseline`.
/// False when the text has to go in type instead (no folder, a non-digit)
let private drawDigits (canvas: SKCanvas) (text: string) (x: float32) (baseline: float32) (size: float32) (align: SKTextAlign) (alpha: byte) =
    let tiles = text |> Seq.map Glyphs.digit |> List.ofSeq
    if text = "" || tiles |> List.exists Option.isNone then false
    else
        let tiles = tiles |> List.map Option.get
        let gap = size * 0.12f
        let widths = tiles |> List.map (fun (_, box: SKRect) -> size * box.Width / box.Height)
        let total = List.sum widths + gap * float32 (tiles.Length - 1)
        let mutable cx =
            match align with
            | SKTextAlign.Center -> x - total / 2f
            | SKTextAlign.Right -> x - total
            | _ -> x
        use paint = new SKPaint(FilterQuality = SKFilterQuality.High, Color = SKColors.White.WithAlpha alpha)
        for ((bmp, box), w) in List.zip tiles widths do
            canvas.DrawBitmap(bmp, box, SKRect(cx, baseline - size, cx + w, baseline), paint)
            cx <- cx + w + gap
        true

/// a house-style icon fitted inside `rect` (contained, centred); false when there is none
let private drawIcon (canvas: SKCanvas) (name: string) (rect: SKRect) (alpha: byte) =
    match Glyphs.icon name with
    | Some(bmp, box) ->
        let s = min (rect.Width / box.Width) (rect.Height / box.Height)
        let w, h = box.Width * s, box.Height * s
        use paint = new SKPaint(FilterQuality = SKFilterQuality.High, Color = SKColors.White.WithAlpha alpha)
        canvas.DrawBitmap(bmp, box, SKRect(rect.MidX - w / 2f, rect.MidY - h / 2f, rect.MidX + w / 2f, rect.MidY + h / 2f), paint)
        true
    | None -> false

/// Wrapped lines by text, size and width: the words are measured once and the same card at
/// the same size costs nothing in later frames
let private wrapped = Collections.Generic.Dictionary<struct (string * int * int * int * string * bool), string list>()

let private wrapText (paint: SKPaint) (text: string) (maxWidth: float32) (maxLines: int) =
    if isNull paint.Typeface then paint.Typeface <- typefaceOf sansFamily SKFontStyle.Normal
    let family = paint.Typeface.FamilyName
    let key = struct (text, int (paint.TextSize * 4f), int maxWidth, maxLines, family, paint.FakeBoldText)
    match wrapped.TryGetValue key with
    | true, lines -> lines
    | _ ->
        if wrapped.Count > 50000 then wrapped.Clear()
        let lines = wrapWords paint text maxWidth maxLines
        wrapped[key] <- lines
        lines

/// The widest of the wrapped `lines`, cached like the lines themselves. A word longer than the
/// column cannot wrap and sticks out of it, so a block behind the text has to know how far
let private widestOf = Collections.Generic.Dictionary<struct (string * int * int * int * string * bool), float32>()

let private widestLine (paint: SKPaint) (text: string) (maxWidth: float32) (maxLines: int) (lines: string list) =
    let key = struct (text, int (paint.TextSize * 4f), int maxWidth, maxLines, paint.Typeface.FamilyName, paint.FakeBoldText)
    match widestOf.TryGetValue key with
    | true, w -> w
    | _ ->
        if widestOf.Count > 50000 then widestOf.Clear()
        let w = lines |> List.fold (fun acc line -> max acc (paint.MeasureText line)) 0f
        widestOf[key] <- w
        w

/// A headline that has to stay inside its box (the side panel, the reading stage): the paint
/// shrinks until the whole text wraps on word boundaries within `maxWidth`, `maxLines` and
/// `maxHeight`, no word sticking out. At `minSize` it gives up and the last line gets its "…"
let private fitLines (paint: SKPaint) (text: string) (maxWidth: float32) (maxHeight: float32) (maxLines: int) (minSize: float32) =
    let whole = String.Join(" ", text.Split(' ', StringSplitOptions.RemoveEmptyEntries))
    let fits (lines: string list) =
        String.concat " " lines = whole
        && float32 lines.Length * paint.TextSize * 1.15f <= maxHeight
        && lines |> List.forall (fun line -> paint.MeasureText line <= maxWidth)
    let mutable lines = wrapText paint text maxWidth maxLines
    while not (fits lines) && paint.TextSize > minSize do
        paint.TextSize <- max minSize (paint.TextSize * 0.94f)
        lines <- wrapText paint text maxWidth maxLines
    lines

// ── Newspaper card (news items) — styled after the timeline concept's article cards: dark
//    masthead with the paper name and a category chip, cream paper, bold serif headline over a
//    rule, italic date, serif body. Detail follows the on-screen size: a small card is paper +
//    headline; from ~90px it becomes the full front-page snippet. ─────────────────────────────
//    `fit`: the card is a panel's picture, so the headline shrinks to stay inside the rect.
let private stableHash (text: string) = text |> Seq.fold (fun h c -> (h * 31 + int c) &&& 0x7fffffff) 17

/// Fonos: an item's colour family, chosen on its id so it never flickers between frames or sessions
let private tintFor (item: CollectionKit.Core.CollectionItem) =
    let n = max 1 overlayTints.Length
    if overlayByKind >= 0.5 then overlayTints[(if isCard item.Kind then 1 else 0) % n]
    else overlayTints[stableHash item.Id % n]

type private LitEdge = Left | Top | Right | Bottom

/// A band along the chosen edges of `rect`, `width` wide, lit from the outside in: a sharp outer
/// edge in `colour`, fading inward to `inner` (transparent, or a dark floor). Where two chosen
/// edges meet the bands are mitred, so a corner reads as one continuous frame: the rings of the
/// style film and the photo frames of the brand manual. No blur, one gradient per edge.
let private drawEdgeBands (canvas: SKCanvas) (rect: SKRect) (width: float32) (edges: LitEdge list) (colour: SKColor) (inner: SKColor) =
    let has e = List.contains e edges
    let w = min width (min rect.Width rect.Height / 2f)
    let l, t, r, b = rect.Left, rect.Top, rect.Right, rect.Bottom
    use paint = new SKPaint(IsAntialias = true)
    for edge in edges do
        // outer corners o0 o1 on the edge, inner corners i0 i1 inset by w (mitred where a
        // neighbouring band exists), and the gradient from the outer line to the inner line
        let o0, o1, i0, i1, g0, g1 =
            match edge with
            | Top ->
                let m0, m1 = (if has Left then w else 0f), (if has Right then w else 0f)
                SKPoint(l, t), SKPoint(r, t), SKPoint(r - m1, t + w), SKPoint(l + m0, t + w), SKPoint(l, t), SKPoint(l, t + w)
            | Bottom ->
                let m0, m1 = (if has Left then w else 0f), (if has Right then w else 0f)
                SKPoint(l, b), SKPoint(r, b), SKPoint(r - m1, b - w), SKPoint(l + m0, b - w), SKPoint(l, b), SKPoint(l, b - w)
            | Left ->
                let m0, m1 = (if has Top then w else 0f), (if has Bottom then w else 0f)
                SKPoint(l, t), SKPoint(l, b), SKPoint(l + w, b - m1), SKPoint(l + w, t + m0), SKPoint(l, t), SKPoint(l + w, t)
            | Right ->
                let m0, m1 = (if has Top then w else 0f), (if has Bottom then w else 0f)
                SKPoint(r, t), SKPoint(r, b), SKPoint(r - w, b - m1), SKPoint(r - w, t + m0), SKPoint(r, t), SKPoint(r - w, t)
        use path = new SKPath()
        path.MoveTo o0
        path.LineTo o1
        path.LineTo i0
        path.LineTo i1
        path.Close()
        paint.Shader <- SKShader.CreateLinearGradient(g0, g1, [| colour; inner |], [| 0f; 1f |], SKShaderTileMode.Clamp)
        canvas.DrawPath(path, paint)

/// The Fonos photo treatment: a narrow band of the item's family colour along two adjacent
/// edges, left and top or right and bottom (by the item's id, so a wall mixes both), sharp on
/// the outside and fading into the picture; `overlayReach` is its width as a share of the
/// shorter side, `strength` its opacity
let private drawOverlayEdges (canvas: SKCanvas) (rect: SKRect) (item: CollectionKit.Core.CollectionItem) (strength: float32) =
    if strength > 0.01f then
        let tint = tintFor item
        let edges = if stableHash (item.Id + "|edges") % 2 = 0 then [ Left; Top ] else [ Right; Bottom ]
        let width = max 1.5f (float32 overlayReach * min rect.Width rect.Height)
        drawEdgeBands canvas rect width edges (tint.WithAlpha(byte (min 255f (255f * strength)))) (tint.WithAlpha 0uy)

let private drawNewsCard (canvas: SKCanvas) (rect: SKRect) (item: CollectionKit.Core.CollectionItem) (alpha: byte) (fit: bool) =
    // use paper = new SKPaint(Color = newsCardColor.WithAlpha alpha, IsAntialias = true)
    // canvas.DrawRoundRect(rect, 3f, 3f, paper)
    if rect.Height > 30f then
        let serifBold = typefaceOf serifFamily SKFontStyle.Bold
        let serif = typefaceOf serifFamily SKFontStyle.Normal
        let serifItalic = typefaceOf serifFamily SKFontStyle.Italic

        let headerHeight = min 26f (max 11f (rect.Height * 0.16f))
        if rect.Height > 75f then
            // Masthead: the source paper for real Delpher headlines, the timeline's voice otherwise
            // use masthead = new SKPaint(Color = mastheadColor.WithAlpha alpha, IsAntialias = true)
            // canvas.DrawRoundRect(SKRect(rect.Left, rect.Top, rect.Right, rect.Top + headerHeight), 3f, 3f, masthead)
            // canvas.DrawRect(SKRect(rect.Left, rect.Top + headerHeight / 2f, rect.Right, rect.Top + headerHeight), masthead)
            use mastText = new SKPaint(Color = paperInk.WithAlpha alpha, IsAntialias = true,
                                       TextSize = headerHeight * 0.5f, Typeface = serifBold)
            // Category chip, LEFT (the timeline's tag: RAMP, POLITIEK, …)
            match item.Fields.TryGetValue "tag" with
            | true, tag when tag <> "" ->
                let label = tag.ToUpperInvariant()
                let chipWidth = mastText.MeasureText label + 12f
                use chip = new SKPaint(Color = newsChipColor.WithAlpha alpha, IsAntialias = true)
                canvas.DrawRoundRect(SKRect(rect.Left + 6f, rect.Top + headerHeight * 0.16f,
                                            rect.Left + 6f + chipWidth, rect.Top + headerHeight * 0.86f), 3f, 3f, chip)
                drawText canvas (label, rect.Left + 12f, rect.Top + headerHeight * 0.68f, mastText)
            | _ -> ()

            // // Paper name: hard right, on a slightly LOWER baseline than the chip — clearly the
            // // masthead's signature, never to be confused with the headline below
            // let paperName = if item.Creator <> "" then item.Creator.ToUpperInvariant() else "NEDERLANDS NIEUWS"
            // use paperText = new SKPaint(Color = newsTextColor.WithAlpha alpha, IsAntialias = true,
            //                             TextSize = headerHeight * 0.44f, Typeface = serifBold,
            //                             TextAlign = SKTextAlign.Right)
            // drawText canvas (paperName, rect.Right - 8f, rect.Top + headerHeight * 0.82f, paperText)

        // Headline (bold serif) over a rule, then italic date and body once there's room
        let mutable y = rect.Top + headerHeight
        let contentX = rect.Left + 8f
        let contentWidth = rect.Width - 16f
        use headlinePaint = new SKPaint(Color = paperInk.WithAlpha alpha, IsAntialias = true,
                                        TextSize = max 10f (rect.Height / 6.2f), Typeface = serifBold)
        y <- y + headlinePaint.TextSize * 1.25f
        // The headline takes the lines it needs (multi-line rather than truncated)
        let headlineLines = if rect.Height > 300f then 5 else 3
        let lines =
            if fit then fitLines headlinePaint item.Title contentWidth (rect.Height * 0.5f) headlineLines 10f
            else wrapText headlinePaint item.Title contentWidth headlineLines
        for line in lines do
            drawText canvas (line, contentX, y, headlinePaint)
            y <- y + headlinePaint.TextSize * 1.15f
        if rect.Height > 90f then
            use rule = new SKPaint(Color = paperInk.WithAlpha alpha, StrokeWidth = 1.4f)
            canvas.DrawLine(contentX, y - headlinePaint.TextSize * 0.7f, rect.Right - 8f,
                            y - headlinePaint.TextSize * 0.7f, rule)
            use datePaint = new SKPaint(Color = paperDateColor.WithAlpha alpha, IsAntialias = true,
                                        TextSize = (if fit then max 9f (headlinePaint.TextSize * 0.55f) else max 9f (rect.Height / 10f)),
                                        Typeface = serifItalic)
            if item.Date.HasValue then
                drawText canvas (item.Date.Value.ToString("d MMMM yyyy", dutchCulture), contentX, y + datePaint.TextSize * 0.4f, datePaint)
                y <- y + datePaint.TextSize * 1.6f
            use bodyPaint = new SKPaint(Color = paperInk.WithAlpha(byte (float alpha * 0.9)), IsAntialias = true,
                                        TextSize = (if fit then max 9f (headlinePaint.TextSize * 0.5f) else max 9f (rect.Height / 9f)),
                                        Typeface = serif)
            let maxLines = int ((rect.Bottom - y - 6f) / (bodyPaint.TextSize * 1.25f))
            for line in wrapText bodyPaint item.Summary contentWidth (max 0 maxLines) do
                y <- y + bodyPaint.TextSize * 1.25f
                drawText canvas (line, contentX, y, bodyPaint)

/// The headline alone, wrapped in a narrow column at its year: the row along the top of the
/// stream wall (concept 3c). Nothing else: the paper and the date are for the tijdsnede.
let private drawHeadline (canvas: SKCanvas) (rect: SKRect) (item: CollectionKit.Core.CollectionItem) (alpha: byte) =
    if rect.Height > 18f then
        let w = rect.Height * 2.0f
        let x0 = rect.MidX - w / 2f
        use textPaint = new SKPaint(Color = paperColor.WithAlpha alpha, IsAntialias = true, FakeBoldText = true,
                                    TextSize = max 8f (rect.Height / 4.2f), Typeface = (typefaceOf serifFamily SKFontStyle.Normal))
        let title = item.Title.Split([| " — "; " - " |], StringSplitOptions.None).[0].ToUpperInvariant()
        let lines = wrapText textPaint title (w - 12f) 5
        let h = float32 lines.Length * textPaint.TextSize * 1.15f + 10f
        // the block is as wide as its widest line: one long word would stick out of the column
        let w = max w (widestLine textPaint title (w - 12f) 5 lines + 12f)
        // Fonos: a solid block in the item's family colour with ink on it (cardBlock); else the dark fill
        let block = cardBlock > 0.0
        use fill = new SKPaint(Color = (if block then (tintFor item).WithAlpha(byte (float alpha * cardBlock)) else hintFillColor.WithAlpha(byte (float alpha * 0.85))), IsAntialias = true)
        canvas.DrawRect(SKRect(x0, rect.Top, x0 + w, rect.Top + h), fill)
        if block then textPaint.Color <- inkOnGoldColor.WithAlpha alpha
        use rule = new SKPaint(Color = goldColor.WithAlpha(byte (float alpha * 0.6)), StrokeWidth = 1.5f, IsAntialias = true)
        canvas.DrawLine(x0, rect.Top, x0 + w, rect.Top, rule)
        let mutable y = rect.Top + textPaint.TextSize * 1.05f + 4f
        for line in lines do
            drawText canvas (line, x0 + 6f, y, textPaint)
            y <- y + textPaint.TextSize * 1.15f

/// `fit`: the card stands in for the picture in a panel (side panel, reading stage) and keeps
/// its text inside `rect`; on the wall (`fit` = false) a title may run past its marker.
/// A schakel (a person, a group, a place between the works; it hangs in de dwaal only, never on the wall): what it is,
/// its name, its one checked line, in a frame of the accent colour
let private drawSchakelCard (canvas: SKCanvas) (rect: SKRect) (item: CollectionKit.Core.CollectionItem) (alpha: byte) =
    use edge = new SKPaint(Color = goldColor.WithAlpha alpha, IsAntialias = true, Style = SKPaintStyle.Stroke, StrokeWidth = 2f)
    canvas.DrawRoundRect(rect, 6f, 6f, edge)
    let soort =
        match item.Fields.TryGetValue "soort" with
        | true, s when not (String.IsNullOrWhiteSpace s) -> s.Trim().ToUpperInvariant()
        | _ -> "SCHAKEL"
    let pad = max 6f (rect.Height / 12f)
    let column = rect.Width - 2f * pad
    use kicker = new SKPaint(Color = goldColor.WithAlpha alpha, IsAntialias = true, FakeBoldText = true, TextSize = max 9f (rect.Height / 10f),
                             Typeface = typefaceOf sansFamily SKFontStyle.Bold)
    drawText canvas (soort, rect.Left + pad, rect.Top + pad + kicker.TextSize, kicker)
    use name = new SKPaint(Color = paperColor.WithAlpha alpha, IsAntialias = true, FakeBoldText = true, TextSize = max 10f (rect.Height / 6f))
    let mutable y = rect.Top + pad + kicker.TextSize + 4f + name.TextSize
    for line in wrapText name item.Title column 2 do
        drawText canvas (line, rect.Left + pad, y, name)
        y <- y + name.TextSize * 1.12f
    use body = new SKPaint(Color = paperDimColor.WithAlpha alpha, IsAntialias = true, TextSize = max 8f (name.TextSize * 0.6f))
    let bodyLines = max 0 (int ((rect.Bottom - pad - y) / (body.TextSize * 1.2f)) + 1)
    for line in wrapText body (match item.Summary with null -> "" | s -> s) column bodyLines do
        drawText canvas (line, rect.Left + pad, y, body)
        y <- y + body.TextSize * 1.2f

let private drawCard (canvas: SKCanvas) (rect: SKRect) (item: CollectionKit.Core.CollectionItem) (alpha: byte) (fit: bool) =
    if item.Kind = "schakel" then
        drawSchakelCard canvas rect item alpha
    elif item.Kind = "news" && fit then
        drawNewsCard canvas rect item alpha true
    elif item.Kind = "news" && streams >= 0.5 then
        // in the visitor's lens the headline opens into the full clipping (detail with the distance)
        let t = min 1f (max 0f ((Lens.factor rect.MidX - 1f) / max 0.01f (float32 lensGrow - 1f)))
        let t = t * t * (3f - 2f * t)
        if t < 0.03f then drawHeadline canvas rect item alpha
        elif t > 0.97f then drawNewsCard canvas rect item alpha false
        else
            drawHeadline canvas rect item (byte (float32 alpha * (1f - t)))
            drawNewsCard canvas rect item (byte (float32 alpha * t)) false
    elif item.Kind = "news" then
        drawNewsCard canvas rect item alpha false
    else
        // Fonos: the era marker as a solid block in its family colour, ink on it (cardBlock); else text only
        // (only once its text is readable: below that size a solid block would be confetti on the wall)
        let block = cardBlock > 0.0
        let ink = if block then inkOnGoldColor else movementTextColor
        // Text only becomes readable past a minimum size — below that the card is just a marker.
        // The movement title always shows COMPLETE (as many lines as it needs); the body fills
        // whatever height remains.
        if rect.Height > 26f then
            use textPaint = new SKPaint(Color = ink.WithAlpha alpha, IsAntialias = true,
                              FakeBoldText = true, TextSize = max 9f (rect.Height / 4.4f))
            let column = rect.Width - 10f
            let lines =
                if fit then fitLines textPaint item.Title column (rect.Height * 0.6f) 5 9f
                else wrapText textPaint item.Title column 5
            let lineHeight = textPaint.TextSize * 1.15f
            let afterTitle = rect.Top + textPaint.TextSize * 1.1f + float32 lines.Length * lineHeight
            use bodyPaint = new SKPaint(Color = ink.WithAlpha(byte (float alpha * 0.85)),
                                        IsAntialias = true,
                                        TextSize = (if fit then max 8f (textPaint.TextSize * 0.45f) else max 8f (rect.Height / 6.2f)))
            let bodyLines = max 0 (int ((rect.Bottom - afterTitle - 4f) / (bodyPaint.TextSize * 1.2f)))
            let body = wrapText bodyPaint item.Summary column bodyLines
            if block then
                // The block follows the paragraph. On the wall it ends right under the last line
                // (a short title leaves no empty block below it, five lines run past the marker
                // and the block goes with them) and widens for a word longer than the column. In
                // a panel (`fit`) the card stands in for the picture and keeps the whole `rect`
                let textRight =
                    rect.Left + 10f + max (widestLine textPaint item.Title column 5 lines)
                                          (widestLine bodyPaint item.Summary column bodyLines body)
                let lastBaseline, lastSize =
                    if body.IsEmpty then afterTitle - lineHeight, textPaint.TextSize
                    else afterTitle + float32 body.Length * bodyPaint.TextSize * 1.2f, bodyPaint.TextSize
                let textBottom = lastBaseline + lastSize * 0.45f
                let bottom = if fit then max rect.Bottom textBottom else textBottom
                use fill = new SKPaint(Color = (tintFor item).WithAlpha(byte (float alpha * cardBlock)), IsAntialias = true)
                canvas.DrawRect(SKRect(rect.Left, rect.Top, max rect.Right textRight, bottom), fill)
            let mutable y = rect.Top + textPaint.TextSize * 1.1f
            for line in lines do
                drawText canvas (line, rect.Left + 5f, y, textPaint)
                y <- y + lineHeight
            for line in body do
                y <- y + bodyPaint.TextSize * 1.2f
                drawText canvas (line, rect.Left + 5f, y, bodyPaint)

// ── The lifted item: title, a line under it, the description - inside the album's square or
//    on a card, at a text size that reads from a distance. No links, no QR. ────────────────────
type private LiftLayout =
    { Title: string list; Sub: string list; Body: string list
      TitleSize: float32; SubSize: float32; BodySize: float32; Pad: float32
      /// everything fits in the panel at this height
      Fits: bool }

/// the description's text size: the theme's, or a sixtieth of the screen height
let private liftBodySize (height: int) = if liftBodyPx > 0.0 then float32 liftBodyPx else max 11f (float32 height / 60f)

/// lays the item's text out in a panel `L` high and `L * aspectW` wide
let private liftLayout (item: CollectionKit.Core.CollectionItem) (aspectW: float32) (L: float32) (bodySize: float32) (thumbWidth: float32) =
    let pad = max 8f (L / 16f)
    let titleSize = min (L / 11f) (bodySize * 2.2f)
    let subSize = bodySize * 1.15f
    let width = L * aspectW - 2f * pad - (if thumbWidth > 0f then thumbWidth + pad else 0f)
    use titlePaint = new SKPaint(TextSize = titleSize, Typeface = (typefaceOf serifFamily SKFontStyle.Bold), IsAntialias = true)
    use subPaint = new SKPaint(TextSize = subSize, Typeface = (typefaceOf serifFamily SKFontStyle.Italic), IsAntialias = true)
    use bodyPaint = new SKPaint(TextSize = bodySize, Typeface = (typefaceOf serifFamily SKFontStyle.Normal), IsAntialias = true)
    let year = if item.Date.HasValue then string item.Date.Value.Year else ""
    let date = if item.Date.HasValue then item.Date.Value.ToString("d MMMM yyyy", Globalization.CultureInfo.GetCultureInfo "nl-NL") else ""
    let joined (parts: string list) = parts |> List.filter (fun s -> s <> "") |> String.concat "  ·  "
    let sub =
        match item.Kind with
        | "album" -> joined [ item.Creator; year ]
        | "news" -> joined [ item.Creator; date ]
        | _ -> joined [ item.Subtitle; year ]
    let body = if item.Kind = "album" && item.Subtitle <> "" then item.Subtitle + " — " + item.Summary else item.Summary
    let title = wrapText titlePaint item.Title width 4
    let subLines = if sub = "" then [] else wrapText subPaint sub width 2
    let room = L - 2f * pad - float32 title.Length * titleSize * 1.15f - (if subLines.IsEmpty then 0f else float32 subLines.Length * subSize * 1.3f) - bodySize * 0.8f
    let maxBodyLines = max 0 (int (room / (bodySize * 1.28f)))
    let bodyAll = if body = "" then [] else wrapText bodyPaint body width 200
    let bodyLines = if bodyAll.Length <= maxBodyLines then bodyAll else wrapText bodyPaint body width (max 1 maxBodyLines)
    { Title = title; Sub = subLines; Body = bodyLines
      TitleSize = titleSize; SubSize = subSize; BodySize = bodySize; Pad = pad
      Fits = bodyAll.Length <= maxBodyLines && maxBodyLines >= 0 }

/// The size of a newspaper article's page thumbnail on its lifted panel, kept free of text; (0, 0) for any other item.
let private liftThumbSize (scene: Scene) (i: int) =
    let item = scene.Bundle.Items[i]
    match scene.Thumbs[i] with
    | Some bitmap when item.Kind = "news" && item.MediaFile <> "" ->
        let s = min 1f (min (Rights.thumbMax / float32 bitmap.Width) (Rights.thumbMax / float32 bitmap.Height))
        float32 bitmap.Width * s, float32 bitmap.Height * s
    | _ -> 0f, 0f

/// the height the lifted item grows to: the smallest, from `liftMinShare` of the screen up,
/// at which title, line and description fit - or `liftMaxShare` when they never do
let liftTargetFor (scene: Scene) (i: int) (h0: float32) (width: int) (height: int) =
    let item = scene.Bundle.Items[i]
    let aspectW = if isCard item.Kind then 1.7f else max 0.3f scene.Aspects[i]
    let bodySize = liftBodySize height
    let thumbW, thumbH = liftThumbSize scene i
    let lo = max (max (h0 * 2.5f) (float32 height * float32 liftMinShare)) (thumbH * 1.15f)
    let hi = max lo (min (float32 height * float32 liftMaxShare) (float32 width * 0.92f / aspectW))
    let mutable L = lo
    let mutable found = hi
    let mutable searching = true
    while searching do
        if (liftLayout item aspectW L bodySize thumbW).Fits then
            found <- L
            searching <- false
        elif L >= hi then searching <- false
        else L <- min hi (L * 1.08f)
    found

/// the lifted item's panel: over the cover (dimmed) or as a card, with the text on it
let private drawLifted (canvas: SKCanvas) (rect: SKRect) (item: CollectionKit.Core.CollectionItem) (pictured: bool) (height: int) (thumbWidth: float32) =
    let L = rect.Height
    let lay = liftLayout item (rect.Width / max 1f rect.Height) L (liftBodySize height) thumbWidth
    // a card is its panel — unless a picture (a sleeve, a printed page) already fills it
    let card = isCard item.Kind && not pictured
    // a card is its panel; a cover shows through a veil (liftVeil), the text carries a shadow
    use veil = new SKPaint(Color = hintFillColor.WithAlpha(if card then 252uy else byte (255.0 * liftVeil)), IsAntialias = true)
    canvas.DrawRoundRect(rect, L / 48f, L / 48f, veil)
    // Fonos: the edge band over the veil (so it keeps its colour) and under the text
    if overlay >= 0.5 && pictured && not card then drawOverlayEdges canvas rect item (float32 overlayStrength)
    use shadow = new SKPaint(Color = SKColor(0uy, 0uy, 0uy, (if card then 0uy else 200uy)), IsAntialias = true,
                             MaskFilter = SKMaskFilter.CreateBlur(SKBlurStyle.Normal, 2.5f))
    let text (line: string) (x: float32) (y: float32) (paint: SKPaint) =
        if not card then
            shadow.TextSize <- paint.TextSize
            shadow.Typeface <- paint.Typeface
            drawText canvas (line, x + 1f, y + 1.5f, shadow)
        drawText canvas (line, x, y, paint)
    // the thin line around the panel (liftEdge; 0 = none)
    if liftEdge > 0.0 then
        use edge = new SKPaint(Color = goldColor.WithAlpha(byte (255.0 * liftEdge)), IsAntialias = true, Style = SKPaintStyle.Stroke, StrokeWidth = max 1.5f (L / 240f))
        canvas.DrawRoundRect(rect, L / 48f, L / 48f, edge)
    let x = rect.Left + lay.Pad
    let mutable y = rect.Top + lay.Pad + lay.TitleSize
    use titlePaint = new SKPaint(Color = paperColor, TextSize = lay.TitleSize, Typeface = (typefaceOf serifFamily SKFontStyle.Bold), IsAntialias = true)
    for line in lay.Title do
        text line x y titlePaint
        y <- y + lay.TitleSize * 1.15f
    if not lay.Sub.IsEmpty then
        use subPaint = new SKPaint(Color = accentTextColor, TextSize = lay.SubSize, Typeface = (typefaceOf serifFamily SKFontStyle.Italic), IsAntialias = true)
        y <- y + lay.SubSize * 0.2f
        for line in lay.Sub do
            text line x y subPaint
            y <- y + lay.SubSize * 1.3f
    if not lay.Body.IsEmpty then
        use rule = new SKPaint(Color = goldColor.WithAlpha 120uy, StrokeWidth = 1f, IsAntialias = true)
        y <- y + lay.BodySize * 0.1f
        canvas.DrawLine(x, y, rect.Right - lay.Pad - (if thumbWidth > 0f then thumbWidth + lay.Pad else 0f), y, rule)
        y <- y + lay.BodySize * 1.1f
        use bodyPaint = new SKPaint(Color = paperColor.WithAlpha 235uy, TextSize = lay.BodySize, Typeface = (typefaceOf serifFamily SKFontStyle.Normal), IsAntialias = true)
        for line in lay.Body do
            text line x y bodyPaint
            y <- y + lay.BodySize * 1.28f

// ── Tijdbeeld kinds: the objects of a cross-collection timeline (see the tijdbeeld importer).
//    Works hang framed with a museum label, books/prints as title pages or designed bands,
//    events as labels at the axis, the present as covers below it, periods as bands. ───────────

/// A field value, or `fallback` when the item has no such field.
let private fieldOr (item: CollectionKit.Core.CollectionItem) (key: string) (fallback: string) =
    match item.Fields.TryGetValue key with
    | true, v -> v
    | _ -> fallback

/// The text size of the label under a hung object of this height
let private labelSize (rect: SKRect) = max 9f (min 15f (rect.Height / 8f))

/// The widest a title runs before it breaks to a second line: one and a half frames
let private labelTitleCap (rect: SKRect) = max (rect.Width * 1.5f) (labelSize rect * 9f)

/// A label's title on its lines, balanced: when the words need exactly two lines, the break goes
/// where the two lines are closest in width ("Koning / Willem II", not "Koning Willem / II").
/// A title that does not fit keeps the plain wrap with its "…"; on a single line that cut can
/// leave next to nothing ("Het…" for "Het Sint-Nicolaasfeest"), so a line that would stay under
/// 60% of its width is cut inside the word instead. Cached like the other wraps.
let private labelLines = Collections.Generic.Dictionary<struct (string * int * int * int), string list>()

let private wrapLabel (paint: SKPaint) (text: string) (maxWidth: float32) (maxLines: int) =
    let key = struct (text, int (paint.TextSize * 4f), int maxWidth, maxLines)
    match labelLines.TryGetValue key with
    | true, lines -> lines
    | _ ->
        if labelLines.Count > 20000 then labelLines.Clear()
        let plain = wrapText paint text maxWidth maxLines
        let words = text.Split(' ', StringSplitOptions.RemoveEmptyEntries)
        let lines =
            if plain.Length = 2 && String.concat " " plain = String.Join(" ", words) then
                let breaks =
                    [ for k in 1 .. words.Length - 1 do
                        let first, second = String.Join(" ", words[.. k - 1]), String.Join(" ", words[k ..])
                        let widest = max (paint.MeasureText first) (paint.MeasureText second)
                        if widest <= maxWidth then yield widest, [ first; second ] ]
                if breaks.IsEmpty then plain else breaks |> List.minBy fst |> snd
            elif maxLines = 1 && plain.Length = 1 && plain.Head.EndsWith "…" && paint.MeasureText plain.Head < maxWidth * 0.6f then
                let joined = String.Join(" ", words)
                let mutable n = joined.Length - 1
                while n > 1 && paint.MeasureText(joined.Substring(0, n).TrimEnd() + "…") > maxWidth do
                    n <- n - 1
                [ joined.Substring(0, n).TrimEnd() + "…" ]
            else plain
        // a single word wider than the label's room cannot wrap and would stick out into the
        // label beside it ("stadshistorieschrijver" under a narrow portrait): cut it inside the word
        let lines =
            lines
            |> List.map (fun line ->
                let bare = line.TrimEnd '…'
                if paint.MeasureText bare <= maxWidth + 1f then line
                else
                    let mutable n = bare.Length - 1
                    while n > 1 && paint.MeasureText(bare.Substring(0, n).TrimEnd() + "…") > maxWidth do
                        n <- n - 1
                    bare.Substring(0, n).TrimEnd() + "…")
        labelLines[key] <- lines
        lines

/// The width a label takes when nothing is in its way (the widest of its title lines and the line
/// under it), by texts and size: measured once, a later frame costs a lookup
let private labelWidths = Collections.Generic.Dictionary<struct (string * string * int * int), float32>()

let private labelNaturalWidth (rect: SKRect) (title: string) (sub: string) =
    let size = labelSize rect
    let maxWidth = labelTitleCap rect
    let key = struct (title, sub, int (size * 4f), int maxWidth)
    match labelWidths.TryGetValue key with
    | true, w -> w
    | _ ->
        if labelWidths.Count > 20000 then labelWidths.Clear()
        use titlePaint = new SKPaint(TextSize = size, Typeface = typefaceOf serifFamily SKFontStyle.Italic)
        use subPaint = new SKPaint(TextSize = size * 0.78f, Typeface = typefaceOf sansFamily SKFontStyle.Normal)
        let titleW = wrapLabel titlePaint title maxWidth 2 |> List.fold (fun acc line -> max acc (titlePaint.MeasureText line)) 0f
        let w = max titleW (if sub = "" then 0f else subPaint.MeasureText sub)
        labelWidths[key] <- w
        w

/// The width of a label's title when it stands on one line, uncut, and of the line under it
let private labelOneLineWidths = Collections.Generic.Dictionary<struct (string * string * int), struct (float32 * float32)>()

let private labelOneLine (rect: SKRect) (title: string) (sub: string) =
    let size = labelSize rect
    let key = struct (title, sub, int (size * 4f))
    match labelOneLineWidths.TryGetValue key with
    | true, widths -> widths
    | _ ->
        if labelOneLineWidths.Count > 20000 then labelOneLineWidths.Clear()
        use titlePaint = new SKPaint(TextSize = size, Typeface = typefaceOf serifFamily SKFontStyle.Italic)
        use subPaint = new SKPaint(TextSize = size * 0.78f, Typeface = typefaceOf sansFamily SKFontStyle.Normal)
        let widths = struct (titlePaint.MeasureText title, (if sub = "" then 0f else subPaint.MeasureText sub))
        labelOneLineWidths[key] <- widths
        widths

/// How far a label reaches below its object: the title on `titleLines` lines and the line under it
let private labelHeight (rect: SKRect) (titleLines: int) (hasSub: bool) =
    let size = labelSize rect
    size * (1.3f + 1.15f * float32 (if hasSub then titleLines else max 0 (titleLines - 1)) + 0.3f)

/// The line under a title on one line of `room` wide: of "maker · year" the maker gives way and
/// the year stays ("naar Jan Ver… · 1686"); any other line is cut at a word. Cached like the wraps.
let private labelSubs = Collections.Generic.Dictionary<struct (string * int * int), string>()

let private fitSub (paint: SKPaint) (sub: string) (room: float32) =
    let key = struct (sub, int (paint.TextSize * 4f), int room)
    match labelSubs.TryGetValue key with
    | true, fitted -> fitted
    | _ ->
        if labelSubs.Count > 20000 then labelSubs.Clear()
        let cut = sub.LastIndexOf " · "
        let fitted =
            if cut > 0 then
                let head, tail = sub.Substring(0, cut), sub.Substring cut
                let mutable n = head.Length - 1
                while n > 1 && paint.MeasureText(head.Substring(0, n).TrimEnd() + "…" + tail) > room do
                    n <- n - 1
                head.Substring(0, n).TrimEnd() + "…" + tail
            else
                match wrapText paint sub room 1 with
                | line :: _ -> line
                | [] -> sub
        labelSubs[key] <- fitted
        fitted

/// The same line on two lines: "maker · year" breaks with the dot before the year, not behind the
/// name; a maker too long for both lines is cut on the second one, where the year stays
let private wrapSub (paint: SKPaint) (sub: string) (room: float32) =
    match wrapText paint (sub.Replace(" · ", " · ")) room 2 with
    | [ first; second ] when second.EndsWith "…" && first.Length < sub.Length ->
        [ first; fitSub paint (sub.Substring(first.Length).TrimStart()) room ]
    | lines -> lines

/// Museum label under a hung object: italic serif title, small sans line below it. `room` is the
/// width the label may take, `titleLines` the lines its title may use and `below` the height down
/// to the next frame: a lane wall narrows a label that would run into its neighbour and keeps a
/// title on one line where the row below hangs close; elsewhere the room is unbounded and the
/// title has two lines.
let private drawLabel (canvas: SKCanvas) (rect: SKRect) (minHeight: float32) (room: float32) (titleLines: int) (below: float32) (title: string) (sub: string) (subColor: SKColor) (alpha: byte) =
    // Only when the object itself is large enough to read a label under (zoomed out, the
    // wall is a wall — labels would only pile up)
    if rect.Height > minHeight then
        let serifItalic = typefaceOf serifFamily SKFontStyle.Italic
        let size = labelSize rect
        use titlePaint = new SKPaint(Color = paperColor.WithAlpha alpha, IsAntialias = true, TextSize = size,
                                     Typeface = serifItalic, TextAlign = SKTextAlign.Center)
        use subPaint = new SKPaint(Color = subColor.WithAlpha alpha, IsAntialias = true, TextSize = size * 0.78f,
                                   TextAlign = SKTextAlign.Center)
        let maxWidth = min room (labelTitleCap rect)
        let mutable y = rect.Bottom + size * 1.3f
        let titleDrawn = wrapLabel titlePaint title maxWidth titleLines
        for line in titleDrawn do
            drawText canvas (line, rect.MidX, y, titlePaint)
            y <- y + size * 1.15f
        // the line under the title is drawn as it is while it fits its room; a long maker's name
        // wraps once, so the year at its end stays. Where the frame below leaves no height for
        // that second line, the name is cut instead
        if sub <> "" then
            if isNull subPaint.Typeface then subPaint.Typeface <- typefaceOf sansFamily SKFontStyle.Normal
            if subPaint.MeasureText sub <= room then drawText canvas (sub, rect.MidX, y, subPaint)
            elif size * (1.3f + 1.15f * float32 titleDrawn.Length + 0.78f * 1.25f + 0.3f) > below then
                drawText canvas (fitSub subPaint sub room, rect.MidX, y, subPaint)
            else
                for line in wrapSub subPaint sub room do
                    drawText canvas (line, rect.MidX, y, subPaint)
                    y <- y + size * 0.78f * 1.25f

/// Event: "1602  Oprichting van de VOC…" — the year in gold, two lines, left-aligned at the axis.
let private drawEventLabel (canvas: SKCanvas) (rect: SKRect) (item: CollectionKit.Core.CollectionItem) (alpha: byte) =
    if rect.Height > 20f then
        let year = if item.Date.HasValue then string item.Date.Value.Year else ""
        let size = max 8f (min 13f (rect.Height / 2.7f))
        use yearPaint = new SKPaint(Color = accentTextColor.WithAlpha alpha, IsAntialias = true, TextSize = size, FakeBoldText = true)
        use textPaint = new SKPaint(Color = paperDimColor.WithAlpha alpha, IsAntialias = true, TextSize = size)
        // Hanging indent: the year in gold, the text beside it and wrapping under itself
        let indent = if year = "" then 0f else yearPaint.MeasureText(year) + size * 0.5f
        if year <> "" then drawText canvas (year, rect.Left, rect.Top + size, yearPaint)
        let mutable y = rect.Top + size
        for line in wrapText textPaint item.Title (rect.Width - indent) 2 do
            drawText canvas (line, rect.Left + indent, y, textPaint)
            y <- y + size * 1.25f

/// A designed book band for a historical title without a rights-free image: vellum before
/// 1800, cloth after — never a borrowed cover.
let private drawBookBand (canvas: SKCanvas) (rect: SKRect) (item: CollectionKit.Core.CollectionItem) (alpha: byte) =
    let vellum = not item.Date.HasValue || item.Date.Value.Year < 1800
    let fillColor = if vellum then bookVellumFillColor else bookBoardFillColor
    let inkColor = if vellum then bookVellumInkColor else bookBoardInkColor
    use fill = new SKPaint(Color = fillColor.WithAlpha alpha, IsAntialias = true)
    canvas.DrawRoundRect(rect, 2f, 2f, fill)
    use spine = new SKPaint(Color = SKColor(0uy, 0uy, 0uy, byte (float alpha * 0.3)))
    canvas.DrawRect(SKRect(rect.Left, rect.Top, rect.Left + max 2f (rect.Width * 0.07f), rect.Bottom), spine)
    if rect.Height > 30f then
        let serifItalic = typefaceOf serifFamily SKFontStyle.Italic
        use titlePaint = new SKPaint(Color = inkColor.WithAlpha alpha, IsAntialias = true, TextSize = max 7f (rect.Height / 7f),
                                     Typeface = serifItalic, TextAlign = SKTextAlign.Center)
        let lines = wrapText titlePaint item.Title (rect.Width - 8f) 3
        let mutable y = rect.MidY - float32 (lines.Length - 1) * titlePaint.TextSize * 0.6f
        for line in lines do
            drawText canvas (line, rect.MidX + rect.Width * 0.03f, y, titlePaint)
            y <- y + titlePaint.TextSize * 1.15f
        if item.Creator <> "" && rect.Height > 50f then
            use makerPaint = new SKPaint(Color = inkColor.WithAlpha(byte (float alpha * 0.7)), IsAntialias = true,
                                         TextSize = max 6f (rect.Height / 11f), TextAlign = SKTextAlign.Center)
            drawText canvas (item.Creator.ToUpperInvariant(), rect.MidX, rect.Bottom - makerPaint.TextSize * 0.8f, makerPaint)

/// The present looking back: a modern cover in a slate tint with the title and the source;
/// under it "1995 kijkt naar ± 1650".
let private drawArticleCard (canvas: SKCanvas) (rect: SKRect) (item: CollectionKit.Core.CollectionItem) (alpha: byte) =
    use fill = new SKPaint(Color = articleTints[stableHash item.Id % articleTints.Length].WithAlpha alpha, IsAntialias = true)
    canvas.DrawRoundRect(rect, 2f, 2f, fill)
    use spine = new SKPaint(Color = SKColor(0uy, 0uy, 0uy, byte (float alpha * 0.35)))
    canvas.DrawRect(SKRect(rect.Left, rect.Top, rect.Left + max 2f (rect.Width * 0.06f), rect.Bottom), spine)
    if rect.Height > 30f then
        use titlePaint = new SKPaint(Color = articleTextColor.WithAlpha alpha, IsAntialias = true,
                                     TextSize = max 7f (rect.Height / 9f), FakeBoldText = true)
        let mutable y = rect.Top + titlePaint.TextSize * 1.4f
        for line in wrapText titlePaint item.Title (rect.Width - 10f) 4 do
            drawText canvas (line, rect.Left + 6f, y, titlePaint)
            y <- y + titlePaint.TextSize * 1.2f
        if item.Creator <> "" && rect.Height > 50f then
            use makerPaint = new SKPaint(Color = articleTextColor.WithAlpha(byte (float alpha * 0.72)),
                                         IsAntialias = true, TextSize = max 6f (rect.Height / 12f))
            let lines = wrapText makerPaint item.Creator (rect.Width - 10f) 2
            let mutable my = rect.Bottom - makerPaint.TextSize * (1.2f * float32 lines.Length)
            for line in lines do
                drawText canvas (line, rect.Left + 6f, my, makerPaint)
                my <- my + makerPaint.TextSize * 1.2f

/// The music hook: a record sleeve with the vinyl peeking out.
let private drawSleeve (canvas: SKCanvas) (rect: SKRect) (item: CollectionKit.Core.CollectionItem) (alpha: byte) =
    use fill = new SKPaint(Color = sleeveColor.WithAlpha alpha, IsAntialias = true)
    canvas.DrawRoundRect(rect, 2f, 2f, fill)
    canvas.Save() |> ignore
    canvas.ClipRect rect
    let pictogram = SKRect(rect.Right - rect.Height * 0.72f, rect.Top + rect.Height * 0.14f, rect.Right - rect.Height * 0.06f, rect.Bottom - rect.Height * 0.14f)
    if not (drawIcon canvas "lp" pictogram alpha) then
        use vinyl = new SKPaint(Color = vinylColor.WithAlpha alpha, IsAntialias = true)
        use vinylLabel = new SKPaint(Color = vinylLabelColor.WithAlpha alpha, IsAntialias = true)
        let r = rect.Height * 0.36f
        canvas.DrawCircle(rect.Right - r * 0.5f, rect.Top + rect.Height * 0.5f, r, vinyl)
        canvas.DrawCircle(rect.Right - r * 0.5f, rect.Top + rect.Height * 0.5f, r * 0.35f, vinylLabel)
    canvas.Restore()
    if rect.Height > 30f then
        use textPaint = new SKPaint(Color = sleeveTextColor.WithAlpha alpha, IsAntialias = true,
                                    TextSize = max 7f (rect.Height / 8f), FakeBoldText = true)
        let mutable y = rect.Top + textPaint.TextSize * 1.4f
        for line in wrapText textPaint item.Title (rect.Width * 0.6f) 3 do
            drawText canvas (line, rect.Left + 6f, y, textPaint)
            y <- y + textPaint.TextSize * 1.2f

/// A period: a faint band from its label strip down to the axis, its name letterspaced.
/// A period: its tinted lane from the band down to the axis. `named` = its name in the band itself;
/// a lane wall with the chip band shows the name there instead (pinned, see renderCloud).
let private drawPeriodBand (canvas: SKCanvas) (rect: SKRect) (axisY: float32) (item: CollectionKit.Core.CollectionItem) (alpha: byte) (named: bool) =
    let band = SKRect(rect.Left, rect.Top, rect.Right, max rect.Bottom axisY)
    let tint = if stableHash item.Id % 2 = 0 then periodTintWarmColor else periodTintCoolColor
    use fill = new SKPaint(Color = tint.WithAlpha(byte (float alpha * 0.16)))
    canvas.DrawRect(band, fill)
    use edge = new SKPaint(Color = goldColor.WithAlpha(byte (float alpha * 0.14)), StrokeWidth = 1f)
    canvas.DrawLine(band.Left, band.Top, band.Left, band.Bottom, edge)
    if named && rect.Height > 9f then
        use label = new SKPaint(Color = paperDimColor.WithAlpha(byte (float alpha * 0.75)), IsAntialias = true,
                                TextSize = max 8f (min 14f (rect.Height * 0.62f)))
        drawText canvas (String.Join(" ", item.Title.ToUpperInvariant().ToCharArray()), rect.Left + 12f, rect.Top + rect.Height * 0.78f, label)

/// The maker's life as a bar with the work's year on it: "Rembrandt was 36; hij werd 63".
/// Needs the tijdbeeld fields geboren/gestorven (geboren_circa, zij optional).
let private drawLifeline (canvas: SKCanvas) (x: float32) (y: float32) (item: CollectionKit.Core.CollectionItem) =
    match Int32.TryParse(fieldOr item "geboren" ""), Int32.TryParse(fieldOr item "gestorven" ""), item.Date with
    | (true, born), (true, died), date when date.HasValue && died > born ->
        let year = date.Value.Year
        let age = year - born
        let circa = if fieldOr item "geboren_circa" "" = "1" then "\u00b1" else ""
        let barW = 170f
        use barPaint = new SKPaint(Color = hairlineColor, StrokeWidth = 2f)
        use dotPaint = new SKPaint(Color = goldColor, IsAntialias = true)
        use textPaint = new SKPaint(Color = paperDimColor, TextSize = 12f, IsAntialias = true)
        use boldPaint = new SKPaint(Color = accentTextColor, TextSize = 12f, IsAntialias = true, FakeBoldText = true)
        let x0 = x + textPaint.MeasureText(circa + string born) + 8f
        drawText canvas (circa + string born, x, y + 4f, textPaint)
        canvas.DrawLine(x0, y, x0 + barW, y, barPaint)
        let t = min 1f (max 0f (float32 age / float32 (died - born)))
        canvas.DrawCircle(x0 + barW * t, y, 4f, dotPaint)
        drawText canvas (string died, x0 + barW + 8f, y + 4f, textPaint)
        let name =
            let raw = item.Creator
            let cut = raw.IndexOf(" (", StringComparison.Ordinal)
            let raw = if cut > 0 then raw[..cut - 1] else raw
            if raw.StartsWith("naar ", StringComparison.OrdinalIgnoreCase) then raw[5..] else raw
        let pronoun = if fieldOr item "zij" "" = "1" then "zij" else "hij"
        let tx = x0 + barW + 8f + textPaint.MeasureText(string died) + 14f
        drawText canvas (name + " was ", tx, y + 4f, textPaint)
        let tx2 = tx + textPaint.MeasureText(name + " was ")
        drawText canvas (circa + string age, tx2, y + 4f, boldPaint)
        drawText canvas ($"; {pronoun} werd {died - born}", tx2 + boldPaint.MeasureText(circa + string age), y + 4f, textPaint)
    | _ -> ()


/// A panel's close control: a ring with a cross, registered as ChromeBack. Draw it LAST so it
/// sits above the panel's content (and, with the reversed hit test, above the panel surface).
let private drawCloseRing (canvas: SKCanvas) (cx: float32) (cy: float32) =
    use bg = new SKPaint(Color = chromeColor.WithAlpha 210uy, IsAntialias = true)
    canvas.DrawCircle(cx, cy, 18f, bg)
    use ring = new SKPaint(Color = closeRingColor, IsAntialias = true, Style = SKPaintStyle.Stroke, StrokeWidth = 1.5f)
    use cross = new SKPaint(Color = paperColor, IsAntialias = true, Style = SKPaintStyle.Stroke, StrokeWidth = 2f)
    canvas.DrawCircle(cx, cy, 17f, ring)
    canvas.DrawLine(cx - 6f, cy - 6f, cx + 6f, cy + 6f, cross)
    canvas.DrawLine(cx + 6f, cy - 6f, cx - 6f, cy + 6f, cross)
    chromeRects.Add(ChromeBack, SKRect(cx - 24f, cy - 24f, cx + 24f, cy + 24f))

/// A panel image is tappable: fullscreen. A small ring with a diagonal arrow in its corner says so.
let private drawImmerseHint (canvas: SKCanvas) (rect: SKRect) =
    chromeRects.Add(ChromeImmerse, rect)
    let cx, cy = rect.Right - 22f, rect.Top + 22f
    use bg = new SKPaint(Color = chromeColor.WithAlpha 190uy, IsAntialias = true)
    canvas.DrawCircle(cx, cy, 14f, bg)
    use arrow = new SKPaint(Color = paperColor, IsAntialias = true, Style = SKPaintStyle.Stroke, StrokeWidth = 1.8f)
    canvas.DrawLine(cx - 5f, cy + 5f, cx + 5f, cy - 5f, arrow)
    canvas.DrawLine(cx - 1f, cy - 5f, cx + 5f, cy - 5f, arrow)
    canvas.DrawLine(cx + 5f, cy - 5f, cx + 5f, cy + 1f, arrow)

/// The tijdsnede: one work, and around it what happened, what was printed then, and what we
/// write about it now — from the bundle's links. A bottom panel, so the wall stays in view.
let private drawTijdsnede (canvas: SKCanvas) (scene: Scene) (focus: int) (width: int) (height: int) =
    let items = scene.Bundle.Items
    let item = items[focus]
    let w, h = float32 width, float32 height
    let panel = SKRect(0f, h * 0.55f, w, h)
    use bg = new SKPaint(Color = chromeColor.WithAlpha 246uy)
    canvas.DrawRect(panel, bg)
    use rule = new SKPaint(Color = goldColor, StrokeWidth = 1f)
    canvas.DrawLine(0f, panel.Top, w, panel.Top, rule)
    chromeRects.Add(ChromePanel, panel)
    drawCloseRing canvas (w - 36f) (panel.Top + 32f)

    let serif = typefaceOf serifFamily SKFontStyle.Normal
    let serifItalic = typefaceOf serifFamily SKFontStyle.Italic
    let serifBold = typefaceOf serifFamily SKFontStyle.Bold

    // Left: the work, framed, with its label
    let imgColW = w * 0.30f
    let image = match Scene.fullImageFor scene focus with Some full -> Some full | None -> scene.Thumbs[focus]
    let mutable labelY = panel.Top + 30f
    (match image with
     | Some bitmap ->
         let maxW, maxH = imgColW - 60f, panel.Height - 110f
         let scale = min (maxW / float32 bitmap.Width) (maxH / float32 bitmap.Height)
         let iw, ih = float32 bitmap.Width * scale, float32 bitmap.Height * scale
         let ix, iy = 30f + (maxW - iw) / 2f, panel.Top + 30f
         use frame = new SKPaint(Color = frameColor, IsAntialias = true)
         canvas.DrawRect(SKRect(ix - 6f, iy - 6f, ix + iw + 6f, iy + ih + 6f), frame)
         use paint = new SKPaint(FilterQuality = SKFilterQuality.High)
         canvas.DrawBitmap(bitmap, SKRect(ix, iy, ix + iw, iy + ih), paint)
         drawImmerseHint canvas (SKRect(ix, iy, ix + iw, iy + ih))
         labelY <- iy + ih + 26f
     | None -> ())
    use titlePaint = new SKPaint(Color = paperColor, TextSize = 19f, IsAntialias = true, Typeface = serifItalic, TextAlign = SKTextAlign.Center)
    use makerPaint = new SKPaint(Color = paperDimColor, TextSize = 12f, IsAntialias = true, TextAlign = SKTextAlign.Center)
    let cx = 30f + (imgColW - 60f) / 2f
    for line in wrapText titlePaint item.Title (imgColW - 60f) 2 do
        drawText canvas (line, cx, labelY, titlePaint)
        labelY <- labelY + 22f
    let year = if item.Date.HasValue then string item.Date.Value.Year else ""
    drawText canvas (item.Creator + (if year <> "" then " \u00b7 " + year else ""), cx, labelY, makerPaint)

    // Right: the year, the maker's life, the story, the three columns
    let x0 = imgColW + 24f
    let colsW = w - x0 - 80f
    use yearPaint = new SKPaint(Color = accentTextColor, TextSize = 40f, IsAntialias = true, Typeface = serif)
    let mutable y = panel.Top + 52f
    drawText canvas ("\u00b1 " + year, x0, y, yearPaint)
    y <- y + 22f
    drawLifeline canvas x0 y item
    y <- y + 24f
    use storyPaint = new SKPaint(Color = paperColor, TextSize = 15f, IsAntialias = true, Typeface = serif)
    for line in wrapText storyPaint item.Summary (min colsW 760f) 3 do
        drawText canvas (line, x0, y, storyPaint)
        y <- y + 21f
    y <- y + 14f

    // Column contents from the links (both directions)
    let linked = scene.LinkedIndices[focus]
    let yearOf (i: int) = if items[i].Date.HasValue then items[i].Date.Value.Year else 0
    let events = linked |> List.filter (fun i -> items[i].Kind = "event") |> List.sortBy yearOf
    let toen = linked |> List.filter (fun i -> items[i].Kind = "book" || items[i].Kind = "print" || items[i].Kind = "news") |> List.sortBy yearOf
    let nu = linked |> List.filter (fun i -> items[i].Kind = "article" || items[i].Kind = "music")
             |> List.sortBy (fun i -> match Int32.TryParse(fieldOr items[i] "publicatiejaar" "") with | true, p -> p | _ -> 9999)
    let colW = colsW / 3f
    use headPaint = new SKPaint(TextSize = 11f, IsAntialias = true, FakeBoldText = true)
    use rowYear = new SKPaint(TextSize = 12f, IsAntialias = true)
    use rowText = new SKPaint(Color = paperDimColor, TextSize = 13f, IsAntialias = true)
    use rowTitle = new SKPaint(Color = paperColor, TextSize = 13f, IsAntialias = true, Typeface = serifBold)
    use hairline = new SKPaint(Color = hairlineColor, StrokeWidth = 1f)
    let column (index: int) (title: string) (color: SKColor) (rows: int list) (render: int -> float32 -> float32 -> float32) =
        let x = x0 + float32 index * (colW + 16f)
        headPaint.Color <- color
        drawText canvas (String.Join(" ", title.ToUpperInvariant().ToCharArray()), x, y, headPaint)
        canvas.DrawLine(x, y + 8f, x + colW - 8f, y + 8f, hairline)
        let mutable ry = y + 30f
        for i in rows do
            if ry < panel.Bottom - 18f then
                ry <- render i x ry
    let renderEvent i x ry =
        rowYear.Color <- goldColor
        drawText canvas (string (yearOf i), x, ry, rowYear)
        let indent = rowYear.MeasureText(string (yearOf i)) + 8f
        let mutable ly = ry
        for line in wrapText rowText items[i].Title (colW - indent - 8f) 2 do
            drawText canvas (line, x + indent, ly, rowText)
            ly <- ly + 17f
        ly + 6f
    let renderToen i x ry =
        let mutable tx = x
        (match scene.Thumbs[i] with
         | Some thumb ->
             let th = 34f
             let tw = th * float32 thumb.Width / float32 thumb.Height
             use paint = new SKPaint(FilterQuality = SKFilterQuality.Medium)
             canvas.DrawBitmap(thumb, SKRect(x, ry - 12f, x + tw, ry - 12f + th), paint)
             tx <- x + tw + 8f
         | None -> ())
        rowYear.Color <- toenColor
        drawText canvas (string (yearOf i), tx, ry, rowYear)
        let indent = rowYear.MeasureText(string (yearOf i)) + 8f
        let mutable ly = ry
        for line in wrapText rowTitle items[i].Title (colW - (tx - x) - indent - 8f) 1 do
            drawText canvas (line, tx + indent, ly, rowTitle)
            ly <- ly + 17f
        if items[i].Creator <> "" then
            for line in wrapText rowText items[i].Creator (colW - (tx - x) - 8f) 1 do
                drawText canvas (line, tx, ly, rowText)
                ly <- ly + 17f
        max (ly + 6f) (ry + 30f)
    let renderNu i x ry =
        rowYear.Color <- nuColor
        let published = fieldOr items[i] "publicatiejaar" (string (yearOf i))
        drawText canvas (published, x, ry, rowYear)
        let indent = rowYear.MeasureText published + 8f
        let mutable ly = ry
        let lines = wrapText rowTitle items[i].Title (colW - indent - 30f) 2
        for line in lines do
            drawText canvas (line, x + indent, ly, rowTitle)
            ly <- ly + 17f
        if items[i].Url <> "" && not lines.IsEmpty then
            // A drawn "opens elsewhere" arrow: Georgia has no glyph for it
            let ax = x + indent + rowTitle.MeasureText(List.last lines) + 8f
            let ay = ly - 17f - 4f
            use arrow = new SKPaint(Color = nuColor, IsAntialias = true, Style = SKPaintStyle.Stroke, StrokeWidth = 1.4f)
            canvas.DrawLine(ax, ay + 7f, ax + 7f, ay, arrow)
            canvas.DrawLine(ax + 2f, ay, ax + 7f, ay, arrow)
            canvas.DrawLine(ax + 7f, ay, ax + 7f, ay + 5f, arrow)
        if items[i].Creator <> "" then
            for line in wrapText rowText items[i].Creator (colW - indent - 8f) 1 do
                drawText canvas (line, x + indent, ly, rowText)
                ly <- ly + 17f
        ly + 6f
    column 0 "In die jaren" goldColor events renderEvent
    column 1 "Van die tijd" toenColor toen renderToen
    column 2 "Over die tijd \u2014 vandaag" nuColor nu renderNu

// ── Chrome icons (drawn, not font glyphs — echoing the original's white Path buttons) ────────────

/// Back chevron in the unit square of `rect`.
let private drawBackIcon (canvas: SKCanvas) (rect: SKRect) (paint: SKPaint) =
    // the house style's arrow when there is one, else the drawn chevron
    let inset = SKRect(rect.Left + rect.Width * 0.2f, rect.Top + rect.Height * 0.2f, rect.Right - rect.Width * 0.2f, rect.Bottom - rect.Height * 0.2f)
    if not (drawIcon canvas "pijl" inset paint.Color.Alpha) then
        use path = new SKPath()
        path.MoveTo(rect.Left + rect.Width * 0.62f, rect.Top + rect.Height * 0.26f)
        path.LineTo(rect.Left + rect.Width * 0.36f, rect.Top + rect.Height * 0.5f)
        path.LineTo(rect.Left + rect.Width * 0.62f, rect.Top + rect.Height * 0.74f)
        canvas.DrawPath(path, paint)

/// Molecule / network icon: a central node bonded to three satellites — a simplified take on
/// the original app's "find related" molecule.
let private drawNetworkIcon (canvas: SKCanvas) (rect: SKRect) (stroke: SKPaint) (fill: SKPaint) =
    let point (fx: float32) (fy: float32) = rect.Left + rect.Width * fx, rect.Top + rect.Height * fy
    let cx, cy = point 0.5f 0.54f
    let radius = rect.Width * 0.075f
    let satellites = [ point 0.5f 0.22f; point 0.24f 0.74f; point 0.76f 0.74f ]
    for (sx, sy) in satellites do
        canvas.DrawLine(cx, cy, sx, sy, stroke)
        canvas.DrawCircle(sx, sy, radius, fill)
    canvas.DrawCircle(cx, cy, radius * 1.35f, fill)

/// Shared story block — everything we know about an item: ALL metadata fields, the
/// description, a QR code to the source page and the link itself, bottom-anchored in `panel`.
/// Both applications use this one component (the Rijksmuseum wall's fullscreen Reading stage
/// and the B&G swarm's side panel) even though their journeys differ. Registers ChromeOpenUrl
/// rects for the QR and the link.
/// Bundle fields that steer the renderer or duplicate what the panel already shows (date, life
/// years, lane geometry, the hi-res url) — never listed as "facts" in a story block.
let private hiddenFields =
    Collections.Generic.HashSet<string>(
        [ "beeld"; "w"; "h"; "x_jaar"; "x_van"; "laag"; "draad_ids"; "van"; "tot"; "jaar"
          "geboren"; "gestorven"; "geboren_circa"; "zij"; "kijkt_naar"; "publicatiejaar"; "tag"; "bronbestand"
          "portal"; "portal_label"; "knip"; "pagina"; "rechten"; "belang"; "zones" ])

/// Whether a story block leaves a field out: the fields above, and those that are for the renderer
/// alone (the time axis "tijdas"), which Core keeps in one place because the search leaves them out too
let isHiddenField (key: string) =
    hiddenFields.Contains key || CollectionKit.Core.RendererHints.IsRendererOnly key

let private drawStory (canvas: SKCanvas) (item: CollectionKit.Core.CollectionItem) (panel: SKRect)
                      (chromeAlpha: float32) (drawBackdrop: bool) (anchorTop: bool) =
    let a (baseAlpha: byte) = byte (chromeAlpha * float32 baseAlpha)
    let arial = typefaceOf sansFamily SKFontStyle.Normal
    use bodyPaint = new SKPaint(Color = textColor.WithAlpha(a 235uy), TextSize = 20f, IsAntialias = true, Typeface = arial)
    use metaPaint = new SKPaint(Color = accentTextColor.WithAlpha(a 255uy), TextSize = 18f, IsAntialias = true, Typeface = arial)
    let x = panel.Left + 16f
    let contentWidth = panel.Right - panel.Left - 32f
    // Everything shows COMPLETE: fields wrap instead of truncating, the description gets all
    // the lines it needs (the top clamp below sacrifices the backdrop margin, never the text)
    let fieldLines =
        [ for kv in item.Fields do
            if not (isHiddenField kv.Key) && kv.Value <> "" then
                yield! wrapText metaPaint $"{kv.Key}: {kv.Value}" contentWidth 3 ]
    let descriptionLines = if item.Summary = "" then [] else wrapText bodyPaint item.Summary contentWidth 60
    let qr = qrFor item.Url
    let qrBlock = match qr with Some _ -> 180f + 46f | None -> 0f
    let textBlock =
        float32 fieldLines.Length * 26f + (if fieldLines.IsEmpty then 0f else 10f)
        + float32 descriptionLines.Length * 27f
        + (if item.Url <> "" then 26f else 0f)
    // anchorTop (the swarm side panel): the story CONNECTS to the title above it instead of
    // sinking to the bottom of a tall panel; bottom-anchor remains for the fullscreen column
    let top =
        if anchorTop then panel.Top
        else max panel.Top (panel.Bottom - 24f - qrBlock - textBlock - 16f)
    if drawBackdrop then
        use strip = new SKPaint(Color = stripColor.WithAlpha(a 76uy))
        canvas.DrawRect(SKRect(panel.Left, top, panel.Right, panel.Bottom), strip)

    let mutable y = top + 26f
    for line in fieldLines do
        drawText canvas (line, x, y, metaPaint)
        y <- y + 26f
    if not fieldLines.IsEmpty then y <- y + 10f
    for line in descriptionLines do
        drawText canvas (line, x, y, bodyPaint)
        y <- y + 27f
    match qr with
    | Some qrBitmap ->
        y <- y + 10f
        let qrRect = SKRect(x, y, x + 180f, y + 180f)
        use qrPaint = new SKPaint(FilterQuality = SKFilterQuality.None, Color = SKColors.White.WithAlpha(a 255uy))
        canvas.DrawBitmap(qrBitmap, qrRect, qrPaint)
        use captionPaint = new SKPaint(Color = textColor.WithAlpha(a 200uy), TextSize = 12f, IsAntialias = true, Typeface = arial)
        let caption = if item.Id.StartsWith "krant:" then "lees het hele artikel op Delpher" else "scan voor de collectie-pagina"
        drawText canvas (caption, qrRect.Left, qrRect.Bottom + 18f, captionPaint)
        y <- qrRect.Bottom + 24f
        chromeRects.Add(ChromeOpenUrl, SKRect(qrRect.Left, qrRect.Top, qrRect.Right, qrRect.Bottom + 22f))
    | None -> ()
    if item.Url <> "" then
        use urlPaint = new SKPaint(Color = dimTextColor.WithAlpha(a 190uy), TextSize = 14f, IsAntialias = true, Typeface = arial)
        let shownUrl = if item.Url.Length > 52 then item.Url[..51] + "…" else item.Url
        drawText canvas (shownUrl, x, y + 14f, urlPaint)
        chromeRects.Add(ChromeOpenUrl, SKRect(x, y, x + contentWidth, y + 22f))

// ── Fullscreen stages (Immersed = image only; Reading = image + story chrome) ────────────────────

/// chromeAlpha ∈ [0,1]: the host fades the Reading chrome in over ~½ s like the original's
/// storyboards; screenshots pass 1.
let private renderFullscreen (model: Model) (scene: Scene) (item: int) (withChrome: bool)
                             (chromeAlpha: float32) (canvas: SKCanvas) (width: int) (height: int) =
    canvas.Clear SKColors.Black
    let info = scene.Bundle.Items[item]
    let w, h = float32 width, float32 height

    // The work itself: uniform fit, centred — nothing else competes with it
    if isCard info.Kind then
        // a news item with its printed page (overleg KB 12-11-2026): the page as an unreadable
        // background with the card over it and the page thumbnail beside the card (Titus 27-11-2026:
        // background and thumbnail together); an article free of rights readable in its own zones
        // instead of the card. Without the background: the card with the thumbnail beside it.
        let backdrop = if info.Kind = "news" && pageBackdrop >= 0.5 then Scene.backdropFor scene item else None
        let readable =
            match backdrop with
            | Some bd -> snd (drawNewsPage canvas scene item bd (SKRect(0f, 0f, (if withChrome then w - 416f else w), h)))
            | None -> false
        let page = if info.Kind = "news" then scene.Thumbs[item] else None
        match readable with
        | true -> ()
        | false ->
            // with the story column on the right, the card centres in what is left of the screen
            let w = if withChrome then w - 416f else w
            let cardW = w * 0.62f
            let cardH = cardW / (if info.Kind = "news" then 1.35f else 1.7f) // news: room for the full snippet
            let card = SKRect(w / 2f - cardW / 2f, h / 2f - cardH / 2f, w / 2f + cardW / 2f, h / 2f + cardH / 2f)
            drawCard canvas card info 255uy true
            match page with
            | Some bitmap -> drawPageThumb canvas bitmap (SKRect(card.Left - Rights.thumbMax - 24f, card.Top, card.Left - 24f, card.Bottom)) 255uy |> ignore
            | None -> ()
    else
        let bitmap =
            match Scene.fullImageFor scene item with
            | Some full -> Some full
            | None -> scene.Thumbs[item]
        match bitmap with
        | Some bitmap ->
            let scale = min (w / float32 bitmap.Width) (h / float32 bitmap.Height)
            let iw, ih = float32 bitmap.Width * scale, float32 bitmap.Height * scale
            use paint = new SKPaint(FilterQuality = SKFilterQuality.High)
            canvas.DrawBitmap(bitmap, SKRect(w / 2f - iw / 2f, h / 2f - ih / 2f,
                                             w / 2f + iw / 2f, h / 2f + ih / 2f), paint)
        | None ->
            use paint = new SKPaint(Color = dimTextColor, TextSize = 28f, IsAntialias = true,
                                    TextAlign = SKTextAlign.Center)
            drawText canvas (info.Title, w / 2f, h / 2f, paint)

    if withChrome then
        let a (baseAlpha: byte) = byte (chromeAlpha * float32 baseAlpha)
        use strip = new SKPaint(Color = stripColor.WithAlpha(a 76uy))
        let arial = typefaceOf sansFamily SKFontStyle.Normal
        use titlePaint = new SKPaint(Color = textColor.WithAlpha(a 255uy), TextSize = 24f,
                                     IsAntialias = true, Typeface = arial, FakeBoldText = true)
        use creatorPaint = new SKPaint(Color = textColor.WithAlpha(a 255uy), TextSize = 17f, IsAntialias = true,
                                       Typeface = (typefaceOf sansFamily SKFontStyle.Italic))
        use bodyPaint = new SKPaint(Color = textColor.WithAlpha(a 235uy), TextSize = 15f,
                                    IsAntialias = true, Typeface = arial)
        use iconStroke = new SKPaint(Color = SKColors.White.WithAlpha(a 255uy), IsAntialias = true,
                                     Style = SKPaintStyle.Stroke, StrokeWidth = 3.5f,
                                     StrokeCap = SKStrokeCap.Round, StrokeJoin = SKStrokeJoin.Round)
        use iconFill = new SKPaint(Color = SKColors.White.WithAlpha(a 255uy), IsAntialias = true)

        // Title strip, top-left (title + creator like the original)
        let titleLines = wrapText titlePaint info.Title (w * 0.55f) 2
        let creatorText =
            [ if info.Creator <> "" then info.Creator
              if info.Date.HasValue then string info.Date.Value.Year ]
            |> String.concat ", "
        let stripHeight = 18f + float32 titleLines.Length * 30f + (if creatorText <> "" then 26f else 6f)
        // only as wide as the title: wider, it lay as a grey bar over a cover filling the screen
        let stripWidth = 36f + List.max (creatorPaint.MeasureText creatorText :: (titleLines |> List.map titlePaint.MeasureText))
        canvas.DrawRect(SKRect(0f, 0f, min (w * 0.62f) stripWidth, stripHeight), strip)
        titleLines |> List.iteri (fun lineIndex line ->
            drawText canvas (line, 18f, 34f + float32 lineIndex * 30f, titlePaint))
        if creatorText <> "" then
            drawText canvas (creatorText, 18f, 18f + float32 titleLines.Length * 30f + 12f, creatorPaint)

        // Buttons, top-right: network (molecule) then back — white on the translucent strip;
        // not on the lift-and-dwell wall, where they are too small for a finger in a lidar
        // plane and a tap anywhere closes the story
        if not Lift.minimalChrome then
            let buttonSize = 64f
            let buttonsRect = SKRect(w - 2f * buttonSize - 24f, 0f, w, buttonSize + 8f)
            canvas.DrawRect(buttonsRect, strip)
            let networkRect = SKRect(w - 2f * buttonSize - 12f, 6f, w - buttonSize - 12f, buttonSize)
            let backRect = SKRect(w - buttonSize - 6f, 6f, w - 6f, buttonSize)
            drawNetworkIcon canvas networkRect iconStroke iconFill
            drawBackIcon canvas backRect iconStroke
            chromeRects.Add(ChromeNetwork, networkRect)
            chromeRects.Add(ChromeBack, backRect)

        // Story column, bottom-right — the shared block: ALL fields, description, QR, link
        drawStory canvas info (SKRect(w - 416f, 0f, w - 8f, h)) chromeAlpha true false

// ── The cloud (curated opening set, a work's neighbourhood, or search hits) ──────────────────────

/// An item's true-year x, where the bundle gives it (field "x_jaar"): in a baked hanging an item
/// may have slid away from its year
let private trueYearXOf (item: CollectionKit.Core.CollectionItem) =
    match item.Fields.TryGetValue "x_jaar" with
    | true, v ->
        match Single.TryParse(v, Globalization.NumberStyles.Float, Globalization.CultureInfo.InvariantCulture) with
        | true, x -> Some x
        | _ -> None
    | _ -> None

/// Read once per bundle (the items do not change underneath a running viewer), and let go with it
let private axisPiecesOf = Runtime.CompilerServices.ConditionalWeakTable<CollectionKit.Core.CollectionBundle, TimeAxis.Pieces option>()

/// The time axis of a time-pinned layout in pieces (TimeAxis). A bundle of the Tijdbeeld importer
/// whose theme runs its axis in pieces states it on every item (field "tijdas"; Woord & beeld,
/// thin before 1500), and then that is the axis. Without the field, or with one that is no axis
/// (one line on stderr), the pieces are read back from the true-year x of every dated item and
/// where a period band's first year stands (fields "van" and "x_van"). None = neither: the bundle
/// does not give every dated item its true-year x, or the years lie on one straight line; such a
/// wall keeps the straight fits it always had.
let private axisPieces (scene: Scene) (layoutName: string) : TimeAxis.Pieces option =
    if not (Scene.timePinned layoutName) then None
    else
        axisPiecesOf.GetValue(scene.Bundle, fun bundle ->
            // the importer writes the same value on every item: the first one that has it says it
            let stated =
                bundle.Items
                |> Seq.tryPick (fun item ->
                    match item.Fields.TryGetValue "tijdas" with
                    | true, text -> Some text
                    | _ -> None)
                |> Option.bind (fun text ->
                    match TimeAxis.parse text with
                    | Ok axis -> Some axis
                    | Error why ->
                        eprintfn $"tijdas \"{text}\" ignored ({why}): the time axis is read from the items' x_jaar"
                        None)
            match stated with
            | Some axis -> Some axis
            | None ->
                let number (text: string) =
                    match Double.TryParse(text, Globalization.NumberStyles.Float, Globalization.CultureInfo.InvariantCulture) with
                    | true, value -> Some value
                    | _ -> None
                let dated = bundle.Items |> Seq.filter (fun item -> item.Date.HasValue) |> Array.ofSeq
                let pts = dated |> Array.choose (fun item -> trueYearXOf item |> Option.map (fun x -> float item.Date.Value.Year, float x))
                let bandStarts =
                    bundle.Items
                    |> Seq.filter (fun item -> item.Kind = "period")
                    |> Seq.choose (fun item ->
                        match number (fieldOr item "van" ""), number (fieldOr item "x_van" "") with
                        | Some year, Some x -> Some(year, x)
                        | _ -> None)
                    |> Array.ofSeq
                if pts.Length = dated.Length then TimeAxis.pieces (Array.append pts bandStarts) else None)

/// The year at a screen x on a time-pinned wall: read off the stream model's warped axis when
/// there is one, off the wall's own axis when that runs in pieces, else off a straight fit
/// through the dated items
let yearAtScreenX (model: Model) (scene: Scene) (sx: float32) : int option =
    let wx = fst (Camera.screenToWorld model.Camera (sx, 0f))
    match Scene.streamModelFor scene model.LayoutName, axisPieces scene model.LayoutName with
    | Some sm, _ when sm.Years.Length > 1 ->
        let n = sm.Years.Length
        if wx <= sm.XOfSample[0] then Some(int sm.Years[0])
        elif wx >= sm.XOfSample[n - 1] then Some(int sm.Years[n - 1])
        else
            let k = max 1 (sm.XOfSample |> Array.findIndex (fun x -> x >= wx))
            let t = (wx - sm.XOfSample[k - 1]) / max 1e-3f (sm.XOfSample[k] - sm.XOfSample[k - 1])
            Some(int (Math.Round(sm.Years[k - 1] + float t * (sm.Years[k] - sm.Years[k - 1]))))
    | _, Some axis -> Some(int (Math.Round(TimeAxis.yearAt axis (float wx))))
    | _ ->
        let items = scene.Bundle.Items
        let positions = Scene.positionsFor scene model.LayoutName model.Stage
        let pts = [| for i in 0 .. min items.Count positions.Length - 1 do if items[i].Date.HasValue then float items[i].Date.Value.Year, float (positions[i][0]) |]
        if pts.Length < 3 then None
        else
            let n = float pts.Length
            let sy = pts |> Array.sumBy fst
            let sxx = pts |> Array.sumBy snd
            let sxy = pts |> Array.sumBy (fun (y, x) -> x * y)
            let sx2 = pts |> Array.sumBy (fun (_, x) -> x * x)
            let b = (n * sxy - sxx * sy) / max 1e-6 (n * sx2 - sxx * sxx)   // year per world x
            let a = (sy - b * sxx) / n
            Some(int (Math.Round(a + b * float wx)))

/// The least distance between the centres of two year labels on a time axis: a four-digit year in
/// the 15 px type and a gap. Within one piece the label rhythm keeps them further apart (64 px for a
/// label every 10 years, 65 for one every 50), but where two pieces meet it can bring a label this
/// close to the last one of the other piece: on a bend at 1510 the years before it are labelled every
/// 50 and those after it every 10, and 1500 and 1510 stand ten narrow years apart.
let private minLabelSpacing = 48f

/// A decade the time axis marks, as the cloud draws it
type DecadeMark =
    { Decade: int
      /// where it stands on screen, in logical px
      ScreenX: float32
      /// how wide a decade is on screen there: the stream wall sizes its years to it
      PxPerDecade: float32
      /// whether it carries a year label and a grid line besides its tick
      Labelled: bool }

/// The decade markers of a time-pinned layout ("timeline") that lie on screen, more than 30 px in from
/// either edge. A decade stands on the wall's own axis: the stream model's warped axis, else the axis
/// in pieces (axisPieces), else a straight fit through the dated items (their true-year x where the
/// bundle gives it). It carries a year every 10 years where a decade is 64 px wide on screen, every
/// 50 from 13 px, else every 100, by the scale of its own piece. On the stream wall that is all;
/// elsewhere a year that would stand closer than minLabelSpacing to the one before it is left out, so
/// the years on either side of a bend never run into each other. That is decided along the whole
/// axis, so no year comes or goes as the wall pans. None = no time axis: no timeline, a work in focus,
/// or fewer than three dated items.
let decadeMarks (model: Model) (scene: Scene) (positions: float32[][]) (width: int) : DecadeMark list option =
    let items = scene.Bundle.Items
    let focus = match model.Stage with Cloud focusItem -> focusItem | _ -> None
    if not (model.LayoutName.Contains "timeline" && items.Count > 0 && focus.IsNone) then None
    else
        // x = a + b·year, fitted over the dated items (their true-year x when the bundle gives
        // it, else their position) — steadier than per-decade medians, and it extends past the
        // first and last item so the axis never ends mid-screen
        let pts =
            Seq.init items.Count id
            |> Seq.filter (fun i -> items[i].Date.HasValue)
            |> Seq.map (fun i ->
                let fallback = positions[i][0]
                float items[i].Date.Value.Year, float (defaultArg (trueYearXOf items[i]) fallback))
            |> Array.ofSeq
        if pts.Length < 3 then None
        else
            let a, b = TimeAxis.fit pts
            let minYear = pts |> Array.map fst |> Array.min
            let maxYear = pts |> Array.map fst |> Array.max
            // an axis in pieces (Woord & beeld) has a scale of its own in every piece: a decade stands
            // where its piece puts it, and the labels thin out where the years lie close together
            let pieces = axisPieces scene model.LayoutName
            let pxPerDecadeAt (decade: int) =
                let unitsPerYear = match pieces with Some axis -> TimeAxis.unitsPerYear axis (float decade) | None -> b
                abs (float32 unitsPerYear * 10f * model.Camera.Zoom)
            let hasLanes = items[0].Fields.ContainsKey "laag"
            // a lane wall may begin before its first item and go on after its last (Woord & beeld: period
            // bands from 950 to 1975 around items from 975 to 1945): the decades cover the bands too
            let bandYears =
                [| if hasLanes then
                     for item in items do
                         if item.Kind = "period" then
                             for key in [ "van"; "tot" ] do
                                 match Double.TryParse(fieldOr item key "", Globalization.NumberStyles.Float, Globalization.CultureInfo.InvariantCulture) with
                                 | true, year -> yield year
                                 | _ -> () |]
            let firstDecade, lastDecade = TimeAxis.decades minYear maxYear bandYears
            // the stream wall's axis is warped (busy years take more room): read the decade's x
            // off the stream model's axis instead of the straight fit
            let axisX (decade: int) =
                match Scene.streamModelFor scene model.LayoutName with
                | Some sm when sm.Years.Length > 1 ->
                    let y = float decade
                    if y <= sm.Years[0] then sm.XOfSample[0] + float32 (y - sm.Years[0]) * (sm.XOfSample[1] - sm.XOfSample[0]) / float32 (sm.Years[1] - sm.Years[0])
                    elif y >= sm.Years[sm.Years.Length - 1] then
                        let n = sm.Years.Length
                        sm.XOfSample[n - 1] + float32 (y - sm.Years[n - 1]) * (sm.XOfSample[n - 1] - sm.XOfSample[n - 2]) / float32 (sm.Years[n - 1] - sm.Years[n - 2])
                    else
                        let k = sm.Years |> Array.findIndex (fun sy -> sy >= y)
                        sm.XOfSample[max 0 (k - 1)]
                | _ ->
                    match pieces with
                    | Some axis -> float32 (TimeAxis.xOf axis (float decade))
                    | None -> float32 (a + b * float decade)
            // the stream wall's big years are sized to their decade and keep their distance by themselves
            let spaced = hasLanes || streams < 0.5
            let marks = ResizeArray<DecadeMark>()
            let mutable lastLabelX = None
            for decade in firstDecade .. 10 .. lastDecade do
                let screenX, _ = Camera.worldToScreen model.Camera (axisX decade, 0f)
                let pxPerDecade = pxPerDecadeAt decade
                let labelStep = if pxPerDecade >= 64f then 10 elif pxPerDecade >= 13f then 50 else 100
                let roomy =
                    match lastLabelX with
                    | Some x when spaced -> abs (screenX - x) >= minLabelSpacing
                    | _ -> true
                let labelled = decade % labelStep = 0 && roomy
                if labelled then lastLabelX <- Some screenX
                if screenX > 30f && screenX < float32 width - 30f then
                    marks.Add { Decade = decade; ScreenX = screenX; PxPerDecade = pxPerDecade; Labelled = labelled }
            Some(List.ofSeq marks)

/// The light column: the visitor's shadow on the wall - a warm, person-wide column where they
/// stand, taller and brighter as they come closer, leaning into their walk, with a head at eye
/// height and the year above it. The camera-free stand-in for the mirror image.
let private drawColumnBody (canvas: SKCanvas) (width: int) (height: int) (x: float32) (proximity: float32) (a: float32) (scale: float32) (speed: float32) =
    if x >= 0f && a > 0.01f then
        let w, h = float32 width, float32 height
        let colW = float32 columnWidth * (0.55f + 0.7f * proximity) * scale
        let top = h * (0.12f + 0.10f * (1f - proximity)) + h * 0.15f * (1f - scale)
        let alpha (share: float32) = byte (min 255f (255f * float32 columnAlpha * a * share))
        canvas.Save() |> ignore
        // leans into the walk: skew about the foot of the column
        let lean = max -0.28f (min 0.28f (-speed * 0.6f))
        canvas.Translate(x, h)
        canvas.Skew(lean, 0f)
        canvas.Translate(-x, -h)
        // the body: bright at the foot, gone at `top`; the sides softened by a blur
        use body = new SKPaint(IsAntialias = true, BlendMode = SKBlendMode.Plus, MaskFilter = SKMaskFilter.CreateBlur(SKBlurStyle.Normal, colW * 0.45f))
        body.Shader <- SKShader.CreateLinearGradient(SKPoint(x, h), SKPoint(x, top),
                                                     [| focusWarmColor.WithAlpha(alpha 1.3f); focusWarmColor.WithAlpha(alpha 0.7f); focusWarmColor.WithAlpha 0uy |],
                                                     [| 0f; 0.55f; 1f |], SKShaderTileMode.Clamp)
        canvas.DrawRect(SKRect(x - colW * 0.5f, top, x + colW * 0.5f, h), body)
        canvas.Restore()

let private drawPresenceColumn (canvas: SKCanvas) (width: int) (height: int) =
    // the others first (behind), thinner and dimmer; then the one who steers
    for (x, proximity, near) in Presence.others do
        drawColumnBody canvas width height x proximity (near * 0.6f) 0.6f 0f
    drawColumnBody canvas width height Presence.x Presence.proximity (Presence.near * (0.35f + 0.65f * Presence.level)) 1f Presence.speed

/// The head of the column and the year above it, over the items: the second self-image
let private drawPresenceHead (canvas: SKCanvas) (width: int) (height: int) =
    let a = Presence.near * (0.35f + 0.65f * Presence.level)
    if Presence.x >= 0f && a > 0.01f then
        let w, h = float32 width, float32 height
        let x = Presence.x
        let colW = float32 columnWidth * (0.55f + 0.7f * Presence.proximity)
        let alpha (share: float32) = byte (min 255f (255f * float32 columnAlpha * a * share))
        let headY = h * 0.30f
        // the others' heads, smaller and dimmer
        for (ox, oprox, onear) in Presence.others do
            let ow = float32 columnWidth * (0.55f + 0.7f * oprox) * 0.6f
            use ohead = new SKPaint(IsAntialias = true, BlendMode = SKBlendMode.Plus)
            ohead.Shader <- SKShader.CreateRadialGradient(SKPoint(ox, headY), ow * 0.9f,
                                                          [| focusWarmColor.WithAlpha(byte (255f * float32 columnAlpha * onear * 0.5f)); focusWarmColor.WithAlpha 0uy |], [| 0f; 1f |], SKShaderTileMode.Clamp)
            canvas.DrawCircle(ox, headY, ow * 0.9f, ohead)
        // light that adds up over the covers, so the column reads as light and not as a haze
        use head = new SKPaint(IsAntialias = true, BlendMode = SKBlendMode.Plus)
        head.Shader <- SKShader.CreateRadialGradient(SKPoint(x, headY), colW * 0.9f,
                                                     [| focusWarmColor.WithAlpha(alpha 1.3f); focusWarmColor.WithAlpha(alpha 0.5f); focusWarmColor.WithAlpha 0uy |], [| 0f; 0.4f; 1f |], SKShaderTileMode.Clamp)
        canvas.DrawCircle(x, headY, colW * 0.9f, head)
        // the year above the head: the second self-image - where in time you stand
        match Presence.year with
        | Some year ->
            let size = max 18f (h * 0.055f)
            let tx = max (h * 0.06f) (min (w - h * 0.06f) x)
            let ty = headY - colW - 6f
            // a soft dark shadow under the year, so it reads over covers and light alike
            use shadow = new SKPaint(Color = SKColor(0uy, 0uy, 0uy, byte (min 255f (230f * a * 1.8f))), TextSize = size, IsAntialias = true,
                                     FakeBoldText = true, TextAlign = SKTextAlign.Center, Typeface = (typefaceOf serifFamily SKFontStyle.Bold),
                                     MaskFilter = SKMaskFilter.CreateBlur(SKBlurStyle.Normal, size * 0.08f))
            let inDigits = drawDigits canvas (string year) tx ty size SKTextAlign.Center (byte (min 255f (255f * a * 1.8f)))
            if not inDigits then drawText canvas (string year, tx + size * 0.04f, ty + size * 0.06f, shadow)
            use yearPaint = new SKPaint(Color = paperColor.WithAlpha(byte (min 255f (255f * a * 1.8f))), TextSize = size, IsAntialias = true,
                                        FakeBoldText = true, TextAlign = SKTextAlign.Center, Typeface = (typefaceOf serifFamily SKFontStyle.Bold))
            if not inDigits then drawText canvas (string year, tx, ty, yearPaint)
        | None -> ()

/// The trail: where the visitor walked, fading along the bottom edge, and the year they passed
/// last once they have gone - the second chance for whoever looks back (the landing effect)
let private drawPresenceTrail (canvas: SKCanvas) (width: int) (height: int) =
    let now = Spotlight.clock ()
    let life = max 0.1 trailSeconds
    let h = float32 height
    use mark = new SKPaint(IsAntialias = true)
    let mutable last = None
    for struct (tx, year, t) in Presence.trail do
        let age = now - t
        if age >= 0.0 && age < life then
            let share = float32 (1.0 - age / life)
            mark.Color <- focusWarmColor.WithAlpha(byte (90f * share))
            canvas.DrawRoundRect(SKRect(tx - 6f, h - 74f + 20f * (1f - share), tx + 6f, h - 30f), 4f, 4f, mark)
            last <- Some(tx, year, share)
    if Presence.x < 0f && now - Presence.leftAt < life then
        match last with
        | Some(tx, year, share) when year > 0 ->
            use yearPaint = new SKPaint(Color = paperColor.WithAlpha(byte (200f * share)), TextSize = max 14f (h * 0.03f), IsAntialias = true,
                                        TextAlign = SKTextAlign.Center, Typeface = (typefaceOf serifFamily SKFontStyle.Normal))
            drawText canvas (string year, tx, h - 84f, yearPaint)
        | _ -> ()

/// The invitation at the glass: three words at the visitor's column, where the hand has to go,
/// once they are within reach and have not made a gesture yet. Text, not an icon; no attract loop.
let private drawInvitation (canvas: SKCanvas) (width: int) (height: int) =
    if Presence.x >= 0f && Presence.glass > 0.3f && not Presence.gestured && Presence.inviteSince > 0.0 then
        // the first seconds only: after that the swipe hint (the fingertip with its words) takes over
        let t = Spotlight.clock () - Presence.inviteSince
        let a = float32 (min 1.0 (t / 0.6)) * float32 (max 0.0 (min 1.0 (4.0 - t))) * Presence.glass
        let words = "raak de ruit aan"
        let w, h = float32 width, float32 height
        use text = new SKPaint(Color = focusWarmColor.WithAlpha(byte (235f * a)), TextSize = max 16f (h * 0.034f), IsAntialias = true,
                               TextAlign = SKTextAlign.Center,
                               Typeface = (if displaySans >= 0.5 then typefaceOf sansFamily SKFontStyle.Bold else typefaceOf serifFamily SKFontStyle.Italic))
        let half = text.MeasureText words / 2f + 20f
        let x = max half (min (w - half) Presence.x)
        drawText canvas (words, x, h - 110f, text)

// ── Logo-taal (Fonos): het woordmerk uit zijn geometrie ────────────────────────────────────────
// Lava's wordmark is five square cells, F O N O S. Every piece is a rectangle lit from one edge:
// the colour sits on that edge and fades inward over `reach` (Light/Standard/Heavy in the brand
// manual = how far it reaches). The O's are discs lit from the rim. Drawn as gradients, never as
// blur, so it costs nothing at any size and takes any colour (handover §5: no realtime blur).

/// a rectangle lit from `edge`, `levels` times: each further level is the same light, inset
/// one reach further in and a little fainter (the brand manual's level 2 and 3)
let private drawLitRect (canvas: SKCanvas) (rect: SKRect) (edge: LitEdge) (reach: float32) (colour: SKColor) (alpha: float32) (levels: int) =
    let p0, p1 =
        match edge with
        | Left -> SKPoint(rect.Left, rect.MidY), SKPoint(rect.Right, rect.MidY)
        | Right -> SKPoint(rect.Right, rect.MidY), SKPoint(rect.Left, rect.MidY)
        | Top -> SKPoint(rect.MidX, rect.Top), SKPoint(rect.MidX, rect.Bottom)
        | Bottom -> SKPoint(rect.MidX, rect.Bottom), SKPoint(rect.MidX, rect.Top)
    let span = match edge with Left | Right -> rect.Width | _ -> rect.Height
    let none = colour.WithAlpha 0uy
    for level in 0 .. levels - 1 do
        let inset = float32 level * reach * 1.6f
        if inset < span then
            let a = alpha * (1f - 0.3f * float32 level)
            let lit = colour.WithAlpha(byte (min 255f (255f * a)))
            let s0, s1 = inset / span, min 1f ((inset + reach) / span)
            use paint = new SKPaint(IsAntialias = true)
            paint.Shader <- SKShader.CreateLinearGradient(p0, p1, [| none; lit; none; none |], [| 0f; s0; s1; 1f |], SKShaderTileMode.Clamp)
            canvas.DrawRect(rect, paint)

/// a disc lit from its rim, `levels` rings inward
let private drawLitDisc (canvas: SKCanvas) (cx: float32) (cy: float32) (r: float32) (reach: float32) (colour: SKColor) (alpha: float32) (levels: int) =
    let none = colour.WithAlpha 0uy
    for level in 0 .. levels - 1 do
        let inset = float32 level * reach * 1.6f
        if inset < r then
            let a = alpha * (1f - 0.3f * float32 level)
            let lit = colour.WithAlpha(byte (min 255f (255f * a)))
            let s1, s0 = 1f - inset / r, max 0f (1f - (inset + reach) / r)
            use paint = new SKPaint(IsAntialias = true)
            paint.Shader <- SKShader.CreateRadialGradient(SKPoint(cx, cy), r, [| none; none; lit; none |], [| 0f; s0; s1; 1f |], SKShaderTileMode.Clamp)
            canvas.DrawCircle(cx, cy, r, paint)

/// the wordmark with its top-left corner at (x, y), cell height h (width 5h); `weight` 0..1 is
/// the brand manual's Light..Heavy (the reach of the light as a share of h)
let drawFonosLogo (canvas: SKCanvas) (x: float32) (y: float32) (h: float32) (colour: SKColor) (weight: float32) (levels: int) (alpha: float32) =
    let reach = h * (0.06f + 0.41f * max 0f (min 1f weight))
    let cell (c: float32) = x + c * h
    let rect (c0: float32) (r0: float32) (c1: float32) (r1: float32) = SKRect(cell c0, y + r0 * h, cell c1, y + r1 * h)
    let lit r e = drawLitRect canvas r e reach colour alpha levels
    // F: the top bar lit from the top, the stem from the left, the middle bar from its own top edge
    lit (rect 0f 0f 1f 0.5f) Top
    lit (rect 0f 0f 0.5f 0.5f) Left
    lit (rect 0f 0.5f 1f 1f) Top
    lit (rect 0f 0.5f 0.5f 1f) Left
    // O
    drawLitDisc canvas (cell 1.5f) (y + 0.5f * h) (0.5f * h) reach colour alpha levels
    // N: an arch, the columns lit from the outside, the bar from the top
    lit (rect 2f 0f 2.5f 1f) Left
    lit (rect 2f 0f 3f 0.5f) Top
    lit (rect 2.5f 0f 3f 1f) Right
    // O
    drawLitDisc canvas (cell 3.5f) (y + 0.5f * h) (0.5f * h) reach colour alpha levels
    // S: two steps, the top one lit from the top and the left, the bottom one from the bottom and the right
    lit (rect 4f 0f 5f 0.5f) Top
    lit (rect 4f 0f 4.5f 0.5f) Left
    lit (rect 4f 0.5f 5f 1f) Bottom
    lit (rect 4.5f 0.5f 5f 1f) Right

/// Attract: the logo shapes large behind the wall, cut by the screen edges (the "logovormen"
/// lay-outs of the brand manual), breathing slowly: a disc lit from the rim on the right in the
/// first family colour, a bar lit from its top edge on the left in the second
let private drawAttractShapes (canvas: SKCanvas) (width: int) (height: int) =
    let level = Attract.level ()
    if attractRings >= 1.0 && level > 0.01f then
        let w, h = float32 width, float32 height
        let t = Spotlight.clock ()
        let levels = int attractRings
        let alpha = float32 attractRingAlpha * level
        let tint k = overlayTints[k % max 1 overlayTints.Length]
        let breath = 1f + 0.03f * float32 (sin (t / 6.0))
        let r = h * 0.62f * breath
        let reach = r * 0.22f
        drawLitDisc canvas (w * 0.8f) (h * 0.52f + h * 0.02f * float32 (sin (t / 9.0))) r reach (tint 0) alpha levels
        let top = h * (0.58f + 0.015f * float32 (sin (t / 7.0)))
        drawLitRect canvas (SKRect(0f, top, w * 0.36f, h)) Top (h * 0.16f) (tint 1) alpha levels

/// The wordmark badge in the bottom-right corner, one cell of margin all round (brand manual:
/// the logo always sits in a corner, the safety margin is one shape); brighter in attract mode
let private drawLogoBadge (canvas: SKCanvas) (width: int) (height: int) =
    if logoCorner > 0.01 then
        let h = float32 height * float32 logoHeight
        let alpha = float32 logoCorner * (0.75f + 0.25f * Attract.level ())
        drawFonosLogo canvas (float32 width - 6f * h) (float32 height - 2f * h) h logoColor (float32 logoWeight) (int logoLevels) alpha

let private renderCloud (model: Model) (scene: Scene) (canvas: SKCanvas) (width: int) (height: int) =
    canvas.Clear backgroundColor
    drawAttractShapes canvas width height
    // detail with the distance: someone near sees more of the news (the thinning eases)
    Density.detailBoost <- (if joystickMode >= 0.5 && Presence.x >= 0f then detailNear * float (Presence.near * Presence.level) else 0.0)
    let items = scene.Bundle.Items
    let positions = Scene.positionsFor scene model.LayoutName model.Stage
    let baseSize = Scene.baseItemSizeFor scene model.LayoutName
    let depthScale =
        match model.Stage with
        | Cloud(Some _) when not (Scene.timePinned model.LayoutName) -> Array.empty // network layout is 2D
        | _ -> Scene.depthScaleFor scene model.LayoutName

    // Fresh install: the sync process is still harvesting its first works
    if items.Count = 0 then
        use waitPaint = new SKPaint(Color = dimTextColor, TextSize = 22f, IsAntialias = true,
                                    TextAlign = SKTextAlign.Center)
        drawText canvas ("De collectie wordt opgehaald — de eerste werken verschijnen vanzelf…",
                        float32 width / 2f, float32 height / 2f, waitPaint)
    let tv = Diagnostics.Stopwatch.StartNew()
    let visible = Scene.visibleFor scene model.LayoutName model.Stage model.SearchResults (float (model.Camera.Zoom / max 1e-4f model.HomeCamera.Zoom))
    let tVisible = tv.Elapsed.TotalMilliseconds
    let lifted = Lift.current ()
    // the lifted item shows whatever the thinning says (it was chosen, and the wall may zoom
    // under it); a lifted card is drawn as its panel only - its small-card text at the big
    // size would bleed out around the panel
    // what de dwaal draws in its swarm is drawn there only, not also where it hangs
    // a schakel (a person, a group between the works) hangs in de dwaal only, never on the wall
    let shown i =
        not (Dwaal.isPlaced i) && items[i].Kind <> "schakel"
        && (lifted = Some i || (match visible with Some set -> set.Contains i | None -> true))
    let liftedCard i = lifted = Some i && isCard items[i].Kind
    let focus = match model.Stage with Cloud focusItem -> focusItem | _ -> None
    // A bundle with lanes (Tijdbeeld: field "laag") hangs everything around a time axis at y = 0
    let hasLanes = items.Count > 0 && items[0].Fields.ContainsKey "laag"
    // De dwaal: on a time-pinned wall of the swarm journey, what is related to the selected work gathers round it:
    // the work in the side panel (in the wall left of the panel), or the work a visitor lifted (the kiosk, all the wall)
    let dwaalFocus = match focus with Some i -> Some i | None -> Lift.chosen ()
    // a lifted work sends its echo rings out first (Titus 27-11-2026: "wel tonen, daarna de zwerm laten verschijnen"):
    // the satellites pop out once the first ring is half way
    let dwaalDelay =
        match dwaalFocus with
        | Some i when lifted = Some i && echo >= 0.5 -> min 1.0 (echoLife * 0.5)
        | _ -> 0.12
    Dwaal.update scene (if Dwaal.enabled && model.Swarm && not hasLanes && Scene.timePinned model.LayoutName then dwaalFocus else None) dwaalDelay
    // the press on the centre's theme (Gothic: first scorned in the big papers, later praised, Titus 27-11-2026) gets a
    // band along the bottom of the free wall; the swarm keeps above it
    let dwaalPress = if Dwaal.active () then Dwaal.pressFor scene else [||]
    let dwaalFree =
        let f =
            if focus.IsSome then SKRect(24f, 70f, float32 width - 520f - 24f, float32 height - 36f)
            else SKRect(24f, 24f, float32 width - 24f, float32 height - 36f)
        if dwaalPress.Length > 0 then SKRect(f.Left, f.Top, f.Right, f.Bottom - 162f) else f
    // at most 1560 wide: on a kiosk the Fonos mark keeps its corner
    let dwaalBand = SKRect(dwaalFree.Left, dwaalFree.Bottom + 12f, min dwaalFree.Right (dwaalFree.Left + 1560f), dwaalFree.Bottom + 162f)
    if Dwaal.active () then
        let c = Dwaal.centreItem ()
        Dwaal.layout (itemRectAt model.Camera model.HomeCamera.Zoom baseSize scene positions depthScale c) dwaalFree
                     (float32 height * 0.13f) (fun i -> scene.Aspects[i]) (fun i -> isCard items[i].Kind)
    let axisY = snd (Camera.worldToScreen model.Camera (0f, 0f))
    let trueYearX (i: int) = trueYearXOf items[i]
    // A lane wall with thread chips has a band along the top: the chips, and the name of the period
    // over the view (drawn with the chips, below)
    let chipBand = hasLanes && focus.IsNone && not model.ShowHelp && not (threadsOf scene).IsEmpty
    // The label under a hung object, by kind: the height from which it shows, the title, the line
    // under it and that line's colour. The heights follow the opening camera: a lane wall that
    // stepped back for the chip band still labels the works its hanging was designed to label
    let labelScale =
        match scene.OpeningZoom with
        | Some designed when hasLanes && designed > 0f -> min 1f (model.HomeCamera.Zoom / designed)
        | _ -> 1f
    let labelOf (item: CollectionKit.Core.CollectionItem) =
        let year = if item.Date.HasValue then string item.Date.Value.Year else ""
        match item.Kind with
        | "article" ->
            let sub = fieldOr item "publicatiejaar" year + "  kijkt naar ± " + fieldOr item "kijkt_naar" "" + (if item.Url <> "" then "  ↗" else "")
            Some(struct (60f * labelScale, "", sub, nuColor))
        | "music" -> Some(struct (50f * labelScale, "", year + "  de lp, de single", nuColor))
        // on a lane wall a smaller work is labelled too (80): it hangs between labelled works, and the label
        // plan below gives every label only the room it has. Elsewhere a work is labelled from 110 up.
        | "artwork" -> Some(struct ((if hasLanes then 80f else 110f) * labelScale, item.Title, item.Creator + (if year <> "" then " · " + year else ""), paperDimColor))
        | "book" -> Some(struct (44f * labelScale, item.Title, year, toenColor))
        | "print" -> Some(struct (48f * labelScale, item.Title, year + "  " + fieldOr item "soort" "", toenColor))
        | _ -> None
    // Lane walls: what each label may take — its width, the lines of its title and the height down
    // to the frame below (filled just before the base pass, when it is known what is drawn);
    // elsewhere a label is free
    let labelPlan = Collections.Generic.Dictionary<int, struct (float32 * int * float32)>()
    let drawLabelOf (i: int) (rect: SKRect) (alpha: byte) =
        match labelOf items[i] with
        | Some(struct (minHeight, title, sub, subColor)) ->
            let struct (room, titleLines, below) = match labelPlan.TryGetValue i with | true, plan -> plan | _ -> struct (Single.PositiveInfinity, 2, Single.PositiveInfinity)
            drawLabel canvas rect minHeight room titleLines below title sub subColor alpha
        | None -> ()

    // Paints are reused across all items (mutating properties per item) instead of allocated
    // per item — with hundreds of covers per frame the per-item `new SKPaint()` churn was
    // measurable GC pressure on the render thread
    use bitmapPaint = new SKPaint(FilterQuality = SKFilterQuality.Medium)
    use placeholderPaint = new SKPaint(IsAntialias = true)
    use highlightPaint = new SKPaint(Color = accentColor, IsAntialias = true, Style = SKPaintStyle.Stroke)

    // ── Items: far-to-near on 3D layouts (bundle order otherwise), then a CROSS-FADING
    //    spotlight pass — every item cycles on its own long, phase-staggered rhythm and fades
    //    smoothly to the foreground and back, so somewhere on the wall the picture is always
    //    subtly changing and nothing stays buried (hosts repaint continuously in cloud view) ──
    let drawOrder = Scene.drawOrderFor scene model.LayoutName
    Spotlight.advance ()
    Lift.tick ()
    for style in [ SKFontStyle.Normal; SKFontStyle.Bold; SKFontStyle.Italic ] do typefaceOf serifFamily style |> ignore
    let spotlightWeight = Spotlight.weight
    let mutable shownCount = 0
    /// Draws when the rect intersects the viewport; returns whether it did (for the count).
    let drawItem (i: int) (alpha: byte) =
        // the tour (Tour.fs): only its stream shows, and what comes back as a visitor comes closer
        let alpha = if Tour.active then byte (float32 alpha * Tour.alpha i) else alpha
        let rect = itemRect model.Camera model.HomeCamera.Zoom baseSize scene positions depthScale i
        if alpha > 0uy && rect.Right > 0f && rect.Bottom > 0f && rect.Left < float32 width && rect.Top < float32 height then
            let item = items[i]
            // depth in the wave: while the lens is up the wall outside it dims a little, and what
            // is inside brightens (below, after the item is drawn)
            let lensT = min 1f (max 0f ((Lens.factor rect.MidX - 1f) / max 0.01f (float32 lensGrow - 1f)))
            let depth = Presence.strength ()
            // (what the visitor saw during the tour does not dim: Tour.kept)
            let seen = min 1f (Tour.keptOf i * 2f)
            let alpha = if depth > 0.001f then byte (float32 alpha * (1f - float32 depthDim * depth * (1f - lensT) * (1f - seen))) else alpha
            let year = if item.Date.HasValue then string item.Date.Value.Year else ""
            match item.Kind with
            | "news" | "movement" -> drawCard canvas rect item alpha false
            | "period" -> drawPeriodBand canvas rect axisY item alpha (not chipBand)
            | "event" -> drawEventLabel canvas rect item alpha
            | "article" ->
                drawArticleCard canvas rect item alpha
                drawLabelOf i rect alpha
            | "music" ->
                drawSleeve canvas rect item alpha
                drawLabelOf i rect alpha
            | _ ->
                // Sharper renditions stream in as the item grows on screen (media, then hi-res)
                match Scene.sharpImageFor scene i rect.Height with
                | Some bitmap ->
                    if item.Kind = "artwork" then
                        // A frame around the canvas, a shadow under it: the wall of a museum
                        use shadow = new SKPaint(Color = SKColor(0uy, 0uy, 0uy, byte (float alpha * 0.55)), IsAntialias = true,
                                                 MaskFilter = SKMaskFilter.CreateBlur(SKBlurStyle.Normal, max 2f (rect.Height * 0.05f)))
                        canvas.DrawRect(SKRect(rect.Left, rect.Top + rect.Height * 0.06f, rect.Right, rect.Bottom + rect.Height * 0.06f), shadow)
                        let border = max 1.5f (rect.Height * 0.03f)
                        use frame = new SKPaint(Color = frameColor.WithAlpha alpha, IsAntialias = true)
                        canvas.DrawRect(SKRect(rect.Left - border, rect.Top - border, rect.Right + border, rect.Bottom + border), frame)
                    bitmapPaint.Color <- SKColors.White.WithAlpha alpha
                    canvas.DrawBitmap(bitmap, rect, bitmapPaint)
                    if item.Kind = "book" || item.Kind = "print" then
                        use border = new SKPaint(Color = coverBorderColor.WithAlpha alpha, Style = SKPaintStyle.Stroke, StrokeWidth = 1.5f)
                        canvas.DrawRect(rect, border)
                | None ->
                    if item.Kind = "book" then drawBookBand canvas rect item alpha
                    else
                        placeholderPaint.Color <- placeholderColor.WithAlpha(alpha / 2uy)
                        canvas.DrawRect(rect, placeholderPaint)
                drawLabelOf i rect alpha

            if lensT > 0.02f && depthLift > 0.0 then
                use lift = new SKPaint(Color = SKColors.White.WithAlpha(byte (255f * float32 depthLift * lensT)), BlendMode = SKBlendMode.Plus)
                canvas.DrawRect(rect, lift)
            // The focus work needs no border or link lines: the layout itself is the
            // relation — it sits in the middle and similarity decreases ring by ring
            if model.Hovered = Some i && alpha = 255uy then
                highlightPaint.StrokeWidth <- 1.5f
                canvas.DrawRect(rect, highlightPaint)
            true
        else false
    // ── The streams (concept 3c): a soft glow band per run, and a blurred thread through the
    //    covers of the run as they stand now - the band says where the stream flows, the thread
    //    ties the albums to it, so the items keep their freedom to spread ────────────────────
    let streamsWatch = Diagnostics.Stopwatch.StartNew()
    match Scene.streamModelFor scene model.LayoutName with
    | Some sm when sm.Runs.Length > 0 ->
        let tintOf (line: string) =
            let idx = Array.IndexOf(sm.Lines, line)
            streamTints[(max 0 idx) % streamTints.Length]
        /// the tint lifted to full brightness with its hue kept: the strongest channel becomes 255
        let liftOf (line: string) =
            let tint = tintOf line
            let top = max 1 (max (int tint.Red) (max (int tint.Green) (int tint.Blue)))
            let lift (c: byte) = byte (min 255 (int c * 255 / top))
            SKColor(lift tint.Red, lift tint.Green, lift tint.Blue)
        let toScreen (wx: float32) (wy: float32) = Camera.worldToScreen model.Camera (wx, wy)
        let z = model.Camera.Zoom
        let mutable bandLift: int -> float32 = fun _ -> 1f
        let bandLiftFor r = bandLift r
        // the bands, on whatever canvas (the small layer below)
        let drawBands (c: SKCanvas) =
            for r in 0 .. sm.Runs.Length - 1 do
                let run = sm.Runs[r]
                let ks = [| for k in run.K0 .. run.K1 do if not (Single.IsNaN(fst (sm.Edges[r][k]))) then k |]
                if ks.Length > 1 then
                    let x0, _ = toScreen (sm.XOfSample[ks[0]]) 0f
                    let x1, _ = toScreen (sm.XOfSample[ks[ks.Length - 1]]) 0f
                    if x1 > -200f && x0 < float32 width + 200f then
                        use path = new SKPath()
                        let sx, sy = toScreen (sm.XOfSample[ks[0]]) (fst (sm.Edges[r][ks[0]]))
                        path.MoveTo(sx, sy)
                        for k in ks do
                            let px, py = toScreen (sm.XOfSample[k]) (fst (sm.Edges[r][k]))
                            path.LineTo(px, py)
                        for k in Array.rev ks do
                            let px, py = toScreen (sm.XOfSample[k]) (snd (sm.Edges[r][k]))
                            path.LineTo(px, py)
                        path.Close()
                        let thick = ks |> Array.map (fun k -> (snd (sm.Edges[r][k]) - fst (sm.Edges[r][k])) * z) |> Array.max
                        use glow = new SKPaint(Color = (liftOf run.Line).WithAlpha(byte (min 255.0 (255.0 * streamGlow * float (bandLiftFor r)))), IsAntialias = true, BlendMode = SKBlendMode.Plus,
                                               MaskFilter = SKMaskFilter.CreateBlur(SKBlurStyle.Normal, max 6f (thick * 0.22f)))
                        c.DrawPath(path, glow)
        let tw = Diagnostics.Stopwatch.StartNew()
        // the threads: through the items of each run, in order of x, as they stand now
        let members = Array.init sm.Runs.Length (fun _ -> ResizeArray<int>())
        for i in 0 .. min sm.RunOf.Length positions.Length - 1 do
            if sm.RunOf[i] >= 0 && shown i && items[i].Kind = "album" then members[sm.RunOf[i]].Add i
        // the stream the visitor stands in front of: the run whose albums fill the lens most;
        // its light grows with the nearness (streamFocusLift). Choosing a stream by standing there
        let focusRun, focusLift =
            let s = Presence.strength ()
            if s <= 0.01f || Presence.x < 0f then -1, 0f
            else
                let lensW = max 1f (float32 lensWidth)
                let scores =
                    Array.init sm.Runs.Length (fun r ->
                        members[r] |> Seq.sumBy (fun i ->
                            let d = abs (fst (toScreen (positions[i][0]) (positions[i][1])) - Presence.lensX) / lensW
                            if d < 1f then 1f - d * d else 0f))
                if scores.Length = 0 || Array.max scores <= 0f then -1, 0f
                else Array.findIndex (fun v -> v = Array.max scores) scores, float32 streamFocusLift * s
        // the tour lights its own stream and dims the others (Tour.streamLight; 1 without the tour)
        let liftFor r = (if r = focusRun then 1f + focusLift else 1f) * Tour.streamLight r
        bandLift <- (fun r -> let l = liftFor r in if l < 1f then l else 1f + 0.5f * (l - 1f))
        let threadPaths =
            [| for r in 0 .. sm.Runs.Length - 1 do
                let pts = members[r] |> Seq.map (fun i -> toScreen (positions[i][0]) (positions[i][1])) |> Seq.sortBy fst |> Array.ofSeq
                if pts.Length > 1 && fst (pts[pts.Length - 1]) > -200f && fst (pts[0]) < float32 width + 200f then
                    let path = new SKPath()
                    path.MoveTo(fst (pts[0]), snd (pts[0]))
                    for j in 1 .. pts.Length - 1 do
                        // a smooth curve: control points a third of the way along each segment
                        let (ax, ay) = pts[j - 1]
                        let (bx, by) = pts[j]
                        let dx = (bx - ax) / 3f
                        path.CubicTo(ax + dx, ay, bx - dx, by, bx, by)
                    yield Some path
                else yield None |]
        // neon: a one-to-two pixel core that is almost white, and light that ADDS up around
        // it (additive blending, so crossing threads brighten instead of muddying) in a
        // saturated, lifted version of the stream's tint; streamThreadGlow sets its reach.
        // The light goes on the small layer, the core on the wall itself
        let w = float32 streamThreadWidth
        let g = float32 streamThreadGlow
        let a (share: float) = byte (min 255.0 (255.0 * streamThread * share))
        if streamGlow > 0.0 || (g > 0f && streamThread > 0.0) then
            StreamLayers.light canvas width height (fun c ->
                if streamGlow > 0.0 then drawBands c
                for r in 0 .. sm.Runs.Length - 1 do
                    match threadPaths[r] with
                    | Some path when g > 0f && streamThread > 0.0 ->
                        let neon = liftOf sm.Runs[r].Line
                        let lift = liftFor r
                        let a (share: float) = a (share * float lift)
                        use far = new SKPaint(Color = neon.WithAlpha(a 0.30), IsAntialias = true, BlendMode = SKBlendMode.Plus,
                                              Style = SKPaintStyle.Stroke, StrokeWidth = w * 14f * g * lift, StrokeCap = SKStrokeCap.Round,
                                              MaskFilter = SKMaskFilter.CreateBlur(SKBlurStyle.Normal, w * 7f * g))
                        c.DrawPath(path, far)
                        use near = new SKPaint(Color = neon.WithAlpha(a 0.7), IsAntialias = true, BlendMode = SKBlendMode.Plus,
                                               Style = SKPaintStyle.Stroke, StrokeWidth = w * 5f * g * lift, StrokeCap = SKStrokeCap.Round,
                                               MaskFilter = SKMaskFilter.CreateBlur(SKBlurStyle.Normal, w * 2f * g))
                        c.DrawPath(path, near)
                    | _ -> ())
        let tLight = tw.Elapsed.TotalMilliseconds
        tw.Restart()
        for r in 0 .. sm.Runs.Length - 1 do
            match threadPaths[r] with
            | Some path ->
                let neon = liftOf sm.Runs[r].Line
                let mix (c: byte) (share: int) = byte (int c + (255 - int c) * share / 10)
                let core = SKColor(mix neon.Red 8, mix neon.Green 8, mix neon.Blue 8)
                use filament = new SKPaint(Color = core.WithAlpha(a (min 1.0 (float (Tour.streamLight r)))), IsAntialias = true,
                                           Style = SKPaintStyle.Stroke, StrokeWidth = w, StrokeCap = SKStrokeCap.Round)
                canvas.DrawPath(path, filament)
                path.Dispose()
            | None -> ()
        debugParts <- $"light {tLight:F1} filament {tw.Elapsed.TotalMilliseconds:F1}"
        // the name of the stream at the widest point of each run
        use label = new SKPaint(Color = paperColor.WithAlpha 120uy, IsAntialias = true, FakeBoldText = true,
                                TextSize = max 9f (baseSize * Camera.sizeZoom model.HomeCamera.Zoom model.Camera * 0.28f),
                                TextAlign = SKTextAlign.Center, Typeface = (typefaceOf serifFamily SKFontStyle.Normal))
        for r in 0 .. sm.Runs.Length - 1 do
            let run = sm.Runs[r]
            let ks = [| for k in run.K0 .. run.K1 do if not (Single.IsNaN(fst (sm.Edges[r][k]))) then k |]
            if ks.Length > 0 then
                let widest = ks |> Array.maxBy (fun k -> snd (sm.Edges[r][k]) - fst (sm.Edges[r][k]))
                let t, b = sm.Edges[r][widest]
                if (b - t) * z > label.TextSize * 2.5f then
                    let px, py = toScreen (sm.XOfSample[widest]) t
                    // the tour's stream has its name large (below): its small one gives way
                    let named = if r = Tour.run then 1f - Tour.titleAlpha () else 1f
                    label.Color <- paperColor.WithAlpha(byte (min 255f (120f * Tour.streamLight r * named)))
                    if px > 0f && px < float32 width then drawText canvas (run.Line.ToUpperInvariant(), px, py + label.TextSize * 1.3f, label)
    | _ -> ()
    let streamsMs = streamsWatch.Elapsed.TotalMilliseconds

    // Threads: a hung object that slid away from its year keeps a thin gold line to it
    if hasLanes then
        use thread = new SKPaint(Color = goldColor.WithAlpha 80uy, StrokeWidth = 1f, IsAntialias = true)
        use dot = new SKPaint(Color = goldColor.WithAlpha 170uy, IsAntialias = true)
        for i in drawOrder do
            if shown i then
                match trueYearX i with
                | Some xTrue when items[i].Kind <> "period" ->
                    let rect = itemRect model.Camera model.HomeCamera.Zoom baseSize scene positions depthScale i
                    let sx, _ = Camera.worldToScreen model.Camera (xTrue, 0f)
                    if sx > -50f && sx < float32 width + 50f then
                        let below = rect.MidY > axisY
                        let fromY = if below then rect.Top else rect.Bottom + (if items[i].Kind = "event" then 0f else rect.Height * 0.35f)
                        canvas.DrawLine(rect.MidX, fromY, sx, axisY, thread)
                        canvas.DrawCircle(sx, axisY, 2.2f, dot)
                | _ -> ()

    // diagnostics for the styling loop: COLLECTIONKIT_DEBUG=1 prints what a frame draws, and
    // how long the streams took and how long since the previous frame (the frame rate)
    let debug = Environment.GetEnvironmentVariable "COLLECTIONKIT_DEBUG" = "1"
    if debug then
        let visibleCount = match visible with Some set -> set.Count | None -> items.Count
        let p0 = if positions.Length > 0 then $"({positions[0][0]:F0},{positions[0][1]:F0})" else "-"
        let r0 = if positions.Length > 0 then (itemRect model.Camera model.HomeCamera.Zoom baseSize scene positions depthScale 0).ToString() else "-"
        let sinceLast = frameClock.Elapsed.TotalMilliseconds
        frameClock.Restart()
        let liftState =
            match Lift.current (), Lift.dwelling () with
            | Some i, _ -> $"lift {i} ({(itemRect model.Camera model.HomeCamera.Zoom baseSize scene positions depthScale i).Height:F0} px)"
            | None, Some(i, p) -> $"dwell {i} {p:F2} ({(itemRect model.Camera model.HomeCamera.Zoom baseSize scene positions depthScale i).Height:F0} px)"
            | _ -> "lift -"
        // one cover that is wholly on screen, for a test to aim at
        let onscreen =
            drawOrder
            |> Array.tryFind (fun i -> shown i && items[i].Kind = "album" && (let r = itemRect model.Camera model.HomeCamera.Zoom baseSize scene positions depthScale i in r.Left > 40f && r.Top > 40f && r.Right < float32 width - 40f && r.Bottom < float32 height - 40f))
            |> Option.map (fun i -> let r = itemRect model.Camera model.HomeCamera.Zoom baseSize scene positions depthScale i in $"onscreen {i} ({r.MidX:F0},{r.MidY:F0})")
            |> Option.defaultValue "onscreen -"
        eprintfn $"frame: {sinceLast:F0} ms since last, {width}x{height}, {liftState}, {onscreen}, presence x {Presence.x:F0} near {Presence.near:F2} joy {Presence.joystick:F2} glass {Presence.glass:F2} lvl {Presence.level:F2} invite {Presence.inviteSince:F0} gest {Presence.gestured} year {Presence.year}, streams {streamsMs:F1} ms ({debugParts}) | cam zoom {model.Camera.Zoom:F4} off ({model.Camera.OffsetX:F0},{model.Camera.OffsetY:F0}) home {model.HomeCamera.Zoom:F4} | positions {positions.Length} first {p0} rect0 {r0} | visible {visibleCount} | baseSize {baseSize:F1} | streams {(Scene.streamModelFor scene model.LayoutName).IsSome}"
        // de dwaal: where its centre and satellites are, for a test to aim at
        if Dwaal.active () then
            let at i =
                let r = itemRect model.Camera model.HomeCamera.Zoom baseSize scene positions depthScale i
                sprintf "%d (%.0f,%.0f)" i r.MidX r.MidY
            let sats = Dwaal.current () |> Array.map (fun s -> sprintf "%s:%s" (s.Why.Replace(' ', '_')) (at s.Item)) |> String.concat " | "
            eprintfn "dwaal: centre %s, gathered %.2f, veil %.2f, sats %s" (at (Dwaal.centreItem ())) (Dwaal.gathered ()) (Dwaal.veil ()) sats
    if joystickMode >= 0.5 then drawPresenceColumn canvas width height
    // Base pass: everything in place… (only this pass counts — the spotlight pass redraws).
    // On a lane wall a thread/search dims the rest instead of hiding it: the wall stays whole
    let dimOthers = hasLanes && not model.SearchResults.IsEmpty
    // What each label may take on a lane wall. Its title keeps two lines only where the row below
    // leaves the height for them. A label keeps its own width unless it would run into its
    // neighbour in the row (the rows of a baked hanging share their y): two labels that would
    // touch share the gap between their frames, the one that needs less leaving the rest to the
    // other, and a label beside a taller frame stops short of it.
    if hasLanes then
        let pad = 16f
        // every hung object in view: its frame, and the width of its label when it has one
        let hung =
            [| for i in 0 .. items.Count - 1 do
                 let kind = items[i].Kind
                 if kind <> "period" && kind <> "event" && (shown i || dimOthers) then
                     let rect = itemRect model.Camera model.HomeCamera.Zoom baseSize scene positions depthScale i
                     if rect.Right > -600f && rect.Left < float32 width + 600f then
                         let natural =
                             match labelOf items[i] with
                             | Some(struct (minHeight, title, sub, _)) when rect.Height > minHeight -> labelNaturalWidth rect title sub
                             | _ -> 0f
                         yield struct (i, rect, natural, (match labelOf items[i] with Some(struct (_, _, sub, _)) -> sub <> "" | None -> false)) |]
        // the lines of each title: two where the nearest frame below the label, in any row, leaves the height
        let lines = Collections.Generic.Dictionary<int, int>()
        for struct (i, r, w, hasSub) in hung do
            if w > 0f then
                let reach = w / 2f
                let mutable below = Single.PositiveInfinity
                for struct (j, other, _, _) in hung do
                    if j <> i && other.Top >= r.Bottom - 1f && other.Left < r.MidX + reach && other.Right > r.MidX - reach then
                        below <- min below (other.Top - r.Bottom)
                lines[i] <- if labelHeight r 2 hasSub <= below then 2 else 1
        // the width each label wants with those lines: a title held to one line runs up to its cap
        let wanted (i: int) (r: SKRect) (w: float32) =
            if w <= 0f || lines[i] = 2 then w
            else
                match labelOf items[i] with
                | Some(struct (_, title, sub, _)) ->
                    let struct (titleW, subW) = labelOneLine r title sub
                    max (min titleW (labelTitleCap r)) subW
                | None -> w
        let rows =
            hung
            |> Array.map (fun struct (i, r, w, hasSub) -> struct (i, r, wanted i r w, hasSub))
            |> Array.groupBy (fun struct (i, _, _, _) -> int (round (positions[i][1])))
            |> Array.map (fun (_, row) -> row |> Array.sortBy (fun struct (_, r, _, _) -> r.MidX))
        // a label is only narrowed for what shows: three pixels closer to its neighbour cut no title
        let room = Collections.Generic.Dictionary<int, float32>()
        let narrow (i: int) (want: float32) (width: float32) =
            if width < want - 3f then room[i] <- (match room.TryGetValue i with | true, w -> min w width | _ -> width)
        for row in rows do
            for k in 0 .. row.Length - 2 do
                let struct (a, ra, wa, subA) = row[k]
                let struct (b, rb, wb, subB) = row[k + 1]
                let aRight, bLeft = ra.MidX + wa / 2f, rb.MidX - wb / 2f
                // label against label: where both would touch at the same height, each keeps what lies
                // under its own frame and they share the gap between the frames; a label that does not
                // need its half leaves the rest to the other
                if wa > 0f && wb > 0f && aRight + pad > bLeft
                   && ra.Bottom < rb.Bottom + labelHeight rb lines[b] subB && rb.Bottom < ra.Bottom + labelHeight ra lines[a] subA then
                    let ownA, ownB = min (wa / 2f) (ra.Width / 2f), min (wb / 2f) (rb.Width / 2f)
                    let gap = rb.MidX - ra.MidX - pad - ownA - ownB
                    if gap <= 0f then
                        narrow a wa (2f * ownA)
                        narrow b wb (2f * ownB)
                    else
                        let moreA, moreB = wa / 2f - ownA, wb / 2f - ownB
                        let extraA, extraB =
                            if moreA <= gap / 2f then moreA, min moreB (gap - moreA)
                            elif moreB <= gap / 2f then min moreA (gap - moreB), moreB
                            else gap / 2f, gap / 2f
                        narrow a wa (2f * (ownA + extraA))
                        narrow b wb (2f * (ownB + extraB))
                // label against frame: a label under the shorter of two works stops before the taller one
                if wa > 0f && ra.Bottom < rb.Bottom && aRight + pad > rb.Left then narrow a wa (2f * (rb.Left - pad - ra.MidX))
                if wb > 0f && rb.Bottom < ra.Bottom && bLeft - pad < ra.Right then narrow b wb (2f * (rb.MidX - ra.Right - pad))
        for row in rows do
            for struct (i, r, w, _) in row do
                if w > 0f then
                    let width = match room.TryGetValue i with | true, limit -> max r.Width limit | _ -> Single.PositiveInfinity
                    // the height down to the next frame, now over the width the label ends up with
                    let reach = (min w width) / 2f
                    let mutable below = Single.PositiveInfinity
                    for struct (j, other, _, _) in hung do
                        if j <> i && other.Top >= r.Bottom - 1f && other.Left < r.MidX + reach && other.Right > r.MidX - reach then
                            below <- min below (other.Top - r.Bottom)
                    labelPlan[i] <- struct (width, lines[i], below)
    let tp = Diagnostics.Stopwatch.StartNew()
    // what the visitor's lens has grown lies on top of the rest, the biggest last, whatever its
    // kind - an album swelling in the lens is not covered by the news cards around it
    let inLens = ResizeArray<struct (int * float32)>()
    let lensStrength = Presence.strength ()
    for i in drawOrder do
        if liftedCard i then shownCount <- shownCount + 1
        elif shown i then
            let t =
                if lensStrength <= 0.001f then 0f
                else
                    let r = itemRect model.Camera model.HomeCamera.Zoom baseSize scene positions depthScale i
                    min 1f (max 0f ((Lens.factor r.MidX - 1f) / max 0.01f (float32 lensGrow - 1f)))
            if Tour.front i then inLens.Add(struct (i, 1f + Tour.grow i))
            elif t > 0.05f then inLens.Add(struct (i, t))
            elif drawItem i 255uy then shownCount <- shownCount + 1
        elif dimOthers && not (Dwaal.isPlaced i) then drawItem i 48uy |> ignore
    for struct (i, _) in inLens |> Seq.sortBy (fun struct (_, t) -> t) do
        if drawItem i 255uy then shownCount <- shownCount + 1
    // …and the thread itself: a dashed gold line through the hits, in order of time
    if dimOthers then
        let hits =
            drawOrder
            |> Array.filter shown
            |> Array.map (fun i -> itemRect model.Camera model.HomeCamera.Zoom baseSize scene positions depthScale i)
            |> Array.sortBy (fun r -> r.MidX)
        if hits.Length > 1 then
            use path = new SKPath()
            path.MoveTo(hits[0].MidX, hits[0].MidY)
            for r in hits |> Array.skip 1 do path.LineTo(r.MidX, r.MidY)
            use dash = SKPathEffect.CreateDash([| 6f; 7f |], 0f)
            use threadPaint = new SKPaint(Color = goldColor.WithAlpha 190uy, StrokeWidth = 1.4f, IsAntialias = true,
                                          Style = SKPaintStyle.Stroke, PathEffect = dash)
            canvas.DrawPath(path, threadPaint)
    let tBase = tp.Elapsed.TotalMilliseconds
    tp.Restart()
    // …then the risers cross-fade OVER their neighbours (drawn again, alpha = rise weight)
    let mutable risers = 0
    for i in drawOrder do
        if shown i && not (liftedCard i) then
            let weight = spotlightWeight i
            if weight > 0.02f then
                risers <- risers + 1
                drawItem i (byte (weight * 255f)) |> ignore
                if overlay >= 0.5 && not (isCard items[i].Kind) then
                    let rect = itemRect model.Camera model.HomeCamera.Zoom baseSize scene positions depthScale i
                    drawOverlayEdges canvas rect items[i] (float32 overlayStrength * weight)
    // …what the visitor saw during the tour (Tour.kept): on top again, over the risers, with a
    // thin edge, so it can be found again as the wall fills in around it
    if Tour.active && Tour.kept.Count > 0 then
        use keptEdge = new SKPaint(IsAntialias = true, Style = SKPaintStyle.Stroke, StrokeWidth = 2f)
        for KeyValue(i, k) in Tour.kept |> Seq.sortBy (fun kv -> Tour.grow kv.Key) do
            if i < items.Count && shown i && k > 0.02f && not (liftedCard i) then
                drawItem i 255uy |> ignore
                if tourKeepEdge > 0.0 then
                    let rect = itemRect model.Camera model.HomeCamera.Zoom baseSize scene positions depthScale i
                    keptEdge.Color <- goldColor.WithAlpha(byte (255f * float32 tourKeepEdge * min 1f (k * 2f) * Tour.alpha i))
                    canvas.DrawRect(rect, keptEdge)
    // …the guide's rings: the important items in the visitor's lens, lit the way a dwell lights
    // them, so the wall shows what selecting means before anything is touched
    for (i, p) in Guide.rings do
        if i < items.Count && shown i && p > 0.02f && Lift.current () <> Some i then
            drawItem i 255uy |> ignore
            let rect = itemRect model.Camera model.HomeCamera.Zoom baseSize scene positions depthScale i
            use light = new SKPaint(Color = goldColor.WithAlpha(byte (150f * p)), IsAntialias = true, Style = SKPaintStyle.Stroke,
                                    StrokeWidth = 3f + 5f * p, MaskFilter = SKMaskFilter.CreateBlur(SKBlurStyle.Normal, 4f + 8f * p))
            canvas.DrawRect(rect, light)
            use edge = new SKPaint(Color = goldColor.WithAlpha(byte (220f * p)), IsAntialias = true, Style = SKPaintStyle.Stroke, StrokeWidth = 2f)
            canvas.DrawRect(rect, edge)
    // …the item under a still finger: on top, brighter as the dwell goes on, with a light
    // around it that grows with it
    match Lift.dwelling () with
    | Some(i, p) when i < items.Count ->
        drawItem i 255uy |> ignore
        let rect = itemRect model.Camera model.HomeCamera.Zoom baseSize scene positions depthScale i
        use light = new SKPaint(Color = goldColor.WithAlpha(byte (170f * p)), IsAntialias = true, Style = SKPaintStyle.Stroke,
                                StrokeWidth = 3f + 6f * p, MaskFilter = SKMaskFilter.CreateBlur(SKBlurStyle.Normal, 4f + 10f * p))
        canvas.DrawRect(rect, light)
        use edge = new SKPaint(Color = goldColor.WithAlpha(byte (230f * p)), IsAntialias = true, Style = SKPaintStyle.Stroke, StrokeWidth = 2f)
        canvas.DrawRect(rect, edge)
        use lift = new SKPaint(Color = SKColors.White.WithAlpha(byte (70f * p)), BlendMode = SKBlendMode.Plus)
        canvas.DrawRect(rect, lift)
    | _ -> ()
    // …het selectie-echo (Fonos): uitdijende gloedringen rond het getilde werk, de bewegende
    // variant van de ringen uit de huisstijlposters. Alleen de burst bij het openen (de wand is
    // daarna weer stil), getekend vóór het panel zodat de ringen eronder vandaan komen.
    let drawSelectionEcho (rect: SKRect) (liftAge: float) =
        if echo >= 0.5 && liftAge >= 0.0 then
            let size = min rect.Width rect.Height
            for k in 0 .. int (max 1.0 echoRings) - 1 do
                let a = float32 ((liftAge - float k * echoInterval) / max 0.05 echoLife)
                if a > 0f && a < 1f then
                    // uit het midden van het album naar buiten, met zachte rem: de ring komt onder
                    // de hoes vandaan en reist tot echoSpread voorbij de rand (stijlfilm 0:06-0:09)
                    let eased = 1f - (1f - a) * (1f - a)
                    let offset = -0.5f * size + eased * (0.5f + float32 echoSpread) * size
                    let ring = SKRect(rect.Left - offset, rect.Top - offset, rect.Right + offset, rect.Bottom + offset)
                    let half = 0.5f * min ring.Width ring.Height
                    if half > 2f then
                        // de band zoals in de film: een scherpe buitenrand in de echo-kleur, naar
                        // binnen uitdovend in het donker; breed bij vertrek, smal bij aankomst, en
                        // aan het eind blijft alleen de hairline over. Geen blur: vier gradiënten.
                        let fade = float32 echoStrength * (1f - a) * min 1f (a * 6f)
                        let band = max 2f (half * (0.04f + 0.3f * (1f - a) * (1f - a)))
                        let lit = echoColor.WithAlpha(byte (min 255f (240f * fade)))
                        let floor = SKColors.Black.WithAlpha(byte (min 255f (190f * fade * float32 echoFloor)))
                        drawEdgeBands canvas ring band [ Top; Bottom; Left; Right ] lit floor
                        use edge = new SKPaint(Color = echoColor.WithAlpha(byte (min 255f (255f * float32 echoStrength * (1f - a * a)))), IsAntialias = true,
                                               Style = SKPaintStyle.Stroke, StrokeWidth = max 1f (size * 0.004f))
                        canvas.DrawRect(ring, edge)
    // …and the lifted item on top of all: the cover again at its lifted size with the text
    // over it, or a card's text on its panel (under de dwaal's veil: after the swarm, below)
    let liftedRect (i: int) = Lift.panelRect (itemRect model.Camera model.HomeCamera.Zoom baseSize scene positions depthScale i) width height
    /// the lifted item; its echo rings with it, unless de dwaal drew them already (on its veil, under the swarm)
    let drawLiftedItem (i: int) (withEcho: bool) =
        let rect = liftedRect i
        if withEcho then drawSelectionEcho rect (Lift.age ())
        let mutable pictured = false
        if not (isCard items[i].Kind) then
            // the cover again, at the panel's place
            match Scene.sharpImageFor scene i rect.Height with
            | Some bitmap ->
                use paint = new SKPaint(FilterQuality = SKFilterQuality.Medium)
                canvas.DrawBitmap(bitmap, rect, paint)
                pictured <- true
            | None -> ()
        let thumbW, thumbH = liftThumbSize scene i
        drawLifted canvas rect items[i] pictured height thumbW
        // a newspaper article: the page thumbnail the KB allows, top-right in the column the text leaves free
        match scene.Thumbs[i] with
        | Some bitmap when thumbW > 0f ->
            let pad = max 8f (rect.Height / 16f)
            drawPageThumb canvas bitmap (SKRect(rect.Right - pad - thumbW, rect.Top + pad, rect.Right - pad, rect.Top + pad + thumbH)) 255uy |> ignore
        | _ -> ()
    match lifted with
    | Some i when i < items.Count && not (Dwaal.shown ()) -> drawLiftedItem i true
    | _ -> ()
    if joystickMode >= 0.5 then
        drawPresenceHead canvas width height
        drawPresenceTrail canvas width height
        drawInvitation canvas width height
    if debug then eprintfn $"passes: visible {tVisible:F1} ms, base {tBase:F1} ms ({shownCount} drawn), risers {tp.Elapsed.TotalMilliseconds:F1} ms ({risers})"

    // ── Decade markers along the x-axis of time-pinned layouts ("timeline"): faint vertical
    //    gridlines with the year at the bottom, on the axis the wall's own items give
    //    (decadeMarks), so no layout-provider contract is needed ─────────────────────────────────
    match decadeMarks model scene positions width with
    | Some marks ->
        use gridPaint = new SKPaint(Color = dimTextColor.WithAlpha 36uy, StrokeWidth = 1f)
        use tickPaint = new SKPaint(Color = goldColor.WithAlpha 140uy, StrokeWidth = 1f)
        use yearPaint = new SKPaint(Color = dimTextColor, TextSize = 15f, IsAntialias = true,
                                    TextAlign = SKTextAlign.Center,
                                    Typeface = (typefaceOf serifFamily SKFontStyle.Normal))
        if hasLanes then
            use axis = new SKPaint(Color = goldColor.WithAlpha 200uy, StrokeWidth = 2f)
            canvas.DrawLine(0f, axisY, float32 width, axisY, axis)
        for mark in marks do
            let decade, screenX = mark.Decade, mark.ScreenX
            if hasLanes then
                canvas.DrawLine(screenX, axisY - 5f, screenX, axisY + 5f, tickPaint)
                if mark.Labelled then
                    canvas.DrawLine(screenX, 0f, screenX, axisY - 6f, gridPaint)
                    drawText canvas (string decade, screenX, axisY + 24f, yearPaint)
            elif mark.Labelled && streams >= 0.5 then
                // the stream wall: the year large at the top, the gridline from there down
                use bigYear = new SKPaint(Color = paperColor.WithAlpha 230uy, TextSize = max 22f (float32 height * 0.04f), IsAntialias = true,
                                          FakeBoldText = true, TextAlign = SKTextAlign.Left, Typeface = (typefaceOf serifFamily SKFontStyle.Normal))
                // the house style's digits are square tiles, four of them a decade wide: sized to the decade spacing
                let digitSize = min (bigYear.TextSize * 0.8f) (mark.PxPerDecade / 7.5f)
                if not (drawDigits canvas (string decade) (screenX + 10f) (digitSize + 16f) digitSize SKTextAlign.Left 230uy) then
                    drawText canvas (string decade, screenX + 10f, bigYear.TextSize + 8f, bigYear)
                canvas.DrawLine(screenX, bigYear.TextSize + 18f, screenX, float32 height, gridPaint)
            elif mark.Labelled then
                canvas.DrawLine(screenX, 0f, screenX, float32 height - 34f, gridPaint)
                drawText canvas (string decade, screenX, float32 height - 40f, yearPaint)
    | None -> ()

    // ── De dwaal: what is related to the selected work, gathered round it, each with its word for why. The wall
    //    steps back under a veil; a thread from the centre to each satellite (gold for the bundle's own links, pale
    //    for a likeness); the satellites; their words; the centre on top, ringed (a lifted work as the lift draws
    //    it). A lifted work's echo rings go out over the veil first, and then the satellites pop out of it, each
    //    with its thread and its word. A tap on a satellite wanders on. ─
    if Dwaal.shown () then
        use veil = new SKPaint(Color = backgroundColor.WithAlpha(byte (185f * Dwaal.veil ())))
        canvas.DrawRect(SKRect(0f, 0f, float32 width, float32 height), veil)
        match lifted with
        | Some i when i < items.Count -> drawSelectionEcho (liftedRect i) (Lift.age ())
        | _ -> ()
    Dwaal.setDots []
    if Dwaal.active () && dwaalPress.Length > 0 then
        // ── the press on the theme: a dot per piece over the years, above the line where it praised, below where it
        //    scorned (2 steps each way), larger for a national paper, open where the tone is the model's estimate and
        //    not a person's (no review round follows; Titus, 30-11-2026). The pieces of the centre itself (its album,
        //    its maker) bright with their own course, the rest of the theme dimmed with its course behind them; under
        //    it the pop agendas, a tick per day, the centre's own bright too. A stroming of the theme has no own pieces:
        //    it shows the theme's whole band ──
        let t = Dwaal.gathered ()
        let band = dwaalBand
        use bandPlate = new SKPaint(Color = panelColor.WithAlpha(byte (225f * t)), IsAntialias = true)
        canvas.DrawRoundRect(band, 8f, 8f, bandPlate)
        let theme = (Dwaal.themeOf scene (Dwaal.centreItem ())).ToUpperInvariant()
        let own = Dwaal.ownPress scene
        let toned (p: Dwaal.Press) = p.Tone.IsSome && not p.Listing
        // the agendas' days, each with whether it is the centre's own (its album's dates, a tip on its band)
        let ticks = Dwaal.listed () |> Array.map (fun day -> day.At, Dwaal.ownListed scene day)
        let hasOwn = dwaalPress |> Array.exists (fun p -> toned p && own.Contains p.Item) || ticks |> Array.exists snd
        use labelPaint = new SKPaint(Color = paperColor.WithAlpha(byte (235f * t)), IsAntialias = true, TextSize = 13f, FakeBoldText = true,
                                     Typeface = typefaceOf sansFamily SKFontStyle.Bold)
        drawText canvas ("DE KRANTEN", band.Left + 16f, band.Top + 28f, labelPaint)
        drawText canvas ("OVER " + theme, band.Left + 16f, band.Top + 46f, labelPaint)
        use smallPaint = new SKPaint(Color = dimTextColor.WithAlpha(byte (230f * t)), IsAntialias = true, TextSize = 11f,
                                     Typeface = typefaceOf sansFamily SKFontStyle.Normal)
        let maker =
            let s = Dwaal.ownMakerName ()
            if s.Length > 26 then s.Substring(0, 25).TrimEnd() + "…" else s
        let legend =
            [ if hasOwn && maker <> "" then yield "fel: over " + maker
              if dwaalPress |> Array.exists (fun p -> toned p && not p.ByHand) then yield "open: schatting van het model" ]
        legend |> List.iteri (fun k line -> drawText canvas (line, band.Left + 16f, band.Top + 76f + 16f * float32 k, smallPaint))
        let left, right = band.Left + 250f, band.Right - 24f
        let years = Array.append (dwaalPress |> Array.map (fun p -> p.Year)) (ticks |> Array.map fst)
        let y0 = floor (Array.min years)
        let y1 = max (y0 + 10f) (ceil (Array.max years))
        let xOf (y: float32) = left + (right - left) * (y - y0) / (y1 - y0)
        // two tone steps above the line, two below; under them the agendas, then the years
        let mid = band.Top + 62f
        let step = 20f
        let rug = mid + 2f * step + 16f
        use axisPaint = new SKPaint(Color = dimTextColor.WithAlpha(byte (160f * t)), StrokeWidth = 1f, IsAntialias = true)
        canvas.DrawLine(left, mid, right, mid, axisPaint)
        use rowPaint = new SKPaint(Color = dimTextColor.WithAlpha(byte (230f * t)), IsAntialias = true, TextSize = 11f, TextAlign = SKTextAlign.Right,
                                   Typeface = typefaceOf sansFamily SKFontStyle.Normal)
        drawText canvas ("lovend", left - 12f, mid - 2f * step + 4f, rowPaint)
        drawText canvas ("afkeurend", left - 12f, mid + 2f * step + 4f, rowPaint)
        use yearPaint = new SKPaint(Color = dimTextColor.WithAlpha(byte (230f * t)), IsAntialias = true, TextSize = 11f, TextAlign = SKTextAlign.Center,
                                    Typeface = typefaceOf sansFamily SKFontStyle.Normal)
        for y in int y0 .. int y1 do
            if y % 5 = 0 then
                let x = xOf (float32 y)
                canvas.DrawLine(x, mid - 3f, x, mid + 3f, axisPaint)
                drawText canvas (string y, x, band.Bottom - 8f, yearPaint)
        if ticks.Length > 0 then
            drawText canvas ("agenda", left - 12f, rug + 4f, rowPaint)
            // as the dots: the centre's own days bright and a little longer, over the theme's dimmed
            use tickPaint = new SKPaint(IsAntialias = true)
            let tick (y: float32) (alpha: float32) (width: float32) (half: float32) =
                tickPaint.Color <- paperColor.WithAlpha(byte (alpha * t))
                tickPaint.StrokeWidth <- width
                let x = xOf y
                canvas.DrawLine(x, rug - half, x, rug + half, tickPaint)
            for y, mine in ticks do if not mine then tick y (if hasOwn then 70f else 110f) 1.2f 4f
            for y, mine in ticks do if mine then tick y 235f 1.6f 5f
        // a course: the mean tone of each year with toned pieces; over two or more silent years it breaks off (the
        // papers said nothing then, and a line would say they did)
        let drawCourse (pieces: Dwaal.Press[]) (alpha: float32) (width: float32) =
            let course =
                pieces
                |> Array.filter toned
                |> Array.map (fun p -> int p.Year, float32 p.Tone.Value)
                |> Array.groupBy fst
                |> Array.map (fun (y, vs) -> float32 y + 0.5f, (vs |> Array.averageBy snd))
                |> Array.sortBy fst
            if course.Length >= 2 then
                use coursePaint = new SKPaint(Color = goldColor.WithAlpha(byte (alpha * t)), StrokeWidth = width, IsAntialias = true,
                                              Style = SKPaintStyle.Stroke, StrokeJoin = SKStrokeJoin.Round)
                use path = new SKPath()
                course |> Array.iteri (fun k (y, v) ->
                    let x, yy = xOf y, mid - v * step
                    if k = 0 || y - fst course[k - 1] > 2.5f then path.MoveTo(x, yy) else path.LineTo(x, yy))
                canvas.DrawPath(path, coursePaint)
        if hasOwn then
            drawCourse dwaalPress 70f 1.5f
            drawCourse (dwaalPress |> Array.filter (fun p -> own.Contains p.Item)) 235f 2.5f
        else drawCourse dwaalPress 150f 2f
        // where each dot goes, in order of date: a dot that would cover another of its row steps aside, right and left
        // in turn, so the date stays the middle of a cluster (four reviews of one evening sit side by side); rings may
        // overlap a little, like links of a chain: still to count, and a cluster keeps close to its date
        let rows = Collections.Generic.Dictionary<int, Collections.Generic.List<float32 * float32>>()
        let placed =
            [| for p in dwaalPress do
                 if toned p then
                     let v = p.Tone.Value
                     let r = if p.National then 5.5f else 3.5f
                     let row =
                         match rows.TryGetValue v with
                         | true, l -> l
                         | _ ->
                             let l = Collections.Generic.List<float32 * float32>()
                             rows[v] <- l
                             l
                     let x0 = xOf p.Year
                     let free (x: float32) =
                         x >= left - 4f && x <= right + 4f && row |> Seq.forall (fun (px, pr) -> abs (x - px) >= max r pr + 3f)
                     let x =
                         seq { yield x0
                               for k in 1 .. 40 do
                                   yield x0 + 3f * float32 k
                                   yield x0 - 3f * float32 k }
                         |> Seq.tryFind free
                         |> Option.defaultValue x0
                     row.Add((x, r))
                     yield p, x, mid - float32 v * step, r |]
        use dot = new SKPaint(IsAntialias = true, StrokeWidth = 1.6f)
        let drawn = Collections.Generic.List<int * SKRect>()
        let drawDot (p: Dwaal.Press, x: float32, y: float32, r: float32) (alpha: float32) =
            let v = p.Tone.Value
            dot.Color <- (if v > 0 then goldColor elif v < 0 then paperDimColor else paperColor).WithAlpha(byte (alpha * t))
            dot.Style <- (if p.ByHand then SKPaintStyle.Fill else SKPaintStyle.Stroke)
            canvas.DrawCircle(x, y, r, dot)
            if p.Item = Dwaal.centreItem () then
                use ring = new SKPaint(Color = goldColor.WithAlpha(byte (255f * t)), IsAntialias = true, Style = SKPaintStyle.Stroke, StrokeWidth = 2f)
                canvas.DrawCircle(x, y, r + 5f, ring)
            // a finger needs more than the dot
            drawn.Add((p.Item, SKRect(x - 11f, y - 11f, x + 11f, y + 11f)))
        let isOwn ((p: Dwaal.Press), _, _, _) = hasOwn && own.Contains p.Item
        for d in placed do if not (isOwn d) then drawDot d (if hasOwn then 90f else 235f)
        for d in placed do if isOwn d then drawDot d 250f
        Dwaal.setDots drawn
    if Dwaal.active () then
        let t = Dwaal.gathered ()
        let c = Dwaal.centreItem ()
        let rectOf i = itemRect model.Camera model.HomeCamera.Zoom baseSize scene positions depthScale i
        let centreRect = rectOf c
        // a card in the swarm (an article, a stroming) shows its text fitted to its size, as in the side panel, and
        // on a plate of the panel's colour: an article has no block of its own, and the wall shows through the veil
        use plate = new SKPaint(IsAntialias = true)
        let drawPlaced i =
            if isCard items[i].Kind then
                let r = rectOf i
                plate.Color <- panelColor.WithAlpha(byte (235f * t))
                canvas.DrawRoundRect(SKRect(r.Left - 7f, r.Top - 7f, r.Right + 7f, r.Bottom + 7f), 6f, 6f, plate)
                drawCard canvas r items[i] 255uy true
            else drawItem i 255uy |> ignore
        use thread = new SKPaint(IsAntialias = true, Style = SKPaintStyle.Stroke, StrokeWidth = 1.6f)
        for s in Dwaal.current () do
            let r = rectOf s.Item
            let p = Dwaal.popped s.Item
            thread.Color <- (if s.Linked then goldColor.WithAlpha(byte (200f * p)) else paperDimColor.WithAlpha(byte (130f * p)))
            if p > 0f then canvas.DrawLine(centreRect.MidX, centreRect.MidY, r.MidX, r.MidY, thread)
        use wordPaint = new SKPaint(IsAntialias = true, TextSize = 13f, FakeBoldText = true, Typeface = typefaceOf sansFamily SKFontStyle.Bold)
        use pill = new SKPaint(IsAntialias = true)
        for s in Dwaal.current () do
            // a satellite that has not popped out yet hides under the centre; its word waits for the last half of the pop
            let p = Dwaal.popped s.Item
            if p > 0f then
                drawPlaced s.Item
                let w8 = max 0f (min 1f (p * 2f - 1f))
                let r = rectOf s.Item
                let word = s.Why.ToUpperInvariant()
                let w = wordPaint.MeasureText word + 18f
                let box = SKRect(r.MidX - w / 2f, r.Bottom + 6f, r.MidX + w / 2f, r.Bottom + 28f)
                pill.Color <- (if s.Linked then goldColor.WithAlpha(byte (235f * w8)) else panelColor.WithAlpha(byte (235f * w8)))
                canvas.DrawRoundRect(box, 11f, 11f, pill)
                wordPaint.Color <- (if s.Linked then backgroundColor.WithAlpha(byte (255f * w8)) else paperColor.WithAlpha(byte (255f * w8)))
                drawText canvas (word, box.Left + 9f, box.Bottom - 7f, wordPaint)
        if lifted <> Some c then
            drawPlaced c
            use ring = new SKPaint(Color = goldColor.WithAlpha(byte (230f * t)), IsAntialias = true, Style = SKPaintStyle.Stroke, StrokeWidth = 3f)
            canvas.DrawRect(SKRect(centreRect.Left - 4f, centreRect.Top - 4f, centreRect.Right + 4f, centreRect.Bottom + 4f), ring)
    if Dwaal.shown () then
        match lifted with
        | Some i when i < items.Count -> drawLiftedItem i false
        | _ -> ()

    // ── Swarm side panel (B&G journey): the selected work LARGE with its full story, while
    //    the cloud around it re-centres on its neighbourhood — panel and swarm are one gesture ─
    chromeRects.Clear()
    (match focus with
     | Some focusItem when model.Swarm && hasLanes && items[focusItem].Kind = "artwork" ->
         drawTijdsnede canvas scene focusItem width height
     | Some focusItem when model.Swarm ->
         // The panel starts below the search box (which spans the same width)
         let panelWidth = 520f
         let panel = SKRect(float32 width - panelWidth, 44f, float32 width, float32 height)
         use panelBg = new SKPaint(Color = panelColor)
         canvas.DrawRect(panel, panelBg)
         chromeRects.Add(ChromePanel, panel)
         let item = items[focusItem]

         // Cover / image, big (hi-res swaps in when the loader lands one)
         let mutable y = panel.Top + 16f
         let image = Scene.sharpImageFor scene focusItem (float32 height * 0.5f)
         (match image with
          | Some bitmap ->
              let maxW, maxH = panelWidth - 32f, float32 height * 0.42f
              let scale = min (maxW / float32 bitmap.Width) (maxH / float32 bitmap.Height)
              let iw, ih = float32 bitmap.Width * scale, float32 bitmap.Height * scale
              use paint = new SKPaint(FilterQuality = SKFilterQuality.High)
              let imageRect = SKRect(panel.Left + (panelWidth - iw) / 2f, y, panel.Left + (panelWidth + iw) / 2f, y + ih)
              canvas.DrawBitmap(bitmap, imageRect, paint)
              if overlay >= 0.5 then drawOverlayEdges canvas imageRect item (float32 overlayStrength)
              drawImmerseHint canvas imageRect
              y <- y + ih + 16f
          | None ->
              if isCard item.Kind then
                  let cardH = (panelWidth - 32f) / 1.35f
                  drawCard canvas (SKRect(panel.Left + 16f, y, panel.Right - 16f, y + cardH)) item 255uy true
                  y <- y + cardH + 16f)

         // the poster voice (displaySans): the title bold in the sans, a size up
         let poster = displaySans >= 0.5
         use titlePaint = new SKPaint(Color = textColor, TextSize = (if poster then 30f else 26f), IsAntialias = true, FakeBoldText = not poster,
                                      Typeface = (if poster then typefaceOf sansFamily SKFontStyle.Bold else null))
         for line in wrapText titlePaint item.Title (panelWidth - 32f) 3 do
             drawText canvas (line, panel.Left + 16f, y + 6f, titlePaint)
             y <- y + (if poster then 38f else 33f)
         let creatorText =
             [ if item.Creator <> "" then item.Creator
               if item.Date.HasValue then string item.Date.Value.Year ]
             |> String.concat "  ·  "
         if creatorText <> "" then
             if cardBlock > 0.0 then
                 // maker and year as a chip in the family colour with ink on it: the poster's label
                 use chipText = new SKPaint(Color = inkOnGoldColor, TextSize = 17f, IsAntialias = true, Typeface = (typefaceOf sansFamily SKFontStyle.Bold))
                 let chipWidth = chipText.MeasureText creatorText + 24f
                 use chipFill = new SKPaint(Color = (tintFor item).WithAlpha(byte (255.0 * cardBlock)), IsAntialias = true)
                 canvas.DrawRect(SKRect(panel.Left + 16f, y + 4f, panel.Left + 16f + chipWidth, y + 36f), chipFill)
                 drawText canvas (creatorText, panel.Left + 28f, y + 27f, chipText)
                 y <- y + 30f
             else
                 use creatorPaint = new SKPaint(Color = accentTextColor, TextSize = 19f, IsAntialias = true)
                 drawText canvas (creatorText, panel.Left + 16f, y + 10f, creatorPaint)
                 y <- y + 16f

         // The shared story block, TOP-anchored: the info connects directly to the title
         // instead of sinking to the bottom of a tall panel
         drawStory canvas item (SKRect(panel.Left, y + 10f, panel.Right, float32 height)) 1f false true
         // A portal item ("portal" = another profile) gets one big gold button: the bridge
         (match item.Fields.TryGetValue "portal" with
          | true, portal when portal <> "" ->
              let label = fieldOr item "portal_label" "Naar de andere wand"
              let button = SKRect(panel.Left + 16f, float32 height - 96f, panel.Right - 16f, float32 height - 40f)
              use fill = new SKPaint(Color = goldColor, IsAntialias = true)
              canvas.DrawRoundRect(button, 8f, 8f, fill)
              use text = new SKPaint(Color = inkOnGoldColor, TextSize = 21f, IsAntialias = true, FakeBoldText = true, TextAlign = SKTextAlign.Center)
              drawText canvas (label + "  \u2192", button.MidX, button.MidY + 7f, text)
              chromeRects.Add(ChromePortal, button)
          | _ -> ())
         drawCloseRing canvas (panel.Right - 36f) (panel.Top + 32f)
     | _ -> ())

    // ── Facet browse panel (left) — the curated opening view only ────────────
    facetRects.Clear()
    // Lane walls have the thread chips instead of the facet panel
    if showFacets && focus.IsNone && model.SearchResults.IsEmpty && not model.ShowHelp && not scene.Facets.IsEmpty && not hasLanes then
        use facetBg = new SKPaint(Color = panelColor)
        use headerPaint = new SKPaint(Color = accentTextColor, TextSize = 12f, IsAntialias = true, FakeBoldText = true)
        use rowPaint = new SKPaint(Color = dimTextColor, TextSize = 12f, IsAntialias = true)
        let panelWidth = 230f
        let mutable fy = 44f
        let totalRows = scene.Facets |> List.sumBy (fun (_, values) -> values.Length + 1)
        canvas.DrawRoundRect(SKRect(8f, 30f, 8f + panelWidth, 46f + float32 totalRows * 19f + 12f), 6f, 6f, facetBg)
        for (field, values) in scene.Facets do
            drawText canvas (field.ToUpperInvariant(), 20f, fy, headerPaint)
            fy <- fy + 19f
            for (value, count) in values do
                let shownValue = if value.Length > 24 then value[..23] + "…" else value
                drawText canvas ($"{shownValue}  ({count})", 26f, fy, rowPaint)
                // Row click puts the value in the search box — filtering reuses the search stack
                facetRects.Add(value, SKRect(20f, fy - 13f, 8f + panelWidth - 8f, fy + 4f))
                fy <- fy + 19f

    // ── Thread chips (lane walls): a click puts the thread in the search box; the active
    //    chip clears it. Right-aligned under the search box. ──────────────────────────────
    if chipBand then
        let threads = threadsOf scene
        if not threads.IsEmpty then
            // the chips' own band: the wall's ground over the top edge, closed behind the chips and
            // fading out just above where the opening camera hangs the top row (Scene.laneChromeTop),
            // so a work that passes under the chips after a pan or zoom disappears behind the band
            // instead of colliding with them
            let chipPlan, chipRowCount = chipRows (threads |> List.map fst) (float32 width)
            let bandBottom = laneChromeTopFor chipRowCount
            use band = new SKPaint(Shader = SKShader.CreateLinearGradient(SKPoint(0f, 0f), SKPoint(0f, bandBottom),
                                                                         [| backgroundColor; backgroundColor; backgroundColor.WithAlpha 0uy |],
                                                                         [| 0f; 0.84f; 1f |], SKShaderTileMode.Clamp))
            canvas.DrawRect(SKRect(0f, 0f, float32 width, bandBottom), band)
            // the name of the period over the view, pinned in the band above the chips: it stays at
            // the left while the wall pans under it and gives way where the next period begins
            use periodPaint = new SKPaint(Color = paperDimColor.WithAlpha 200uy, IsAntialias = true, TextSize = 12f)
            for i in 0 .. items.Count - 1 do
                if items[i].Kind = "period" then
                    let rect = itemRect model.Camera model.HomeCamera.Zoom baseSize scene positions depthScale i
                    if rect.Right > 0f && rect.Left < float32 width then
                        let name = String.Join(" ", items[i].Title.ToUpperInvariant().ToCharArray())
                        let nameWidth = periodPaint.MeasureText name
                        let x = min (max 12f (rect.Left + 12f)) (rect.Right - nameWidth - 12f)
                        if x + nameWidth > 0f then drawText canvas (name, x, 40f, periodPaint)
            use chipText = new SKPaint(TextSize = 11f, IsAntialias = true)
            use chipFill = new SKPaint(IsAntialias = true)
            use chipEdge = new SKPaint(Color = hairlineColor, IsAntialias = true, Style = SKPaintStyle.Stroke, StrokeWidth = 1f)
            // right-aligned, row by row (Scene.chipRows): a row that does not fit the width breaks off
            let rowWidth = Array.zeroCreate<float32> chipRowCount
            for (row, cw) in chipPlan do rowWidth[row] <- rowWidth[row] + cw + (if rowWidth[row] > 0f then 6f else 0f)
            let cursor = rowWidth |> Array.map (fun w -> float32 width - 12f - w)
            for ((name, _), (row, cw)) in List.zip threads chipPlan do
                let label = name.ToUpperInvariant()
                let top = 50f + 28f * float32 row
                let rect = SKRect(cursor[row], top, cursor[row] + cw, top + 22f)
                let active = String.Equals(model.SearchQuery, name, StringComparison.OrdinalIgnoreCase)
                chipFill.Color <- if active then goldColor else chipFillColor
                canvas.DrawRoundRect(rect, 11f, 11f, chipFill)
                if not active then canvas.DrawRoundRect(rect, 11f, 11f, chipEdge)
                chipText.Color <- if active then inkOnGoldColor else paperDimColor
                drawText canvas (label, rect.Left + 11f, rect.Top + 15f, chipText)
                facetRects.Add((if active then "" else name), rect)
                cursor[row] <- rect.Right + 6f

    // ── The tour's stream by name (Tour.fs): what the wall is showing, readable from across the
    //    street; it goes once someone comes closer ─────────────────────────────────────────────
    let titleA = Tour.titleAlpha ()
    if titleA > 0.01f then
        match Scene.streamModelFor scene model.LayoutName with
        | Some sm when Tour.run >= 0 && Tour.run < sm.Runs.Length ->
            // bottom left, across from the logo: the tour keeps the covers above it (Tour.spawnOne)
            let x = float32 width * 0.045f
            let poster = displaySans >= 0.5
            use namePaint = new SKPaint(Color = paperColor.WithAlpha(byte (240f * titleA)), TextSize = float32 height * 0.065f, IsAntialias = true,
                                        Typeface = (if poster then typefaceOf sansFamily SKFontStyle.Bold else typefaceOf serifFamily SKFontStyle.Bold))
            use yearPaint = new SKPaint(Color = paperColor.WithAlpha(byte (200f * titleA)), TextSize = float32 height * 0.032f, IsAntialias = true,
                                        Typeface = (if poster then typefaceOf sansFamily SKFontStyle.Normal else typefaceOf serifFamily SKFontStyle.Normal))
            let baseline = float32 height * 0.95f - yearPaint.TextSize * 1.6f
            drawText canvas (sm.Runs[Tour.run].Line.ToUpperInvariant(), x, baseline, namePaint)
            match Tour.runYears items Tour.run with
            | Some(a, b) -> drawText canvas ((if a = b then string a else $"{a} – {b}"), x + 3f, baseline + yearPaint.TextSize * 1.6f, yearPaint)
            | None -> ()
        | _ -> ()

    drawLogoBadge canvas width height

    // ── HUD: status line + optional help + hovered title ─────────────────────
    use hudPaint = new SKPaint(Color = dimTextColor, TextSize = 13f, IsAntialias = true)
    let status =
        let view =
            if not model.SearchResults.IsEmpty then $"search: {model.SearchResults.Length} hits"
            else
                match focus with
                | Some focusItem -> $"netwerk rond “{items[focusItem].Title}”"
                | None -> $"{shownCount} van {items.Count} werken"
        $"{model.LayoutName}   |   {view}   |   H = help"
    if showFacets then drawText canvas (status, 12f, float32 height - 12f, hudPaint) // development chrome, like the facets

    if model.ShowHelp then
        let helpLines =
            [ "Click             work fullscreen → tap again: its story"
              "In the story      back icon = previous view, molecule = related works"
              "Network view      distance to the centre = similarity"
              "Drag              pan"
              "Wheel             zoom (to cursor)"
              "Double-click      open source page"
              "L                 cycle layout"
              "A                 live layout-animatie (sammon)"
              "O                 stream order: heaviest / longest in the middle"
              "F12               save this frame as a PNG (temp\\CollectionKit-frames)"
              "J                 radar: lean / walk / joystick / hybrid"
              "P (hold)          a visitor at the mouse: x = place along the window, y = distance (top = the glass)"
              "I                 the tour now (--tour; any other key or a click ends it)"
              "R                 reset view"
              "T                 reload theme.json"
              "Ctrl+F            search"
              "Esc               back / quit"
              "H                 toggle this help" ]
        use helpBg = new SKPaint(Color = panelColor)
        use helpPaint = new SKPaint(Color = textColor, TextSize = 14f, IsAntialias = true, Typeface = (typefaceOf monoFamily SKFontStyle.Normal))
        let boxHeight = float32 helpLines.Length * 22f + 24f
        canvas.DrawRoundRect(SKRect(12f, 12f, 470f, 12f + boxHeight), 6f, 6f, helpBg)
        helpLines |> List.iteri (fun lineIndex line ->
            drawText canvas (line, 26f, 38f + float32 lineIndex * 22f, helpPaint))

    match model.Hovered with
    | Some hovered ->
        use hoverPaint = new SKPaint(Color = textColor, TextSize = 15f, IsAntialias = true)
        drawText canvas (items[hovered].Title, 12f, 24f, hoverPaint)
    | None -> ()

/// Paints the full frame for any stage. chromeAlpha fades the Reading chrome in (hosts animate
/// it 0→1 after the stage switch; headless screenshots pass 1).
let render (model: Model) (scene: Scene) (chromeAlpha: float32) (canvas: SKCanvas) (width: int) (height: int) =
    chromeRects.Clear() // stale rects must never hijack clicks after a stage switch
    match model.Stage with
    | Immersed item -> renderFullscreen model scene item false 0f canvas width height
    | Reading item -> renderFullscreen model scene item true chromeAlpha canvas width height
    | Cloud _ -> renderCloud model scene canvas width height
