module CollectionKit.Explorer.Theme

open System
open System.Text.Json
open SkiaSharp

/// The wall's styling in one place, reloadable while it runs.
///
/// Every colour and font family the renderer draws with lives here as a mutable module value,
/// read at DRAW time rather than captured once — so saving theme.json restyles a running wall
/// without a restart. F# has no hot reload (dotnet watch can only rebuild and restart), and this
/// is what keeps a styling session at one save per change instead of one rebuild per change.
///
/// Mutable module state, like Rendering's chromeRects: written from the UI thread at startup and
/// on reload, read by the renderer on that same thread.
///
/// A theme.json lists ONLY what it overrides; every other value keeps the default below. Colours
/// are "#RRGGBB" or "#AARRGGBB" (SKColor.Parse — alpha FIRST, as in the original installation's
/// #4C000000 overlay).

// ── Fonts ─────────────────────────────────────────────────────────────────────────────────────
/// The timeline's voice: mastheads, headlines, story text, year labels.
let mutable serifFamily = "Georgia"
/// The fullscreen stages (Rijksmuseum parity: white Arial on black) and the focus chrome.
let mutable sansFamily = "Arial"
/// The help overlay's key list, where the columns have to line up.
let mutable monoFamily = "Consolas"

// ── The wall itself ───────────────────────────────────────────────────────────────────────────
let mutable backgroundColor = SKColor(18uy, 18uy, 28uy)
let mutable panelColor = SKColor(10uy, 10uy, 18uy, 235uy)
/// The original's #4C000000 title/story overlay.
let mutable stripColor = SKColor(0uy, 0uy, 0uy, 76uy)
let mutable textColor = SKColor(235uy, 240uy, 250uy)
let mutable dimTextColor = SKColor(180uy, 190uy, 210uy, 170uy)
let mutable accentColor = SKColor(255uy, 165uy, 0uy)
/// text that would otherwise take the accent (story fields, maker and year, facet headers);
/// Fonos sets it white: text is only ever black or white on a Fonos colour
let mutable accentTextColor = SKColor(255uy, 165uy, 0uy)

// ── Het selectie-echo (Fonos-huisstijl) ───────────────────────────────────────────────────────
/// Uitdijende gloedringen rond het werk dat uit de wand wordt getild — de bewegende variant van
/// de concentrische ringen uit de huisstijlposters. 0 = uit (de standaard: andere wanden tonen
/// geen Fonos-taal), 1 = aan; de B&G-theme.json zet hem aan.
let mutable echo = 0.0
/// de kleur van de ringen (Fonos lichtblauw #05C8F0)
let mutable echoColor = SKColor(0x05uy, 0xC8uy, 0xF0uy)
/// hoeveel ringen één selectie uitstuurt
let mutable echoRings = 4.0
/// s tussen het vertrek van twee opeenvolgende ringen
let mutable echoInterval = 0.28
/// s die één ring leeft: uitdijen, verdunnen tot hairline, vervagen
let mutable echoLife = 1.6
/// hoe ver een ring reikt, als deel van de item-maat (0.9 ≈ één itemhoogte eromheen)
let mutable echoSpread = 0.9
/// de sterkte van het hele effect: vermenigvuldigt de dekking van de donkere banden, de gloed
/// en de hairlines (1 = zoals ontworpen; op een lichte of drukke wand hoger zetten)
let mutable echoStrength = 1.0
/// how dark a ring fades inward: 0 = transparent (the wall stays visible), 1 = to black as in the film
let mutable echoFloor = 0.0

// ── Gradiënt-overlay en kleurblokken (Fonos-huisstijl) ─────────────────────────────────────────
/// De behandeling van de foto's op de Fonos-posters: een smal randje in de kleur van het item langs
/// twee randen (links+boven of rechts+onder), scherp aan de buitenkant en naar binnen uitdovend in
/// het beeld. 0 = uit (de standaard), 1 = aan: op het getilde werk en het zijpaneel voluit, op de
/// risers van de spotlight naar hun gewicht.
let mutable overlay = 0.0
/// dekking van de gradiënt en de rand (0..1)
let mutable overlayStrength = 0.6
/// de kleurfamilies; een item kiest er stabiel één op zijn id, zodat roze en blauw afwisselen
/// zonder geflikker (standaard: Fonos lichtblauw en roze)
let mutable overlayTints = [| SKColor(0x05uy, 0xC8uy, 0xF0uy); SKColor(0xFFuy, 0x00uy, 0xBCuy) |]
/// tekstkaarten (tijdvakken, koppen) als massieve kleurblokken in de familiekleur, met inkOnGold
/// als tekstkleur — de posters: zwarte tekst op roze of cyaan. Dekking 0..1, 0 = uit.
let mutable cardBlock = 0.0
/// the width of the edge band as a share of the picture's shorter side (0.14 = a narrow rim)
let mutable overlayReach = 0.14
/// 1 = the colour family follows the kind: covers take the first tint, text cards the second;
/// 0 = each item picks its family on its id (roze and blauw mixed over the wall)
let mutable overlayByKind = 0.0
/// Delpher pages (fullscreen and as news thumbnails) in duotone: the ink in pageDuotoneDark, the
/// paper in pageDuotoneLight. 0 = the scan as it is, 1 = full duotone, in between a mix.
let mutable pageDuotone = 0.0
/// The printed page as the unreadable background of a newspaper article in the fullscreen story
/// (overleg KB 12-11-2026: the running text may not be readable; the paper's name, the date and
/// big headlines may be). 1 = on; 0 = the card with the page thumbnail only.
let mutable pageBackdrop = 0.0
/// its blur, in device pixels at the size it is shown (a Gaussian sigma)
let mutable pageBackdropBlur = 8.0
/// its darkening: 0 = the page as it is, 1 = black
let mutable pageBackdropDim = 0.55
/// the tallest it is ever shown, in device pixels (2160 = the full height of one 43-inch 4K screen):
/// readability depends on the size on the glass, so the cap belongs to the validated setting
let mutable pageBackdropMax = 2160.0
/// 1 = the poster voice: the invitation and the side panel title bold in the sans (Fonos);
/// 0 = the timeline voice (serif italic invitation, the panel title as it was)
let mutable displaySans = 0.0

// ── Logo-taal (Fonos): het woordmerk live getekend uit zijn geometrie ──────────────────────────
/// dekking van het woordmerk in de hoek rechtsonder (0 = geen badge)
let mutable logoCorner = 0.0
/// hoogte van de badge als deel van de schermhoogte (de breedte is vijf keer de hoogte)
let mutable logoHeight = 0.035
/// het gradiëntgewicht uit de brand manual: 0 = Light (een dunne lichtrand), 0.5 = Standard,
/// 1 = Heavy (het licht vult de vorm)
let mutable logoWeight = 0.5
/// de levels uit de brand manual: 1 = enkele lichtlijn, 2 = dubbel, 3 = drievoudig
let mutable logoLevels = 1.0
/// attract-modus: de logovormen groot achter de wand, afgesneden door de schermranden (de
/// lay-outs uit de brand manual): het aantal levels van die vormen, 0 = uit
let mutable attractRings = 0.0
/// dekking van die vormen (0..1)
let mutable attractRingAlpha = 0.35

// ── Drukte: hoeveel er op de wand staat (Density.fs) ───────────────────────────────────────────
/// share of the albums on the wall, the most important first (field "belang", else a story and
/// context around it), spread over the decades; 1 = all of them
let mutable albumShare = 1.0
/// 1 = the big public events among the newspaper cards show; 0 = only music news and clippings
let mutable newsEvents = 1.0
/// 1 = the era markers (kind "movement") show
let mutable movementShow = 1.0

// ── Layout: how big and how full ──────────────────────────────────────────────────────────────
/// Covers relative to the layout's own item size (1 = as baked).
let mutable albumScale = 1.0f
/// Newspaper cards and era markers relative to a cover's height.
let mutable newsScale = 0.72f
let mutable movementScale = 0.58f
/// The share of the newspaper cards on the wall, ranked by how much they matter (Density.fs):
/// at the home zoom, and once zoomed in `newsZoomForAll` times. 1 = all of them.
let mutable newsShareHome = 1.0
let mutable newsShareZoomed = 1.0
let mutable newsZoomForAll = 3.0
/// Live relaxation on screen (Relax.fs): 1 = on. The wall then settles itself at every zoom:
/// items on a spring to their baked place, overlapping ones push each other apart.
let mutable relax = 0.0
let mutable relaxSpring = 0.06
let mutable relaxXStiffness = 3.0
let mutable relaxOverlap = 0.15
/// a text card's mass against a cover's 1: the lighter one yields
/// the relaxation's damping: 0 = every step moves the full push at once (snappy), 0.7 = the
/// move builds up and dies down over a few steps (a glide); higher = softer but slower
let mutable relaxDamping = 0.7
let mutable relaxCardMass = 0.25
/// The theme lines as streams (Streams.fs): 1 = on. Items then aim for the middle of their
/// stream instead of the baked y, a glow band and a thread run behind each stream, and the
/// headlines sit in rows along the top.
let mutable streams = 0.0
/// 0 = the heaviest stream in the middle; 1 = the longest (a river with the others bulging around it)
let mutable streamOrder = 0.0
let mutable streamSigmaYears = 2.2
let mutable streamThreshold = 0.35
/// the river's height as a share of the baked layout's own height
let mutable streamFill = 0.9
/// the glow band's opacity (0..1) and the thread's
let mutable streamGlow = 0.35
let mutable streamThread = 0.55
/// the thread's core width in screen pixels (a filament); the glow around it scales with it
let mutable streamThreadWidth = 1.5
/// the gap between two bands, as a share of a cover's height
let mutable streamGap = 0.6
/// a run takes the centre from the run holding it when its rank is this many times higher
let mutable streamTakeover = 2.0
/// how far the thread's light reaches: 1 = the glow is about ten thread widths wide
let mutable streamThreadGlow = 1.0

// ── Spotlight: every item rises to the front now and then ─────────────────────────────────────
/// seconds per item cycle: every item rises once per period, staggered so neighbours never sync
let mutable spotlightPeriod = 40.0
/// how long one rise lasts, seconds: grow, hold the light, shrink again
let mutable spotlightSeconds = 6.0
/// how big an item gets at the top of its rise (1 = only the cross-fade, no growth); the
/// relaxation pushes the neighbours away while it is big, and they flow back after
let mutable spotlightGrow = 1.8
/// how much faster the spotlight runs when someone stands near the wall (1 = twice as fast)
let mutable spotlightLively = 1.0
/// attract mode with the fullscreen showcase off: an interesting item lifts by itself, this long
let mutable attractLiftSeconds = 6.0

// ── The lift: the selected item grows in place until its text fits (the lidar dwell) ────────
/// seconds the growth takes (and the shrink after the next interaction elsewhere)
let mutable liftSeconds = 0.35
/// the lifted item's height, as a share of the screen height: at least this much ...
let mutable liftMinShare = 0.2
/// ... and at most this much (a long description is cut off with an ellipsis)
let mutable liftMaxShare = 0.8
/// the description's text size in pixels; 0 = a sixtieth of the screen height
let mutable liftBodyPx = 0.0
/// how much the item under a still finger has grown by the time the dwell fires (1 = not at all)
let mutable liftDwellGrow = 2.0
/// how dark the veil over the lifted cover is (0 = the cover as it is, 1 = black)
let mutable liftVeil = 0.4
/// how strong the thin line around the lifted item is, in the `gold` colour (0 = no line)
let mutable liftEdge = 0.59

// ── Panning by finger or lidar: damped, so a wild move or a ghost point cannot throw the wall ──
/// the share of the pending pan the wall covers per 16 ms (1 = the wall is glued to the finger)
let mutable panFollow = 0.35
/// the wall's largest move per 16 ms, screen pixels: a jump is spread over frames
let mutable panMaxStep = 40.0
/// one pan event larger than this (pixels) is not a finger: dropped
let mutable panJumpReject = 200.0
/// a flick's speed cap, pixels per second, and its decay per 16 ms (lower = it dies out faster)
let mutable flickMaxSpeed = 1500.0
let mutable flickDecay = 0.85

// ── The radar as human joystick (docs/beeldengeluid-human-joystick.md) ───────────────────────
/// 0 = lean (the view leans a little, as before), 1 = walk (your step is the wall's step),
/// 2 = joystick (out of the middle the time runs), 3 = hybrid (walk in the middle, roll at the edges)
let mutable joystickMode = 3.0
/// walk: wall widths moved per window width walked
let mutable joystickGain = 1.5
/// joystick: pixels per second at the edge of the window
let mutable joystickRoll = 400.0
/// hybrid: the share of the window (centred) where walking pans; outside it the time rolls
let mutable joystickBand = 0.7
/// joystick: the dead band each side of the middle, as a share of the window
let mutable joystickDeadband = 0.06
/// faster than this (window widths per second) is a passer-by: no steering, only the wave and the column
let mutable joystickMaxSpeed = 0.25
/// proximity (0 far .. 1 at the glass) from which the joystick zone starts; the glass zone starts at the profile's presenceHandover
let mutable zoneNear = 0.45
/// how much closer the view comes across the joystick zone (fraction of zoom)
let mutable presenceZoomNear = 1.5
/// seconds the proximity zoom takes to settle (its own spring; the anchor under it follows the visitor as slowly)
let mutable presenceZoomDamping = 1.5
/// the lens around the visitor's line: half-width in pixels, and the growth in its heart
let mutable lensWidth = 320.0
let mutable lensGrow = 1.6
/// the guide: items at least this important get the ring / the lift; seconds between two lifts; how long a lift stays
let mutable guideMin = 0.6
let mutable guideGap = 0.8
let mutable guideLiftSeconds = 1.5
/// the light column: width in pixels (at the glass; narrower far away) and opacity
let mutable columnWidth = 120.0
let mutable columnAlpha = 0.9
/// the trail the visitor leaves along the bottom, seconds
let mutable trailSeconds = 4.0
/// detail with the distance: this share of the news the thinning hides comes back when someone stands near;
/// in the lens a headline becomes the full clipping
let mutable detailNear = 0.7
/// depth in the wave: how much the wall outside the lens dims, and how much what is in it lifts (brightens)
let mutable depthDim = 0.3
let mutable depthLift = 0.25
/// sound through the glass: the volume of the tones (guide tile, selection, hand-over); 0 = silent
let mutable soundVolume = 0.4
/// the voice: 0 = the low hum (110 Hz, the default), 1 = tones in the pitch of the year (low = early, high = late), 2 = the bloob (a drop)
let mutable soundStyle = 0.0
/// 1 = the wall's own moments sound too (guide tile, attract lift, hand-over); 0 = only a visitor's click or dwell
let mutable soundAuto = 0.0
/// the stream the visitor stands in front of lights up: how much brighter its thread and band get at full nearness
let mutable streamFocusLift = 1.0

// ── Attract mode (installation only: the screen is left alone for a minute) ──────────────────
/// 1 = every 18-30 s a card or cover fills the screen for nine seconds; 0 = only the slow drift
let mutable attractShowcase = 1.0

// ── The tour: nobody in front of the wall (Tour.fs, docs/beeldengeluid-rondleiding.md) ─────────
// Only with the tour switched on (profile renderer "tour": "true", or --tour)
/// how close the tour comes to a stream, times the opening zoom
let mutable tourZoom = 2.0
/// how fast the tour glides along a stream: screen widths per second
let mutable tourSpeed = 0.025
/// how many covers of the stream are large at once
let mutable tourFeatured = 3.0
/// how large they get, times their own size
let mutable tourGrow = 3.0
/// how long one cover stays large, seconds (growing and shrinking included)
let mutable tourFeatureSeconds = 9.0
/// the stream's other covers during the tour: 0 = not shown, 1 = as usual
let mutable tourRunAlpha = 0.3
/// the light of the other streams during the tour (1 = as usual)
let mutable tourStreamDim = 0.25
/// the extra light on the stream the tour is in
let mutable tourStreamLift = 1.0
/// 1 = the stream's name and years large on the wall during the tour; 0 = not
let mutable tourTitle = 1.0
/// how far the wall comes back the moment someone is detected at the edge of the radar's zone (0..1)
let mutable tourDetect = 0.2
/// someone detected, further away than the joystick zone, walks sideways: 1 = the time walks with
/// them (what is in front of them stays in front of them), 0 = the wall stands still, below 0 =
/// they walk through time the way the joystick does closer by (-1.5 = as fast)
let mutable tourWalk = 1.0
/// what the visitor saw keeps this size when the wall fills in around it
let mutable tourKeepGrow = 1.4
/// the thin edge around what the visitor saw (0 = none)
let mutable tourKeepEdge = 0.6
/// seconds what they saw stays marked after they left
let mutable tourKeepSeconds = 20.0
/// seconds without a touch (and nobody detected) before the tour starts
let mutable tourAfter = 30.0
/// seconds the tour lingers at the end of a stream before it moves on
let mutable tourRest = 2.5

// ── Newspaper cards (news items) ──────────────────────────────────────────────────────────────
let mutable newsCardColor = SKColor(0uy, 0uy, 0uy)
let mutable newsTextColor = SKColor(245uy, 240uy, 225uy)
let mutable mastheadColor = SKColor(16uy, 16uy, 20uy)
let mutable paperInk = SKColor(180uy, 190uy, 210uy, 170uy)
let mutable paperDateColor = SKColor(112uy, 96uy, 72uy)
/// The category chip in the masthead (RAMP, POLITIEK, …).
let mutable newsChipColor = SKColor(70uy, 78uy, 96uy)

// ── Era/genre markers ─────────────────────────────────────────────────────────────────────────
let mutable movementCardColor = SKColor(58uy, 78uy, 128uy)
let mutable movementTextColor = SKColor(225uy, 232uy, 248uy)

// ── Tijdbeeld palette (the cross-collection timeline) ─────────────────────────────────────────
let mutable goldColor = SKColor(201uy, 163uy, 92uy)
let mutable paperColor = SKColor(239uy, 230uy, 212uy)
let mutable paperDimColor = SKColor(184uy, 171uy, 146uy)
/// "Toen": the historical side of a tijdsnede.
let mutable toenColor = SKColor(192uy, 90uy, 50uy)
/// "Nu": what we write about it today.
let mutable nuColor = SKColor(127uy, 163uy, 189uy)
/// The frame around a work hanging on the wall.
let mutable frameColor = SKColor(61uy, 47uy, 28uy)

// ── Designed stand-ins for items without a rights-free image ──────────────────────────────────
/// Book bands: vellum before 1800, cloth after.
let mutable bookVellumFillColor = SKColor(226uy, 212uy, 176uy)
let mutable bookVellumInkColor = SKColor(92uy, 58uy, 32uy)
let mutable bookBoardFillColor = SKColor(85uy, 96uy, 111uy)
let mutable bookBoardInkColor = SKColor(226uy, 231uy, 238uy)
/// Article cards pick a tint per item id — keep these close in value or the wall gets restless.
let mutable articleTints =
    [| SKColor(61uy, 90uy, 116uy); SKColor(84uy, 104uy, 125uy); SKColor(47uy, 77uy, 94uy)
       SKColor(93uy, 85uy, 70uy); SKColor(58uy, 78uy, 107uy); SKColor(97uy, 83uy, 95uy) |]
let mutable articleTextColor = SKColor(237uy, 242uy, 247uy)
/// One tint per theme line, in order of the line's size; a muted family, the covers keep the colour.
let mutable streamTints =
    [| SKColor(104uy, 78uy, 52uy); SKColor(128uy, 62uy, 74uy); SKColor(176uy, 104uy, 46uy); SKColor(64uy, 86uy, 128uy)
       SKColor(92uy, 70uy, 118uy); SKColor(112uy, 106uy, 54uy); SKColor(78uy, 96uy, 104uy); SKColor(122uy, 60uy, 44uy)
       SKColor(70uy, 110uy, 100uy); SKColor(120uy, 92uy, 88uy) |]
/// Record sleeves: the music hook.
let mutable sleeveColor = SKColor(46uy, 42uy, 54uy)
let mutable vinylColor = SKColor(17uy, 17uy, 17uy)
let mutable vinylLabelColor = SKColor(58uy, 58uy, 66uy)
let mutable sleeveTextColor = SKColor(232uy, 226uy, 242uy)
/// Period bands alternate between these two.
let mutable periodTintWarmColor = SKColor(56uy, 44uy, 30uy)
let mutable periodTintCoolColor = SKColor(30uy, 30uy, 44uy)
/// A cover that has not decoded yet.
let mutable placeholderColor = SKColor(110uy, 130uy, 180uy)
/// The line around a book/print rendition.
let mutable coverBorderColor = SKColor(36uy, 28uy, 18uy)

// ── Chrome: panels, rules, chips, buttons ─────────────────────────────────────────────────────
/// Panel and icon backgrounds; each site picks its own alpha.
let mutable chromeColor = SKColor(26uy, 21uy, 15uy)
/// Hairlines: column rules, chip edges, the lifeline bar.
let mutable hairlineColor = SKColor(56uy, 44uy, 30uy)
let mutable closeRingColor = SKColor(120uy, 100uy, 70uy)
/// An inactive thread chip (the active one is gold).
let mutable chipFillColor = SKColor(42uy, 33uy, 24uy, 200uy)
/// Text on a gold surface: the active chip, the portal button.
let mutable inkOnGoldColor = SKColor(22uy, 18uy, 14uy)
/// the duotone of the printed pages (pageDuotone): ink and paper
let mutable pageDuotoneDarkColor = SKColor(0x07uy, 0x13uy, 0x49uy)
let mutable pageDuotoneLightColor = SKColors.White
/// the colour of the wordmark badge (Fonos: light pink); the attract shapes take the overlay tints
let mutable logoColor = SKColor(0xFFuy, 0xA1uy, 0xEBuy)
/// The chip that leads back out of a wall entered through a portal.
let mutable returnChipColor = SKColor(42uy, 33uy, 24uy, 225uy)
let mutable returnChipTextColor = SKColors.WhiteSmoke

// ── Focus chrome (the lidar/OSC focus line and its hint panel) ────────────────────────────────
let mutable focusGlowColor = SKColor(255uy, 180uy, 90uy)
let mutable focusWarmColor = SKColor(255uy, 190uy, 110uy)
let mutable hintFillColor = SKColor(30uy, 23uy, 18uy)
let mutable hintTitleColor = SKColors.WhiteSmoke
let mutable hintSubColor = SKColor(230uy, 215uy, 200uy)
let mutable hintBodyColor = SKColor(215uy, 205uy, 195uy)
/// The label that follows a standing visitor.
let mutable labelTextColor = SKColor(255uy, 240uy, 225uy)
let mutable pillColor = SKColor(24uy, 18uy, 14uy)

// ── theme.json → the values above ─────────────────────────────────────────────────────────────

/// Every themeable colour by its theme.json key, with a way to read and to write it. One table,
/// so the key list, the defaults snapshot and the assignment can never drift apart. It doubles
/// as the list of valid keys: a typo gets named instead of silently doing nothing, which is the
/// thing you want most in a styling loop.
let private colorFields : (string * (unit -> SKColor) * (SKColor -> unit)) list =
    [ "background", (fun () -> backgroundColor), (fun c -> backgroundColor <- c)
      "panel", (fun () -> panelColor), (fun c -> panelColor <- c)
      "strip", (fun () -> stripColor), (fun c -> stripColor <- c)
      "text", (fun () -> textColor), (fun c -> textColor <- c)
      "dimText", (fun () -> dimTextColor), (fun c -> dimTextColor <- c)
      "accent", (fun () -> accentColor), (fun c -> accentColor <- c)
      "accentText", (fun () -> accentTextColor), (fun c -> accentTextColor <- c)
      "echo", (fun () -> echoColor), (fun c -> echoColor <- c)
      "newsCard", (fun () -> newsCardColor), (fun c -> newsCardColor <- c)
      "newsText", (fun () -> newsTextColor), (fun c -> newsTextColor <- c)
      "masthead", (fun () -> mastheadColor), (fun c -> mastheadColor <- c)
      "paperInk", (fun () -> paperInk), (fun c -> paperInk <- c)
      "paperDate", (fun () -> paperDateColor), (fun c -> paperDateColor <- c)
      "newsChip", (fun () -> newsChipColor), (fun c -> newsChipColor <- c)
      "movementCard", (fun () -> movementCardColor), (fun c -> movementCardColor <- c)
      "movementText", (fun () -> movementTextColor), (fun c -> movementTextColor <- c)
      "gold", (fun () -> goldColor), (fun c -> goldColor <- c)
      "paper", (fun () -> paperColor), (fun c -> paperColor <- c)
      "paperDim", (fun () -> paperDimColor), (fun c -> paperDimColor <- c)
      "toen", (fun () -> toenColor), (fun c -> toenColor <- c)
      "nu", (fun () -> nuColor), (fun c -> nuColor <- c)
      "frame", (fun () -> frameColor), (fun c -> frameColor <- c)
      "bookVellumFill", (fun () -> bookVellumFillColor), (fun c -> bookVellumFillColor <- c)
      "bookVellumInk", (fun () -> bookVellumInkColor), (fun c -> bookVellumInkColor <- c)
      "bookBoardFill", (fun () -> bookBoardFillColor), (fun c -> bookBoardFillColor <- c)
      "bookBoardInk", (fun () -> bookBoardInkColor), (fun c -> bookBoardInkColor <- c)
      "articleText", (fun () -> articleTextColor), (fun c -> articleTextColor <- c)
      "sleeve", (fun () -> sleeveColor), (fun c -> sleeveColor <- c)
      "vinyl", (fun () -> vinylColor), (fun c -> vinylColor <- c)
      "vinylLabel", (fun () -> vinylLabelColor), (fun c -> vinylLabelColor <- c)
      "sleeveText", (fun () -> sleeveTextColor), (fun c -> sleeveTextColor <- c)
      "periodTintWarm", (fun () -> periodTintWarmColor), (fun c -> periodTintWarmColor <- c)
      "periodTintCool", (fun () -> periodTintCoolColor), (fun c -> periodTintCoolColor <- c)
      "placeholder", (fun () -> placeholderColor), (fun c -> placeholderColor <- c)
      "coverBorder", (fun () -> coverBorderColor), (fun c -> coverBorderColor <- c)
      "chrome", (fun () -> chromeColor), (fun c -> chromeColor <- c)
      "hairline", (fun () -> hairlineColor), (fun c -> hairlineColor <- c)
      "closeRing", (fun () -> closeRingColor), (fun c -> closeRingColor <- c)
      "chipFill", (fun () -> chipFillColor), (fun c -> chipFillColor <- c)
      "inkOnGold", (fun () -> inkOnGoldColor), (fun c -> inkOnGoldColor <- c)
      "pageDuotoneDark", (fun () -> pageDuotoneDarkColor), (fun c -> pageDuotoneDarkColor <- c)
      "pageDuotoneLight", (fun () -> pageDuotoneLightColor), (fun c -> pageDuotoneLightColor <- c)
      "logo", (fun () -> logoColor), (fun c -> logoColor <- c)
      "returnChip", (fun () -> returnChipColor), (fun c -> returnChipColor <- c)
      "returnChipText", (fun () -> returnChipTextColor), (fun c -> returnChipTextColor <- c)
      "focusGlow", (fun () -> focusGlowColor), (fun c -> focusGlowColor <- c)
      "focusWarm", (fun () -> focusWarmColor), (fun c -> focusWarmColor <- c)
      "hintFill", (fun () -> hintFillColor), (fun c -> hintFillColor <- c)
      "hintTitle", (fun () -> hintTitleColor), (fun c -> hintTitleColor <- c)
      "hintSub", (fun () -> hintSubColor), (fun c -> hintSubColor <- c)
      "hintBody", (fun () -> hintBodyColor), (fun c -> hintBodyColor <- c)
      "label", (fun () -> labelTextColor), (fun c -> labelTextColor <- c)
      "pill", (fun () -> pillColor), (fun c -> pillColor <- c) ]

/// theme.json "layout": numbers, with the range each may take.
let private numberFields : (string * float * float * (unit -> float) * (float -> unit)) list =
    [ "albumScale", 0.2, 5.0, (fun () -> float albumScale), (fun v -> albumScale <- float32 v)
      "echo", 0.0, 1.0, (fun () -> echo), (fun v -> echo <- v)
      "echoRings", 1.0, 10.0, (fun () -> echoRings), (fun v -> echoRings <- v)
      "echoInterval", 0.05, 2.0, (fun () -> echoInterval), (fun v -> echoInterval <- v)
      "echoLife", 0.2, 5.0, (fun () -> echoLife), (fun v -> echoLife <- v)
      "echoSpread", 0.1, 4.0, (fun () -> echoSpread), (fun v -> echoSpread <- v)
      "echoStrength", 0.2, 2.0, (fun () -> echoStrength), (fun v -> echoStrength <- v)
      "echoFloor", 0.0, 1.0, (fun () -> echoFloor), (fun v -> echoFloor <- v)
      "overlay", 0.0, 1.0, (fun () -> overlay), (fun v -> overlay <- v)
      "overlayStrength", 0.0, 1.0, (fun () -> overlayStrength), (fun v -> overlayStrength <- v)
      "cardBlock", 0.0, 1.0, (fun () -> cardBlock), (fun v -> cardBlock <- v)
      "overlayReach", 0.02, 1.0, (fun () -> overlayReach), (fun v -> overlayReach <- v)
      "overlayByKind", 0.0, 1.0, (fun () -> overlayByKind), (fun v -> overlayByKind <- v)
      "pageDuotone", 0.0, 1.0, (fun () -> pageDuotone), (fun v -> pageDuotone <- v)
      "pageBackdrop", 0.0, 1.0, (fun () -> pageBackdrop), (fun v -> pageBackdrop <- v)
      "pageBackdropBlur", 0.0, 60.0, (fun () -> pageBackdropBlur), (fun v -> pageBackdropBlur <- v)
      "pageBackdropDim", 0.0, 1.0, (fun () -> pageBackdropDim), (fun v -> pageBackdropDim <- v)
      "pageBackdropMax", 400.0, 4320.0, (fun () -> pageBackdropMax), (fun v -> pageBackdropMax <- v)
      "displaySans", 0.0, 1.0, (fun () -> displaySans), (fun v -> displaySans <- v)
      "logoCorner", 0.0, 1.0, (fun () -> logoCorner), (fun v -> logoCorner <- v)
      "logoHeight", 0.01, 0.3, (fun () -> logoHeight), (fun v -> logoHeight <- v)
      "logoWeight", 0.0, 1.0, (fun () -> logoWeight), (fun v -> logoWeight <- v)
      "logoLevels", 1.0, 3.0, (fun () -> logoLevels), (fun v -> logoLevels <- v)
      "attractRings", 0.0, 3.0, (fun () -> attractRings), (fun v -> attractRings <- v)
      "attractRingAlpha", 0.0, 1.0, (fun () -> attractRingAlpha), (fun v -> attractRingAlpha <- v)
      "newsScale", 0.1, 3.0, (fun () -> float newsScale), (fun v -> newsScale <- float32 v)
      "movementScale", 0.1, 3.0, (fun () -> float movementScale), (fun v -> movementScale <- float32 v)
      "newsShareHome", 0.0, 1.0, (fun () -> newsShareHome), (fun v -> newsShareHome <- v)
      "newsShareZoomed", 0.0, 1.0, (fun () -> newsShareZoomed), (fun v -> newsShareZoomed <- v)
      "newsZoomForAll", 1.0, 100.0, (fun () -> newsZoomForAll), (fun v -> newsZoomForAll <- v)
      "albumShare", 0.02, 1.0, (fun () -> albumShare), (fun v -> albumShare <- v)
      "newsEvents", 0.0, 1.0, (fun () -> newsEvents), (fun v -> newsEvents <- v)
      "movementShow", 0.0, 1.0, (fun () -> movementShow), (fun v -> movementShow <- v)
      "relax", 0.0, 1.0, (fun () -> relax), (fun v -> relax <- v)
      "relaxSpring", 0.005, 0.5, (fun () -> relaxSpring), (fun v -> relaxSpring <- v)
      "relaxXStiffness", 0.0, 20.0, (fun () -> relaxXStiffness), (fun v -> relaxXStiffness <- v)
      "relaxOverlap", 0.0, 0.9, (fun () -> relaxOverlap), (fun v -> relaxOverlap <- v)
      "relaxCardMass", 0.01, 1.0, (fun () -> relaxCardMass), (fun v -> relaxCardMass <- v)
      "relaxDamping", 0.0, 0.95, (fun () -> relaxDamping), (fun v -> relaxDamping <- v)
      "streams", 0.0, 1.0, (fun () -> streams), (fun v -> streams <- v)
      "streamOrder", 0.0, 1.0, (fun () -> streamOrder), (fun v -> streamOrder <- v)
      "streamSigmaYears", 0.5, 10.0, (fun () -> streamSigmaYears), (fun v -> streamSigmaYears <- v)
      "streamThreshold", 0.0, 5.0, (fun () -> streamThreshold), (fun v -> streamThreshold <- v)
      "streamFill", 0.1, 3.0, (fun () -> streamFill), (fun v -> streamFill <- v)
      "streamGlow", 0.0, 1.0, (fun () -> streamGlow), (fun v -> streamGlow <- v)
      "streamThread", 0.0, 1.0, (fun () -> streamThread), (fun v -> streamThread <- v)
      "streamThreadWidth", 0.5, 8.0, (fun () -> streamThreadWidth), (fun v -> streamThreadWidth <- v)
      "streamGap", 0.0, 2.0, (fun () -> streamGap), (fun v -> streamGap <- v)
      "streamTakeover", 1.0, 10.0, (fun () -> streamTakeover), (fun v -> streamTakeover <- v)
      "streamThreadGlow", 0.0, 10.0, (fun () -> streamThreadGlow), (fun v -> streamThreadGlow <- v)
      "spotlightPeriod", 5.0, 600.0, (fun () -> spotlightPeriod), (fun v -> spotlightPeriod <- v)
      "spotlightSeconds", 0.5, 60.0, (fun () -> spotlightSeconds), (fun v -> spotlightSeconds <- v)
      "spotlightGrow", 1.0, 4.0, (fun () -> spotlightGrow), (fun v -> spotlightGrow <- v)
      "spotlightLively", 0.0, 5.0, (fun () -> spotlightLively), (fun v -> spotlightLively <- v)
      "attractLiftSeconds", 0.0, 60.0, (fun () -> attractLiftSeconds), (fun v -> attractLiftSeconds <- v)
      "attractShowcase", 0.0, 1.0, (fun () -> attractShowcase), (fun v -> attractShowcase <- v)
      "liftSeconds", 0.05, 3.0, (fun () -> liftSeconds), (fun v -> liftSeconds <- v)
      "liftMinShare", 0.05, 1.0, (fun () -> liftMinShare), (fun v -> liftMinShare <- v)
      "liftMaxShare", 0.1, 1.0, (fun () -> liftMaxShare), (fun v -> liftMaxShare <- v)
      "liftBodyPx", 0.0, 80.0, (fun () -> liftBodyPx), (fun v -> liftBodyPx <- v)
      "liftDwellGrow", 1.0, 3.0, (fun () -> liftDwellGrow), (fun v -> liftDwellGrow <- v)
      "liftVeil", 0.0, 1.0, (fun () -> liftVeil), (fun v -> liftVeil <- v)
      "liftEdge", 0.0, 1.0, (fun () -> liftEdge), (fun v -> liftEdge <- v)
      "panFollow", 0.02, 1.0, (fun () -> panFollow), (fun v -> panFollow <- v)
      "panMaxStep", 2.0, 1000.0, (fun () -> panMaxStep), (fun v -> panMaxStep <- v)
      "panJumpReject", 10.0, 5000.0, (fun () -> panJumpReject), (fun v -> panJumpReject <- v)
      "flickMaxSpeed", 0.0, 10000.0, (fun () -> flickMaxSpeed), (fun v -> flickMaxSpeed <- v)
      "flickDecay", 0.3, 0.99, (fun () -> flickDecay), (fun v -> flickDecay <- v)
      "joystickMode", 0.0, 3.0, (fun () -> joystickMode), (fun v -> joystickMode <- v)
      "joystickGain", 0.1, 6.0, (fun () -> joystickGain), (fun v -> joystickGain <- v)
      "joystickRoll", 0.0, 3000.0, (fun () -> joystickRoll), (fun v -> joystickRoll <- v)
      "joystickBand", 0.1, 1.0, (fun () -> joystickBand), (fun v -> joystickBand <- v)
      "joystickDeadband", 0.0, 0.4, (fun () -> joystickDeadband), (fun v -> joystickDeadband <- v)
      "joystickMaxSpeed", 0.02, 5.0, (fun () -> joystickMaxSpeed), (fun v -> joystickMaxSpeed <- v)
      "zoneNear", 0.05, 0.95, (fun () -> zoneNear), (fun v -> zoneNear <- v)
      "presenceZoomNear", 0.0, 2.0, (fun () -> presenceZoomNear), (fun v -> presenceZoomNear <- v)
      "presenceZoomDamping", 0.2, 10.0, (fun () -> presenceZoomDamping), (fun v -> presenceZoomDamping <- v)
      "lensWidth", 20.0, 2000.0, (fun () -> lensWidth), (fun v -> lensWidth <- v)
      "lensGrow", 1.0, 3.0, (fun () -> lensGrow), (fun v -> lensGrow <- v)
      "guideMin", 0.0, 1.0, (fun () -> guideMin), (fun v -> guideMin <- v)
      "guideGap", 0.0, 10.0, (fun () -> guideGap), (fun v -> guideGap <- v)
      "guideLiftSeconds", 0.2, 20.0, (fun () -> guideLiftSeconds), (fun v -> guideLiftSeconds <- v)
      "columnWidth", 10.0, 800.0, (fun () -> columnWidth), (fun v -> columnWidth <- v)
      "columnAlpha", 0.0, 1.0, (fun () -> columnAlpha), (fun v -> columnAlpha <- v)
      "trailSeconds", 0.0, 30.0, (fun () -> trailSeconds), (fun v -> trailSeconds <- v)
      "detailNear", 0.0, 1.0, (fun () -> detailNear), (fun v -> detailNear <- v)
      "depthDim", 0.0, 0.9, (fun () -> depthDim), (fun v -> depthDim <- v)
      "depthLift", 0.0, 1.0, (fun () -> depthLift), (fun v -> depthLift <- v)
      "soundVolume", 0.0, 1.0, (fun () -> soundVolume), (fun v -> soundVolume <- v)
      "soundStyle", 0.0, 2.0, (fun () -> soundStyle), (fun v -> soundStyle <- v)
      "soundAuto", 0.0, 1.0, (fun () -> soundAuto), (fun v -> soundAuto <- v)
      "streamFocusLift", 0.0, 4.0, (fun () -> streamFocusLift), (fun v -> streamFocusLift <- v)
      "tourZoom", 1.0, 6.0, (fun () -> tourZoom), (fun v -> tourZoom <- v)
      "tourSpeed", 0.002, 0.3, (fun () -> tourSpeed), (fun v -> tourSpeed <- v)
      "tourFeatured", 1.0, 8.0, (fun () -> tourFeatured), (fun v -> tourFeatured <- v)
      "tourGrow", 1.0, 6.0, (fun () -> tourGrow), (fun v -> tourGrow <- v)
      "tourFeatureSeconds", 3.0, 60.0, (fun () -> tourFeatureSeconds), (fun v -> tourFeatureSeconds <- v)
      "tourRunAlpha", 0.0, 1.0, (fun () -> tourRunAlpha), (fun v -> tourRunAlpha <- v)
      "tourStreamDim", 0.0, 1.0, (fun () -> tourStreamDim), (fun v -> tourStreamDim <- v)
      "tourStreamLift", 0.0, 4.0, (fun () -> tourStreamLift), (fun v -> tourStreamLift <- v)
      "tourTitle", 0.0, 1.0, (fun () -> tourTitle), (fun v -> tourTitle <- v)
      "tourDetect", 0.05, 0.6, (fun () -> tourDetect), (fun v -> tourDetect <- v)
      "tourWalk", -3.0, 3.0, (fun () -> tourWalk), (fun v -> tourWalk <- v)
      "tourKeepGrow", 1.0, 3.0, (fun () -> tourKeepGrow), (fun v -> tourKeepGrow <- v)
      "tourKeepEdge", 0.0, 1.0, (fun () -> tourKeepEdge), (fun v -> tourKeepEdge <- v)
      "tourKeepSeconds", 0.0, 120.0, (fun () -> tourKeepSeconds), (fun v -> tourKeepSeconds <- v)
      "tourAfter", 3.0, 600.0, (fun () -> tourAfter), (fun v -> tourAfter <- v)
      "tourRest", 0.0, 20.0, (fun () -> tourRest), (fun v -> tourRest <- v) ]

let private fontFields : (string * (unit -> string) * (string -> unit)) list =
    [ "serif", (fun () -> serifFamily), (fun f -> serifFamily <- f)
      "sans", (fun () -> sansFamily), (fun f -> sansFamily <- f)
      "mono", (fun () -> monoFamily), (fun f -> monoFamily <- f) ]

// ── Assets: drawn glyphs from the house style (PNG tiles) ─────────────────────────────────────
/// folder with 0.png .. 9.png: the big year labels set in these digits; "" = type
let mutable digitsDir = ""
/// folder with <name>.png icons (pijl, vergrootglas, lp, ...): the chrome takes them when present
let mutable iconsDir = ""
/// theme.json "assets": folders, relative to the theme file
let private assetFields : (string * (unit -> string) * (string -> unit)) list =
    [ "digits", (fun () -> digitsDir), (fun d -> digitsDir <- d)
      "icons", (fun () -> iconsDir), (fun d -> iconsDir <- d) ]

/// The built-in styling, snapshotted before any theme.json is applied. Kept so that REMOVING a
/// key from theme.json and saving goes back to the default, instead of leaving the last value
/// that key happened to have.
let private defaultColors = Collections.Generic.Dictionary<string, SKColor>()
let private defaultFonts = Collections.Generic.Dictionary<string, string>()
let private defaultAssets = Collections.Generic.Dictionary<string, string>()
let private defaultNumbers = Collections.Generic.Dictionary<string, float>()
let mutable private defaultTints = articleTints
let mutable private defaultStreamTints = streamTints
let mutable private defaultOverlayTints = overlayTints

// ── Verborgen waarden: items met deze veldwaarden staan niet op de wand ─────────────────────────
/// theme.json "hidden": { "themalijn": ["Experimenteel"] }. The styling room switches lines on
/// and off this way: an item whose field holds one of the values is not drawn, and a stream
/// without items has no band. Empty by default.
let mutable hidden : Map<string, Set<string>> = Map.empty
/// the hidden values of one field
let hiddenOf (field: string) : Set<string> = match hidden.TryFind field with | Some s -> s | None -> Set.empty
/// one text for the whole hidden set, for cache keys
let hiddenKey () = hidden |> Map.toList |> List.map (fun (f, s) -> f + ":" + String.concat "|" (Set.toList s)) |> String.concat ";"

let private captureDefaults () =
    if defaultColors.Count = 0 then
        for (key, current, _) in colorFields do defaultColors[key] <- current ()
        for (key, current, _) in fontFields do defaultFonts[key] <- current ()
        for (key, current, _) in assetFields do defaultAssets[key] <- current ()
        for (key, _, _, current, _) in numberFields do defaultNumbers[key] <- current ()
        defaultTints <- articleTints
        defaultStreamTints <- streamTints
        defaultOverlayTints <- overlayTints

let private resetToDefaults () =
    captureDefaults ()
    for (key, _, setValue) in colorFields do setValue defaultColors[key]
    for (key, _, setFont) in fontFields do setFont defaultFonts[key]
    for (key, _, setAsset) in assetFields do setAsset defaultAssets[key]
    for (key, _, _, _, setValue) in numberFields do setValue defaultNumbers[key]
    articleTints <- defaultTints
    streamTints <- defaultStreamTints
    overlayTints <- defaultOverlayTints
    hidden <- Map.empty

let private parseColor (key: string) (text: string) : SKColor option =
    match SKColor.TryParse text with
    | true, color -> Some color
    | _ ->
        eprintfn $"theme: {key} = '{text}' is not a colour — use #RRGGBB or #AARRGGBB (alpha first)"
        None

/// Applies a theme file over the defaults. Returns false and changes NOTHING when the file will
/// not read or parse, so catching it half-written mid-save never blanks a running wall.
let loadFrom (themePath: string) : bool =
    captureDefaults ()
    try
        // Comments and trailing commas allowed: a theme file is edited by hand, and the value a
        // colour USED to have is the most useful note you can keep next to it
        let options = JsonDocumentOptions(CommentHandling = JsonCommentHandling.Skip, AllowTrailingCommas = true)
        // Parsed before anything is applied, for that same reason
        use document = JsonDocument.Parse(IO.File.ReadAllText themePath, options)
        let root = document.RootElement
        resetToDefaults ()
        let colors = colorFields |> List.map (fun (key, _, setValue) -> key, setValue) |> dict
        let fonts = fontFields |> List.map (fun (key, _, setFont) -> key, setFont) |> dict

        match root.TryGetProperty "hidden" with
        | true, node when node.ValueKind = JsonValueKind.Object ->
            hidden <-
                [ for entry in node.EnumerateObject() do
                    if entry.Value.ValueKind = JsonValueKind.Array then
                        let values =
                            entry.Value.EnumerateArray()
                            |> Seq.choose (fun v -> if v.ValueKind = JsonValueKind.String && v.GetString() <> "" then Some(v.GetString()) else None)
                            |> Set.ofSeq
                        if not values.IsEmpty then yield entry.Name, values
                    else eprintfn $"theme: hidden.{entry.Name} must be a list of values in quotes" ]
                |> Map.ofList
        | true, _ -> eprintfn "theme: hidden must be an object: field -> list of values"
        | _ -> ()

        match root.TryGetProperty "assets" with
        | true, node when node.ValueKind = JsonValueKind.Object ->
            let themeDir = IO.Path.GetDirectoryName(IO.Path.GetFullPath themePath)
            for asset in node.EnumerateObject() do
                match assetFields |> List.tryFind (fun (key, _, _) -> key = asset.Name) with
                | Some(_, _, setAsset) when asset.Value.ValueKind = JsonValueKind.String ->
                    let folder = IO.Path.GetFullPath(IO.Path.Combine(themeDir, asset.Value.GetString()))
                    if IO.Directory.Exists folder then setAsset folder
                    else eprintfn $"theme: assets.{asset.Name} = '{folder}' is not a folder — ignored"
                | Some _ -> eprintfn $"theme: assets.{asset.Name} must be a folder path in quotes"
                | None ->
                    let known = assetFields |> List.map (fun (key, _, _) -> key) |> String.concat ", "
                    eprintfn $"theme: unknown asset '{asset.Name}' — known: {known}"
        | _ -> ()

        match root.TryGetProperty "fonts" with
        | true, node when node.ValueKind = JsonValueKind.Object ->
            for font in node.EnumerateObject() do
                match fonts.TryGetValue font.Name with
                | true, setFont when font.Value.ValueKind = JsonValueKind.String ->
                    setFont (font.Value.GetString())
                | true, _ -> eprintfn $"theme: fonts.{font.Name} must be a family name in quotes"
                | _ ->
                    let known = fontFields |> List.map (fun (key, _, _) -> key) |> String.concat ", "
                    eprintfn $"theme: unknown font '{font.Name}' — known: {known}"
        | _ -> ()

        match root.TryGetProperty "layout" with
        | true, node when node.ValueKind = JsonValueKind.Object ->
            for entry in node.EnumerateObject() do
                match numberFields |> List.tryFind (fun (key, _, _, _, _) -> key = entry.Name) with
                | Some(key, lo, hi, _, setValue) when entry.Value.ValueKind = JsonValueKind.Number ->
                    let v = entry.Value.GetDouble()
                    if v < lo || v > hi then eprintfn $"theme: layout.{key} = {v} is outside {lo} to {hi}, kept at the default"
                    else setValue v
                | Some _ -> eprintfn $"theme: layout.{entry.Name} must be a number"
                | None ->
                    let known = numberFields |> List.map (fun (key, _, _, _, _) -> key) |> String.concat ", "
                    eprintfn $"theme: unknown layout key '{entry.Name}' — known: {known}"
        | _ -> ()

        match root.TryGetProperty "colors" with
        | true, node when node.ValueKind = JsonValueKind.Object ->
            for color in node.EnumerateObject() do
                if color.Name = "streamTints" then
                    if color.Value.ValueKind = JsonValueKind.Array then
                        let tints = color.Value.EnumerateArray() |> Seq.choose (fun tint -> parseColor "colors.streamTints" (tint.GetString())) |> Array.ofSeq
                        if tints.Length > 0 then streamTints <- tints
                    else eprintfn "theme: colors.streamTints must be a list of colours"
                elif color.Name = "overlayTints" then
                    if color.Value.ValueKind = JsonValueKind.Array then
                        let tints = color.Value.EnumerateArray() |> Seq.choose (fun tint -> parseColor "colors.overlayTints" (tint.GetString())) |> Array.ofSeq
                        if tints.Length > 0 then overlayTints <- tints
                    else eprintfn "theme: colors.overlayTints must be a list of colours"
                elif color.Name = "articleTints" then
                    if color.Value.ValueKind = JsonValueKind.Array then
                        let tints =
                            color.Value.EnumerateArray()
                            |> Seq.choose (fun tint -> parseColor "colors.articleTints" (tint.GetString()))
                            |> Array.ofSeq
                        if tints.Length > 0 then articleTints <- tints
                    else eprintfn "theme: colors.articleTints must be a list of colours"
                else
                    match colors.TryGetValue color.Name with
                    | true, setColor when color.Value.ValueKind = JsonValueKind.String ->
                        parseColor $"colors.{color.Name}" (color.Value.GetString()) |> Option.iter setColor
                    | true, _ -> eprintfn $"theme: colors.{color.Name} must be a colour in quotes"
                    | _ ->
                        let known = colorFields |> List.map (fun (key, _, _) -> key) |> String.concat ", "
                        eprintfn $"theme: unknown colour '{color.Name}' — known: {known}, articleTints, streamTints, overlayTints"
        | _ -> ()
        true
    with ex ->
        eprintfn $"theme: {themePath} not applied — {ex.Message}"
        false

/// The theme file this wall is styled by, once one has been applied ("" = the built-in styling).
/// The host watches this path and re-applies it on change.
let mutable filePath = ""

/// Points the wall at a theme file and applies it. A missing file leaves the built-in styling
/// standing and reports false — a profile without a theme.json is the normal case, not an error.
let apply (themePath: string) : bool =
    captureDefaults ()
    if themePath = "" || not (IO.File.Exists themePath) then false
    else
        filePath <- themePath
        loadFrom themePath

/// Re-reads the applied theme file: the T key, and the host's file watcher.
let reload () : bool = if filePath = "" then false else loadFrom filePath

// ── The knobs as data, for the styling room (Tuner) ─────────────────────────────────────────────
/// every number knob: key, min, max, current value, built-in default
let numberKnobs () : (string * float * float * float * float) list =
    captureDefaults ()
    [ for (key, lo, hi, get, _) in numberFields -> key, lo, hi, get (), defaultNumbers[key] ]

/// every colour knob: key, current, built-in default
let colourKnobs () : (string * SKColor * SKColor) list =
    captureDefaults ()
    [ for (key, get, _) in colorFields -> key, get (), defaultColors[key] ]

/// a number knob's current value
let numberOf (key: string) : float option =
    numberFields |> List.tryPick (fun (k, _, _, get, _) -> if k = key then Some(get ()) else None)

/// sets a number knob in memory, clamped to its range, without touching the file: the example
/// renderer flips knobs this way; a running wall takes its values from the file
let setNumber (key: string) (value: float) =
    numberFields |> List.tryFind (fun (k, _, _, _, _) -> k = key)
    |> Option.iter (fun (_, lo, hi, _, set) -> set (max lo (min hi value)))

/// sets a colour knob in memory, without touching the file
let setColour (key: string) (colour: SKColor) =
    colorFields |> List.tryFind (fun (k, _, _) -> k = key) |> Option.iter (fun (_, _, set) -> set colour)
