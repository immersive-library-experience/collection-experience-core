/// What every theme.json knob means, in words, for the styling room: grouped the way a styling
/// session thinks (how full, the Fonos layer, the echo, the light, ...), each with a label, a
/// description and, where a still can show it, an example scene with a low and a high setting.
/// Ranges and current values come from Theme.fs; this file only explains.
module CollectionKit.Explorer.Knobs

/// an example frame: the headless scene to render ("home", "zoom", "lift", "echo", "panel",
/// "presence", "attract", "logo") and the two settings to render it at
type Example = { Scene: string; Lo: float; Hi: float }

type Info =
    { Key: string
      Group: string
      Label: string
      Help: string
      /// drawn as a switch (0 / 1)
      Toggle: bool
      /// slider step; 0 = from the range
      Step: float
      Example: Example option }

let private ex scene lo hi = Some { Scene = scene; Lo = lo; Hi = hi }

let private knob group key label help toggle step example =
    { Key = key; Group = group; Label = label; Help = help; Toggle = toggle; Step = step; Example = example }

let private n group key label help example = knob group key label help false 0.0 example
let private t group key label help example = knob group key label help true 1.0 example
let private i group key label help example = knob group key label help false 1.0 example

/// the groups in the order the room shows them, each with one line of intro
let groups : (string * string) list =
    [ "Drukte op de wand", "Hoeveel er tegelijk op de wand staat. De hoezen zijn de inhoud; de krantenkaarten en tijdvakken zijn context en worden als eerste uitgedund."
      "Fonos-randje, blokken en duotone", "De Fonos-fotobehandeling op getild werk, risers en het zijpaneel; de kleurblokken op tekstkaarten; de duotone op de Delpher-pagina's."
      "Selectie-echo", "De vierkante ringen die bij een selectie uit het midden van het album naar buiten reizen (stijlfilm 0:06-0:09)."
      "Stromen", "De stromingen als rivieren van licht: de gloedband, de draad door de albums, hun hoogte en afstand."
      "Lift (het getilde werk)", "Hoe het gekozen werk ter plekke groeit, hoe donker de waas eroverheen is en hoe snel het gaat."
      "Ontspanning", "De wand zet zich na elke zoom zelf recht: items duwen elkaar weg en veren terug naar hun gebakken plek. Alleen live te beoordelen."
      "Spotlight en attract", "Wat de wand uit zichzelf doet: het item dat naar voren komt, en de attract-stand na een minuut zonder aanraking."
      "Rondleiding (niemand voor de wand)", "Alleen met de rondleiding aan (profile.json renderer \"tour\": \"true\", of --tour). Staat er niemand voor de wand, dan licht er één stroming op: de camera komt dichtbij, een paar hoezen zijn groot en wisselen elkaar af, en het beeld glijdt van het begin van de stroming naar het eind (of terug) en dan naar een andere. Komt er iemand, dan verdwijnt er niets meer en vult de wand zich naarmate die persoon dichterbij komt."
      "Logo", "Het FONOS-woordmerk in de hoek, live getekend uit zijn geometrie."
      "Aanwezigheid (radar)", "Hoe de wand antwoordt op wie ervoor staat: de lichtzuil, de lens, de gids en de besturing met het lichaam."
      "Pannen en flicks", "Hoe de wand een vinger of de lidar volgt. Alleen live te beoordelen."
      "Geluid", "Geluid door de ruit bij gids, selectie en hand-over." ]

let infos : Info list =
    let d = "Drukte op de wand"
    let f = "Fonos-randje, blokken en duotone"
    let e = "Selectie-echo"
    let s = "Stromen"
    let l = "Lift (het getilde werk)"
    let r = "Ontspanning"
    let a = "Spotlight en attract"
    let g = "Logo"
    let tr = "Rondleiding (niemand voor de wand)"
    let p = "Aanwezigheid (radar)"
    let m = "Pannen en flicks"
    let o = "Geluid"
    [ // ── drukte ──
      n d "albumShare" "Aandeel hoezen" "Deel van de albums dat op de wand staat, de belangrijkste eerst (veld belang, anders een verhaal en koppelingen) en per decennium gespreid. 1 = alle albums." (ex "home" 0.4 1.0)
      n d "newsShareHome" "Kranten op de thuiszoom" "Deel van de krantenkaarten dat thuis staat, de belangrijkste eerst: grote gebeurtenissen en landelijke kranten voorop. De rest is geparkeerd." (ex "home" 0.03 0.5)
      n d "newsShareZoomed" "Kranten ingezoomd" "Deel van de krantenkaarten als je zoveel keer bent ingezoomd als newsZoomForAll zegt; daartussen loopt het op." (ex "zoom" 0.1 0.8)
      n d "newsZoomForAll" "Zoom voor het volle aandeel" "Zoveel keer de thuiszoom, en het aandeel kranten staat op newsShareZoomed." None
      t d "newsEvents" "Gebeurtenissen" "De grote publieke gebeurtenissen (watersnood, Live Aid, MH17 ...) als krantenkaart. Uit = alleen muzieknieuws en de knipsels bij albums." (ex "home" 0.0 1.0)
      t d "movementShow" "Tijdvakken" "De tijdvakmarkeringen (stromingen, scenes) als kaart op de wand." (ex "home" 0.0 1.0)
      n d "albumScale" "Maat van de hoezen" "Grootte van de hoezen ten opzichte van de gebakken maat (1 = zoals gebakken)." (ex "home" 1.0 2.0)
      n d "newsScale" "Maat van de kranten" "Krantenkaarten ten opzichte van een hoes." (ex "home" 0.5 1.0)
      n d "movementScale" "Maat van de tijdvakken" "Tijdvakmarkeringen ten opzichte van een hoes." (ex "home" 0.4 0.9)
      n d "detailNear" "Detail dichtbij" "Zoveel van het verborgen nieuws komt terug als iemand dichtbij de wand staat (radar); in de lens wordt een kop het hele knipsel." None
      // ── Fonos-laag ──
      t f "overlay" "Randje aan" "De fotobehandeling: een smal randje in de familiekleur langs twee randen van het beeld, scherp aan de buitenkant en naar binnen uitdovend." (ex "lift" 0.0 1.0)
      n f "overlayStrength" "Dekking van het randje" "Hoe sterk het randje is, op het getilde werk, het zijpaneel en (naar gewicht) de risers van de spotlight." (ex "lift" 0.4 1.0)
      n f "overlayReach" "Breedte van het randje" "Breedte als deel van de korte zijde van het beeld: 0.06 is een hairline, 0.3 een brede band." (ex "lift" 0.06 0.3)
      t f "overlayByKind" "Familie op soort" "Uit: elk item kiest roze of blauw op zijn id, gemengd over de wand. Aan: hoezen blauw, tekstkaarten roze." (ex "home" 0.0 1.0)
      n f "cardBlock" "Kleurblokken" "Tijdvakken en koppen als massieve blokken in de familiekleur met zwarte tekst, zoals de Fonos-posters; in het zijpaneel maker en jaar als chip. 0 = uit." (ex "zoom" 0.0 0.92)
      n f "pageDuotone" "Duotone op de pagina's" "De Delpher-pagina's als inkt op papier in de huiskleuren (pageDuotoneDark / pageDuotoneLight): 0 = de grijze scan, 1 = volledig." None
      t f "pageBackdrop" "Krantenpagina als achtergrond" "In het verhaal van een krantenartikel de gedrukte pagina onleesbaar op de achtergrond (de KB staat dat toe als de lopende tekst niet te lezen is; krantentitel, datum en grote koppen mogen). Aan: de pagina op de achtergrond, met de kaart en het paginaatje erop. Uit: alleen de kaart met het paginaatje." None
      n f "pageBackdropBlur" "Vervaging van de pagina" "Gaussische vervaging in beeldpunten op het scherm, bij de grootte waarop de pagina staat. Hoger = minder leesbaar." None
      n f "pageBackdropDim" "Donkerte van de pagina" "0 = de pagina zoals hij is, 1 = zwart. De kop en de tekst van de kaart staan erop." None
      n f "pageBackdropMax" "Maximale hoogte van de pagina" "In beeldpunten op het scherm (2160 = de hele hoogte van een 43-inch 4K-scherm). Leesbaarheid hangt af van de grootte op het glas: deze grens hoort bij de vervaging die de KB heeft goedgekeurd." None
      t f "displaySans" "Posterstem" "Aan: de uitnodiging en de titel in het zijpaneel vet in de grotesk. Uit: de tijdlijnstem, cursief in de serif." (ex "panel" 0.0 1.0)
      // ── echo ──
      t e "echo" "Echo aan" "De selectie-echo bij het openen van een werk." (ex "echo" 0.0 1.0)
      i e "echoRings" "Aantal ringen" "Ringen per burst." (ex "echo" 2.0 6.0)
      n e "echoInterval" "Interval" "Seconden tussen twee ringen." None
      n e "echoLife" "Levensduur" "Seconden die één ring leeft: uitdijen, versmallen, vervagen tot hairline." None
      n e "echoSpread" "Reikwijdte" "Hoe ver voorbij de rand van het album de ringen reizen, als deel van de item-maat." (ex "echo" 0.5 1.6)
      n e "echoStrength" "Sterkte" "Kleur, donkere vloer en hairline samen; hoger als de ringen verdrinken op een felle wand." (ex "echo" 0.5 1.6)
      n e "echoFloor" "Donkere vloer" "Hoe donker een ring naar binnen uitdooft: 0 = doorzichtig (de wand blijft zichtbaar), 1 = naar zwart zoals in de stijlfilm." (ex "echo" 0.0 1.0)
      // ── stromen ──
      t s "streams" "Stromen aan" "De stromingen als rivieren: albums mikken op het midden van hun stroming, met een gloedband en een draad erachter." (ex "home" 0.0 1.0)
      t s "streamOrder" "Volgorde" "Uit: de zwaarste stroming in het midden. Aan: de langste in het midden (een rivier)." (ex "home" 0.0 1.0)
      n s "streamSigmaYears" "Uitsmeren" "Over zoveel jaren wordt het gewicht van een stroming uitgesmeerd." None
      n s "streamThreshold" "Drempel" "Daaronder heeft een stroming hier geen inhoud: de band stopt." None
      n s "streamFill" "Hoogte van de rivier" "Hoogte van het geheel ten opzichte van de gebakken layout." (ex "home" 0.8 1.5)
      n s "streamGlow" "Gloedband" "Dekking van de gloedband achter een stroming." (ex "home" 0.2 1.0)
      n s "streamThread" "Draad" "Dekking van de lichtdraad door de albums." (ex "home" 0.2 1.0)
      n s "streamThreadWidth" "Dikte van de draad" "Kern van de draad in pixels; de gloed eromheen schaalt mee." (ex "home" 1.0 4.0)
      n s "streamThreadGlow" "Licht van de draad" "Bereik van het licht om de draad (1 is ongeveer tien draadbreedtes)." (ex "home" 0.5 4.0)
      n s "streamGap" "Ruimte tussen banden" "Ruimte tussen twee stromingen, ten opzichte van een hoes." (ex "home" 0.2 1.2)
      n s "streamTakeover" "Overname" "Een stroming neemt het midden over als haar rang zoveel keer hoger is dan die van de huidige." None
      n s "streamFocusLift" "Oplichten bij nabijheid" "De stroming waar iemand voor staat licht zoveel feller op bij volle nabijheid." (ex "presence" 0.0 3.0)
      // ── lift ──
      n l "liftSeconds" "Duur" "Seconden van het groeien, en van het krimpen." None
      n l "liftMinShare" "Minimale hoogte" "Het getilde werk is minstens dit deel van de schermhoogte ..." (ex "lift" 0.15 0.4)
      n l "liftMaxShare" "Maximale hoogte" "... en hoogstens dit deel; een langere beschrijving wordt afgekapt." None
      n l "liftBodyPx" "Tekstgrootte" "Tekstgrootte van de beschrijving in pixels; 0 = een zestigste van de schermhoogte." (ex "lift" 0.0 40.0)
      n l "liftDwellGrow" "Groei onder de vinger" "Zover groeit een item onder een stilstaande vinger al tijdens de dwell (1 = niet)." None
      n l "liftVeil" "Waas" "Donkerte van de waas over de getilde hoes: 0 = hoes ongewijzigd, 1 = zwart. De tekst staat op die waas." (ex "lift" 0.1 0.7)
      n l "liftEdge" "Randje" "Dekking van het dunne lijntje om het getilde werk, in de kleur gold. 0 = geen randje." (ex "lift" 0.0 1.0)
      // ── relax ──
      t r "relax" "Ontspanning aan" "Na elke zoom zet de wand zich zelf recht; R zet alles terug op de bake." None
      n r "relaxSpring" "Veer" "Trek naar de gebakken plek per stap, als deel van de afstand." None
      n r "relaxXStiffness" "Stijfheid in x" "De x-veer is zoveel sterker: x is tijd en mag maar weinig meegeven." None
      n r "relaxOverlap" "Toegestane overlap" "Zoveel van het kleinste item mag bedekt blijven." None
      n r "relaxCardMass" "Massa van een kaart" "Een krantenkaart (deze massa) wijkt voor een hoes (massa 1)." None
      n r "relaxDamping" "Demping" "0 = elke duw meteen (schokkerig), 0.7 = de beweging bouwt op en sterft uit (glijdt)." None
      // ── spotlight / attract ──
      n a "spotlightPeriod" "Periode" "Elk item komt eens per zoveel seconden naar voren." None
      n a "spotlightSeconds" "Duur" "Zo lang blijft een item naar voren." None
      n a "spotlightGrow" "Groei" "Zoveel keer groeit het item dat naar voren komt; de buren wijken." None
      n a "spotlightLively" "Levendig bij nabijheid" "Zoveel sneller loopt de spotlight als iemand dichtbij staat (1 = twee keer zo snel)." None
      t a "attractShowcase" "Showcase" "Attract: om de 18-30 s vult een kaart of hoes negen seconden het scherm. Uit: alleen de drift door de tijd en de attract-lift." None
      n a "attractLiftSeconds" "Attract-lift" "Showcase uit: een interessant item opent zichzelf ter plekke en sluit na zoveel seconden; 0 = niet." None
      i a "attractRings" "Logovormen in attract" "De logovormen groot achter de wand, afgesneden door de randen, ademend: het aantal levels; 0 = uit." (ex "attract" 0.0 3.0)
      n a "attractRingAlpha" "Dekking logovormen" "Hoe sterk die vormen zijn." (ex "attract" 0.15 0.6)
      // ── rondleiding ──
      n tr "tourZoom" "Hoe dichtbij" "Zo dichtbij komt de rondleiding bij een stroming, keer de openingszoom." None
      n tr "tourSpeed" "Tempo" "Zo snel glijdt het beeld langs de stroming, in schermbreedtes per seconde." None
      i tr "tourFeatured" "Groot tegelijk" "Zoveel hoezen van de stroming zijn tegelijk groot." None
      n tr "tourGrow" "Hoe groot" "Zoveel keer hun eigen maat worden die hoezen." None
      n tr "tourFeatureSeconds" "Hoe lang groot" "Zo lang blijft één hoes groot, groeien en krimpen meegerekend, in seconden." None
      n tr "tourRunAlpha" "De rest van de stroming" "De andere hoezen van de stroming tijdens de rondleiding: 0 = weg, 1 = zoals altijd." None
      n tr "tourStreamDim" "Andere stromingen" "Het licht van de andere stromingen tijdens de rondleiding (1 = zoals altijd)." None
      n tr "tourStreamLift" "Licht op de stroming" "Zoveel extra licht krijgt de stroming waar de rondleiding is." None
      t tr "tourTitle" "Naam groot" "De naam van de stroming en haar jaren groot op de wand, leesbaar van de overkant." None
      n tr "tourDetect" "Bij het opmerken" "Zo ver komt de wand terug op het moment dat er iemand aan de rand van het radarvak verschijnt (0 = niets, 1 = alles)." None
      n tr "tourWalk" "Meelopen" "Iemand verderop dan de joystickzone loopt langs de ruit: 1 = de tijd loopt met de bezoeker mee (wat voor iemand hangt, blijft voor die persoon), 0 = de wand staat stil, negatief = door de tijd lopen zoals de joystick dichterbij (-1,5 = even snel)." None
      n tr "tourKeepGrow" "Wat gezien is" "Wat de bezoeker gezien heeft, houdt deze maat als de wand zich eromheen vult." None
      n tr "tourKeepEdge" "Randje om wat gezien is" "Dekking van het dunne randje om wat de bezoeker gezien heeft; 0 = geen randje." None
      n tr "tourKeepSeconds" "Zo lang onthouden" "Zo veel seconden na het weggaan blijft wat gezien is nog gemarkeerd." None
      n tr "tourAfter" "Wachten" "Seconden zonder aanraking, en zonder iemand voor de radar, voordat de rondleiding begint." None
      n tr "tourRest" "Rust aan het eind" "Seconden dat de rondleiding aan het eind van een stroming blijft staan voordat ze verder gaat." None
      // ── logo ──
      n g "logoCorner" "Badge" "Dekking van het woordmerk rechtsonder; 0 = geen badge." (ex "logo" 0.0 1.0)
      n g "logoHeight" "Hoogte" "Hoogte van de badge als deel van de schermhoogte (de breedte is vijf keer de hoogte)." (ex "logo" 0.025 0.06)
      n g "logoWeight" "Gradiëntgewicht" "0 = Light (een dunne lichtrand), 0.5 = Standard, 1 = Heavy (het licht vult de vorm)." (ex "logo" 0.0 1.0)
      i g "logoLevels" "Levels" "1 = enkele lichtlijn, 2 = dubbel, 3 = drievoudig." (ex "logo" 1.0 3.0)
      // ── aanwezigheid ──
      i p "joystickMode" "Besturing" "0 = meeleunen, 1 = lopen (jouw stap is de stap van de wand), 2 = joystick (uit het midden loopt de tijd), 3 = hybride. Toets J wisselt live." None
      n p "joystickGain" "Loopversnelling" "Lopen: wandbreedtes per raambreedte." None
      n p "joystickRoll" "Rolsnelheid" "Joystick: pixels per seconde aan de rand van het raam." None
      n p "joystickBand" "Loopzone" "Hybride: het middelste deel van het raam waar lopen schuift; daarbuiten rolt de tijd." None
      n p "joystickDeadband" "Dode zone" "Joystick: dode zone naast het midden, als deel van het raam." None
      n p "joystickMaxSpeed" "Passantgrens" "Sneller dan dit (raambreedtes per seconde) is een passant: geen besturing, wel golf en zuil." None
      n p "zoneNear" "Begin van de joystickzone" "Nabijheid (0 ver .. 1 ruit) waar de joystickzone begint." None
      n p "presenceZoomNear" "Nabijheidszoom" "Zoveel dichterbij komt het beeld over de joystickzone heen, rond het jaar voor je neus." None
      n p "presenceZoomDamping" "Demping van die zoom" "Seconden waarin de nabijheidszoom tot rust komt." None
      n p "lensWidth" "Lensbreedte" "Halve breedte van de lens rond jouw lijn, in pixels." (ex "presence" 150.0 600.0)
      n p "lensGrow" "Lensvergroting" "Vergroting in het hart van de lens: de golf die met je meeloopt." (ex "presence" 1.0 2.4)
      n p "guideMin" "Gidsdrempel" "Items met minstens dit belang krijgen de ring of de lift van de gids." None
      n p "guideGap" "Gidstempo" "Seconden tussen twee gids-lifts." None
      n p "guideLiftSeconds" "Gidslift" "Zo lang blijft een gids-lift staan." None
      n p "columnWidth" "Lichtzuil" "Breedte van de lichtzuil bij de ruit, in pixels (verder weg smaller)." (ex "presence" 60.0 300.0)
      n p "columnAlpha" "Helderheid zuil" "Licht dat optelt over de hoezen." (ex "presence" 0.3 1.0)
      n p "trailSeconds" "Spoor" "Naleeftijd van het spoor langs de onderrand, in seconden." None
      n p "depthDim" "Diepte buiten de lens" "Zoveel dimt de wand buiten de lens." (ex "presence" 0.0 0.7)
      n p "depthLift" "Licht in de lens" "... en zoveel licht op wat erin staat." (ex "presence" 0.0 1.0)
      // ── pannen ──
      n m "panFollow" "Volgen" "Deel van de resterende pan dat de wand per 16 ms aflegt (1 = vastgeplakt aan de vinger)." None
      n m "panMaxStep" "Grootste stap" "Grootste stap van de wand per 16 ms, in pixels." None
      n m "panJumpReject" "Spookgrens" "Eén pan-stap groter dan dit (px) is geen vinger en wordt genegeerd." None
      n m "flickMaxSpeed" "Flicksnelheid" "Snelheidsgrens van een flick, pixels per seconde." None
      n m "flickDecay" "Flickdemping" "Demping van de flick per 16 ms (lager = sneller uit)." None
      // ── geluid ──
      n o "soundVolume" "Volume" "Geluid door de ruit bij gids-tegel, selectie en hand-over; 0 = stil." None
      i o "soundStyle" "Klank" "0 = lage bromtoon 110 Hz, 1 = tonen in de toonhoogte van het jaar, 2 = bloob (druppel)." None
      t o "soundAuto" "Ook bij de wand zelf" "Aan: ook geluid bij wat de wand zelf doet (gids-tegel, attract-lift, hand-over). Uit: alleen bij een klik of dwell." None ]

let find (key: string) = infos |> List.tryFind (fun i -> i.Key = key)

/// the scenes an example can be rendered in
let scenes = [ "home"; "zoom"; "lift"; "echo"; "panel"; "presence"; "attract"; "logo" ]
