# CollectionKit.Lidar — aanraking door het glas

Een Slamtec RPLIDAR S3 hangt boven de ruit en scant een verticaal vlak vlak vóór het glas. Deze
service leest hem uit over USB, herkent vingers en handen die dat vlak kruisen, en meldt ze als
contacten over OSC (`/pointer/down|move|up id u v`, contract v0.3 in `src/Renderers.TD/contract.md`).
De Explorer voert ze in dezelfde gesture-engine als zijn touchscreen: tik, slepen en flick, pinch,
lang indrukken.

**Eigen proces, met opzet.** Op de TU Delft-wand zat elk lidar-incident aan de hostkant: een
handshake die de hoofdthread blokkeerde, een poort die opent terwijl het apparaat zwijgt, een
handle-lek, USB-hotplug. Hier is een hapering of crash van de lidar een gat in de aanraking, nooit
een bevroren Explorer. Alles wat kan blokkeren draait op een eigen thread met een time-out; "geen
poort" en "poort opent maar niets antwoordt" zijn gewone toestanden met een herverbindlus.

**Puur .NET.** De decoders voor DenseBoost (antwoordtype 0x85) en UltraDense (0x86) zijn overgezet
uit de officiële `rplidar_sdk` (BSD 2-clause, © Shanghai Slamtec) en getoetst op opnamen van een
echte S3M1 (firmware 1.02): nul checksumfouten, 3 226 punten per omwenteling bij 10 Hz (0,1125°),
en beide coderingen geven dezelfde afstanden. Niet tegen de SDK zelf gekruist.

## Snel beginnen

```powershell
dotnet build src/CollectionKit.Lidar -c Release
$lidar = "src/CollectionKit.Lidar/bin/Release/net10.0/CollectionKit.Lidar.exe"
& $lidar --probe                                  # zoekt de lidar op alle poorten; model, firmware, health, scanmodi; start geen scan
Copy-Item src/CollectionKit.Lidar/lidar.example.json profiles/<profiel>/lidar.<installatie>.json
& $lidar --profile profiles/<profiel> --osc-log     # welke installatie: zie "Een config per installatie"
```

Open daarna `http://localhost:7410/`: de live view tekent wat de lidar ziet, de schermvlakken, de
gevonden blobs en de pointers met hun `u v`. De muis toont positie, afstand en **lidarhoek**.

| Optie | |
|---|---|
| `--probe [--port COM7] [--baud 1000000]` | apparaatgegevens en scanmodi, zonder config; zonder `--port` worden alle poorten geprobeerd |
| `--profile <profielmap> [--install <naam>]` | de `lidar.<installatie>.json` van dit profiel; welke staat in `active.install` |
| `--config <pad>` | in plaats daarvan: één los configbestand |
| `--port <COMx\|auto>`, `--baud`, `--view <poort>` | overschrijven de config |
| `--record <map>` | ruwe stroom naar `lidar-<tijd>.bin` (stopt bij 64 MB) |
| `--replay <bin> [--loop] [--speed 1]` | een opname in plaats van de poort: de echte pijplijn op echte bytes |
| `--osc-log` | elke down en up in het log |
| `--seconds N` | stopt vanzelf, netjes (motor tot rust) |

De service zet bij het starten quick-edit uit op zijn eigen consolevenster: een klik in het venster
bevriest een Windows-console anders tot iemand een toets indrukt, en een bevroren service is een demo
zonder touch. (De radar-service doet hetzelfde.)

Netjes stoppen kan ook van buitenaf: `POST http://localhost:7410/quit` (alleen lokaal). De service
stopt dan zoals bij Ctrl+C: scan stoppen, motor tot rust, pointers loslaten. Een gekild proces laat
de lidar doordraaien. `demo.ps1 -Stop` in de root gebruikt deze ingang.

De kiosk-watchdog (`tools/kiosk/run-kiosk.ps1`) start de service zodra het profiel een
`lidar.<installatie>.json` heeft; het log komt in `lidar.log` in de profielmap. De Explorer moet op dezelfde poort
luisteren (`--osc-port 7401` of renderer `"oscPort"`).

## Meer afnemers van dezelfde lidar

Een schermvlak heeft één OSC-doel (`"osc": "127.0.0.1:7401"`, de vorm die elk profiel heeft) of een
lijst (`"osc": ["127.0.0.1:7401", "127.0.0.1:7420"]`): elk doel krijgt elk `/pointer/*`-bericht, in
die volgorde. Zo kunnen de Explorer en OpenStack/LidarMan dezelfde S3 delen; poort **7420** is in het
contract voor OpenStack gereserveerd (contract v0.4, `src/Renderers.TD/contract.md` §2b). Zet het
tweede doel pas in een profiel als de afnemer er is; een doel zonder luisteraar kost verder niets.

Wil een afnemer de punten zelf (een puntenwolk, een eigen aanwezigheidsregel), dan is er het
**scan-kanaal**: `"scan": { "osc": "127.0.0.1:7421" }` stuurt elke omwenteling als `/scan/points`
(contract §2c: seq, part, parts, count, rateHz en een blob van int16 x,y-paren in millimeters in het
scanvlak, hoogstens 300 punten per datagram). Standaard uit (`""` of geen `scan`-sectie); wordt bij
elke herlaad gelezen, net als de doelenlijst.

## De poort vinden

`"port": "auto"` (de standaard) laat de service de lidar zelf zoeken, zoals de radar-service zijn
CH340-adapters zoekt: van elke aanwezige seriële poort wordt de USB-adapter uit het register gelezen;
de CP210x van Slamtec (10C4:EA60) krijgt als eerste een `GET_INFO` op de ingestelde baudrate, daarna de
overige poorten, en een CH340 (1A86:7523, de radars) nooit. Elke poging draait op een eigen thread met
een harde grens van 3 s, zodat een hangende adapter de service niet vasthoudt. De poort die met
apparaatgegevens antwoordt, is de lidar. Een vaste poort (`"port": "COM7"`) wordt gebruikt zolang hij
bestaat; is hij er niet (na opnieuw inpluggen verschuiven de nummers), dan zoekt de service alsnog op
de andere poorten en meldt dat één keer in het log. De live view en het log noemen de poort die in
gebruik is. `--probe` zonder `--port` laat per poort zien wat erop zit.

## Een config per installatie

Zoals de TU Delft-wand `env.prod.json`, `env.scratch.json` en `env.scratch42.json` had, houdt een
profiel één lidar-config per installatie bij: `profiles/<profiel>/lidar.<installatie>.json`. Voor
Beeld & Geluid zijn dat

| installatie | wat | bestand |
|---|---|---|
| `42` | de bureau-opstelling: CTouch 42 inch met de lidar erbovenop | `lidar.42.json` |
| `etalage` | de etalage, productie | `lidar.etalage.json` (geometrie uit de tekening, nog niet ingemeten) |

Masker en referentie horen bij de installatie en liggen ernaast: `lidar.42.mask.json`,
`lidar.42.reference.json`. Alles staat in git: de kalibratie, de tikken waar hij uit komt en het
masker zijn meetresultaten die je bij een vervangen pc terug wilt hebben. Alleen de kopieën die elke
opgeslagen kalibratie achterlaat (`.bak-<tijd>`) niet.

**Welke installatie deze machine is** staat in `profiles/<profiel>/active.install`: één regel met de
naam, níét in git (zoals `config/active.env` op de wand). Zetten of bekijken:

```
tools/kiosk/set-install.ps1 -Profile profiles/beeldengeluid            # toont de huidige en wat er is
tools/kiosk/set-install.ps1 -Profile profiles/beeldengeluid -Install etalage
```

De service start met `--profile profiles/beeldengeluid` en zegt in zijn eerste logregel welke
installatie hij nam en waarom. Zonder `active.install` neemt hij de enige die er is; zijn er meer,
dan neemt hij `etalage` en waarschuwt (de wand nam op een onbekende machine ook prod: veiliger dan
een bureau-opstelling op een vreemde pc). `--install <naam>` wint van het bestand; `--config <pad>`
blijft bestaan voor een los bestand. Het kiosk-script start de service zodra het profiel een
`lidar.<installatie>.json` heeft.

## Ophangen en instellen

*Waar hieronder `lidar.json`, `lidar.mask.json` of `lidar.reference.json` staat, is dat het bestand van
de installatie: `lidar.42.json`, `lidar.42.mask.json`, enzovoort.*

Eenheden zijn millimeters in het scanvlak **zoals de bezoeker het ziet**: x naar rechts langs het
glas, y omlaag vanaf de sensor. Nooit sample-indices: de resolutie verandert met het toerental, een
millimeter niet.

1. **Waar is omlaag?** Start met `zeroAngleDeg: 0` en kijk in de live view (knop *overzicht*) waar de
   grond of de plint ligt. Wijs die met de muis aan en lees de lidarhoek af: dat is `zeroAngleDeg`.
2. **Draairichting.** Beweeg een hand rechts van de sensor. Verschijnt hij links in beeld, zet dan
   `clockwise` om. (`true` = de bovenkant van de sensor wijst naar de bezoeker.)
3. **Vlak uitlijnen.** De uitlijncontrole hieronder zegt binnen tien seconden of het vlak vrij is.
   De datasheet staat tot 1,5° scheefstand van het scanvlak toe: ruim 3 cm op 1,4 m. Schuif een
   kaartje langs een liniaal die haaks op het glas staat, op de vier hoeken van het scherm, en
   kijk wanneer het in de live view verschijnt. Stel de beugel bij tot alle vier gelijk
   zijn. Het vlak mag de kappen van regels en stijlen niet raken: die zouden als vaste blobs in
   beeld staan.
4. **Schermvlak.** Zet per scherm een `surface` met de `roi` van het BEELD (niet de behuizing), afgelezen
   in de live view. Zonder `calibration` loopt `u v` lineair over de roi; de tik-kalibratie
   hieronder maakt het precies.
5. **Toerental.** 600 rpm = 10 Hz en 0,1125° per punt; 1200 rpm = 20 Hz en 0,225°. Een tik wil het
   hoge toerental, een vingertop op 2 m de fijne hoek. Begin op 900 en beslis op opnamen
   (`--record`), niet op gevoel.

| Afstand | 10 Hz | 15 Hz | 20 Hz |
|---|---|---|---|
| 1,4 m | 2,7 mm | 4,1 mm | 5,5 mm |
| 1,9 m | 3,7 mm | 5,6 mm | 7,5 mm |

Horizontaal komt de positie uit de hoek (millimeters), verticaal uit de afstandsmeting
(specificatie ±30 mm, na middelen één à twee centimeter). Ontwerp de interface daarop: horizontaal
fijn, verticaal in banden.

## Uitlijncontrole: is het scanvlak vrij?

Binnen een schermvlak hoort het scanvlak alleen lucht te kruisen. Wat er omwenteling na
omwenteling terugkomt is het oppervlak zelf (de sensor hangt scheef en het vlak loopt het scherm of
het glas in) of iets dat in het vlak staat. Beide zetten aanraking stil uit, dus de service meet
het: per venster van `windowSeconds` telt hij de cellen van `cellMm` die in minstens `staticShare`
van de omwentelingen iets teruggaven.

| Oordeel | Wanneer | Betekenis |
|---|---|---|
| `clear` | minder dan `clearBelow` vaste punten per omwenteling | het vlak is vrij |
| `surface` | vaste cellen in minstens `spreadSectors` van 8 stroken over de breedte of de hoogte | waarschijnlijk raakt het vlak het oppervlak: sensor scheef |
| `objects` | vaste cellen op één plek | er staat iets in het vlak |

Gemeten, niet bedacht: op het bureau van 17-09-2026 stond de sensor scheef op een 42 inch scherm.
Dat gaf géén dichte band maar vlekken, want een glanzend scherm kaatst onder een scherpe hoek maar
hier en daar terug. Wel lagen die vlekken over de volle breedte, vanaf 30 cm onder de sensor, stabiel
en met gewone kwaliteit: een kwaliteitsdrempel had ze niet weggehaald. Die opname is de testfixture
`s3_tilted_plane_900rpm.bin`. Meerdere voorwerpen kunnen hetzelfde beeld geven, dus de melding zegt
"waarschijnlijk" en geeft de getallen: plaats, omvang, punten per omwenteling.

Waar je het ziet:

- **Live view**: een regel in de balk (groen "vlak vrij", rood met plaats en omvang) en de vaste
  cellen rood in beeld.
- **Log**: het eerste oordeel altijd, ook als het goed is; daarna alleen een verandering die twee
  vensters standhoudt, zodat een hand die even op het glas rust geen melding geeft.
- **Heartbeat**: `align` (clear, surface, objects, unknown) en `roi_static` (vaste punten per
  omwenteling).
- **Alarm** `lidar_blocked {instance, surface, what, returns}` als het vlak `alarmAfterSeconds`
  geblokkeerd blijft, één keer per episode. Zo merk je het ook als iemand later tegen de beugel stoot.

## Tik-kalibratie

De roi zegt waar het scherm ongeveer hangt; de kalibratie zegt waar een vinger het scanvlak kruist
als iemand een punt op het scherm aanwijst. Dat neemt alles in één keer mee: de afstand van het vlak
tot het glas, een sensor die niet precies boven het midden of niet precies recht hangt, een
gespiegelde montage.

1. Stop de kiosk (die staat altijd bovenop) en laat de lidar-service draaien.
2. Open `http://localhost:7410/calibrate` in een browser **op het scherm achter het glas** en kies
   Start. De pagina wordt schermvullend: de doelen staan dan op dezelfde plek als waar de Explorer
   ze zou tekenen.
3. **Handen weg**: de eerste twee seconden meet de service wat er vanzelf in beeld is. Dat wordt
   het masker (zie hieronder).
4. Raak elk doel aan door het glas en houd je vinger stil tot de ring vol is; haal hem daarna weg.
   Negen doelen, of vijf met `?points=5`.
5. Lees het resultaat: de **restfout** in millimeters (rms en grootste, per doel), de **gemeten
   beeldmaat** (klopt die met je scherm?) en de **draaiing** (zoveel staat `zeroAngleDeg` ernaast).
   Meer dan 20 mm rms of 40 mm op één doel is een tik naast het doel of een sensor die bewoog: doe
   het opnieuw.
6. Opslaan schrijft `calibration` en de bijbehorende `roi` in `lidar.json`, met een regel
   `_calibrated` (wanneer, hoe goed) en de vorige versie als `lidar.json.bak-<tijd>`, en het masker
   in `lidar.mask.json`. De service laadt het bestand vanzelf opnieuw.

**Waar de draaiing en de beeldmaat vandaan komen.** De fit is vrij: zes getallen, dus het beeld mag
in het scanvlak schuiven, draaien, in beide richtingen anders rekken en scheeftrekken. De hoeken
van het beeld (u, v = 0 of 1) worden daarmee teruggerekend naar millimeters. De **breedte** is de
lengte van de bovenrand, de **hoogte** die van de linkerrand. De **draaiing** is de richting van de
bovenrand ten opzichte van wat de lidar "horizontaal" noemt, dus de hoek tussen `zeroAngleDeg` en
de verticaal van het scherm: een verkeerd ingestelde nulhoek, een gedraaid gemonteerde lidar en een
scherm dat niet waterpas hangt zitten er samen in. De linkerrand geeft een tweede, onafhankelijke
schatting; omdat de fit mag scheeftrekken hoeven die twee niet gelijk te zijn, en hun verschil is
een maat voor de ruis. Bij elke hoek staat wat negen tikken kunnen weten (één standaardafwijking,
uit de restfout en de spreiding van de doelen): bij 6 mm rms ongeveer 0,4° over de breedte en 0,7°
over de hoogte. De kalibratie compenseert de draaiing zelf volledig; `zeroAngleDeg` bijstellen is
alleen nodig als de `roi`-rechthoek of de live view er scheef van wordt.

Staat bij het schermvlak `pictureMm` (de echte beeldmaat, zelf gemeten), dan zegt het resultaat
ook hoeveel procent de gemeten maat ernaast zit, hoe goed de tikken als **star** geheel op het
echte beeld passen (draaien en schuiven, niet rekken), en of een **vaste afstandsfout van de
lidar** de afwijking verklaart. Dat laatste is wat je ziet als de lidar dicht op het scherm zit: een
lidar die 10 mm te ver meet schuift elke tik 10 mm verder weg langs zijn eigen kijklijn, en op 0,4
tot 0,7 m is dat een beeld dat 2% te breed meet, in de bovenste rij breder dan in de onderste,
terwijl de hoogte in het midden klopt. De S3 belooft ±30 mm, dus zo'n fout valt binnen de
specificatie. In de etalage, op 1,4 tot 2,1 m, is dezelfde 10 mm minder dan een procent. De
schatting uit negen tikken is ruw (± 4 mm); hij wordt alleen genoemd als hij de restfout merkbaar
verkleint. De tikken zelf staan na het opslaan als `_taps` in `lidar.json`.

**Na een kalibratie is het schermvlak het beeld zelf**, niet de `roi`. De `roi` is dan alleen nog
de rechte rechthoek om een beeld dat een beetje gedraaid kan hangen, en bij de hoeken steekt die
rechthoek buiten het beeld: gemeten op 17-09-2026 bij 1,5° draaiing 26 mm, genoeg om de voet van
de monitor (25 mm onder het beeld) voor een vinger aan te zien. Een punt telt als het volgens de
kalibratie op het beeld ligt (0 ≤ u, v ≤ 1); zonder kalibratie geldt de `roi`.

Tijdens een sessie neemt het schermvlak ook aanrakingen tot `marginMm` buiten zijn roi aan (de roi
is een van de dingen die gevonden worden) en stuurt het geen pointers naar de Explorer. Wat er al
was toen het doel verscheen, wat vastzit en wat op een ander scherm gebeurt, telt niet mee.

**Stilhouden, met de ruis van de sensor erbij.** Wat er met een vinger op een doel gebeurt:

1. De eerste `settleScans` (4) omwentelingen worden gezien maar niet gemeten: de vinger zoekt dan
   nog zijn plek op het doel. De ring begint pas daarna.
2. Daarna schuift een venster van de laatste `holdScans` (16, bij 15 Hz ruim een seconde) mee, en
   bij elke omwenteling wordt opnieuw gekeken. Het doel telt zodra het venster vol is, minstens
   `steadyShare` ervan (0,85 = 14 van de 16) binnen `stableMm` van de mediaan ligt, en de vinger niet
   meer onderweg is: de nieuwere helft van het venster mag niet meer dan een halve `stableMm` van de
   oudere helft af liggen. Dat laatste is nodig omdat een vinger die langzaam doorschuift (3 mm per
   omwenteling) ook "bij elkaar" ligt.
3. De plek die bewaard wordt is de mediaan van de omwentelingen die bij elkaar lagen; wat
   afdwaalde (de aanloop, een spiegeling, een trilling) doet niet mee. De mediaan en niet het
   gemiddelde: de omwentelingen van een vinger die nog naar zijn plek glijdt wijken allemaal naar
   dezelfde kant af.

Op de TU Delft-wand zwierf een stilliggende vinger ongeveer 26 mm, vandaar `stableMm` 30 en niet
20. De ring loopt mee met hoeveel omwentelingen bij elkaar liggen en krimpt weer onder een vinger
die beweegt. Raakt de tracker de vinger even kwijt en vindt hij hem onder een nieuw nummer terug op
dezelfde plek, dan loopt het stilhouden door. Het resultaat toont per doel de **ruis**: hoeveel de
meting tijdens het stilhouden rond de bewaarde plek zwierf (rms), en uit hoeveel omwentelingen de
plek komt. Een doel met veel ruis naast doelen met weinig is een plek waar de lidar het moeilijk
heeft (een rand, een spiegeling), geen slordige tik.

**Je ziet wat de lidar ziet.** De kalibratiepagina tekent de detectie live over het scherm, op de
plaats die het schermvlak vandaag aan elk punt geeft (roi of bestaande kalibratie; buiten het scherm
plakt het tegen de rand): blauw = punten in het vlak, grijs = punten in het masker, paars kruis =
weggelaten spiegeling, stippelring = groepje dat geen vinger is (met de reden: te weinig punten, te
smal, te breed), oranje ring = vinger, witte ring = gevolgd spoor met zijn nummer en wat ermee
gebeurt (telt niet mee, nog niet bevestigd, wordt gemeten). Onderin staat het in woorden, met de
teller van het stilhouden. Reageert een doel niet, dan lees je daar af of de vinger niet gezien
wordt, wel gezien maar afgewezen, of gezien maar onrustig.

**Het masker.** Juist die verruimde rand haalt dingen binnen die geen vinger zijn: een schermrand,
een verhoging, een kabel. Flikkert zo'n voorwerp, dan vindt de tracker het telkens opnieuw onder een
nieuw nummer, en dat ging door voor "een vinger die er net nog niet was": de kalibratie liep dan in
haar eentje alle doelen af (gemeld 17-09-2026, en terug te zien in de test met die naam). Daarom
begint elke sessie met `maskSeconds` handen weg. Cellen van `maskCellMm` die in minstens
`maskShare` van die omwentelingen iets teruggaven, ook als het maar af en toe was, worden met hun
buurcellen gemaskeerd. Gemaskeerde punten bereiken de tracker niet eens, zodat een vinger vlak naast
een gemaskeerde rand een vinger blijft in plaats van met die rand tot één brede blob te versmelten.
Is meer dan `maxMaskedShare` van het vlak gemaskeerd, dan is het scanvlak niet vrij en stopt de
sessie met die mededeling: eerst vrijmaken (de uitlijnregel in de live view wijst aan waar).

**Het masker blijft.** Wat in die handen-weg-fase vanzelf terugkwam staat er na de kalibratie nog
steeds: de voet van een monitor 25 mm onder het beeld, de kap van een regel. Opslaan schrijft de
gemaskeerde cellen daarom in `lidar.mask.json` naast `lidar.json`, en vanaf dat moment laat de
service ze ook in gewoon bedrijf buiten de detectie (en buiten de uitlijncontrole: een bekend
voorwerp hoeft niet elke tien seconden gemeld te worden; iets nieuws wel). De live view tekent de
weggelaten punten donkergrijs en zegt hoeveel het er zijn; het log noemt bij de start per
schermvlak het aantal cellen en het aandeel van het beeld. Bewust niet vanzelf lerend: een masker
dat ongemerkt groeit verbergt een sensor die langzaam naar het glas zakt. Een nieuwe kalibratie
vervangt het masker; het bestand weggooien en herstarten zet het uit.

Twee kleinere sloten op dezelfde deur: een nieuw doel neemt de eerste `armSeconds` niets aan
(niemand is zo snel, een flikkering wel), en een vinger binnen `minSeparationMm` van de plek waar al
een doel genomen is telt niet. Dat laatste vangt de vinger die even loskomt en op dezelfde plek
weer neerkomt terwijl je het volgende doel zoekt; de pagina zegt het dan. De oplossing is een
kleinste-kwadraten-fit van `u = a·x + b·y + c`, `v = d·x + e·y + f`.

## Bereikproef: wie kan waar bij?

`http://localhost:<view-poort>/trial` (ook bereikbaar vanaf de live view). Het meetinstrument bij de vraag
uit `docs/beeldengeluid-etalage-bereik-gebaren.md`: het beeld hangt op 1,5 tot 2,0 m en ieders
comfortabele zone ligt eronder; dat is berekend, dit meet het.

Zet het venster op het scherm achter het glas, vul een **code** in (geen naam), de **lengte** van de
deelnemer en hoe hoog de **onderrand van het beeld** boven de vloer hangt, en kies het raster (standaard
4 rijen x 5 kolommen, tot 8 % van de rand). Na Start verschijnen de doelen een voor een in een volgorde
die per deelnemer verschilt. De deelnemer tikt; **spatie** = kan er niet bij, **Esc** = stoppen; na 8 s
zonder aanraking telt een doel als niet aangeraakt. Zolang de proef loopt is het schermvlak stil voor de
Explorer, net als bij een kalibratie; sluit iemand de pagina, dan komt het vlak na tien seconden vanzelf
terug.

Per doel wordt vastgelegd: de hoogte boven de vloer, raak (binnen 60 mm) / ernaast / niet aangeraakt /
buiten bereik, de tijd van het tekenen van het doel tot de aanraking (op de klok van de service), en de
fout in millimeters, gemeten in het scanvlak en dus ook goed bij een beeld dat iets gedraaid hangt. De
tijd bevat de vertraging van de lidar zelf (de down komt een tot twee omwentelingen na de aanraking):
vergelijk tijden daarom tussen hoogtes en mensen, niet met een stopwatch.

De uitkomst staat als tabel per band van 10 cm op het scherm en komt als `trial-<tijd>-<code>.jsonl` in
`trials/` naast de config (niet in git). Alles naast elkaar, met een csv voor Excel:

    python tools/trial_report.py profiles/beeldengeluid/trials --csv bereik.csv

Voor de **eerste-poging-proef** (wat probeert iemand als eerste, hoe lang duurt het, wat gaat per
ongeluk) staat `tools/osc_record.py` tussen de sensoren en de Explorer: het neemt alle OSC op met de
markeringen van de proefleider (toets 1-9 = taak begint, s = gelukt, f = opgegeven, x = per ongeluk) en
`tools/osc_report.py` maakt er de tabel van.

## Referentie: hangt de sensor nog waar hij hing?

Een kalibratie is zo goed als de stand waarin hij gemaakt is. Stoot iemand tegen de beugel of laat
een schroef los, dan valt elke tik naast zijn doel zonder dat er iets zichtbaar mis is (op de TU
Delft-wand zat de transformatie wekenlang 40 cm ernaast). De lidar ziet meer dan het scherm: het
kozijn, de plint, de bestrating, muren. Die vaste wereld buiten de schermvlakken is de maat.

- **Vastleggen.** Een opgeslagen tik-kalibratie legt de referentie vanzelf vast; met de knop
  *referentie vastleggen* in de live view kan het ook los. Het eerstvolgende venster van
  `windowSeconds` wordt `lidar.reference.json` naast `lidar.json`: per hoekbin van `binDeg` de
  mediaan van wat stilstond (spreiding binnen `maxSpreadMm`, aanwezig in `minShare` van de
  omwentelingen). Wat in of vlak bij een schermvlak ligt telt niet mee: dat zijn handen.
- **Vergelijken.** Elk venster wordt over de referentie gelegd; de draaiing en verschuiving die het
  beste passen zeggen waar de sensor heen is. Punt-naar-lijn, niet punt-naar-punt: een sensor die
  draait laat elk punt lángs zijn wand schuiven, en dan ligt er altijd wel een referentiepunt
  dichtbij (gemeten: 0,2° werd zo als 0,03° gelezen).
- **Oordeel in millimeters op het scherm.** Draaiing en verschuiving worden omgerekend naar hoe ver
  een tik op een schermvlak ernaast valt; boven `toleranceMm` heet de sensor verschoven. Eén getal
  dat ertoe doet, en een scherm dat verder weg hangt is vanzelf gevoeliger voor draaiing.
- **Wat er verandert mag veranderen.** Een doos die erbij komt verlaagt alleen het herkende aandeel.
  Zakt dat onder `minMatch`, dan is de omgeving niet meer te herkennen: de sensor is ver verschoven
  of er staat iets groots voor. Ook dat is een melding.

De referentie staat in het eigen hoekstelsel van de sensor. `zeroAngleDeg` of `clockwise` aanpassen
maakt hem dus niet ongeldig; alleen een sensor die echt beweegt doet dat.

Waar je het ziet: in de live view (groen "sensor op zijn plek (2 mm)", rood met graden en
millimeters, en de referentiepunten groen door de scan heen), in het log (eerste oordeel altijd,
een verandering na twee vensters), in de heartbeat (`ref`: none, ok, moved, lost en `ref_mm`) en als
alarm `lidar_moved {instance, what, touch_mm, rot_deg, dx_mm, dy_mm}` na `alarmAfterSeconds`.

Getoetst op echte data: twee opnamen van hetzelfde bureau geven 1 tot 4 mm (ruis is geen
verschuiving), en een opname waarin de starthoeken 2° zijn verdraaid wordt als 1,98° gemeten, door
de hele service heen tot en met het alarm. Een draaiing om de as van de sensor is zo exact na te
bootsen; een verschuiving langs de beugel is alleen synthetisch getoetst.

## Instellingen aanpassen terwijl hij draait

`lidar.json` wordt opnieuw gelezen zodra het bestand verandert: schermvlakken, tracker-, uitlijn-,
kalibratie- en referentiewaarden gelden meteen. `port`, `baud`, `scanMode`, `rpm`, `view.port`, `telemetry` en
`instance` worden alleen bij de start gelezen; de service zegt het als je die wijzigt. Een bestand
dat niet laadt (verkeerd schema, typefout) wordt geweigerd en de lopende waarden blijven staan.

## Hoe een vinger een pointer wordt

Punten binnen een schermvlak (verder dan `minRangeMm` van de sensor) → spiegelingen eruit → naburige
punten (tot `clusterGapMm`) vormen een blob → te smal of te weinig punten is een regendruppel, breder
dan `maxWidthMm` is een arm of een tas (geteld, nooit een pointer) → een blob die `confirmScans`
omwentelingen blijft wordt `down` (een hand met `confirmPointsFast` punten meteen) → `move` bij elke
omwenteling → `up` na `releaseScans` gemiste omwentelingen. De live view toont ook wat afviel: paarse
kruisjes voor spiegelingen, een stippelring met de reden voor een afgewezen groepje.

**Dichtstbij wint** (de methode van de verticale lidar op de TU Delft-wand, `vert_nearest_filter`).
Een vinger op glas of voor een glanzend scherm brengt spookpunten mee, en die liggen altijd VERDER
van de sensor dan de vinger zelf: daar spreidde een vinger ongeveer 15 mm in afstand en begon de
eerste groep spiegelingen 90 mm erachter. Een lidar kijkt niet door een vinger heen, dus een punt
dat vlak naast een dichterbij object ligt (binnen `shadowWidthMm` dwars op de kijkrichting) en meer
dan `nearBandMm` erachter, kan geen tweede vinger zijn en valt af. Dat houdt meerdere vingers naast
elkaar heel (de TU-versie liet alleen het ene dichtstbijzijnde object door) en voorkomt dat een
spookpunt tússen de punten van een vinger die vinger in tweeën knipt. Drie details:

- Eén los punt dichtbij telt niet als object: een glinstering zonder buur mag de vinger erachter
  niet wegvagen. Een object is minstens twee punten op ongeveer dezelfde afstand naast elkaar.
- De plek van een blob is het zwaartepunt van zijn punten het dichtst bij de sensor (binnen de
  halve `nearBandMm`), niet het midden van alles wat door het vlak steekt: van een hand die van
  onderaf komt is dat de vingertop. De knokkels die volgen zijn geen tweede pointer.
- Wat dichterbij dan `minRangeMm` (30) antwoordt is geen vinger. De 50 mm van de TU-wand is het
  *blind range* van de S2 die daar hing. De S3 heeft dat niet: volgens zijn datasheet meet hij ook
  onder 0,05 m ("for reference only", de nauwkeurigheid is pas vanaf 50 mm gegarandeerd). Wat bij
  de S3 niet echt kan zijn is wat binnen zijn eigen behuizing valt: 55,6 mm breed, dus 27,8 mm
  vanaf de as. 30 mm ligt daar net buiten; zet 50 als je alleen binnen de garantie wilt meten.

**De breedte schaalt mee met de afstand.** Elk punt staat voor één stapje van de omwenteling, en dat
stapje is op afstand breder: `afstand × hoekstap`. De breedte van een groepje is daarom "van het
eerste tot het laatste punt, plus één stapje op die afstand". Zonder dat stapje mat een vinger die
op 0,75 m in twee punten gezien wordt 2 mm en werd hij als te smal geweigerd, terwijl dezelfde
vinger dichtbij, in twintig punten, gewoon 15 mm mat (gemeld 17-09-2026; dezelfde klif als bij de
horizontale lidar van de TU Delft-wand, waar een mens van 58 cm op 3,5 m uit vijf samples nog
15 cm mat, 2 mm boven de drempel). `minWidthMm` is zo overal dezelfde fysieke maat. `minPoints`
blijft een aantal: één punt is nergens een object, dat is de ruisdrempel en geen maat.

| afstand | 600 rpm (0,1125°) | 900 rpm (0,17°) | 1200 rpm (0,225°) |
|---|---|---|---|
| 0,3 m | 0,6 mm per punt | 0,9 | 1,2 |
| 0,75 m (hoek bureauscherm) | 1,5 | 2,2 | 2,9 |
| 1,4 m (bovenrand etalagescherm) | 2,7 | 4,2 | 5,5 |
| 2,1 m (verste hoek, twee schermen) | 4,1 | 6,2 | 8,2 |

Een vinger van 15 mm geeft op 2,1 m bij 1200 rpm dus hooguit twee punten, en staat hij net tussen
twee stralen, één: dan is hij die omwenteling geen object. Dat is de prijs van de snelle
omwenteling; een verre hoek wil de fijnere hoekstap (600 of 900 rpm). `confirmPointsFast` is
bewust een aantal gebleven (veel punten is veel bewijs): ver weg haalt een vinger dat nooit en
duurt `down` dus altijd `confirmScans` omwentelingen.

`shadowWidthMm` 0 zet de regel uit. Prijs: een hand recht onder een andere hand (binnen die breedte)
wordt niet gezien; dat kon de lidar toch al nauwelijks. Twee dingen zijn verder specifiek voor een
lidar:

- **Deadband** (`moveDeadbandMm`): de gemelde positie blijft staan tot de vinger echt bewogen heeft.
  De afstandsruis zou anders van elke tik een sleepbeweging maken.
- **Vast** (`stuckSeconds`): wat zo lang niet beweegt is een voorwerp (een blad, een sticker), geen
  bezoeker. Het wordt losgelaten en genegeerd tot het uit het vlak is.

Aanraking is bewust NIET gekoppeld aan aanwezigheid uit radar of camera: een gemiste detectie daar
mag de aanraking niet stil uitschakelen.

## Tussen de omwentelingen: een sleep die niet hapert, een veeg die uitloopt

De lidar ziet een vinger één keer per omwenteling: 10 keer per seconde bij 600 rpm, 15 bij 900. Een
scherm tekent 60 keer per seconde. Zonder meer wordt een sleep dus een trapje: bij 300 mm/s verspringt
het beeld elke tiende seconde 3 cm. En er was een tweede, stiller gevolg: **een veeg liep nooit uit.**
De tracker meldt het loslaten pas als hij de vinger `releaseScans` + 1 omwentelingen gemist heeft
(0,2 tot 0,3 s), en de Explorer maakt alleen een uitloop als de laatste beweging minder dan 0,1 s
voor het loslaten kwam. Die was er dan allang niet meer.

De stroom (`Stream.fs`) zit tussen de tracker en OSC en lost beide op, voor elke afnemer tegelijk:

- hij trekt een lijn door de laatste twee metingen en stuurt daarlangs `rateHz` moves per seconde;
  down en up gaan door zoals ze komen;
- een meting die niet op de oude lijn ligt (de vinger versnelt of draait) geeft geen sprong: het
  verschil vloeit in `blendMs` weg;
- **een vinger die verdwijnt houdt zijn koers** tot de tracker de up meldt. De afnemer ziet dus tot
  het eind bewegingen en kan er zijn uitloop uit halen; de up komt op de plek waar de pointer het
  laatst getoond is, zodat er bij het loslaten niets verspringt;
- een tik blijft een tik: geen enkele move, de up waar de down was;
- een pointer die niemand meer meet (zijn schermvlak werd stil voor een kalibratie) wordt na een
  seconde losgelaten.

`delayScans` is de afweging, hier bij 10 omwentelingen per seconde en een vinger van 300 mm/s:

| `delayScans` | wat het doet | achter de vinger | schiet door bij stoppen |
|---|---|---|---|
| 1 | glijdt tussen de laatste twee metingen | 3 cm | niet |
| 0,5 (standaard) | half ertussen, half vooruit | 1,5 cm | hooguit 1,5 cm, komt terug |
| 0 | loopt vooruit op de laatste meting | niets, zolang hij gelijkmatig beweegt | hooguit 3 cm, komt terug |

Dat komt bovenop de vertraging die er al is (de leeftijd van de meting, de afvlakking van de tracker).
`rateHz: 0` zet de stroom uit: dan gaat er één move per omwenteling uit, zoals gemeten. Alle drie de
waarden worden bij elke herlaad gelezen, dus afstellen kan met een vinger op het glas.

**Proberen bij 600 rpm** (de situatie van vier schermen, waar de onderste rij op 2,0 tot 2,7 m ligt):
zet `rpm` op 600 (herstart nodig), sleep de tijdlijn, en wissel `rateHz` tussen 0 en 60. Kijk daarna
naar `tracker.releaseScans`: twee omwentelingen wachten is bij 10 Hz drie tienden van een seconde
tussen loslaten en de up, en de Explorer telt iets alleen als tik als down en up binnen een halve
seconde vallen (na 0,6 s wordt het lang indrukken). Met `releaseScans: 1` is dat 0,2 s; de prijs is
dat één gemiste omwenteling een sleep afbreekt.

## Wat de service over zichzelf meldt

Met `"telemetry": "<map>"` (een relatief pad telt vanaf `lidar.json`, niet vanaf de map waaruit de
service gestart is; `"telemetry"` naast een profiel is dus dezelfde map die het kiosk-script de
Explorer geeft) schrijft hij elke minuut een heartbeat in het monitoring-contract
(`docs/monitoring-contract.md`), instantie `lidar`: `status` (streaming, connecting, noport, silent),
`scan_hz` (gemeten, niet ingesteld), `points`, `crc_err`, `reconnects`, `pointers`, `touches`,
`align`, `roi_static`, `ref`, `ref_mm`, `uptime_s`, `mem_mb`, `handles`. Wie langer dan een minuut niet streamt
geeft het alarm `sensor_dead`; een geblokkeerd scanvlak geeft `lidar_blocked`, een verschoven sensor
`lidar_moved`. De geheugenregel van de Monitor bewaakt `mem_mb` vanzelf.

Bevindingen op de echte S3 die in de code zitten:

- Het toerentalcommando (0xA8) werkt alleen NA de scanstart; de scanstart zet de motor terug op
  600 rpm. De service logt na 30 omwentelingen wat hij meet en waarschuwt bij meer dan 10% afwijking.
- UltraDense geeft een kwaliteit per punt (8 tot 90 op een bureau), DenseBoost een constante.
  UltraDense kost 86 kB/s tegen 68 kB/s; over USB maakt dat niet uit.

## Testen zonder lidar

`dotnet test src/CollectionKit.Lidar.Tests` draait de decoder op twee opnamen van de S3
(`fixtures/`, midden uit een opname geknipt zodat de framer zelf sync moet vinden): omwentelingen,
hoekvolgorde, chunk-onafhankelijkheid, herstel na een omgevallen bit en dertien verloren bytes, en
de kruisvergelijking tussen beide coderingen. Tracker, geometrie, OSC en config zijn puur en worden
direct getoetst. `--replay` speelt elke opname af door de volledige service.

## Nog niet

- Bijsturen in plaats van alleen melden: de gemeten draaiing en verschuiving op de punten toepassen
  zodat aanraking blijft kloppen tot iemand de sensor terugzet (bewust nog niet: eerst zien hoe
  betrouwbaar de meting op locatie is).
- De draadloze variant: XIAO ESP32 als brug of als decoderende node (UDP per omwenteling).
- Een soak-run op de kiosk-pc met de Monitor erbij (geheugen, handles, herverbindingen).
