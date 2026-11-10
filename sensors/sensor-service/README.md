# sensor-service — camera + radar → intents → OSC

Python service that turns a webcam (MediaPipe hands/gestures) and an HLK-LD2450 24 GHz radar into
the OSC streams TouchDesigner and the conductor consume (contract v0.2, see
`src/Renderers.TD/contract.md`). Frames never leave the process: only skeleton coordinates,
cursor positions and intents are emitted — no video is stored or sent.

```
webcam ──► capture ──► MediaPipe (hands / gestures) ──► IntentEngine ──┐
                                                                       ├──► OSC 7401 ──► TouchDesigner
LD2450 ──► ld2450 (serial) ──► Engagement (zones, lock, fallback) ─────┘        (and the .NET conductor)
```

## Run

```powershell
cd sensors\sensor-service
.\run.ps1                       # webcam 0, preview window, OSC → 127.0.0.1:7401
.\run.ps1 --camera 1 --radar COM4
.\run.ps1 --camera C:\clips\test.mp4 --no-preview     # any video file works as a source
.\run.ps1 --engine off --radar COM4                   # radar only
```

First run creates `.venv`, installs requirements and downloads the MediaPipe model (~8 MB) into
`models/`. Any UVC webcam works; a 720p60 camera gives the nicest cursor. Preview keys:
`q` quit · `m` toggle mirror · `b` set the interaction box from the hand(s) in view · `r` reset box.

Set-up tips (learned on the first live test, Logitech C920): put the camera at **eye level, ~1 m
away, facing the visitor** — a camera looking down from above leaves the hands at the bottom edge,
which flickers and pins the cursor to v≈1. Windows may enumerate several cameras (index 0 was a
different webcam here; the C920 was `--camera 1`) — the log line `camera N via dshow … (MJPG)`
tells you which one you got and whether MJPEG (30/60 fps) is active. Calibrate the box with `b`
holding both hands at the corners of a comfortable, small sweep.

Watch what TouchDesigner would receive: run the service with `--osc-port 7401,7405` (it sends to
both) and `.\.venv\Scripts\python tools\osc_monitor.py --port 7405` next to it — two programs
cannot share port 7401 on one PC, so never point the monitor at the port TD listens on.

The .NET Explorer is a consumer too: `CollectionKit.Explorer --profile … --osc-port 7401 [--osc-log]`
(or renderer `"oscPort"` in the profile) maps the intents onto the same journey the mouse drives —
select = tap at the cursor, drag = pan, two-hand zoom = camera zoom, swipe = page pan, `/engage/state`
gates attract mode — and draws the hand cursors with the dwell ring. The radar's `/engage/lateral`
and `/engage/proximity` drive a presence layer: the view leans a little towards where the visitor
stands and comes slightly closer as they approach (≤ 90 px / 6 %; the presence settles over renderer `"presenceDamping"` seconds, default 1.5, so a radar that wanders a few cm does not move the glow, the focus line or the lean), a warm glow
marks their place along the bottom edge, and an attract card folds away when someone walks up. Without hardware,
`.\.venv\Scripts\python tools\osc_demo_sequence.py --port 7401` replays a scripted visitor
(engage → sweep → dwell-select → drag → zoom → swipe → idle); `--osc-log` shows each mapping.

The service switches "quick edit" off on its own console window at start: a click in a Windows
console otherwise freezes the process until a key is pressed, and a frozen service is a demo without
presence (the lidar service does the same).

Radar quick test (no camera, no TD): `.\.venv\Scripts\python tools\radar_test.py --list` shows the
serial ports; `... --port COM4` draws the LD2450 targets as a live top view in the terminal.
Wiring: radar 5V→5V, GND→GND, radar TX→adapter RX, radar RX→adapter TX (3.3 V TTL, 256000 baud).

Radar **analysis** (raw data straight from the UART, no Bluetooth/app in between):
`tools\radar_view.py --port COM4 [--record run.csv]` — top view with the raw targets as blobs (ring
= the module's per-target resolution field), 6 s trails, a white ring for the polar-smoothed
position, and per-target jitter statistics over the last 2 s split into **range sd** and **bearing sd**
(the LD2450's range is precise, its bearing is not — see below). Keys: `s` smoothing overlay, `c`
clear trails, `r` record CSV, `1`/`2` switch the radar to single-/multi-target tracking, `m` mirror.
`--replay run.csv` plays a recording back without a radar. `tools\radar_config.py --port COM4
--query | --single | --multi | --bluetooth off` configures the module (firmware V2.04 tested).

Note: the LD2450 firmware exposes **no raw detections** (no point cloud), only its own tracker's
output (≤ 3 targets at 10 Hz); "raw" here means that stream unfiltered. Range comes from the FMCW
sweep and is stable; bearing comes from phase comparison over just three RX antennas and wobbles by
several degrees, more through glass. `radar_filter.PolarSmoother` damps bearing harder than range.

## Camera+radar fusion

When both `--camera` and `--radar` are given, the service fuses them (disable with `--no-fusion`):
MediaPipe pose (lite, ~9 ms/frame) gives each person's **bearing** from the torso centre at camera
rate and sub-degree precision; the radar keeps supplying the **range**. Camera persons are matched
to radar slots by bearing (gate `--fusion-gate`, default 20°; mounting misalignment corrected with
`--fusion-offset`). Matched slots emit the camera bearing + radar range on the existing
`/person/{i}/pos` addresses — TD sees the same contract, only steadier and faster. Unmatched radar
slots fall back to the polar-smoothed radar position. Camera and radar must be mounted close
together and face the same way.

Assess it visually: `tools\radar_view.py --port COM4 --camera 1` — green rays = camera bearings,
green ring = fused position, coloured blob = raw radar, white ring = polar-smoothed radar, plus a
FUSED line in the stats panel comparing bearing sd against the raw value.

## Radar array: position from ranges only

The September 2026 trial showed the LD2450's bearing is unusable for position (it sticks near
straight ahead for a person up to ~40° aside, whatever the firmware), while its range is right to a
few centimetres. Two radars a baseline apart give the position from their two ranges:

```powershell
.\run.ps1 --engine off --radar-array "COM21:0,0;COM22:1.56,0"      # radar only, two LD2450s 1.56 m apart
.\run.ps1 --camera 1 --radar-array "COM21:0,0;COM22:1.56,0"        # with hands (and camera bearing fusion)
```

Each radar gets `port:x,y` in metres on one line, all looking forward (+y); the output frame is
centred between them, so `/person/{i}/pos`, `/engage/*` and the engagement zone work as with one
radar. `collectionkit_sensors/range_array.py` pairs the targets of the radars whose ranges meet in
a point in front (scored on range misfit, radial-speed agreement and track continuity), keeps each
person in a fixed slot 0-2 and One-Euro smooths it; someone seen by one radar only falls back to
that radar's own position. Measured (indoors, 1.56 m apart): ~6 cm sideways wander and 1-4 cm forward
at 1.5-2.5 m; at 4 m ~28 cm and at 6 m ~1 m sideways, because the sideways error grows with
distance/baseline: put the radars further apart for a deeper zone. A third radar between the two
added nothing. Use a powered USB hub: three CH340s on a bus-powered hub dropped out together.

### As a service beside the Explorer

`collectionkit_sensors/radar_service.py` runs the array on its own, like `src/CollectionKit.Lidar`:

```powershell
.\.venv\Scripts\python -m collectionkit_sensors.radar_service --list                 # radar ID (MAC) per COM port
Copy-Item radar.example.json ..\..\profiles\<profile>\radar.<installation>.json      # fill in IDs and x
.\.venv\Scripts\python -m collectionkit_sensors.radar_service --profile ..\..\profiles\<profile>
```

- **Radars by ID**: each LD2450 answers with its own MAC (`ec:e6:89:71:5b:c1`); the config names them
  by it, so a new COM number after a re-plug does not matter (`port` is only a fallback). A radar
  that falls silent is looked up again by its ID every 10 s; the other keeps giving presence.
- **Installation** as the lidar: `radar.<installation>.json` per installation in the profile, which
  one this machine is in `active.install` (`tools/kiosk/set-install.ps1`), `--install` wins.
- **Output**: `/person/{i}/pos|present`, `/engage/*` and `/sensors/heartbeat` to `osc` (default
  `127.0.0.1:7401`, the Explorer's port: start it with `--osc-port 7401` or renderer `"oscPort"`).
- **Health**: `telemetry-radar-<date>.jsonl` heartbeat every 60 s (radars alive, ports, reconnects,
  persons, state) and a `sensor_dead` alarm once per episode after 60 s of silence, in the
  telemetry folder (`--telemetry`; the kiosk passes the profile's).
- **Live view**: `http://localhost:7411/`: each radar's raw targets with their range arcs, the
  people found (white ring; red = the engaged user), the engagement zone; for chasing ghosts.
- **Kiosk**: `tools/kiosk/run-kiosk.ps1` starts it when the profile has a `radar.*.json` (log in
  `<profile>/radar.log`).

## Simuleren zonder radars

Voor een demo of een test zonder hardware zet `--simulate` mensen in de plattegrond in plaats van
LD2450's. De simulator zit precies waar de radars zitten: elke geconfigureerde radar krijgt een
`SimReader` met dezelfde `latest()` als de echte lezer, die de mensen als doelen in het eigen frame
meldt, op 11 frames per seconde. De ruis van de LD2450 (2,5 cm in de afstand, 2 graden in de
peiling, 2 % uitval) staat standaard **uit**, zodat een demo exact doet wat je sleept; de knop
**ruis** op de bedieningspagina zet hem aan (`--sim-noise 1` = aan vanaf de start, `0.5` = de
helft). Alles erna is de echte dienst: range-array,
engagement, OSC-contract, live view. De Explorer ziet dus wat hij met radars ziet.

```powershell
.\.venv\Scripts\python -m collectionkit_sensors.radar_service --profile ..\..\profiles\<profile> --simulate stop
.\.venv\Scripts\python -m collectionkit_sensors.radar_service --profile ..\..\profiles\<profile> --simulate            # alleen de live view
.\.venv\Scripts\python -m collectionkit_sensors.radar_service --profile ..\..\profiles\<profile> --simulate loop.json
```

- **Bedieningspagina** (`http://localhost:7412/sim`; in simulatie wijkt de live view uit naar 7412
  zodat een echte radar-service op 7411 kan blijven draaien): links de radar, rechts de lidar,
  elk met een eigen schakelaar.
  *Radar*: **simulatie** = één persoon die je in de plattegrond sleept, met de knop "aanwezig"
  (uit = weg of buiten bereik, ook met de spatiebalk); **echt signaal** = de echte radar-service
  stuurt zelf naar de Explorer en de pagina toont wat die ziet (personen, engage, lateral,
  proximity, gelezen uit haar live view, `--sim-radar`, standaard `http://127.0.0.1:7411/state`);
  **uit** = niemand, geen radarberichten. Bij elke wisseling zet de simulator de Explorer eerst
  terug op idle (`/engage/state idle`, `/engage/user -1`, `/person/i/present 0`).
  *Lidar*: **simulatie** = sleep een vinger over het schermvlak rechts (`/pointer/down` waar hij
  landt, elke 0,1 s een `/pointer/move`, `/pointer/up` bij loslaten), of laat de radar-persoon de
  roze band vlak vóór het glas in lopen (standaard 0,30 m: dan een aanraking op u = lateral, v van
  de schuif); **echt signaal** = de echte lidar-service stuurt zelf, haar aanrakingen worden
  gelezen uit haar live view (`--sim-lidar`, standaard `http://localhost:7410/state.json`) en op
  het schermvlak getekend met u, v en de status van de lidar.
  Voor scripts: `POST /sim/control` `{"present", "x", "y", "v", "band"}`, `POST /sim/finger`
  `{"u", "v"}` (`u: null` = loslaten), `POST /sim/mode` `{"radar": "sim"|"real"|"off", "lidar": "sim"|"real"}`.
- **Engaged binnen een meter**: `zone.engageWithin` in de radarconfig (standaard 1,0 m; 0 = uit):
  wie dichter bij het glas staat is meteen `engaged`, verder weg pas na een halve seconde stilstaan.
  De bedieningspagina tekent die afstand als groene stippellijn.
- **Scenario's** (ze lussen, met 1,5 s pauze): `passerby` loopt langs, `stop` loopt aan, staat 4 s
  stil in de zone en loopt door, `approach` staat op 2,4 m en komt tot 0,8 m, `two` twee mensen
  door elkaar. Een eigen scenario is een JSON: `{"loop": true, "persons": [{"name": "A", "path":
  [[t, x, y], ...]}]}`, t in seconden, x en y in meters in het uitvoerframe (x 0 = midden tussen de
  radars, y = afstand tot de radarlijn), rechte lijnen tussen de punten.
- **Live view** (`http://localhost:7411/`) is in de simulatie de bediening: klik = persoon erbij,
  slepen = verplaatsen (de snelheid volgt uit de beweging, stilstaan is stilstaan), dubbelklik =
  weg, `c` = iedereen weg, `1`-`4` = scenario, `0` = scenario uit, spatie = pauze. Gele stippellijn
  = handmatige persoon, groene = uit het scenario; wat de radars ervan maken staat er gewoon
  omheen. Zelf sturen: `POST /sim/persons` `{"persons": [{"name", "x", "y"}]}` (plattegrond,
  radar A op 0,0), `POST /sim/scenario?name=`, `POST /sim/pause`.
- De simulatie schrijft geen telemetrie en meldt zich in het log als SIMULATION.

## Mid-360: people and arm gestures from one 3D lidar

`collectionkit_sensors/mid360_service.py`: one Livox Mid-360 high on the facade (rotation axis level,
square to the glass, pointing into the street; docs/beeldengeluid-sensoren-hoog.md §6) gives who
stands where and what the engaged visitor's arms do, in the same contract as the radars and the
camera: `/person/{i}/*`, `/engage/*`, and for the engaged visitor `/hand/0/*` and `/intent/*`, which
the Explorer already maps to cursor, select, pan through time, swipe and zoom. Written before the
unit arrived (October 2026): the wire protocol from Livox's published spec without the SDK, and
everything tested on a simulator and on packets built in the tests.

```powershell
.\.venv\Scripts\python -m collectionkit_sensors.mid360_service --simulate demo     # no lidar: a simulated street, live view http://localhost:7414/
.\.venv\Scripts\python -m collectionkit_sensors.mid360_service --discover          # which Mid-360s answer on the network
Copy-Item mid360.example.json ..\..\profiles\<profile>\mid360.<installation>.json
.\.venv\Scripts\python -m collectionkit_sensors.mid360_service --profile ..\..\profiles\<profile>
.\.venv\Scripts\python -m collectionkit_sensors.mid360_service --profile ..\..\profiles\<profile> --record   # also the raw packets
.\.venv\Scripts\python -m collectionkit_sensors.mid360_service --config mid360.example.json --replay recordings\mid360_<time>.cklivox
```

- **Chain**: `livox.py` (UDP point packets, CRC-checked, cut into 100 ms frames on the lidar's
  clock; discovery and the host configuration; recorder and replay) → `pointcloud.py` (mount →
  window frame, region, a voxel background that never learns where a tracked visitor stands,
  people as blobs on a floor grid, per person the head axis, height, eye and arms, three
  positional tracks like the radar slots) → `engagement.py` (the radars' model) →
  `arm_gestures.py` (the grammar of docs/beeldengeluid-gebaren-onderzoek.md in the form a lidar
  sees it: **point** = cursor where eye-through-hand meets the glass, **hold** 1.5 s = select,
  **push** the hand out = grab, **sideways while out** = drag through time, **pull back** = release
  (fast = swipe), quick push and back = select, **two arms out** = zoom by spreading them).
- **Window frame**: X along the facade, + to the right as the visitor sees it, 0 = middle of the
  screens; Y from the glass into the street; Z up from the pavement. `mount.position` is the
  optical centre; after a calibration `mount.rows` + `mount.t`.
- **Presence**: `"presence": true` = this service also sends `/person` and `/engage` (it replaces
  the radars); `false` = hands only, the radar service keeps presence. Never both on.
- **Network**: the Mid-360 is `192.168.1.1XX` (XX = last two digits of its serial); give the PC
  a fixed `192.168.1.50/24` on that port. On a shared switch a second address on the same network
  card works too (admin PowerShell: `netsh interface ipv4 set interface interface="Ethernet"
  dhcpstaticipcoexistence=enabled`, then `netsh interface ipv4 add address "Ethernet" 192.168.1.50
  255.255.255.0`); the discovery asks from every address of the PC, because the Mid-360 does not
  answer a request from another subnet. The service finds it by discovery (`lidar.ip` empty) and
  tells it where to send its points (key 0x0006, Cartesian 32-bit, sampling); `--no-configure`
  takes it as Livox Viewer left it. Points arrive on UDP 56301. The Mid-360 leaves the CRC field of
  its point packets at 0; that counts as "not filled in", not as an error.
- **Live view** `http://localhost:7413/`: the street from above (red = foreground, rings = people,
  red ring = the engaged visitor, lines = arms, dashed = the pointing ray to the glass) and the
  screens from the street (cursor; a ring around it while pushed), the last events, and
  **Cursor ijken**: someone points at spots on the screens, you click the same spots, `pas toe`
  fits the eye and hand offsets, `opslaan in config` writes them into `body` of the config.
  In a simulation (port 7414) also the scenarios (`walk`, `approach`, `point`, `browse`, `zoom`,
  `demo`) and **eigen bezoeker**: hover over the screens = point, press = push, drag = browse,
  Shift = the left arm mirrors it (two arms out = zoom).
- **Health and kiosk**: as the radars (`telemetry-mid360-<date>.jsonl`, `sensor_dead` after 60 s
  of silence, `/sensors/heartbeat` with the frame rate); `tools/kiosk/run-kiosk.ps1` starts it when
  the profile has a `mid360.*.json` (log in `<profile>/mid360.log`).
- **What the simulator says** (20 000 rays per frame, 2 cm range noise, people as spheres): an
  adult is 80-150 points per frame, a child right under the lidar 20-40, an arm 15-40, a hand a
  handful. So someone standing still is measured on three frames together, someone walking on the
  newest alone. Pointing, dragging, the quick push and two-arm zoom come through on every seed;
  the cursor is within about 0.10 of the screens over six body sizes (each person's own offset
  within 0.06), which the ijk step takes out on site. Beyond ~2.7 m from the glass a head is
  outside the field of view (the planned mount looks down at most 52° from the facade).

What to measure and check on the first day: `docs/beeldengeluid-mid360-bediening.md`.

### Camera + Mid-360, sessions and learning (October 2026)

Design: `docs/beeldengeluid-camera-lidar-gebaren.md`; findings from the offline side:
`docs/handover-gebaren-leren-2026-10.md`. The camera is a second source in the same process
(`camera_arms.py`: MediaPipe lite/full/heavy, or RTMW on the GPU), its 2D joints are put in depth with
the lidar points (`fusion3d.py`), and while a fresh camera observation and a valid projection are
there the camera drives the cursor and the drag; the push and release stay on the lidar.

```powershell
.\.venv\Scripts\python -m collectionkit_sensors.mid360_service --profile ..\..\profiles\beeldengeluid --install bureau --record
.\.venv\Scripts\python -m collectionkit_sensors.session --replay recordings\mid360_sessie_<time> --report
.\.venv\Scripts\python -m collectionkit_sensors.session --replay recordings\mid360_sessie_<time> --config probeer.json --report
.\.venv\Scripts\python tools\mid360_mount.py recordings\mid360_sessie_<time>
.\.venv\Scripts\python tools\mid360_load.py --profile ..\..\profiles\beeldengeluid --install bureau --recording recordings\mid360_sessie_<time>\lidar.cklivox --out load.json
```

`tools/mid360_load.py` measures what the service costs on a machine (per-frame pipeline time against the
100 ms of a frame, CPU cores, memory), on a recording in real time or the simulator; run it on the
etalage unit to compare. 17-10 on an i9-13900K, the desk recording with Titus right under the lidar
(~2,900 points on one body) with every point: 21 ms per frame (p95 109, max 233: frames dropped) before,
8.4 ms (p95 31, max 36) since `pointcloud` takes fast paths for big bodies (`DENSE_MAX`: groups through
cells, `ARM_CANDIDATES`: at most 768 arm directions; below those sizes the result is exactly the old one,
set both very high for the old result everywhere). The simulator with the etalage defaults: 2 ms (p95 4).

- **Desk config** `profiles/beeldengeluid/mid360.bureau.json`: the etalage at 2/3 scale (15-10): the
  axis level above the monitor at ~2.4 m, cable up (`axisToStreetCableUp`), seated 0.6-1.3 m away;
  seated body model (`scaleOverride`, `deskZ`), zone 0.3-1.4 m, a virtual monitor until the touches,
  the camera on the monitor with preview. Dome down (`domeDown`) is for sitting 1.5-3 m away (design §2.1).
- **Etalage density** (`thin.keep`, desk config 0.5, `thin.where` "foreground" since 19-10): the room learns from
  every point and only the foreground keeps that share (Pipeline.process(..., thin_keep, seed)); thinning
  before the room (`where` "before", what a config without `where` does, as recordings until 19-10) left
  sparse spots under the room's threshold as noise: 90 points per empty frame at the desk, 16 now with the
  desk's `background.threshold` 0.15. The people pipeline keeps that share of each frame's
  points (seeded by the frame's lidar time, so a replay thins the same way), because seated at the desk the
  pointing arm gets ~2x the points it would get in the etalage (simulator at matched angles: 61 against 32
  per frame; the body 2.8x). The recording, the floor fit and `/raw.json` keep
  every point; replay a session with `{"thin": {"keep": 1}}` in `--config` for the full cloud. The live
  view's button 'etalagedichtheid' switches it (not during a recording, and the room is learnt again).
- **One clock, one driver**: `now` (the loop time) is the only time that reaches the gestures, the
  engagement, the background and the OSC; camera and lidar times are only used inside the fusion.
  Every lidar point keeps its own time (`livox.Frame.times`). OSC to the Explorer is merged at 30 Hz
  (drags summed, nothing lost). Every change from the pages runs on the main loop (command queue).
- **Pages**: `/` the live view (big status, push and release meters, depth source per hand, camera
  column with the projected lidar hand, panels Montage, Camera ijken, Opname) and `/regie` the
  direction page: a script (`montage`, `ijken-camera`, `pan-zoom-basis`, `select`), the instruction in
  big type and spoken, 3-2-1 beeps, keys PageDown/PageUp/Tab/Enter/Esc, the report at the end.
- **Montage**: script 'montage' (stand up, fist on the middle of the monitor, fist on its top right
  corner), then *vloer en aanrakingen fitten* (floor RANSAC near the IMU's or the mount's up
  direction, mount rows/t from the floor and the two touches, coverage of the zone) and *opslaan*.
  A new mount rebuilds the pipeline and invalidates the camera projection (`mountHash`).
- **Camera ijken**: script 'ijken-camera' (ten still hand postures on two chair distances, the head
  twice, a slow wave), then *fit* (PnP with known K; give the tape-measured camera-lidar distance:
  that is the test, rms is shown as a bias per kind), *vertraging* (out-and-back method) and
  *opslaan* (projection + `camera.latencyS` in the config).
- **Sessions** in `recordings/mid360_sessie_<time>/` (not in git): `lidar.cklivox`, `inputs.jsonl`,
  `camera.jsonl` (keypoints, never an image), `trace.jsonl`, `osc.jsonl`, `labels.jsonl`,
  `background.npz`, `manifest.json`, `report.md`. A session replays deterministically, so it is a
  regression test; `--config` merges other settings over the recorded ones to try them. The offline
  labeller in the model lab reads the same folders.
- **A replay sees what the service saw live, from the first frame** (17-10, handover §7.1): at the start
  of a recording the service writes the room it has learnt (`background.npz`) and goes on with a fresh
  tracker, engagement and gestures on that room, as a replay's new service starts; the packets of the
  last 0.5 s go into `lidar.cklivox` first (`livox.PreRoll`), so the frames being assembled are complete;
  and a replay repeats the room reset of every take 'leeg'. Live, the start of a recording costs a few
  frames before the person is tracked again.
- **RTMW** (`camera.model: "rtmw"`, the desk config's model): `pip install onnxruntime-directml==1.24.4`,
  `pip install --no-deps rtmlib==0.0.16` and `pip install tqdm` (in this venv since 15-10-2026; `pip check`
  then only says rtmlib wants `onnxruntime`, which onnxruntime-directml provides). The models (~385 MB)
  come from download.openmmlab.com into `%USERPROFILE%\.cache\rtmlib` on first use: fetch them before a
  machine goes on site.
- **Privacy**: no image is stored, sent or logged. `camera.preview` (development only, localhost)
  keeps one small JPEG in memory for the live view.

## Two radars (experiment, September 2026)

Does a second LD2450 next to the first reduce the sideways drift of a standing person? Record both on
one clock and let the numbers say it:

```powershell
.\.venv\Scripts\python.exe tools\radar_pair_record.py --ports COM9,COM8 --baseline 0.35   # LEFT,RIGHT
.\.venv\Scripts\python.exe tools\radar_pair_analyse.py recordings\pair_<time>.csv --truth "1:-1.0,1.5;2:0,1.5;3:1.0,1.5"
```

While recording, keys label the rows: `1`-`9` standing on floor marker n, `w` walking sideways, `s`
standing without a marker, space = none, `q` stop. The analysis splits each radar's spread into
**wander** (spread of the 1-second means: the drift you see on screen) and **fast** noise (which the
smoother removes anyway), reports how strongly the two radars' errors move together (`rho`: averaging
gains a factor sqrt((1+rho)/2), so nothing when both drift together), lays B over A to show a mounting
difference, and adds the range-only position as a check (at a 35 cm baseline it magnifies range noise
about eightfold; it only becomes a candidate with the radars metres apart). Run once with a single
port and the other radar unplugged, and once with it powered, to see whether the two disturb each
other: they share the 24 GHz band and are not synchronised. The arithmetic lives in
`collectionkit_sensors/radar_pair.py` (tests in `tests/test_radar_pair.py`).

Three or more radars, apart or crossed (the shop-window question: a radar at the end of the window
looking *along* the glass measures the sideways position with its accurate range axis):

```powershell
.\.venv\Scripts\python.exe tools\radar_array_record.py --radars "COM8:0,0,0;COM9:2,0,0;COM10:3.5,2,90" --note "kruis"
.\.venv\Scripts\python.exe tools\radar_array_analyse.py recordings\array_<time>.csv --truth "1:1,1.5;2:1,2.5" --align
```

Every radar gets its place and heading on a taped floor plan (`port:x,y,yaw`; yaw +90 = turned to
its left). The analysis adds two fusions to the plain average: the **radial** one (each radar trusted
along its line of sight, distrusted across it) and the position from the **ranges alone**
(multilateration, with the geometric dilution per spot); `--align` estimates each radar's yaw error
from the walking parts. Protocol, set-ups and what to look for: `docs/proef-radars-opstelling-2026-09.md`.
Arithmetic in `collectionkit_sensors/radar_array.py`, tests in `tests/test_radar_array.py`.

For the trial itself use the guided session: the laptop screen says in big letters what to do next
and a presenter (PageDown = ready, PageUp = redo, Tab = skip, Enter = pause) drives it from where
you stand; labels come from the steps, the analysis runs at the end.
`tools\radar_array_session.py --setup 2 --ports A=COM16,B=COM17,C=COM15` (`--ports A=sim,B=sim,C=sim`
rehearses without radars). Set-ups and their floor plans: `tools\radar_array_plans.py`.

## What it emits (OSC, port 7401)

| Address | Args | When |
|---|---|---|
| `/hand/{0,1}/present` | 0/1 | hand appears / disappears (slot 0 = primary) |
| `/hand/{h}/cursor` | u v (0-1, visitor's view: 0,0 top-left) | continuous |
| `/hand/{h}/pinch` | p (≈0.2 pinched … ≈1.2 open) | continuous |
| `/hand/{h}/gesture` | name score | canned gesture: Open_Palm, Closed_Fist, Pointing_Up, Thumb_Up, Thumb_Down, Victory, ILoveYou |
| `/intent/grab` | 1/0 slot | clutch start/end (pinch or fist) |
| `/intent/drag` | du dv su sv slot | while grabbed: delta since last frame and since grab start |
| `/intent/select` | u v "push"/"dwell" | air-push towards the screen, or 0.8 s dwell |
| `/intent/dwell` | progress 0-1 | for a radial progress ring on the cursor |
| `/intent/zoom_active` | 1/0 | both hands grabbed |
| `/intent/zoom` | scale cx cy | scale relative to zoom start, centre between hands |
| `/intent/swipe` | -1/1 slot | fast release left/right |
| `/person/{0-2}/present`, `/person/{i}/pos` | 0/1 · x y (m) | radar targets (existing contract addresses) |
| `/engage/state` | idle/present/engaged/active | radar-driven engagement stage |
| `/engage/user` | index | which target holds the lock |
| `/engage/lateral`, `/engage/proximity` | 0-1 | body position as control: along the window, distance to it |
| `/sensors/heartbeat` | fps radar(0/1) state | 1 Hz |

Continuous addresses are throttled to `--rate` (60 Hz); events are always sent.

## Design notes

- **Cursor** = index fingertip mapped through the *interaction box* (`--box x0,y0,x1,y1`, calibrate
  on site with `b`), mirrored, One-Euro filtered. Keep the box small enough that a relaxed forearm
  sweep covers the screen (gorilla-arm rule).
- **Clutch** = pinch (thumb–index distance / hand size < 0.35, release > 0.50) or a closed fist.
  Everything continuous (scroll, rotate, pan) is a drag while clutched: translations only.
- **Select** = air-push (hand grows > 1.35× within 0.3 s, i.e. moves towards the camera) or dwell;
  both are always active — dwell is the accessible fallback.
- **Two hands clutched** = zoom by hand distance ratio.
- **Radar** gates everything: `/engage/state` goes present → engaged (still ≥ 0.5 s inside the zone
  `--zone halfwidth,ymin,ymax`) → active (hands seen), with 0.5 s hysteresis on leaving. The nearest
  person in the zone holds the lock (radar slots are positional, so the lock follows the same track);
  it survives ~2 s of dropout. `lateral`/`proximity` let the scene react to bodies alone.
- **Without `--radar`** the gate is hand presence: `/engage/state` is `active` while a hand is
  tracked, `idle` otherwise (sent once at start-up and on every change).
- `/intent/drag` is suppressed while both hands zoom; use `su sv` (since grab) for panning if you
  want to be immune to a lost delta, `du dv` for inertia.
- MediaPipe runs on the CPU (XNNPACK); on a desktop this is ~5-8 ms per frame for two hands.
  For hands beyond ~1.5 m add a pose-driven ROI crop (see the research notes) — not needed for the
  indoor demo.

## Tests

```powershell
.\.venv\Scripts\python -m pytest tests
```

`tests/test_intents.py` drives the engine with synthetic landmarks (grab/drag/swipe, dwell,
air-push, two-hand zoom); `tests/test_ld2450.py` covers the radar frame codec and resync.
For the Mid-360: `tests/test_livox.py` (checksums, packets, commands against a fake lidar, frames,
recording), `tests/test_pointcloud.py` (mount, background, blobs, bodies, tracks),
`tests/test_arm_gestures.py` (the grammar on bodies built by hand) and
`tests/test_mid360_service.py` (simulated street to OSC, end to end, and the ijk step).

## TouchDesigner side (for Albert)

An `OSC In CHOP` on port 7401 with *Address* pattern `/hand/*` `/intent/*` `/engage/*` gives one
channel per address (e.g. `hand/0/cursor:1` = u); use `OSC In DAT` if you prefer per-message
callbacks for the events (`/intent/select`, `/intent/swipe`). Unknown addresses must be ignored
(contract rule) — the service will grow.
