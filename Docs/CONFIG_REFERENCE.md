# Config reference

nullCAT reads two config files from the directory next to the executable,
plus an optional third for button bindings:

- **host.json**: per-machine settings (NIC, network, web server, logging,
  GPIO panel). Travels with the controlling computer, not the rig. On the
  Windows/Qt build the desktop app owns this file and the web UI shows it
  read-only; on a headless build the web UI owns it.
- **rig.json**: portable rig config. Mechanics, geometry, motion feel and
  per-axis tuning. Safe to copy between a PC and a Pi. Owned by the web UI
  on both platforms.
- **buttons.json**: HID button bindings. Web-owned on both platforms,
  hot-applied on save (no restart).

Reference copies with every key at its compiled-in default ship as
`resources/host.reference.json` and `resources/rig.reference.json`. Keys
prefixed with `_` are documentation and are ignored by the parser. Missing
keys fall back to compiled-in defaults, so a config file only needs the
values you changed. Saves are merge-on-save: hand-edited keys and unknown
fields survive a save from the UI.

There is no other config file: a `config.json` next to the executable is
ignored (the flat-file migration from pre-release builds was retired).

A file that is there but cannot be read (cut short by a crash mid-write, a
hand edit with a bracket missing) stops nullCAT from starting: the log
names the file and the parse error, and nothing is written over it. Fix or
move the file and start again; a missing file is simply written fresh.
Every save goes to a temporary file beside the target and is renamed over
it, so a crash mid-save leaves the old file whole. The one time a load
rewrites a file by itself (a `rig.json` from 0.9.6 with the old slip tile
keys), the file as it was is kept beside it as `rig.json.bak`.

A value outside its range never stops a start either. The web refuses such
a value when you save; a hand-edited file is taken as it is, and the log
lists every value out of range with its file and field. The haptics
values that would hurt past their range are clamped to it for the run
(an effect's `ampPct` to 0..100, a route `gain` to 0..2 x, or to the
axis's `hapticsMaxMm` for a position axis, a shaker `harm` to 1..8,
`masterGain` to 0..2, `positionBudget` to 0..1, `hapticsMaxMm` to 0..10);
everything else runs as written. The file is left as it is, so the
warnings repeat at every start until you fix it.

## host.json

### Network, telemetry, web

| Field | Type | Default | Notes |
|---|---|---|---|
| `nicName` | string | `""` | EtherCAT adapter (device path on Linux, e.g. `eth0`; adapter description on Windows). Empty = auto-detect the first non-loopback adapter. Use a dedicated NIC for the EtherCAT segment. The Pi installer seeds `eth0` (the onboard port). |
| `controlLoopHz` | int | `500` | RT loop rate, clamped 100 to 4000. The Pi reference platform runs 2000. On Windows, 500 is the validated rate; 1000 was unstable in testing. |
| `rtPinCore` | bool | `true` | Keep the control loop on one CPU (`rtCore`). `false` lets the operating system place it. On Windows: **Pin the control loop to one CPU core** in Application Settings. Applies at the next loop start. |
| `asyncSend` | bool | `true` | Windows only. The EtherCAT frames leave through a few helper threads, so the control loop never waits for the network driver's "transmit done" report; on the Intel I210 and I211 that report can come 15 ms late while the frame itself left in microseconds, and the loop used to sit in the send for all of it (the stalls). `false` sends from the loop itself, the old way, for comparison. The log's loop-stop line says how many frames went each way. The Pi ignores it. |
| `rtCore` | int | `-1` | The logical CPU the loop runs on when pinned. `-1` = auto: core 3 on the Pi (the installer keeps cores 2 and 3 for the loop), and on Windows the first thread of the last physical core (14 on an 8-core / 16-thread CPU, 10 on a 6 / 12; never an efficiency core). Logical CPUs come in pairs per core on a CPU with hyperthreading (14 and 15 are one core). A CPU the machine does not have runs as auto. On Windows, keep the game and SimHub off this CPU and its twin (Task Manager, Details, Set affinity) for the steadiest loop. |
| `tempPollSec` | double | Linux `15.0`, Windows `0.0` | Drive IGBT temperature poll period for the web drive cards. `0` disables. Polled over SDO in OP, round-robin, one drive at a time. |
| `telemetryPort` | int | `4444` | UDP port for telemetry input. |
| `telemetryBindAddr` | string | `"127.0.0.1"` | Telemetry bind address. The default suits the common Windows case (telemetry app on the same PC). A dedicated NUC sets its LAN IP (or `0.0.0.0`) so the game PC can reach it -- see NUC_DEPLOYMENT.md. On Linux/Pi a loopback value is auto-corrected to all-interfaces with a warning (the game PC is always a separate machine there); empty or `0.0.0.0` = platform default. |
| `ncxFrozenMs` | int | `0` | Frozen-stream guard for the sim channel stream (NULLCATX/Y): when packets keep arriving but no value has changed for this many ms, the stream is treated as stopped and every effect releases (a paused sim whose sender repeats its last frame). `0` = off, the default: an idling car at a standstill sends identical packets too, and the guard would mute the engine in the pits. The SimHub plugin goes quiet on pause by itself; a sender that cannot can set `2000`. Allowed: 0, or 500 to 60000. |
| `webPort` | int | `8080` | HTTP + WebSocket port (honored when `webUIEnabled` is true). |
| `webBindAddr` | string | `"127.0.0.1"` | `"0.0.0.0"` allows access from other machines on the LAN. The Pi installer seeds `0.0.0.0` into host.json (a headless controller is browsed from another machine); the compiled default suits the same-PC Windows case. |
| `webAllowedHosts` | string[] | `[]` | Extra Host-header names the web server accepts, e.g. a router-assigned DNS alias. Localhost forms, the machine's own hostname (bare and `.local`), the bind address, and all local interface addresses are always accepted; this list only appends. Part of the fail-closed Host allowlist that blocks DNS rebinding (see KNOWN_LIMITATIONS, security section). |
| `webUIEnabled` | bool | `false` | Off by default on Windows installs where the Qt UI is the primary control surface; the headless build runs with it on. On the Qt build, toggle it with the main window's web on/off button (which persists the choice here); it is not in the Settings dialog. |
| `webShowDevices` | bool | `false` | Shows the Devices section in the web UI (force devices: shifter, active pedal) and adds the device axis types to the axis editor. The tickbox lives under Advanced in the web config; Pi builds only (the row is hidden elsewhere). Purely a UI switch: device axes in rig.json work regardless. |
| `shakersEnabled` | bool | `false` | Drive bass shakers from a USB sound card: opens the device(s) below at start and keeps the haptics layer stepping while the control loop is stopped (so shakers work with no drives). Read once at startup. |
| `audioDevice` | string | `""` | The playback device for shakers: part of its name (case does not matter), `""` for the system default, `"null"` for no hardware (the null backend). Device 1 when `audioDevices` is absent. On a Pi the system default is not the card itself (usually a shared, stereo route with a long delay), and the Shakers page says so on the card's line: name the card to open it directly, with all its channels. |
| `audioChannels` | int | `2` | How many of that device's outputs are shakers, 1 to 8. |
| `audioLevel` | number | `1` | That device's level, 0 to 1: every shaker on it is turned down by it, as the card's own volume would, after everything else (the EQ, the compressor and the limit at full scale). 1 is the card at full, 0 is silent. For a card that plays louder than another machine's (the same rig run from a PC and from a Pi, say), so every effect's shaker routes need not be turned down to match. A save from the web page or the settings window is taken at once, with no restart; an edit of the file by hand is read at the next start, like every other key here. |
| `audioDevices` | array | absent | More than one card: `[{"device": "<name>", "channels": 2, "level": 1}, ...]`, shaker numbers running across the devices in order, 8 in total at most. Each card has its own `level` (as `audioLevel`; 1 when left out). Replaces the three fields above when present. `"null"` (no hardware) is for the first device only: on a later one it would take shaker numbers and play nothing, so the page and the settings window refuse a save with it there (a file that already has it still loads, with a warning). For no second card leave it out: on the page, clear Card 2. In the file an entry with an empty name is the system default opened as that card. |

### EtherCAT timing and init

| Field | Type | Default | Notes |
|---|---|---|---|
| `dcSyncOffsetNs` | int | `0` | DC SYNC0 offset relative to cycle start, ns. Platform practice: Pi runs `0`; Windows builds run `500000` (500 us) to ride out scheduler jitter. |
| `dcPhaseLockEnabled` | bool | `false` | DC phase-lock compensator. A gentle clamped PI that trims the loop period to hold the DC sampling phase constant. Deliberately dormant: shipped off, present for future need. Do not enable without validating on your rig. |
| `dcPhaseLockKp` | double | `2.5` | Phase-lock proportional gain (only read when enabled). |
| `dcPhaseLockKi` | double | `1.6` | Phase-lock integral gain. |
| `dcPhaseLockMaxTrimNs` | int | `10000` | Per-cycle period trim clamp, ns. |
| `pdoWatchdogMs` | int | `100` | Per-slave PDO watchdog timeout, ms. The drives de-energize themselves if frames stop for this long. |
| `enableCapabilityScan` | bool | `false` | Runs ~24 SDO reads per drive during init. Useful on first bring-up, otherwise leave off. |
| `commandSyncCycles` | int | `10` | Cycles to hold controlword 0x07 while syncing target to actual position before the 0x0F (Operation Enabled) transition. |
| `sync0RecycleRounds` | int | `2` | Wedged-SYNC0 recovery during init: drives whose pulse unit fails to start after a cold power-on are cycled PreOP / disarm / re-arm / SafeOP and re-checked, up to this many rounds (about half a second per affected drive, narrated in the log). `0` disables; a failed init then advises retrying Initialize manually. Range 0 to 5. |
| `wkcValidationCycles` | int | `50` | Post-OP working-counter validation: the number of 1 ms cycles it is sized for. Validation passes once `cycles x threshold` cycles (45 by default) have returned the expected WKC, and gives up after 20x `wkcValidationCycles` cycles (1 s by default). A late reply only spends the window. |
| `wkcValidationThreshold` | double | `0.9` | Fraction of `wkcValidationCycles` that must return the expected WKC. |

### Logging and runtime

| Field | Type | Default | Notes |
|---|---|---|---|
| `logFile` | string | `"logs/app.log"` | Main log path. The SOEM diag stream goes to `<name>_soem.log` alongside. |
| `logToConsole` | bool | `true` | Mirror log output to stdout/stderr. |
| `logMinLevel` | string | `"debug"` | Suppress entries below this level: `debug`, `info`, `warning`, `error`, `critical` (case-insensitive). |
| `diagEnabled` | bool | `true` | Gates the DIAG stream (RTT, DC phase, command fingerprints). On the RT thread DIAG lines go through the lock-free log ring, so the overhead when enabled is small; `false` suppresses them entirely. |
| `simulationMode` | bool | `false` | Run the whole engine with no hardware. Simulated drives obey commands and ramp synthetic actuals. Simulation cannot home (see KNOWN_LIMITATIONS). |

### Foreground keeper (Windows only, ignored on Linux)

Windows 11 throttles processes without a visible foreground window, and
process priority alone does not prevent it. The keeper is a 1x1 topmost
window that keeps the process classified as foreground-active. SimHub and
DRSM use the same technique; each app's keeper coexists fine.

| Field | Type | Default | Notes |
|---|---|---|---|
| `foregroundKeeperEnabled` | bool | `true` | Master switch. |
| `foregroundKeeperAlpha` | int | `255` | Window opacity, 1 to 255. Avoid 0: fully transparent windows can be stripped from the foreground list, defeating the purpose. |
| `foregroundKeeperX` | int | `0` | Pixel position (top-left of primary screen by default, away from the corner SimHub/DRSM typically use). |
| `foregroundKeeperY` | int | `0` | |

### GPIO control panel (Pi only, ignored on Windows)

Physical panel wired to the Pi header: e-stop mushroom, engage/park
buttons, status LEDs. Pins are BCM line numbers on `gpioChip`. The panel
stop is a software stop; the safety device is the hardware latch wired to
the drives (see SAFETY.md).

| Field | Type | Default | Notes |
|---|---|---|---|
| `gpioMode` | string | `"off"` | `off`, `estop` (mushroom only), `estop_led` (mushroom + LEDs), `full` (buttons + LEDs). |
| `gpioChip` | string | `"gpiochip0"` | |
| `gpioEstopPin` | int | `17` | Level-sampled; mushroom should be a latching NC type. |
| `gpioEngagePin` | int | `27` | The RUN button: offline = Initialize (start auto-chains), stopped = Start, running = Stop. After an e-stop (once released) it re-initializes the drives (stops the loop, Stop EtherCAT, Initialize) and does not start; press it again to start. `0` = not fitted. |
| `gpioParkPin` | int | `22` | Park/unpark toggle. `0` = not fitted. |
| `gpioBeltPin` | int | `4` | Belt slack/tension toggle (header pin 7, directly above the estop/run/park run at 11/13/15). `0` = not fitted. |
| `gpioDevicePin` | int | `18` | Device home/engage/release toggle (header pin 12). `0` = not fitted. Any subset of buttons may be wired - compact panels just zero the rest. |
| `gpioLedRunPin` | int | `23` | |
| `gpioLedReadyPin` | int | `24` | |
| `gpioLedFaultPin` | int | `25` | |

(`gpioEnabled` is a legacy key: `true` migrates to `gpioMode: "full"` on
load.)

## rig.json

Top level: `configVersion`, `numDrives` (1 to 10, must match `axes[]`),
`global` object, `axes` array.

### global

| Field | Type | Default | Notes |
|---|---|---|---|
| `conditioningMode` | string | `"bypass"` | CSP command conditioning. `bypass`: raw target into the guard chain, lowest latency, right for a smooth high-rate host stream. `interpolate`: first-order gap-fill for a low UDP send rate (latency about one frame). `filter`: 2nd-order low-pass feel shaping for aggressive sources or comfort (latency `2/wn`, see `trackingWnHz`). The guard chain (Vmax, Amax, relative braking, stroke) is always active in every mode. No effect on PP or torque axes. |
| `blendTimeSec` | double | `2.0` | Smoothing time constant for cross-axis blended motion. |
| `blendMaxVelocityMmS` | double | `20.0` | Cap on the blended-axis velocity contribution. |
| `requireUserFaultReset` | bool | `false` | If true, faulted drives need a manual reset from the UI before motion resumes. Safety policy, so it travels with the rig. |
| `ncxBindings` | array | all 94 tokens, slots 0 to 93 | NULLCATX channel bindings for the device and haptic effects. Each entry is `{"token", "slot", "scale", "offset"}`: the wire's numbered channel `slot` (0 to 95) maps onto the semantic `token`, with `value = raw * scale + offset`. Tokens: `rpm`, `speedKmh`, `gear`, `clutchPct` (0 = pedal up, 100 = floored), `throttlePct`, `brakePct`, `absActive`, `skid`, `lockup`, `roadNoise`, `limiter`, `tcActive`, `curbs`, `maxRpm`, and the per-wheel groups `slipAngleFL..RR`, `slipRatioFL..RR`, `wheelSpeedFL..RR`, `loadFL..RR`, `suspVelFL..RR`, `boost`, `pitLimiter`, `wheelSlipFL..RR`, `suspTravelFL..RR`, `roadHeightFL..RR`, `surfaceFL..RR`, `accHeave`, `pitchDeg`, `rollDeg`, `wheelbase`, `trackWidth`, `rain`, `wet`, `wetFL..RR`, `onGroundFL..RR`, `deflatedFL..RR`, `slipSpeedFL..RR`, `inPit`, `lap`, `tyreWearFL..RR`, `accSurge`, `accSway`, `yawRate`, `pitchRate`, `rollRate`, `engCylinders`, `engLayout`, `engLitres`, `engTurbo`, `engLimitHz`, `carType`, `velSurge` and `velSway` (see Docs/PROTOCOL.md for units). Each token binds at most once. The default matches the SimHub plugin's channel order, so it needs no editing; the Sim channels section of the web Setup view edits it and can reset it. An unbound token leaves the effects that use it silent. Bindings only apply to NULLCATX; a NULLCATY line names its tokens directly in canonical units. |
| `haptics` | object | all effects off | Haptic effect layer tuning, one entry per effect plus `masterGain` and `positionBudget`. See below; normally edited on the web Haptics strip. |
| `shakerShaping` | array | `[]` | Each shaker's EQ and compressor, applied at the sound card. See `global.shakerShaping` below; normally edited on the web page's Shakers / audio page. Saves apply live, with no restart or re-initialize. |

### global.haptics

One object per effect: `detentClick`, `gearShift`, `rpmVibe` (the engine), `abs`, `slipLon` (longitudinal slip), `slipLat` (lateral slip), `road`, `limiter`, `tc`, `kerb`, `driveline`, `surface`, `wheels`, `impacts`, plus `masterGain` (number, 0 to 2, default `1`, scales every effect) and `positionBudget` (number, 0 to 1, default `0.4`, the share of each position axis's velocity and acceleration limits that haptics may use; see `hapticsMaxMm` below) and `axisDelayMs` (number, 0 to 60, default `0`: holds the axis haptic overlays back by this much so they land together with the slower shaker path; the motion cue is never delayed) and `beltFullG` (number, `0` or 0.2 to 6, default `0`: the g at which every belt on the car's g reaches its torque max, for the type of car; the starting points set it, about 1 for a road car and 2 for a GT3; `0` leaves each belt on its own `beltGFullG`) and `followCar` (bool, default `true`: whenever the sim names a car the car table knows, the engine, limiter, driveline, ABS and TC entries take that car's values; routes and everything else stay. The shipped table is `cars.json` beside the program, your own entries `cars.local.json` beside this file; a profile never carries this switch). Every effect is off until it has an amplitude above 0 and at least one route. Saves apply live, with no re-initialize. Every value is held to the range and the choices its tile offers on the strip: a save from the page outside them is refused with the field named, and a hand edit outside them is listed in the log at start.

| Field | Type | Default | Notes |
|---|---|---|---|
| `ampPct` | double | `0` | Effect strength at full scale (0 to 100). On a torque axis, % of rated torque; on a position axis, % of the route's gain in mm. 0 = off. |
| `freqHz` | double | per effect | Carrier frequency, in the range its tile offers: 10 to 500 Hz for the detent click and gear shift, 10 to 80 for the engine (the weight of each firing thump, default 30), 4 to 60 for the ABS and TC cycle, 10 to 120 for the road texture, 5 to 120 for the limiter, 15 to 120 for the impact ring; 4 to 500 where a tile does not use it. |
| `durMs` | double | per effect | Length of a one-shot effect (detent click, gear shift), 5 to 100 ms. |
| `jitter` | double | per effect | 0 to 1. Roughens the carrier so skid, road and kerb feel like texture rather than a tone. For the engine it is the idle lope (per-revolution unevenness). |
| `peakPct` | double | `100` | For effects fed by a magnitude channel (`kerb` from `curbs`, `road` from `roadNoise`, the two slip tiles from `skid` / `lockup`, and `slipLat` from the per-wheel combined slip `wheelSlip*`): the channel value that counts as full severity, 1 to 400 (1 to 100 for `road` and `kerb`). A property that peaks at 25 gets 25; on the combined-slip path, where 100 is only the wire's convention for a let-go tyre, a car that reads 140 in a slide gets 140. Present on every effect object; ignored by the others and by the other per-wheel paths (those use `peakDeg`, `peakRatio`, `fullMm`). |
| `routes` | array | `[]` | Where the effect goes: `[{"axis": <index>, "gain": <number>, "part": <string>}]` or `[{"shaker": <index>, "gain": <number>, "harm": <int>}]`, up to 14 entries, any axis or shaker channel. A shaker route's `gain` is full scale at 100 % amplitude (1 = full, soft-clipped above), `harm` (1 to 8, default 1) the harmonic of the effect's carrier it plays, phase-locked. On a torque axis (belt, device) `gain` is a multiplier, 0 to 2. On a position (CSP) axis `gain` is the offset in mm at 100 % amplitude, 0 to that axis's `hapticsMaxMm`. `part` (the two slip effects, road, kerb, ABS, surface, wheels and impacts only, default `"all"`): which wheels this axis carries, `all`, `front`, `rear`, `fl`, `fr`, `rl`, `rr`; the strongest of them plays (ABS, wheels and road: their mean). No routes = the effect reaches nothing. |

Slip-only fields. Both tiles are per-wheel models with two components, each with a mix (0 to 1) and a carrier; the route's `part` picks the wheels. `freqHz` is kept in the object but unused by these two.

| Effect | Field | Default | Notes |
|---|---|---|---|
| `slipLat` | `scrub`, `scrubHz` | `1`, `20` | The fronts pushing wide: mix and carrier (8 to 60 Hz). |
| `slipLat` | `slide`, `slideHz` | `1`, `11` | The rears stepping out: mix and carrier (4 to 30 Hz). |
| `slipLat` | `peakDeg` | `7` | Slip angle (degrees) at full severity, 2 to 20. |
| `slipLat` | `onsetPct` | `40` | The slide starts at this share of `peakDeg` (and of `peakPct` on the combined-slip path), 0 to 90, with `learn` 0, and with 1 where it cannot learn (otherwise `learnOnsetPct` sets it). |
| `slipLat` | `learn` | `1` | Learn onset (0 off, 1 on): each axle's grip limit learned per car from where its sideways g stops rising with its slip. The input as played (the axle's stronger wheel, smoothed) goes into 36 log-spaced bins with the size of `accSway` there (smoothed alike, a running mean over each bin's last 30 s); every 0.5 s the limit is the smallest bin (of those with 0.5 s or more, smoothed over three) reaching 90 % of the highest, which must be 0.4 g or more, with two bins or more below it at 30 to 85 % of the highest (the g seen climbing to it), trusted once 2 s have been spent at 1.3 x it or more, then eased to each new estimate over 20 s; past the highest, the first bin whose g is down to 97 % of it is where the grip falls away. Steady corners only: above 60 km/h, every tyre on the ground, the brake at 5 % or less, `accSurge` under 0.3 g either way, the road speed x `yawRate` within 20 % of the size of `accSway` (plus 0.1 g), on the slip-speed path once its baseline is known; and only once 10 s of cornering at 0.4 g or more by road speed x `yawRate` has 30 % of it or more with the g within 25 %. With 1, each axle's limit in use starts at `peakDeg` (`peakPct` on the combined-slip path) over `learnFullX` and moves to the learned one by its weight, the seconds spent at or past it over those seconds plus 5 (half at 5 s, 0 until learned); the slide starts at `learnOnsetPct` % of it and is full at `learnFullX` x it, or where the grip falls away if that is later, moved from `peakDeg` by the same weight (never under 1.2 x the onset). Both glide there (most of the way in 3 s), and a change between that and `onsetPct` with `peakDeg` blends over 3 s, so nothing jumps; screech counts from that full point, and the grip budget's angle reference is that onset. `onsetPct` is not used with 1, except where it cannot learn: with no `accSway` and `yawRate`, or a sideways g that does not match the turning, before anything is learned, `onsetPct` and `peakDeg` (`peakPct`) play as with 0. It learns with 0 too (the tile shows it). Needs `accSway`, `yawRate` and `accSurge`. Each slip source (the sim's angle, a combined slip, an angle from a slip speed) learns its own, so a moment on another one keeps it, as does a gap in the stream; a new car starts it over, and relearning the baseline starts the slip-speed path's over. |
| `slipLat` | `learnOnsetPct`, `learnFullX` | `80`, `2` | With `learn` 1: the slide from this share of the limit in use (30 to 100), full at this many times it (1.2 to 4) or where the grip falls away if later; `peakDeg` over `learnFullX` is the starting limit. |
| `slipLat` | `ease` | `1` | The way in, 0 to 2: severity = linear rise ^ (1 + ease); 0 linear, 1 squared (a light scrub first), 2 cubed. |
| `slipLat` | `smoothHz` | `8` | One-pole smoothing of the per-wheel slip angle or combined slip (Hz), 0 to 30, 0 = as sent. |
| `slipLat` | `budget` | `1` | Grip budget (0 off, 1 on; it drives both slip tiles): where a wheel has both a slip angle and a slip ratio, u = sqrt((angle / onset angle)^2 + (ratio / 0.15)^2) (a locking wheel's ratio against the lock's onset, later with `slipLon` `learn`; the onset angle the learned one with `slipLat` `learn`); the slide grows from u = 1 to the full point blended by direction (peakDeg / onset, peakRatio / 0.15), shaped by `ease`, and splits into Lateral and Longitudinal by direction, never below what each tile plays alone. |
| `slipLat` | `attackMs` | `30` | How fast a wheel's slide builds, 2 to 200 ms (the longitudinal tile keeps 8). |
| `slipLat` | `screech`, `screechPct`, `screechHz` | `0.3`, `50`, `30` | The front tyres starting to squeal before they let go: mix 0 to 1, from this share of `peakDeg` (and of `peakPct` on the combined-slip path, 0 to 95) up to full at the peak, eased in (smoothstep), on its own carrier (10 to 120 Hz). |
| `slipLat` | `baseMode` | `0` | Where the angle comes from a slip speed (`slipSpeed*`, Automobilista 2). The slip speed is taken apart: along the road, (slip ratio + c) x the road speed, where c is each wheel's own straight-line slip (learned on the straights while that wheel turns within 1 % of the road, kept between -2 % and 12 %); the rest is sideways, as an angle. A wheel spinning or locked past a ratio of 0.5 has no angle, and the angle fades in from 10 km/h to full at 25. The straight-line angle that is left (toe) is then taken off. 0 learn (on steady straights above 60 km/h, off the brake, the fronts within 0.4 % of each other by their `wheelSpeed*` with the rolling factor learned, so a sender without wheel speeds never learns it; each wheel while it turns within 1 % of the road: up on a 2 s time constant, learned after 6 s, then up only slowly and down quickly; c over 2 s, then 10 s), 1 learn once (learned per car, then held), 2 fixed (`baseDegF`, `baseDegR`; c is not learned). A new car, or relearn on the tile, starts the learning over; leaving fixed does too. |
| `slipLat` | `baseDegF`, `baseDegR` | `0`, `0` | With `baseMode` 2: the fronts' and rears' straight-line angle taken off, 0 to 6 degrees. |
| `slipLat` | `pulse`, `pulseHz` | `0.6`, `6` | The fronts past the limit: the slow stick-slip shove of a scrubbing tyre, as strong as the slide itself; mix 0 to 1, about this many shoves a second (2 to 15), each a little different. |
| `slipLon` | `lock`, `lockHz` | `1`, `9` | A wheel locking under braking: mix and carrier (4 to 30 Hz) at 80 km/h; the carrier follows road speed. |
| `slipLon` | `spin`, `spinHz` | `1`, `16` | A driven wheel spinning: mix and carrier (4 to 30 Hz), fixed. |
| `slipLon` | `peakRatio` | `0.8` | Slip ratio at full severity, 0.2 to 2. Nothing plays inside 0.15 (the lock: later with `learn`). |
| `slipLon` | `learn` | `1` | Learn lock onset (0 off, 1 on): the fronts' braking limit learned per car from straight braking (above 40 km/h, every tyre on the ground, the brake past 10 %, `accSway` under 0.25 g either way, the car slowing): the more locking front wheel's slip ratio against `accSurge` smoothed at 5 Hz, binned as for `slipLat` `learn` (bins with 0.3 s or more, trusted after 1 s at 1.3 x it). The lock then starts at 1.5 x that limit, never below 0.15, at most 0.4 and at most `peakRatio` less 0.05 (blended in over 3 s); 0.15 until then and with 0. Spin keeps 0.15; the edge is full where the lock starts. Samples count only while the g moves (a paused game resending its last frame teaches nothing), as for `slipLat` `learn`. Needs `accSurge` and `accSway`. |
| `slipLon` | `edge`, `edgePct`, `edgeHz` | `0.3`, `3`, `35` | Every tyre working short of its limit, braking or driving: mix 0 to 1 (0 = off), from this slip ratio % (0.5 to 14) up to full at 15 % (braking: where the lock starts, later with `learn`), eased in (smoothstep), on its own carrier (10 to 120 Hz). |

Road-only fields. `model` picks how the body's movement is made; when the sim sends nothing that model can use, the tile plays the `roadNoise` texture (`freqHz`, `jitter`, `peakPct`) instead.

| Field | Default | Notes |
|---|---|---|
| `model` | `0` | 0 suspension (each corner's suspension travel replayed, plus the roughness through the corner: the quarter car's wheel-against-body movement), 1 tyre (a quarter car per corner over the road under that tyre: `roadHeight*` where sent, else the suspension, plus roughness laid out by distance), 2 chassis (the sim's `accHeave`, `pitchDeg`, `rollDeg`, spread to the corners; which way the sim's pitch and roll turn is learned from the suspension over the first 20 s of driving above 30 km/h in a game, so it needs `speedKmh` and the four corners' suspension, and the up and down alone plays until then). |
| `hpHz` | `2` | Cut (Hz), 0.5 to 10: the slow body motion below it is left to the motion cue. All models. |
| `bodyMm` | `12` | Tyre and chassis: the body movement (mm) that is 100 % amplitude, 0.1 to 50 (the body moves several mm over a road; at 1 both models sat at full). A belt or shaker gets the matching acceleration (that movement at 8 Hz is 100 %). |
| `rough` | `2` | Tyre and suspension: road roughness laid out by distance, 0 to 20; 1 is a smooth public road (ISO 8608 class A), 0 leaves only the sim's own road. In the suspension model it goes through `suspHz` as well (what is above that cut plays) and is measured against `fullMm` as set, whatever `fullLearn` learned. Its wavelengths under 2 m are scaled by the surface under the tyre (`surface*`), eased over 0.1 s: bumpy 3 x, gravel 6 x, grass 3 x, dirt 5 x, cobbles 4 x. |
| `suspPct` | `100` | Suspension and tyre: how much of the sim's own movement plays (the suspension model's suspension travel, the tyre model's road under the tyre), 0 to 100; the roughness (`rough`) is not affected. 0 = the roughness alone. |
| `suspHz` | `0` | Suspension and tyre: a steep (second-order) cut on the sim's own movement, and in the suspension model on the roughness too (its corner bounces at `bodyHz`, below the cut), 0 to 15 Hz, on top of `hpHz`; 0 = off. Body movement well below it (dive, roll, crests: the motion cue's job) drops away fast (a third of the cut: about a tenth left), bumps above it pass. |
| `bodyHz` | `3` | Tyre, and the suspension model's roughness: the body's bounce on its springs (Hz), 0.8 to 8. |
| `hopHz` | `16` | Tyre, and the suspension model's roughness: the wheel's hop on its tyre (Hz), 6 to 30; lifted to the lowest a real spring and tyre allow for that body hz. |
| `damping` | `0.3` | Tyre, and the suspension model's roughness: the bounce's damping ratio, 0.05 to 1.5. |
| `fullMm` | `25` | Suspension: travel (mm) that is 100 % amplitude, 0.5 to 50. The roughness is always measured against it. Past 60 % of full, every model bends over a soft knee towards 100 % rather than clipping. |
| `fullLearn` | `0` | Suspension: 1 = the sim's own movement is measured against a full mm learned per car instead of `fullMm` (the roughness keeps `fullMm`). Each corner's travel after `hpHz` (and `suspHz`), before `suspPct`, goes into a histogram (160 log-spaced bins, 0.05 to 128 mm), the four corners pooled while the road speed is sent and above 30 km/h with the tyre on the ground. What the driving says is its 99th percentile / 0.09 (Assetto Corsa's Porsche GT3 R at the GT3 starting point's cuts, 3 and 6 Hz: 2.6 mm, about 29 mm), within 0.5 to 50, once 20 s of driving is in it, older driving fading over about 30 minutes of it. The value in use is the mean, of the logarithms and weighted by seconds, of `fullMm` (counting as 60 s), what was remembered for the car (up to 30 minutes) and this session's driving; `fullMm` alone while there is neither of the last two. It eases to a new value over about 1 s. It learns with 0 too (the tile shows it). Each car's value (by game, name and id) is kept in `roadfull.json` beside the settings, with the cuts it was learned under, so the next drive in the car starts from it; a change of `hpHz` or `suspHz` starts it over. |
| `surface` | `0` | Suspension: the tarmac grain under a rolling car, a rough texture at `surfaceHz` whose level rises with road speed, mixed in at this level (0 to 1, 0 = off) on top of the replay or the `roadNoise` texture. |
| `surfaceHz` | `12` | The surface texture's carrier (Hz, 4 to 40): its own, so it can sit low enough for a position axis to carry while the `roadNoise` texture keeps `freqHz`. |
| `surfaceKmh` | `100` | Road speed (km/h, 20 to 300) by which the surface texture is at its full mix; it rises from nothing at a standstill. |
| `shkBumpsPct` | `100` | Shaker routes only: how much of the model's output (the bumps) a shaker route gets, 0 to 100, and of the `roadNoise` tone that stands in for it when the model has nothing to run on. Position axes and belts are not affected. |
| `shkGrainPct` | `100` | Shaker routes only, suspension model: how much of the surface grain's tone (`surface`) a shaker route gets, 0 to 100. Position axes and belts are not affected. |
| `tex` | `0` | Shaker routes only: the road's fine texture, 0 to 5 (0 = off), beside whichever `model` plays. Per wheel: a route's part picks its wheels, several wheels play their mean. The sim's own: each corner's suspension speed between `texLoHz` and `texHiHz` (fourth-order cuts, 6 dB down at each edge); 100 mm/s is 100 % at 1; nothing under 5 km/h, all of it from 15 km/h, where the road speed is sent. It is taken only as far up as the sender's samples carry (0.4 x the rate the corners' values change at), and only when that reaches 2 x `texLoHz` (125 samples a second at the defaults; once taken, until it falls under 100). Made up: noise in the same band (second-order cuts), 12 % rms at full speed at 1, x the square root of the surface's short-wavelength roughness gain (less what water fills, nothing under a floating tyre), nothing from a tyre in the air. In auto it also plays whenever the suspension is not arriving. Past 60 % it bends over the models' soft knee. A Test plays the made-up one at 80 km/h, and with `tex` above 0 the Test's own tone stays off the shaker routes. The sender's rate is read afresh for another game and after 2 s without suspension. |
| `texFrom` | `0` | Where the texture comes from: 0 auto (the sim's own where the sender is fast enough, else made up from road speed), 1 the sim's own only, 2 made up only. |
| `texLoHz` | `25` | The texture band's lower edge (Hz), 15 to 80. |
| `texHiHz` | `90` | Its upper edge (Hz), 40 to 200; at least 1.2 x `texLoHz`. |
| `texKmh` | `200` | Made up from speed: the road speed (km/h, 20 to 300) by which the texture is at full; it rises from nothing at a standstill. |

Rumble strip fields (`kerb`, the Rumble strip tile). Which tyre is on a kerb, as the game says it: `surface*` = 2 (each kerb frame held 0.15 s; the surface is the car's source once all four tyres have named one), else the game's own `curbs` channel sent by name (all wheels, full at `peakPct`; a peak held 0.15 s after the last frame at or above it, then following the value down). A game that says neither (Assetto Corsa) has no rumble strip (the tile reads *not in this game*); road heights are not used for kerbs. `freqHz` is kept in the object but unused; the retired `step`, `riseMm`, `heights` and `detectMm` are ignored if a file still has them.

| Field | Default | Notes |
|---|---|---|
| `pitchCm` | `25` | Rib spacing (cm), 5 to 100: the ribs hum at road speed / pitch. |
| `ribMm` | `3` | Rib height (mm), 0 to 20. |
| `fullMm` | `10` | Kerb movement (mm) that is 100 % on a position axis, 0.5 to 50. A position axis gets the ribs' mean height as a small bump on and off (above 3 Hz); a belt or shaker gets the ribs and their edges, scaled with speed (full at 80 km/h). The car riding up onto the kerb is the motion's. |

ABS and TC fields (`abs`, `tc`; `freqHz` is the cycle rate):

| Effect | Field | Default | Notes |
|---|---|---|---|
| `abs`, `tc` | `sharp` | `0.3` | The drop's edge, 0 to 1: 0 round (the drop takes half the cycle), 1 a knock (ABS dumps in a quarter of the cycle, TC cuts in a third). |
| `abs`, `tc` | `spread` | `0.5` | 0 to 1: each cycle up to 30 % longer or shorter and 35 % shallower; for ABS each corner also on its own rate (up to 18 % apart), so the corners drift in and out of step. 0 = one regular pulse. |
| `abs`, `tc` | `holdMs` | `150` | 0 to 500 ms, 0 = off: the sim's ABS / TC flag is held on over gaps this short, so a flag the sim blips or flickers plays as one effect. TC plays nothing with the throttle under 10 % (nothing to cut), flag and hold alike. |
| `abs` | `fromWheels` | `0` | 0 off, 1 with the flag, 2 on its own: ABS also counts as working when a braked wheel dips towards a lock (past 6 % slip) and spins back up (inside 4 %) twice in a row at an ABS rhythm (0.04 to 0.35 s apart), held 0.4 s. A wheel hovering near a lock, staying locked, or in the air does not count. Each corner's pulse is then pulled into step with its own wheel. With the flag (1): only once the sim's own `absActive` has been on for this car, or when the sender sends no `absActive` at all; a flag that never comes on is the car's ABS switched off (the ABS tile then reads "waiting for the sim's flag"). On its own (2): the wheels alone, for a game whose flag is always 0 (the SimHub plugin sends 0 where SimHub has no ABS flag). Needs `slipRatio*` or `wheelSpeed*`. |
| `abs` | `lowOff` | `1` | 0 off, 1 on: no ABS below 5 km/h, whatever the sim's flag says (a flag held on at a standstill with the brake down). |
| `abs` | `slow` | `0.5` | 0 to 1: how far the cycle slows towards a stop (rate x (1 - slow x (1 - speed / 80 km/h)) below 80 km/h; speed unknown = full rate). |
| `abs` | `buzz`, `buzzHz` | `0.3`, `40` | The pump and valve buzz: mix 0 to 1 and carrier 15 to 120 Hz. |
| `abs` | `brakeFull` | `80` | ABS plays as hard as the driver brakes: from nothing at 10 % brake up to full at this brake %, 10 to 100 (10 = always full). ABS never plays below 10 % brake. |
| `abs` | `slipLink`, `lockLink`, `scrubLink` | `0`, `0.7`, `0.3` | Slip link (0 off, 1 on): while ABS works each corner's valve cycle shapes that wheel's slip tiles. The lock texture is held between 0.5 x the ABS level and 0.6 (never locked) and scaled by 1 - lockLink x (1 - m), m running from 1 with the pressure on to 0 just after the dump; lateral slip by 1 - scrubLink x (1 - m). Spin is untouched. The ABS tile's amp at 0 is no ABS at all, the slip link included; to feel ABS only through the tyres, keep its amp and give it no routes. |

ABS routes take a `part`: one corner plays that corner's valve, an axle or `all` the average of its corners.

Surface fields (`surface`; `freqHz` is kept but unused):

| Field | Default | Notes |
|---|---|---|
| `stones` | `0.6` | 0 to 1: how hard the stones strike on gravel, sand, dirt, mud and grass (how many: `stonesPerM`): a ring around `tickHz` dying in 8 ms on a belt or shaker, a bump of about 1 mm over 5 cm of road on a post; one in eight is 2.5 x bigger. Each is harder with speed, full from 40 km/h; none are struck under 2 km/h. |
| `stonesPerM` | `0.35` | 0.05 to 2: stones a tyre strikes per metre of gravel; sand 0.3 x as many, dirt 0.2 x, mud 0.1 x, grass 0.05 x. Around 0.3 each stone is its own tick; past 1 they run together into a rumble at speed. |
| `tickHz` | `85` | 30 to 250: the pitch the stones ring around on a belt or shaker; each stone rings at its own, from 0.7 to 1.3 times this (60 to 110 Hz at 85). The lower, the more of a thump; the higher, the more of a tick. A setting of the rig (the shaker and where it is mounted): no car entry or type of car sets it; a profile carries it, as it does every setting. A pitch raised above 85 is held so the whole spread stays under a quarter of the loop rate: to about 97 at a 500 Hz loop, not at all below 250 at 2 kHz; the hold never takes it under 85. Above about 230 the shaker output's own 300 Hz smoothing starts to take the highest stones down. A post is not affected. |
| `loadFollow` | `0` | 0 to 1: how far each stone's strike follows its tyre's load share (1 = its usual load): 1 + loadFollow x (share - 1), the share held to 0 to 1.6. The share from `load*` (over the tyre's usual, learned over 5 s rolling), else from `suspTravel*` (how far above its droop stop over how far it usually runs; before the stop is learned the most extended point seen stands in, and the share goes no lower than 0.5). |
| `spinFollow` | `0` | 0 to 1: how far wheelspin adds stones: 1 + spinFollow x the slip ratio past 0.15 as a share of the way to 0.5, so up to twice as many. Each tyre's own slip where `slipRatio*` or `wheelSpeed*` is sent; else the driven wheels' together (the car's `driven`) from `rpm` through a per-gear ratio learned coasting or under 35 % throttle (off the brake, the gear held 0.5 s, within 10 degrees of straight, the engine at 2000 rpm or more, no tyre in the air for 0.3 s; a first value more than 20 % off the controller's own gear learner, where it has the gear, is not taken; kept as long as the car), given only at 50 % throttle or more, the gear held 0.3 s, 5 m/s or more, no tyre in the air for 0.3 s. |
| `crunch` | `0.5` | 0 to 1: granular noise in 25 to 60 Hz (mud 12 to 30 Hz), full on snow, lighter on sand and mud, full by 60 km/h. |
| `studs` | `0` | 0 off, 1 on: studded tyres on ice and snow, a rough buzz at speed over 0.25 m (20 to 100 Hz). |
| `puddles` | `0.6` | 0 to 1: puddles laid out per side on a wet road (a 60 % x wet squared chance per 4 m, 1 to 3.5 m long): the tug entering (stronger with speed squared, full at 90 km/h) and the bite out of a float. |
| `aquaKmh` | `90` | 40 to 250: the speed a tyre floats at in standing water (higher in shallower water). |
| `smooth` | `0.7` | 0 to 1: how far water fills the Road tile's texture under a tyre (its short wavelengths). |
| `assume` | `0` | The ground the tyres are taken to be on when the sim sends no surface type (`surface*` absent): `0` tarmac, `1` gravel, `2` dirt, `3` snow, `4` sand, for the Road and Surface tiles. The rally starting points set it (gravel or tarmac), every other type tarmac. A sim that sends the surface wins. |

Wheels fields (`wheels`; `freqHz` is kept but unused). Each wheel's road input runs through a quarter car per corner with the `road` entry's `bodyHz`, `hopHz`, `damping` and `hpHz`; a post's 100 % is 0.3 mm of body movement, a belt's or shaker's that movement at 8 Hz. A route's `part` plays the mean of its corners. Each wheel turns at speed x (1 + its slip ratio) from `slipRatio*` (or `wheelSpeed*`), else at the road speed, on a 2 m circumference.

| Field | Default | Notes |
|---|---|---|
| `balance` | `1` | 0 to 4: the wheel out of balance, 1 = an imbalance of 0.08 mm per unsprung mass (a force on the hub growing with the wheel's rate squared), plus out of round by 0.02 mm once a revolution and 30 % of that twice a revolution. |
| `flat` | `1` | 0 to 4: flat spots x their depth. A wheel at slip ratio -0.5 or below with the car moving grinds 0.02 mm per metre slid (x its load share from `load*`, up to 2 mm) where its tread sat when it locked; the flat is a dip over 8 % of a revolution and wears off over 30 km (1/e). |
| `judder` | `0.5` | 0 to 1: brake judder, a force (not a movement) twice a revolution while braking above 5 %, scaled by disc heat past 0.3 of full. Heat: + 0.001 x brake x speed (m/s) per second, cooling at heat x (0.2 + speed / 30 m/s) / 40 per second. |
| `puncture` | `1` | 0 to 2: a tyre the sim reports punctured (`deflated*` = 1) rides on its folded sidewall: a 2 mm dip over a quarter of a revolution, plus a fold of 15 % of that twice a revolution. |
| `bite`, `biteHz` | `0.5`, `35` | The pads grabbing the disc: 0 to 1 (0 = off). The grab builds 2 x the pedal's rise (from nothing to half pedal at once = full) and fades with a 0.25 s time constant; a grain at `biteHz` (10 to 200) at 100 km/h, following each wheel's speed (never below 4 Hz), x the square root of speed / 100 km/h (full from there), x how far the wheel turns against the car (a locked wheel: 0), x its load share (0.3 to 1.5). A force at the caliper (not through the quarter car); a post gets a tenth of its 100 % at full, derated at the grain's pitch. Each cycle up to 25 % longer or shorter and 30 % shallower. |
| `drag`, `dragHz` | `0.3`, `60` | The pads rubbing while the brake stays on: 0 to 1 (0 = off), x the pedal, the same speed, wheel and load scaling as `bite`, its own grain at `dragHz` (10 to 200) at 100 km/h. |
| `freshOnReset` | `1` | 1 = fresh tyres on a reset, from live samples only: `inPit` rising after 5 s out, within 1 s of the road speed jumping from above 40 km/h to below 2 km/h between two live samples or of the stream coming back after a gap, is a return to the pits (driving in does not count), and so is `inPit` sent for the first time already 1 within 1 s of such a jump; `lap` going back and holding 0.75 s is a restart (0 or less is no lap); a `tyreWear*` falling more than 0.2 below its highest in the last second and holding 0.75 s is new tyres (all four tyres sent, or none read; the highest is kept across a gap); with no `inPit` sent, the speed jump between two live samples with the car then below 2 km/h for 0.75 s. At most once every 2 s. 0 = off. |

Fresh tyres and cold discs when the sim names a different car (`car=` on the identity line), else after the stream has been quiet for 10 minutes, and on a reset when `freshOnReset` is 1. A different car also starts the rest of the per-car learning over: the rolling factor per wheel, the usual corner load, the kerb detector and the engine's learned redline. A tyre in the air (see below) does none of this, and grinds no flat however locked.

**Ground contact** (no settings). A tyre is in the air when the sim says so (`onGround*` = 0), else when it carries under 3 % of the usual corner load (`load*`, the usual learned over 3 s while the car carries at least half of it), back on the ground above 8 %, else when its wheel hangs on its droop stop (`suspTravel*` within 3 mm of it, back on the ground past 6 mm). The droop stop is learned per car (and game): the suspension holding flat (within 1.5 mm for 50 ms) at least 25 mm beyond where it usually runs while the body falls all that time (`accHeave` 8.5 m/s2 or more under its own usual reading, which takes out a sender that leaves gravity in), above 15 km/h; until it is learned, the travel puts no tyre in the air. A wheel read as on its stop for 3 s, rolling, with the body not falling, is on the ground: the stop is forgotten until the next jump. Unknown means on the ground. A tyre in the air gets no road roughness through its corner (its road input holds, eased over 20 ms), no stones, crunch or puddles, no kerb and no slip, and the Wheels tile goes quiet for it.

Impacts fields (`impacts`; `freqHz` is the ring's carrier, 15 to 120 Hz, `durMs` its decay time constant, 10 to 200 ms). Per corner, one velocity per sim sample: `suspVel*` as sent, else worked out from `suspTravel*` (travel held still for 2.5 sample intervals counts as stopped, so a bump stop is seen though no new value arrives). A knock is a ring from zero, sign x severity x e^(-t / durMs) x sin(2 pi freqHz t), on a belt or shaker; on a post one raised-cosine jolt of 1/15 s, derated at 15 Hz, up when the faster of the two velocities was a compression, down when it was an extension. A corner knocks at most every 80 ms unless the new hit is 1.5 x what still rings. Routes take a `part`; the strongest corner plays.

| Field | Default | Notes |
|---|---|---|
| `fromMmS` | `400` | 100 to 3000: the jump in a corner's suspension velocity between two samples (mm/s) that starts a knock (severity 0). Measured: 1 to 40 knocks a minute by car and track. |
| `fullMmS` | `1500` | 300 to 8000, above `fromMmS`: the jump that is a full knock. |
| `heaveG` | `0.5` | 0 to 5, 0 = off: the jump in `accHeave` from one sample to the next (g) that knocks every corner, full at 3 x this. Nothing knocks with the car standing (under 2 km/h: a reset or a spawn drops it onto the ground). |
| `hitG` | `2.0` | 0 to 10, 0 = off: the jump in `accSurge` and `accSway` together (their combined change, g) that knocks every corner, full at 3 x this: a wall or a contact with another car. With `heaveG` the stronger of the two plays. A body jump (heave or hit) is the change from one sample to the next; on a feed faster than about 120 samples a second, the change over 12 ms, so it knocks as a 60 Hz feed does. A one-sample speed drop no car can make is a reset (nothing knocks for half a second), unless `accSurge` in the same sample is at least half the drop's rate: then it is a crash and knocks. |

Driveline-only fields (`driveline`):

| Field | Default | Notes |
|---|---|---|
| `clutch`, `clutchHz` | `1`, `10` | Clutch judder: mix (0 to 1) and carrier (4 to 20 Hz). Plays while the clutch pedal is between 15 % and 85 % with slip across it (engine rpm against the learned ratio for the gear times road speed; a launch under 5 km/h is full slip), scaled by throttle. Rolling, the pedal has to stay in that range a quarter of a second first (a shift's quick dip is no slip); a launch judders at once. The gear ratios are learned while a gear is held steadily (off the brake, the clutch up, no launch or wheelspin) over seconds of driving. |
| `lug`, `lugHz` | `1`, `7` | Lugging wind-up: mix (0 to 1) and carrier (3 to 15 Hz). Plays in gear at 50 % throttle or more between 12 % and 30 % of the redline, full at the low end. |
| `gearbox` | `0` | 0 synchro, 1 dog. Shapes the gear-shift thunk (synchro: 0.75 x, 1.4 x longer, lower; dog: full, 0.7 x shorter, higher, plus an engagement knock at 60 % throttle or more: 60 ms after a straight gear-to-gear shift, or as the next gear goes in when the shift passes through neutral with `ignoreN` on). |
| `ignoreN` | `1` | 0 off, 1 on: the Gear shift tile knocks once per shift, as the box leaves its gear; the neutral a sim shows mid-shift and the gear going in within half a second are the same shift (a dog box shifted under power adds its engagement knock as that gear goes in). A neutral held half a second is a real one, and the gear after it knocks. Off, going into neutral and into the next gear knock separately. Either way a gear counts only once it has held 45 ms (a one-frame junk gear is none). |
| `diff` | `0` | 0 to 1, 0 = off (an open diff): the differential's clunks at walking pace. An axle's split is its two wheels apart, from `wheelSpeed*` (needed: without them nothing plays). Limited slip (`diffType` 0): the driven axle's split, held to the free axle's split + 3 % (the corner's own geometry; all driven: the axle further apart held to the other + 3 %), from 5 % up to full at 15 %, x (0.5 + 0.5 x throttle; the 0.5 alone in neutral or with the clutch down), full below 8 km/h and gone by 20. Spool (`diffType` 1): the free axle's split from 6 % to full at 15 %, whatever the throttle, full below 10 km/h and gone by 30. Nothing below 2 km/h, with the free axle more than 40 % apart (the car rotating), under braking past 10 %, with a wheel locking or a tyre in the air. Each clunk a 45 Hz knock, spaced up to 15 % either way (never before the last has finished) and struck 80 to 100 %, at `diffHz` x (how fast the wheels turn apart, road speed x split, over 0.5 m/s; 0.3 to 1). |
| `diffType`, `diffHz`, `driven` | `0`, `8`, `0` | 0 limited slip, 1 spool; the clunks' rate when the wheels turn apart at 0.5 m/s or more (2 to 30); the driven wheels: 0 rear, 1 front, 2 all (a spool on all: none). |
| `whine` | `0` | Straight-cut gear whine mix (0 to 1): pitch following the engine buzz (see `whinePitch`) and stepping with the gear, level 0.3 + 0.7 x throttle, in gear with the clutch driving. |
| `whinePitch` | `1` | Where the whine sits against the Engine tile's buzz, 1st gear to 6th: 0 with the buzz (70 to 100 % of its pitch; the top gears beat against it, a slow pulsing), 1 below it (62 to 80 %), 2 an octave down (35 to 50 %), 3 above it (120 to 150 %). A gear whose pitch at the redline the control loop cannot carry (fewer than 8 samples a cycle) plays an octave down through its whole rev range: above the buzz does on a loop slower than about 1.5 kHz. |
| `shunt`, `shuntHz` | `0.5`, `40` | Backlash take-up knock (mix 0 to 1, carrier 20 to 80 Hz) when the throttle crosses 5 % and 20 % within 150 ms, rolling in gear; 1.4 x in a dog box, 0.8 x on a lift. |

A 0.9.6 file that still carries these two effects as `skid` and `lockup` is read through those keys once (amplitude, routes, jitter and the old carrier onto `scrubHz` / `lockHz`) and rewritten under the new keys on the next load.

Engine-only fields (`rpmVibe`):

| Field | Default | Notes |
|---|---|---|
| `cylinders` | `4` | Cylinders, or rotors when `layout` is Wankel (1 to 16). Sets how often it fires. |
| `litres` | `2` | Total displacement (0.1 to 30). Litres per cylinder set how hard each firing hits. |
| `layout` | `0` | 0 inline, 1 V, 2 flat/boxer, 3 Wankel, 4 two-stroke, 5 electric. Sets how much the block shakes and how the engine fires (two-stroke: every cylinder every rev; electric: no firing, a whine). |
| `maxRpm` | `0` | Redline. 0 = learned while you drive (highest rpm seen, set exactly on the first limiter hit). |
| `rock`, `thump`, `buzz` | `1` | Mix of the three parts (0 to 1): the idle rock, the firing thumps, the rpm-following buzz. |
| `order` | `0` | Buzz pitch as a multiple of crank speed (0.25 to 8). 0 = automatic, so the redline lands at the top of the range. |
| `limHit` | `1` | Limiter: strength of each return hit (0 to 2). |
| `limHz` | `12` | Limiter: cut rate (4 to 30 Hz). |
| `limJit` | `0` | Limiter: irregularity of the cut timing (0 to 1). |
| `inertia` | `0.5` | Mix of the rpm-squared reciprocating shake (0 to 1): load-independent, what remains on a lift. |
| `turbo` | `0` | 0 no, 1 yes. Shapes the lift-off event: a pop, or the blow-off whoosh and compressor flutter. |
| `liftoff` | `1` | Lift-off event strength (0 to 2), scaled by `boost` when the sim sends it. |
| `pops` | `0` | Overrun pops (0 to 1): fuel-cut crackle on a shut throttle above 30 % of the redline. |
| `foldback` | `0` | Firing thumps faster than the controller can play (half its loop rate: 250 a second on a 500 Hz PC, 1000 on a 2 kHz Pi). 0 wrap: as before, they fold back into a throb that falls as the revs climb. 1 stop: they fade out before that point and the buzz carries on. 2 keep rising: near that point every other firing takes over, then every fourth, so the felt pitch keeps climbing (an octave or two below the real firing rate up there). Yours: a car preset never changes it. |
| `tcCut` | `0` | Traction control dropping firings (0 to 1): while the sim's TC cuts, bursts of dropped firings, deeper with throttle, x this. 0 = the engine ignores TC (a modern TC trims torque smoothly); toward 1 for an ignition-cut TC. |

### global.shakerShaping

One entry per shaker that is not flat and off, by its number:
`{"shaker": <1 to 8>, "eq": {...}, "comp": {...}}`. A shaker with no
entry plays as it would with no shaping at all; an entry for a shaker
number the cards do not have is kept and does nothing. A save from the
page outside the ranges below is refused with the shaker named; a hand
edit outside them runs clamped, listed in the log at start.

`eq`: `on` (bool, default `false`) and `bands`, five objects in order,
each with:

| Field | Default | Notes |
|---|---|---|
| `type` | `highpass`, `bell`, `bell`, `bell`, `lowpass` | `highpass`, `lowshelf`, `bell`, `highshelf` or `lowpass`. The pass types are 12 dB an octave. |
| `on` | `false`, `true`, `true`, `true`, `false` | The band on or off. |
| `hz` | `20`, `30`, `50`, `80`, `150` | The band's frequency, 10 to 300 Hz: a bell's centre, a shelf's or pass filter's corner. |
| `db` | `0` | Gain, -24 to 12 dB (bells and shelves; the pass types ignore it). |
| `q` | `1` (`0.71` at the ends) | 0.3 to 8: a bell's width (higher is narrower), a shelf's slope, a pass filter's peak at its corner (0.71 is none). |

`comp`:

| Field | Default | Notes |
|---|---|---|
| `on` | `false` | The compressor on or off. |
| `thresholdDb` | `-18` | -48 to 0 dB (0 dB = full scale): above it the level is turned down. |
| `ratio` | `3` | 1 to 20: how much. At 4, a level 12 dB over the threshold comes out 3 dB over it. |
| `kneeDb` | `6` | 0 to 18 dB: how gently it starts around the threshold. |
| `attackMs` | `10` | 1 to 100 ms: how fast it turns a rise down. |
| `releaseMs` | `200` | 20 to 2000 ms: how fast it lets go. Keep it longer than a bass cycle (25 ms at 40 Hz) or it bends each wave. |
| `makeupDb` | `0` | 0 to 18 dB of gain after it, to bring the level back up. |

### axes[] (one object per drive)

| Field | Type | Default | Notes |
|---|---|---|---|
| `slaveIndex` | int | position | 1-based EtherCAT bus position. |
| `name` | string | `"Drive N"` | Label for UI and logs. |
| `mode` | string | `"csp"` | DS402 mode at init. `csp`: cyclic sync position, strict tracking. `pp`: the drive's internal profile generator hunts the target, a softer motion character. `torque`: CST, for belt tensioners and device axes (shifter/pedal require it). (`cst` in old configs is normalised to `torque`.) |
| `axisType` | string | `"linear_vertical"` | `linear_vertical`, `linear_horizontal`, `rotary_lever`, `belt`, `shifter`, `pedal`. The device types (`shifter`, `pedal`) are force-feedback devices: torque mode only, homed by a gentle stall search against a travel stop, engaged/released via their own commands, never touched by belt or unpark commands. Their feel lives in the nested `device` object below. For `rotary_lever` the engineering unit is DEGREES at the lever shaft: `strokeMm` = arc travel in degrees, velocities/accels in deg/s and deg/s2, `homingBackoffMm` in degrees. Internally `ballscrewPitch` is pinned to 360 (360 units per output rev - the web editor forces and hides it) and `reductionRatio` carries the gearbox (e.g. `"50:1"`), giving counts/deg = encoderCountsPerRev x ratio / 360. Motion path, homing, guards, and commissioning are unit-agnostic and behave identically. |
| `invertDir` | bool | `false` | The axis's mechanical polarity: tick (true) for a foldback linkage, leave off for an inline actuator. Determines which motor direction is "retract", so it sets the homing search direction AND the telemetry response together (one mechanical reversal flips both). If a new axis homes toward the wrong end, this is the setting to flip. Since 0.9.2; before that it only reversed the telemetry response. |
| `strokeMm` | double | `100.0` | Usable travel (linear types). Homing's stroke guard trips at 1.5x this if the hardstop is never found. |
| `ballscrewPitch` | double | `10.0` | mm per motor revolution (linear types). |
| `encoderCountsPerRev` | double | `131072.0` | Encoder resolution (A6 family: 131072). Change only for a different drive family. |
| `countsPerMm` | double | derived | `encoderCountsPerRev * reduction / ballscrewPitch`, recomputed at load and on edit. Single source of scaling truth. Do not set by hand. |
| `reductionRatio` | string | `"1:1"` | Gear or belt reduction (rotational and belt types). |
| `homeDirection` | string | `"negative"` | Which stop to home to, in travel terms: `negative` (default) homes to the **retracted** stop, `positive` to the **extended** stop (the rare park-extended case, e.g. an inline actuator you want resting extended). The raw motor direction is derived from this together with `invertDir` -- this field is no longer a raw direction. After homing, position always counts away from whichever stop was found, so a misconfigured axis can home to the unintended end but can never be commanded through it. |
| `parkMode` | string | `"endstop"` | `endstop` (park at the backoff point after homing - verticals, where gravity holds the axis at the bottom) or `center` (park at mid-stroke - the natural rest for a horizontal axis). Both run the same torque-based endstop search; this only sets where the axis parks. Any other value behaves as `endstop`. Named `homeMode` before 0.9.2, which read as though it chose how the axis homed; the old key is still accepted. |
| `homingBackoffMm` | double | `1.5` | Back-off from the hardstop after detection. |
| `homingSpeed` | double | `250.0` | Homing approach speed command. **Not mm/s**: a per-cycle step multiplier applied against a fixed reference dt, so the achieved speed also depends on loop rate and drive gain. Too slow faults the search (torque never builds); values below about 10 are not usable on the reference hardware, and a low value on a long axis can exhaust the 60s search timeout. The timeout message reports the measured mm/s. Named `homingSpeedMmS` before 0.9.2; the old key is still accepted. |
| `homingTorquePct` | int | `25` | Torque threshold for hardstop detection, percent of rated. |
| `maxVelocityMmS` | double | `200.0` | Per-axis velocity cap. |
| `maxAccelerationMmS2` | double | `10000.0` | Acceleration cap. Also the source of the tracking filter's braking clamp. |
| `hapticsMaxMm` | double | `3.0` | Position (CSP) axes: the largest offset a haptic effect may add to the axis's position, 0 to 10 mm. `0` = this axis takes no haptics. Effects are additionally held to what the axis can follow at their carrier frequency: the smaller of this cap, `positionBudget x maxVelocityMmS / (2 pi f)` and `positionBudget x maxAccelerationMmS2 / (2 pi f)^2`. The offset rides on the motion cue, which keeps priority, and the sum is still bound by the axis limits. Only while ONLINE; ignored for torque and PP axes. |
| `maxJerkMmS3` | double | `60000.0` | Retired, ignored. Loaded and saved for round-trip compatibility only; its consumer (the blending s-curve planner's jerk stage) no longer constrains anything. Safe to leave at any value. |
| `followingErrorWindowMm` | double | `100.0` | Per-axis drive-side following-error window, written to object 0x6065 during init (counts = mm x countsPerMm). 100 mm is deliberately wide to tolerate PDO noise without false trips; since 0.9.5 the written value is additionally clamped to the axis's own travel (a window wider than the stroke could never trip, disabling the protection), logged when it happens. The config value itself is kept. |
| `trackingWnHz` | double | `30.0` | The one feel knob for the ONLINE tracking filter (critically damped 2nd-order follower, only active in `filter` conditioning mode). Group delay is about `2/wn`: 10.6 ms at 30 Hz. Raise for tighter tracking, lower for more smoothing. Capped at 125 Hz. No overshoot at any amplitude: the guarantee comes from the braking-aware velocity clamp, not from jerk. |
| `unparkTimeSec` | double | `3.0` | Unpark trajectory duration. |
| `parkTimeSec` | double | `3.0` | Park trajectory duration. |
| `onlineHoldTimeoutSec` | double | `15.0` | Staged response to lost telemetry. Short dropouts (under ~2 s) are ridden out in place. Beyond that the axis eases to center, and at this timeout it parks, once the channel stream (NULLCATY / NULLCATX) has also stopped for 2 s (frozen counts as stopped only with `ncxFrozenMs` set): while a game still sends its channels with the motion line gone (a sender of channels alone, the motion software stopped) the axis waits at center with its haptics, and a belt on `"motion"` waits taut at its minimum. Any returning frame resumes tracking. Arms only after the first valid frame. |
| `spikeFilterEnabled` | bool | `false` | Reject single-frame jumps larger than `spikeMaxMm`. |
| `spikeMaxMm` | double | `5.0` | |
| `torqueMinPct` | double | `5.0` | Torque axes: floor tension while tracking, percent of rated. |
| `torqueMaxPct` | double | `50.0` | Torque axes: tension at full-scale telemetry. The drive's own 0x6072 limit is the hard ceiling above this. |
| `beltSlewPctPerSec` | double | `20000.0` | Belt guard: the fastest the belt tension from your motion telemetry (or from g, with `beltSource` `"g"`) may change, in % of rated torque per second, applied each control cycle. It shapes the tension cue your motion software sends (and any vibration it mixes into it), limits how far a frame that jumps can move the belt in one cycle, and paces the ease back to minimum tension when telemetry stops, the take-up when it returns and the relaxer's ease (`beltRelaxerSec`). nullCAT's own haptic effects on the belt are not limited by it. Lower is softer: at 20000 the tension can move 40% in one cycle on a PC (500 Hz) and 10% on the Pi (2 kHz), so a jump across the default 5 to 50% range takes 2 to 4 ms; at 3000 it takes about 15 ms. |
| `beltOverspeedRpm` | double | `600.0` | Belt guard: sustained shaft speed above this means the load is lost (snapped or detached belt). |
| `beltOverspeedMs` | double | `200.0` | Persistence for the overspeed trip. Transient flicks reset the timer. Trip result: torque zero, latched slack; only an explicit belt tension command re-tensions. |
| `beltMaxTravelRevs` | double | `3.0` | Belt guard: cumulative net winding since tension-up. Catches a slow continuous spin that stays under any rpm threshold. `0` disables; otherwise 0.5 to 100 motor revs. |
| `beltMaxRpm` | double | `800.0` | Master-side velocity fold knee. Commanded tension folds to zero across a band above this speed, capping the slack-take-up lunge. `0` disables the fold (not recommended); otherwise 100 to 3000 rpm. This fold is the enforced speed limit on A6 CST axes; the drive-side speed objects do not restrain CST (see DRIVE_TUNING.md). |
| `beltRelaxerSec` | double | `0.0` | Belt guard: sustained near-max dwell. Tension at or above `beltRelaxerPct`% of `torqueMaxPct` for this long eases to minimum until demand drops, at the rate `beltSlewPctPerSec` allows (quick at the default). Pre-empts the drive's i2t overload fault. `0` disables; otherwise 2 to 120 s. |
| `beltRelaxerPct` | double | `80.0` | |
| `beltSource` | string | `"motion"` | Belt cue source. `"motion"`: the motion software's tension on this axis's motion-line slot, mapped onto `torqueMinPct`..`torqueMaxPct`. `"g"`: nullCAT maps the car's g (the `accSurge`, `accSway` and `accHeave` channels, protocol 1.9) onto the same range, by the fields below; the motion line's value for the axis is unused. Either way the stale-stream stages (hold, ease to minimum, park slack), the relaxer, the slew cap and the speed fold apply. With `"g"` the stream is the channel stream, which goes quiet whenever the game pauses or loses focus: the belt holds, then eases to minimum and stays taut. It slackens by itself only with the posts, once the motion software's stream has also been gone for `onlineHoldTimeoutSec` (with no motion stream at all it stays taut at minimum until you slack it). A value past 8 g is a junk frame and is ignored; a channel that stops changing for half a second counts as no g. The `beltG*` fields below are checked on save only with `"g"` (with `"motion"` they are unused). |
| `beltGMode` | string | `"decel"` | With `beltSource` `"g"`: what the braking and acceleration do. `"decel"` braking (`accSurge` above 0, as SimHub sends it) tightens, `"accel"` acceleration (below 0), `"both"` either, `"off"` neither. A sender whose sign runs the other way is answered by picking the other mode. |
| `beltGSway` | string | `"off"` | With `"g"`: the cornering g (`accSway`) adds to the pull in `"left"` (`accSway` above 0) or `"right"` (below 0) hand corners, or `"both"`. With a belt on each shoulder, give each its own side; if one tightens in the wrong corners, pick the other side. |
| `beltGSwayMix` | double | `1.0` | With `beltGSway` on: how much a g of cornering pulls against a g of braking or acceleration. 0 to 3. |
| `beltGHeave` | string | `"off"` | With `"g"`: the vertical g (`accHeave`) adds to the pull, as sent and for as long as it lasts (a banking, a long compression). Senders leave gravity out (it reads 0 standing still); one that puts it in reads about 1 g standing still, and that is taken off as a constant, learned once the car has stood still and steady for 1 s. `"lift"` (below 0: over a crest, the car going light), `"press"` (above it: into a compression, a banking) or `"both"`. Braking, cornering and heave all `"off"` is flagged on load: the belt would never tighten. |
| `beltGHeaveMix` | double | `1.0` | With `beltGHeave` on: how much a g of vertical change pulls against a g of braking or acceleration. 0 to 3. |
| `beltGFromG` | double | `0.05` | With `"g"`: below this many g (braking or acceleration, cornering and heave at their shares, added up) the tension stays at `torqueMinPct`. 0 to 2. |
| `beltGFullG` | double | `1.5` | With `"g"`: the g (added up as for `beltGFromG`) that reaches `torqueMaxPct`. 0.2 to 6, at least 0.05 above `beltGFromG`. While the haptics `beltFullG` (the type of car's) is set, that one is used instead. |
| `beltGCurve` | double | `1.0` | With `"g"`: the mapping's shape, tension share = (g share) to this power: 1 a straight line, above 1 softer at small g. 0.3 to 3. |
| `beltGSmoothMs` | double | `30.0` | With `"g"`: first-order low-pass on the g before the mapping (the channel arrives about 60 times a second). 0 (off) to 250. A teleport (a reset, a restart: the speed jumps more than 30 km/h from one value to the next, or the road under the car more than 2 m in height) holds the g off for a second with the belt at its minimum, so the g spike it brings never pulls; a crash, whose speed falls less than that in a frame, is felt. When the g comes back after it was away (a pause, the end of that second, a sender repeating its last values), the belt eases back in over 0.4 s from where it is; a car pulling away (under 10 km/h), a crash and a short stutter in the stream pull at once. A car standing with the throttle shut (at or under 5 %) gives the belt no g at all: games send g no car makes while they load a map or put a car down. Standing: under 3 km/h for 0.3 s, or the first speed after the channel starts again (a load, a pause, a reset, the belt tensioned) under 10 km/h; it lasts until 10 km/h. Past 5 % throttle the g counts again at once (a launch pulls with no delay); the brake changes nothing; with a sender that sends no throttle or no speed the g always counts. The log says so once each time it leaves out 0.3 g or more. |
| `beltGCrashPct` | double | `50` | With `"g"`: after a crash (a hit past 8 g with the speed 30 km/h or more under the most of the 0.6 s before it, within 0.6 s after) a second's look, the g taken as it comes. If the car is then under 20 km/h and its g still rough (the fast part of surge and sway over about 0.2 g, as a wrecked car's physics send noise), the g counts at this percent until it stays under that for a second, the car passes 30 km/h, a teleport (a reset), or the sim names another car; then back to full over half a second. A stream that pauses defers the look and counts no quiet. Needs the speed and surge (sway optional). A wreck standing with the throttle shut gets no g at all (see `beltGSmoothMs`), so the share is what a wreck on the throttle or still rolling gets, and any wreck from a sender with no throttle. 0 to 100; 100 = off. Applies live. |

`rotationCount` in old rig files is ignored on load and no longer saved.

### axes[].device (device axes only)

Present only on `shifter`/`pedal` axes: the force feel and the torque
homing. All positions are motor revolutions in the HOME frame (exactly as
configured: neutral, detents, stops); `dir` alone maps a mirrored
mechanical build. Unlike every other setting, the `device` object
LIVE-APPLIES on save the moment that device is limp (staged if engaged,
landing on release) - feel tuning never needs a restart. Curves are `[[x, y], ...]` node arrays sampled
piecewise-linear with ends clamped; `y` is the force RESISTING
displacement at `x` (percent of rated torque). A curve whose first `x` is
negative is sampled as drawn (asymmetric); otherwise it is mirrored about
zero. The web Devices section ships starter presets for the whole object.

| Field | Type | Default | Notes |
|---|---|---|---|
| `dir` | double | `1` | `+1` or `-1`: maps the model's force onto the motor's torque sign (and motor position onto the device frame). Flip for a mirrored build; never edit the geometry for that. |
| `neutralRev` | double | `0.0` | Rest position, revs from home. |
| `springCurve` | nodes | `[]` | Centring force vs displacement from neutral. Empty contributes nothing. |
| `detents` | double[] | `[]` | Detent centre positions (home frame). Only the nearest one acts. |
| `detentCurve` | nodes | `[]` | Force profile relative to a detent centre. Drawn rising through zero it captures; inverted it pushes through (over-centre click). |
| `stopMinRev` / `stopMaxRev` | double | `-0.07` / `0.07` | Soft end stops. Homing lands on the `homeDir` stop and latches the frame there. |
| `stopSpring` | double | `20000` | Stop wall stiffness, %/rev. |
| `stopDamp` | double | `60` | Extra damping inside the stop, %/(rev/s). |
| `lashRev` | double | `0.0` | Free-play band about neutral (worn-linkage feel). |
| `dampPctPerRevS` | double | `15` | Viscous damping everywhere. |
| `frictionPct` | double | `0.0` | Dry (Coulomb) friction opposing motion - the mechanical-linkage feel viscous damping alone cannot give. `0` = off. |
| `breakoutScale` | double | `1.0` | Detent force multiplier while pulling OUT of a slot: into gear easy, out of gear firm. `1` = symmetric. |
| `velLpfHz` | double | `40` | Velocity estimate low-pass. |
| `maxForcePct` | double | `100` | Model output clamp, % of rated. Above it only the drive's own 0x6072 torque limit still caps (`torqueMinPct`/`torqueMaxPct` are belt fields; the device path never reads them). |
| `homeTorquePct` | double | `30` | Homing push, % of rated (5 to 100). Keep low: it presses a mechanism against its own stop. |
| `homeDir` | double | `-1` | Which stop homing pushes toward, in the DEVICE frame: `-1` = `stopMinRev`, `+1` = `stopMaxRev`. |
| `slewPctPerSec` | double | `20000` | Output slew cap. A feel knob at the default; still the safety envelope for a bad curve edit landing mid-session. |
| `thermalDwellSec` | double | `0.0` | Sustained near-ceiling output for this long eases to zero until demand drops (pre-empts drive i2t). `0` disables. |
| `thermalPct` | double | `80` | Fraction of `maxForcePct` that counts as near-ceiling. |
| `foldRpm` | double | `0.0` | Anti-runaway velocity fold knee (same idea as `beltMaxRpm`). `0` disables. |
| `clutchBitePct` | double | `0.0` | State effect (needs a bound `clutchPct` channel): clutch reading below this = the clutch is driving, so moving the lever out of gear blocks and grinds. `0` disables all clutch logic. If the stream stops, every effect drops out and the plain feel remains. |
| `blockGain` | double | `0.0` | Extra force scale while blocked (the whole field stiffens by `1 + blockGain`). `0` = off. |
| `grindAmpPct` | double | `0.0` | Grind texture amplitude while blocked and pushing, % of rated. `0` = off. |
| `grindFreqHz` | double | `33` | Grind texture frequency. |
| `blockStartRev` | double | `0.01` | How far out of the nearest detent the lever must be before block/grind engage (a settled lever in gear is never affected). |
| `rpmMatchPct` | double | `0.0` | Revmatch let-in window, % of the target rpm. With `rpm`, `speedKmh`, and `gear` channels bound, a clutchless shift goes IN (no block, no grind) when the engine speed is already within this window of what the destination gear needs at the current road speed. The per-gear ratios are learned automatically while you drive and remembered per car in `carcache.json` (machine state beside the configs - safe to delete, never hand-edited). `0` disables. |

## Telemetry wire format (UDP input)

What the controller accepts on `telemetryPort`, for anyone integrating motion
software other than SimHub (any tool that can send a custom UDP string
works). One packet per datagram; the parser's exact semantics are pinned
by `TestTelemetryParse`.

```
NULLCAT,<axis1>,<axis2>,...,<axisN>
```

- **Header (required):** everything before the **first comma** must spell
  `NULLCAT` - case-insensitive, embedded whitespace ignored (`null cat ,`
  parses). Anything else, or a packet with no comma, is rejected whole.
- **Values:** comma-separated **decimal** numbers (`32767`, `48000`,
  scientific notation all fine - C `strtod` rules). Bare hexadecimal like
  `7FFF` does NOT parse (a leading digit is read as decimal, letters are
  garbage) - configure the sender for decimal output.
- **Scaling: 16-bit UNSIGNED decimal, and ONLY that.** `0..65535` with
  `32767` = axis centre; full scale spans the axis's configured `strokeMm`
  (so the same wire value moves a 230mm surge proportionally further than
  a 100mm heave). This is SimHub's *Decimal (string)* / 16-bit mode; in
  tools offering a signed/unsigned choice (FlyPT Mover), pick UNSIGNED -
  signed values parse without an error and every axis then sits
  mis-centred against an endstop. Sanity check: an idle rig should be
  sending values near `32767` on every channel. Out-of-range values are
  clamped to the ends of travel. Before 0.9.3 an undocumented
  heuristic guessed "values under 500 are millimetres"; that guess is gone -
  small numbers now mean what 16-bit says they mean (near the low end of
  travel), so a sender emitting raw mm offsets must be reconfigured.
- **All-zeros frames are ignored:** a frame where *every* value is exactly
  `0` is treated as no telemetry (feeding the normal telemetry-loss standby)
  rather than as a command to slam every axis to one end - some telemetry
  tools emit all-zeros while idling at a menu. A frame with any nonzero
  value is a real command, including genuine zeros on individual axes.
- **Axis order:** value 1 feeds your first configured axis (chain order),
  value 2 the second, and so on. At most **10** values are read; extras
  are ignored.
- **Every slot must be present:** an empty or unparseable field is
  *skipped and the remaining values shift down* onto the wrong axes.
  Always send a value for every axis.
- **No lifecycle tokens:** the controller gates motion on its own
  readiness, never on the sender's lifecycle - send only motion lines.
- No timestamp field, no trailing newline required. Telemetry is
  considered lost after ~300 ms without a fresh motion packet; axes hold
  center until it resumes.

### NULLCATX channel packets (device and haptic effects)

A second line format on the SAME port feeds the force-device effects
(shifter/pedal - see the Devices section of the web UI):

    NULLCATX,<ch0>,<ch1>,...,<chN>

- Same parsing rules as motion lines (decimal CSV, case-insensitive
  header, skipped fields compact). At most **96** channels are read.
- The channels are plain numbers in whatever units the sender has; the
  rig's `ncxBindings` config says which channel means what and rescales
  it. Send raw sim values (rpm, speed, gear, clutch) - no shaping on the
  sender side.
- Independent of the motion stream: either runs without the other, at
  its own rate (the reference senders run between 60 Hz, SimHub's tick, and
  about 333 Hz, the direct feed). A NULLCATX packet never counts
  as motion telemetry - it cannot hold off the motion-loss standby.
- If the channel stream stops for 500 ms, every state effect drops out
  and devices fall back to their plain configured feel.
- The same channels can be sent by name instead, with no bindings:
  `NULLCATY,rpm=6500,gear=3,slipAngleFL=4.2,...`, plus `game=` and
  `car=` for the sim identity. See Docs/PROTOCOL.md.

## Tips

- The reference JSONs ship next to the executable, so you can check every
  default on the target machine without the repo.
- After a save from the web page: haptics, shaker and device tuning apply
  live; a change to the rig's axes applies on the next Initialize; host.json
  changes need a restart, except a sound card's level, which is taken at
  once. The header shows a pending pill until the change is
  in, and says which of the two it is waiting for. buttons.json applies live.
- To minimise RT-thread logging cost while keeping error visibility:
  `"logMinLevel": "warning"`, `"diagEnabled": false`.
