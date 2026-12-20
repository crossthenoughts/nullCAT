// SPDX-FileCopyrightText: 2026 Tim Palmgren (Ø Werks) <tim@zerowerks.co.nz>
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
// ============================================================
// Config.h - application + per-axis configuration structures.
//
// Scaling pipeline:
//   countsPerMm = encoderCountsPerRev * reduction / ballscrewPitch
//
//   Computed at config load and any time the dialog mutates either
//   field. A6Drive consumes countsPerMm directly via the single-arg
//   setScaling(double countsPerMm) - one scaling pipeline, one
//   source of truth.
//
// AppConfig::validate() returns a list of error strings.
// Empty = valid. Called between load() and initialize().
// ============================================================

#include <string>
#include <vector>
#include "HapticsRegistry.h"   // haptics::EffectParams / EngineParams + the effect table
#include "ShakerShape.h"       // haptics::ShakerShape (per-shaker EQ + compressor)
#include "NcxTokens.h"         // the sim channel token registry
#include <array>
class QJsonObject;             // the haptics-object statics below; only Qt-linked callers use them

// One node of a piecewise-linear curve (x = position in the device's unit,
// y = force in % of rated). The web curve editor edits exactly these.
struct CurveNode { double x = 0.0; double y = 0.0; };

// Control-loading device parameters (families shifter/pedal), rendered by
// DeviceForceModel as a signed force field from the axis's own encoder
// position. Positions are MOTOR-SHAFT REVOLUTIONS from the homed reference;
// forces are % of rated torque. Serialized as ONE nested "device" object in
// each rig.json axis so presets map onto it 1:1 and merge-on-save treats it
// as a unit. Generic across the family: a pedal is the same field with no
// detents. The L2 state modifiers (force scale, neutral offset, textures)
// arrive over NULLCATX later and are NOT config - config is character.
struct DeviceParams
{
    double dir            = 1.0;     // +1/-1 flips the whole model
    double neutralRev     = 0.0;     // rest position, revs from home
    std::vector<CurveNode> springCurve;   // centring force vs (pos - neutral), signed x
    std::vector<CurveNode> detentCurve;   // one detent profile, x relative to detent centre
    std::vector<double>    detents;       // detent/gate centre positions, revs from home
    double stopMinRev     = -0.07;   // soft end stops (revs from home)
    double stopMaxRev     =  0.07;
    double stopSpring     = 20000.0; // % per rev past a stop
    double stopDamp       = 60.0;    // % per rev/s inside a stop
    double lashRev        = 0.0;     // zero-force free-play halfwidth about neutral
    double dampPctPerRevS = 15.0;    // viscous damping everywhere
    double frictionPct    = 0.0;     // dry (Coulomb) friction opposing motion; 0 = off
    double breakoutScale  = 1.0;     // detent force multiplier pulling OUT of a slot; 1 = symmetric
    double velLpfHz       = 40.0;    // velocity low-pass corner
    double maxForcePct    = 100.0;   // model output clamp (above it only drive 0x6072 caps)
    // Torque-only homing (HomingKind::Torque): push toward a travel stop.
    double homeTorquePct  = 30.0;
    double homeDir        = -1.0;    // search direction sign
    // Family guards (device-domain instances of the torque-guard primitives;
    // the belt keeps its own field-proven set untouched).
    double slewPctPerSec   = 20000.0; // high: the slew cap is a feel knob here
    double thermalDwellSec = 0.0;     // sustained >= thermalPct eases to zero; 0 = off
    double thermalPct      = 80.0;
    double foldRpm         = 0.0;     // velocity fold knee (anti-runaway); 0 = off
    // State-layer effects (NULLCATX-driven). Config here is still CHARACTER
    // - how blocking/grinding FEEL when they happen; the per-cycle decision
    // comes from the bound channels via DeviceStateLayer. Every effect is
    // inert by default AND inert whenever the channel stream is stale.
    double clutchBitePct  = 0.0;   // clutchPct below this = clutch driving; 0 disables clutch logic
    double blockGain      = 0.0;   // extra force scale when shifting clutch-up; 0 = off
    double grindAmpPct    = 0.0;   // grind texture amplitude when blocked and pushing; 0 = off
    double grindFreqHz    = 33.0;
    double blockStartRev  = 0.01;  // displacement from the nearest detent where block/grind engage
    double rpmMatchPct    = 0.0;   // revmatch let-in window (% of target rpm); 0 = off
};

// One NULLCATX channel binding: wire slot -> semantic token, engineering
// value = raw * scale + offset. The wire stays dumb numbers; the RIG says
// what they mean, so any exporter (SimHub DLL, FlyPT template, custom
// script) can feed the same effects. Lives in rig.json global (portable).
// Known tokens: rpm, speedKmh, gear, clutchPct, throttlePct.
struct NcxBinding
{
    std::string token;
    int    slot   = 0;    // 0-based channel index on the wire (0..15)
    double scale  = 1.0;
    double offset = 0.0;
};

struct DriveConfig
{
    int         slaveIndex        = 1;
    std::string name              = "";

    // Drive mode set during init (csp, pp, torque)
    std::string mode              = "csp";

    // Axis type
    std::string axisType          = "linear_vertical";

    bool        invertDir         = false;

    // Linear actuator geometry
    double  strokeMm          = 100.0;
    double  ballscrewPitch    = 10.0;        // mm per motor rev

    // Encoder counts per motor revolution (A6/AS715N family = 131072).
    // Exposed as an Advanced field so future drives with different
    // encoder resolutions can be supported without code changes.
    double  encoderCountsPerRev = 131072.0;

    // Derived scaling: countsPerMm = encoderCountsPerRev / ballscrewPitch.
    // Computed at load() and on dialog edit. Read directly by
    // EtherCATMaster + A6Drive - single source of truth.
    double  countsPerMm       = 13107.2;

    // Belt / rotational
    std::string reductionRatio    = "1:1";

    // Homing
    std::string homeDirection     = "negative";
    // parkMode selects the PARK position only; it has no effect on homing,
    // which always runs the torque search in homeDirection. "center" parks at
    // mid-stroke, anything else parks at homingBackoffMm. (Was "homeMode"
    // until 0.9.2, which read as though it chose how the axis homed.)
    std::string parkMode          = "endstop";
    double  homingBackoffMm   = 1.5;
    // NOT true mm/s: a per-cycle step multiplier applied against a fixed
    // reference dt, so the achieved speed also depends on loop rate and drive
    // gain (see HomingSequence::homingStepMm). Too low a value can exhaust the
    // search timeout on a long axis.
    double  homingSpeed    = 250.0;
    int     homingTorquePct   = 25;

    // Motion limits
    double  maxVelocityMmS    = 200.0;

    // S-curve trajectory parameters (BLENDING planner only; the ONLINE follower
    // ignores jerk). Default jerk satisfies the reversal-time inequality
    // jmax >= 2*amax^2/vmax for the default envelope (2*2000^2/200 = 40000).
    double  maxAccelerationMmS2 = 10000.0;
    double  maxJerkMmS3         = 60000.0;

    // Drive-side following-error window (0x6065), PER AXIS. Written to the drive
    // over SDO during SafeOp (counts = followingErrorWindowMm * countsPerMm).
    // A per-axis drive characteristic, so it travels with the rig. 0 disables.
    double  followingErrorWindowMm = 100.0;

    // ONLINE CSP tracking filter (critically-damped 2nd-order follower).
    // trackingWnHz is the corner frequency AND the only feel knob (smoothness vs
    // responsiveness); wn = 2*pi*trackingWnHz, group delay ~= 2/wn (~10.6ms at
    // 30Hz). The no-overshoot guarantee comes from the braking-aware velocity
    // clamp derived from maxAccelerationMmS2, not a jerk limit -- so maxJerkMmS3
    // is NOT wired to this filter (it still drives the BLENDING s-curve planner).
    double  trackingWnHz             = 30.0;

    // Soft start/stop
    double  unparkTimeSec     = 3.0;
    double  parkTimeSec       = 3.0;

    // ONLINE stale-telemetry response: total seconds to hold before parking.
    // Drop < ~2s is ridden out in place; beyond that the axis eases to center
    // (level standby); at this timeout it parks. Resumes ONLINE on any new frame.
    double  onlineHoldTimeoutSec = 15.0;

    // Filtering
    bool    spikeFilterEnabled= false;
    double  spikeMaxMm        = 5.0;

    // Torque mode (CST) - belt tensioner. Values are % of motor RATED torque
    // (100 = rated, up to ~300 = peak). telemetry raw 0..65535 maps linearly to
    // [torqueMinPct, torqueMaxPct]; the belt never drops below torqueMinPct while
    // tracking. The drive's 0x6072 (max torque) is the HARD ceiling above these.
    double torqueMinPct = 5.0;
    double torqueMaxPct = 50.0;

    // Belt guards (torque mode only). NOTE all values are MOTOR-side: with a
    // reduction ratio R the strap sees torque x R and the motor spins R x faster
    // for the same strap speed, so revisit these (and torqueMax) when R changes.
    //  - Slew: a cap on how fast the TELEMETRY tension may change, applied per
    //    control cycle (rate x cycle time) in stepBeltOnline, before the haptics
    //    overlay. It shapes the motion software's tension cue (and any vibration
    //    it mixes into it), limits how far one frame that jumps moves the belt,
    //    and paces the stall ease-to-min, the relaxer's ease to min and its
    //    release, the take-up when the stream resumes and the recovery after a
    //    velocity fold. nullCAT's own haptic overlay is added later with no
    //    slew, so this never limits the belt effects. A sine at f Hz and A % in
    //    the cue needs 2*pi*f*A %/s. At 20000: 40% per cycle at 500 Hz (a 5..50%
    //    jump in 2 cycles, 4 ms), 10% per cycle at 2 kHz (~2.5 ms); at 3000
    //    ~15 ms either way. 3000 through 0.9.8; 20000 from 0.9.9.
    //  - Overspeed: sustained shaft speed = lost load (snapped/detached belt). Trip =
    //    |rpm| > beltOverspeedRpm continuously for beltOverspeedMs -> torque 0 +
    //    latched slack (PARKED; ONLY an explicit TensionBelts re-tensions --
    //    unpark never touches belts). Transient haptic flicks and hand pulls
    //    reset the timer; they never persist.
    //  - Relaxer: sustained near-max dwell guard (force/thermal axis). Tension >=
    //    beltRelaxerPct% of torqueMaxPct for beltRelaxerSec -> ease to torqueMin
    //    (at the slew cap's rate, so quick at 20000) until demand drops below
    //    (pct-10)%. 0 sec = disabled. Also pre-empts the
    //    drive's i2t overload fault (which would park the whole rig).
    //  - Travel cap: cumulative NET winding since tension-up. An rpm threshold can
    //    miss a slow continuous spin (bare shaft at min tension idles below any sane
    //    rpm limit); net travel can't -- with a belt attached the strap bounds net
    //    winding to ~1 rev, so >beltMaxTravelRevs motor revs = load lost at ANY speed.
    //    Reference re-seeds on every tension-up/unpark.
    //  - Max rpm (MASTER-SIDE velocity fold, beltVelocityFold): caps the
    //    slack-take-up lunge. A momentary slack (lean/shift/pull-release) makes the
    //    motor a free shaft at commanded tension. Commanded tension folds linearly
    //    to zero across a band above beltMaxRpm, reacting one RT cycle after the
    //    knee -- speed tops out just above it (800rpm = 1.26 m/s strap on a 30mm
    //    barrel, ample take-up). A snapped belt sits at the knee until the
    //    overspeed guard's persistence trips latched slack.
    //
    // The drive fault 0x8400 (panel Er06.0) is the drive's RUNAWAY
    // PROTECTION, not overspeed: a CST belt is by design dragged by the
    // driver against its torque, which the check reads as
    // motion-inconsistent-with-torque (manual p181). Remedied by C06.20=0 on
    // torque drives -- a ONE-TIME provisioning/panel write (see
    // drive_profiles torqueOnly), NOT app-managed. The drive-side speed objects
    // (0x607F, C03.47/48) do not restrain CST on the A6 (C03.47/48 are
    // local-mode-only per manual p239); the fold is the enforced speed limit.
    double beltSlewPctPerSec = 20000.0;
    double beltOverspeedRpm  = 600.0;
    double beltOverspeedMs   = 200.0;
    double beltMaxTravelRevs = 3.0;     // 0 = disabled
    double beltMaxRpm        = 800.0;   // fold knee; 0 = fold off (NOT recommended)

    // Haptics on a POSITION (CSP) axis: the largest offset in mm any effect may
    // add to the commanded position (0 = this axis takes no haptics). The
    // amplitude is further limited per cycle to the share of the axis's
    // velocity/acceleration limits set by the rig-global
    // hapticsPositionBudget, so a 35 Hz texture on a heavy vertical lands at
    // what the actuator can actually follow, never a demand the drive clips.
    double hapticsMaxMm      = 3.0;
    double beltRelaxerSec    = 0.0;     // 0 = disabled
    double beltRelaxerPct    = 80.0;
    // Belt cue: where the tension comes from.
    //  "motion": the motion software's tension on this axis's slot of the
    //            motion line (as ever).
    //  "g":      nullCAT maps the car's g (the channels accSurge, accSway
    //            and accHeave, protocol 1.9) straight onto
    //            torqueMinPct..torqueMaxPct.
    // With "g", what tightens it, per axis of the car (a sender whose sign
    // runs the other way is answered by picking the other one):
    //   beltGMode  surge: "decel" braking (accSurge above 0, as SimHub
    //              gives it), "accel" accelerating, "both", "off"
    //   beltGSway  sway:  "left", "right" (corners one way or the other),
    //              "both", "off" (the default)
    //   beltGHeave heave, as sent and held (any gravity in it taken off):
    //              "lift" (over a crest), "press" (into a compression,
    //              a banking), "both", "off" (the default)
    // Each g is folded by its choice; sway and heave count at
    // beltGSwayMix and beltGHeaveMix against surge's 1, and the sum is the
    // g that tightens the belt. Tension leaves torqueMinPct
    // at beltGFromG and reaches torqueMaxPct at beltGFullG (beltGCurve 1 =
    // a straight line; above 1 softer at small g, below 1 sharper), the g
    // low-passed over beltGSmoothMs (the channels arrive about 60 times a
    // second through SimHub, about 333 with the plugin's Kunos direct
    // feed). The stale-stream stages, relaxer, slew cap and speed fold
    // apply as for "motion"; a channel stream that stops is a stream that
    // stops (hold, ease to min, park slack). After a crash (a hit past 8 g
    // that loses 30 km/h) that leaves the car still and its g rough a second
    // on, the g counts at beltGCrashPct percent (a wrecked car's physics
    // send noise) until it settles for a second, the car drives off, a reset
    // or another car; 100 = off.
    std::string beltSource    = "motion";
    std::string beltGMode     = "decel";
    std::string beltGSway     = "off";
    double      beltGSwayMix  = 1.0;
    std::string beltGHeave    = "off";
    double      beltGHeaveMix = 1.0;
    double      beltGFromG    = 0.05;
    double      beltGFullG    = 1.5;
    double      beltGCurve    = 1.0;
    double      beltGSmoothMs = 30.0;
    double      beltGCrashPct = 50.0;

    // NOTE: drive-side safety limits (max torque 0x6072, position 0x607D,
    // following-error 0x6065) are intentionally NOT app-managed. They are set
    // once on the drive itself. The app's protection comes from the drive's
    // own following-error fault, software stroke clamping, and the motion
    // limits above.

    // Control-loading device parameters (see DeviceParams above). Unused by
    // every non-device family; serialized as the nested "device" object.
    DeviceParams device;
};

struct AppConfig
{
    // Schema version: 2 = split host.json (per-machine) + rig.json
    // (portable rig: global + per-axis). The only schema this build reads.
    int         configVersion  = 2;

    std::string nicName        = "";
    int         controlLoopHz  = 500;
    int         numDrives      = 1;
    // host: the control loop thread's CPU. rtPinCore pins it to one logical
    // CPU (false = the OS places it); rtCore is that CPU, -1 = auto: the
    // first thread of the last performance core on Windows (14 on an
    // 8-core/16-thread CPU, 10 on a 6/12), core 3 on Linux (the Pi's
    // installer isolates cores 2 and 3 for the loop).
    bool        rtPinCore      = true;
    int         rtCore         = -1;
    // host, Windows only: the EtherCAT frames leave through helper threads,
    // so the loop never waits for the network driver's transmit-complete
    // report (up to 15 ms late on the Intel I210/I211). false = the loop
    // sends inline, the old path, for comparison.
    bool        asyncSend      = true;

    int     telemetryPort     = 4444;
    // host: UDP bind address for telemetry input. "127.0.0.1" for the
    // same-PC case (loopback); "0.0.0.0" / link-NIC IP for a dedicated NUC
    // fed by a separate game PC. Per-machine, so it lives in host.json.
    std::string telemetryBindAddr = "127.0.0.1";
    // host: frozen-stream guard window for the sim channel stream, ms.
    // 0 (default) = off: packets whose values never change keep their
    // effects playing (an idling car IS unchanging). A sender that replays
    // its last frame through a pause and cannot go silent can set 2000.
    int     ncxFrozenMs       = 0;

    double  blendTimeSec          = 2.0;
    double  blendMaxVelocityMmS   = 20.0;
    int     dcSyncOffsetNs        = 0;
    // Haptic layer (rig-global, routable across torque axes). One entry per
    // effect in HapticsRegistry.h order, seeded with that table's defaults
    // (every effect off, its carrier set). The engine's description and
    // mix live beside it. Routing is one flat per-axis gain table per
    // effect, empty by default - an unrouted effect reaches nothing.
    std::array<haptics::EffectParams, haptics::EFFECT_COUNT> hapticsFx = haptics::defaultEffectParams();
    haptics::EngineParams hapticsEngine;
    // The two per-wheel slip tiles' own tunables (registry slipDefaults).
    haptics::SlipParams   hapticsSlipLat = haptics::effectInfo(haptics::Effect::Skid).slipDefaults;
    haptics::SlipParams   hapticsSlipLon = haptics::effectInfo(haptics::Effect::Lockup).slipDefaults;
    haptics::RoadParams   hapticsRoad;   // the Road tile's model and its settings
    haptics::KerbParams   hapticsKerb;   // the Kerb tile's rumble strip
    haptics::PulseParams  hapticsAbs;    // the ABS tile's pulse (sharp, spread, slow, buzz)
    haptics::PulseParams  hapticsTc{ 0.3, 0.5, 0.0, 0.0, 40.0 };   // the TC tile's (sharp, spread; no slow or buzz)
    haptics::SurfaceParams hapticsSurface;   // the Surface tile (stones, crunch, studs, puddles; water smooths the road)
    haptics::WheelsParams  hapticsWheels;    // the Wheels tile (out of balance, flat spots, brake judder)
    haptics::ImpactParams  hapticsImpacts;   // the Impacts tile (the edge of a hit through the suspension)
    haptics::DrivelineParams hapticsDriveline;   // clutch judder + lug of the Driveline tile
    double                hapticsMasterGain  = 1.0;   // 0..2, scales every overlay
    // Share of each POSITION axis's maxVelocity / maxAcceleration that haptics
    // may use (0..1). Ease first: nothing else to set for safety; a light rig
    // can give haptics more. The motion cue always keeps priority: the sum
    // of cue + haptics passes the full axis guard afterwards.
    double                hapticsPositionBudget = 0.4;
    // Hold the axis haptic overlays back by this much (ms, 0..60) so the
    // fast sinks land together with the slower shaker path. 0 = off.
    double                hapticsAxisDelayMs = 0.0;
    // Belts on the car's g: the g at max for the type of car (a starting
    // point sets it), used by every belt whose source is "g" instead of its
    // own beltGFullG; 0 = each belt's own. Applies live, like the tiles.
    double                hapticsBeltFullG = 0.0;
    // A belt's g at max, its own (DriveConfig::beltGFullG) or the type of
    // car's: the one range (the web page holds the same).
    static constexpr double kBeltFullGMin = 0.2, kBeltFullGMax = 6.0;
    // Each shaker's EQ and compressor (rig.json global.shakerShaping), by
    // shaker number: the transducers belong to the rig, the cards to the
    // host. Applied at the sound card, live on save; the default is flat
    // and off. Limits in ShakerShape.h (shape_k).
    std::array<haptics::ShakerShape, haptics::MAX_SHAKER_OUT> shakerShaping{};
    // Follow the car: when the sim names a car the car table (CarTable.h)
    // knows, take its engine, limiter, driveline, ABS and TC settings.
    // Routes and the rest of the strip never move. Off = the table only
    // acts when asked (the strip's "pull car preset").
    bool                  hapticsFollowCar = true;

    // DC phase-lock compensator. Default OFF - when disabled the loop and
    // pump free-run exactly as before (byte-identical). When enabled, a
    // gentle clamped PI trims the per-cycle period to lock the sampling phase to
    // the DC reference clock, eliminating the ppm-drift walk that slides the
    // frame onto the SYNC0 boundary and faults the drive on long holds.
    // Self-discovers the per-system drift (any magnitude/sign) and re-tracks it
    // with temperature; gains are loop-rate-normalized so one set is valid on
    // every Pi/PC and at any controlLoopHz. Per-machine RT tuning -> host.json.
    bool    dcPhaseLockEnabled    = false;
    double  dcPhaseLockKp         = 2.5;     // PI proportional (damping)
    double  dcPhaseLockKi         = 1.6;     // PI integral (~0.2 Hz bandwidth, critically damped)
    int     dcPhaseLockMaxTrimNs  = 10000;   // absolute clamp on period trim, ns (hard safety bound)

    // CSP command-conditioning mode (global; the input quality is shared across all
    // axes). "bypass" = raw target -> guard (lowest latency; for a smooth high-rate
    // host stream). "interpolate" = fill gaps for a low UDP send rate. "filter" =
    // feel-shaping 2nd-order low-pass (aggressive sources / comfort; adds latency).
    // Default bypass on both platforms -- the host already delivers an interpolated
    // stream. trackingWnHz (the knee) only applies in filter mode.
    std::string conditioningMode  = "bypass";
    int     pdoWatchdogMs         = 100;
    // IGBT temperature poll interval, seconds PER DRIVE (0 = disabled).
    // Host setting -- the non-RT SdoWorker round-robins a CoE read of 0x2040:0x31
    // (AS715N power-stage temp) at this cadence. Per-machine, so it lives in host.json.
    // Platform-gated default: OFF on Windows (PC/NUC), where the SDO poll's mailbox
    // traffic destabilises DC sync on the margin-limited RT loop (verified: a 4-drive
    // rig ran 36 min clean with it off vs repeated 0x8700 sync drops with it on).
    // Linux/Pi keeps the 15s telemetry poll -- its RT headroom absorbs the cost.
    // An explicit tempPollSec in host.json still wins on either platform.
#ifdef _WIN32
    double  tempPollSec           = 0.0;
#else
    double  tempPollSec           = 15.0;
#endif

    std::vector<DriveConfig> drives;

    // NULLCATX channel bindings (rig.json global; empty = no channel wire).
    // Default = the full token registry (NcxTokens.h, Docs/PROTOCOL.md) at
    // its recommended slots, token i at slot i, so a fresh rig works with
    // the SimHub plugin with NO hand-edited JSON. A rig.json that carries
    // its own ncxBindings key replaces this wholesale, as ever - configs
    // are never mutated.
    std::vector<NcxBinding> ncxBindings = defaultNcxBindings();
    static std::vector<NcxBinding> defaultNcxBindings()
    {
        std::vector<NcxBinding> out;
        for (int t = 0; t < NcxTok::TokenCount; ++t)
            out.push_back({ ncxTokenName(t), t, 1.0, 0.0 });
        return out;
    }

    bool    requireUserFaultReset = false;
    // Runs 24+ SDO reads per drive during init -- useful for first-time setup,
    // leave off in normal operation to reduce init time and crash risk.
    bool    enableCapabilityScan  = false;

    // Cycles to hold controlword at 0x07 (SwitchedOn) while syncing
    // target PDO to actual position before transitioning to 0x0F (OperationEnabled).
    int    commandSyncCycles        = 10;
    // In-attempt SYNC0 recycle: when the pre-OP guard verdicts a re-armed
    // slave's pulse unit still dead, walk it PreOP -> disarm -> re-arm ->
    // SafeOP and re-verdict, up to this many rounds (each ~0.5s, loudly
    // logged). 0 disables. Field evidence (2708 session): the wedge clears
    // through exactly this cycle, no power-cycle needed -- five manual
    // Initialize retries did the same thing by hand.
    int    sync0RecycleRounds       = 2;

    // Post-OP WKC validation window and pass threshold.
    int    wkcValidationCycles      = 50;
    double wkcValidationThreshold   = 0.9;

    int         webPort        = 8080;
    std::string webBindAddr    = "127.0.0.1";
    // Optional web password. Empty = no auth (default; bench-friendly).
    // Non-empty = every /api/* request must carry it (X-Nullcat-Auth
    // header); the page prompts once per browser. Plain HTTP transport,
    // so this is a lock on the door, not a hostile-network defense.
    std::string webAuthToken;
    // Extra Host-header names the web server accepts (e.g. an mDNS name like
    // "nullcat.local"). Local interface addresses and localhost forms are
    // always accepted; this list only appends. Part of the Host-header
    // allowlist that blocks DNS-rebinding.
    std::vector<std::string> webAllowedHosts;
    // The web server defaults OFF on Windows installs where the Qt UI is
    // the primary control surface. Set to true to expose the HTTP/WebSocket
    // dashboard at webBindAddr:webPort. Not exposed in the Qt UI; edit
    // config.json directly to enable.
    bool        webUIEnabled   = false;
    // Shows the web UI's Devices section (control-loading: shifter/pedal).
    // Machine fact, so it lives in host.json; the section is additionally
    // absent on Windows builds regardless (Pi-targeted functionality; the
    // engine itself stays platform-neutral).
    bool        webShowDevices = false;

    // Shaker outputs (host.json: the sound cards are a machine fact). Off
    // by default. One or more playback devices, each with how many of its
    // outputs are shakers (1..8, 8 in total); shaker numbers run across
    // the devices in order. device "" = the system default output, "null"
    // = no hardware (the null backend, for a bench with no card). The
    // simple single-card form, audioDevice + audioChannels + audioLevel, is
    // device 1 when audioDevices is absent. A card's level (0..1 of full,
    // 1 = as the card plays it) turns every shaker on it down, as the
    // card's own volume would: for a card that is louder than another
    // machine's.
    struct AudioDevice { std::string device; int channels = 2; double level = 1.0; };
    bool        shakersEnabled = false;
    std::string audioDevice;
    int         audioChannels  = 2;
    double      audioLevel     = 1.0;
    std::vector<AudioDevice> audioDevices;   // empty = just {audioDevice, audioChannels, audioLevel}
    std::vector<AudioDevice> shakerDevices() const
    {
        if (!audioDevices.empty()) return audioDevices;
        return { AudioDevice{ audioDevice, audioChannels, audioLevel } };
    }
    // The same cards in the same places (their levels apart): what the
    // open cards were started as. A list that differs waits for a restart;
    // a level alone is taken while they play.
    static bool sameCards(const std::vector<AudioDevice>& a, const std::vector<AudioDevice>& b)
    {
        if (a.size() != b.size()) return false;
        for (size_t i = 0; i < a.size(); ++i)
            if (a[i].device != b[i].device || a[i].channels != b[i].channels) return false;
        return true;
    }
    // "null" (no hardware) is the first card's bench setting. On a later
    // card it takes shaker numbers and plays nothing (a user's Card 2 set
    // to it left shaker 3 silent): the index of the first such card, -1 for
    // none. The pretend card "null:N" stays, for a bench with two.
    static int noHardwarePastFirst(const std::vector<AudioDevice>& devs)
    {
        for (size_t i = 1; i < devs.size(); ++i) if (devs[i].device == "null") return static_cast<int>(i);
        return -1;
    }
    // The host form's own rules, in words: they refuse a save of the host
    // settings (the web page's, the settings window's) and are warned of
    // at load. NOT part of validate(): that gates rig saves, profiles and
    // Initialize, which a file that already breaks one of these must not
    // lose.
    std::vector<std::string> hostFormErrors() const
    {
        std::vector<std::string> errors;
        const int i = noHardwarePastFirst(audioDevices);
        if (i > 0)
            errors.push_back("audioDevices[" + std::to_string(i) + "].device: card " + std::to_string(i + 1)
                             + " is set to no hardware (null), which takes shaker numbers and plays nothing: take it out if there is no card "
                             + std::to_string(i + 1));
        // A card's level out of its range: run clamped (ShakerBank), so it
        // refuses the host save and nothing else.
        const auto levelOk = [](double l) { return l >= 0.0 && l <= 1.0; };   // false for not a number
        if (!levelOk(audioLevel)) errors.push_back("audioLevel out of range [0, 1]");
        for (size_t d = 0; d < audioDevices.size(); ++d)
            if (!levelOk(audioDevices[d].level))
                errors.push_back("audioDevices[" + std::to_string(d) + "].level out of range [0, 1]");
        return errors;
    }
    int shakerChannelTotal() const
    {
        int t = 0; for (const AudioDevice& d : shakerDevices()) t += std::max(1, std::min(8, d.channels));
        return std::min(8, t);
    }

    std::string logFile        = "logs/app.log";
    bool    logToConsole   = true;
    bool    simulationMode = false;

    // Log-level + DIAG enable toggles.
    std::string logMinLevel    = "debug";   // debug | info | warning | error | critical
    bool        diagEnabled    = true;

    // Foreground keeper.
    bool foregroundKeeperEnabled = true;
    int  foregroundKeeperAlpha   = 255;   // 1..255 (clamped)
    int  foregroundKeeperX       = 0;
    int  foregroundKeeperY       = 0;

    // GPIO control panel (Pi appliance). Pins are BCM line numbers on gpioChip.
    // Consumed only by the Pi build (GpioPanel); ignored on the PC build.
    // gpioMode selects which components are wired/used:
    //   "off"        - panel disabled
    //   "estop"      - E-STOP input only (no LEDs, no buttons)
    //   "estop_led"  - E-STOP + 3 status LEDs
    //   "full"       - E-STOP + ENGAGE/PARK buttons + 3 LEDs
    // gpioEnabled is legacy/back-compat: a config with gpioEnabled=true and no
    // gpioMode is migrated to "full" on load.
    std::string gpioMode        = "off";
    bool        gpioEnabled     = false;
    std::string gpioChip        = "gpiochip0";
    int         gpioEstopPin    = 17;   // input,  NC mushroom (open = e-stop)
    int         gpioEngagePin   = 27;   // input,  momentary
    int         gpioParkPin     = 22;   // input,  momentary
    // Optional extra buttons (0 = not fitted, line left free). Defaults sit
    // physically adjacent to the existing run: belt BCM4 = header pin 7
    // (directly above estop/run/park at 11/13/15), device BCM18 = pin 12.
    int         gpioBeltPin     = 4;    // input,  momentary: belts-toggle
    int         gpioDevicePin   = 18;   // input,  momentary: device-toggle
    int         gpioLedRunPin   = 23;   // output, green
    int         gpioLedReadyPin = 24;   // output, amber
    int         gpioLedFaultPin = 25;   // output, red

    // Physical plausibility checks.
    // Returns empty vector if valid; otherwise one string per error.
    std::vector<std::string> validate() const;
};

class Config
{
public:
    Config();

    // anchorPath is the legacy config.json path; its DIRECTORY holds the
    // split files host.json + rig.json. load() reads the split pair, or
    // writes fresh defaults when neither exists (cold start), so the dir
    // always ends up with a valid two-file set. A file that is THERE but
    // cannot be read (truncated by a crash mid-write, a hand edit gone
    // wrong) is a hard error: false, lastError() names the file and the
    // parse error, the config in memory is left as it was, and nothing is
    // written. Running on defaults instead would let the next save write
    // those defaults over the file.
    //
    // forRun (the default): the haptics values out of the strip's range
    // are clamped in memory and listed in loadWarnings(), ready to run.
    // forRun false: the set exactly as the files hold it, nothing clamped
    // and no warnings, for a caller that edits the set and saves it back
    // (a server-side apply, the boot normalise): a save from a clamped
    // set would write the clamp over the user's file. Such a caller runs
    // a clamped copy (clampHaptics) and saves this one.
    bool load(const std::string& anchorPath, bool forRun = true);
    // What load() does for forRun, on a set loaded without it: clamp, then
    // list the clamps and the remaining validate() errors in loadWarnings().
    void clampForRun();
    // The clamp alone, on any set: each value moved is one warning line.
    static void clampHaptics(AppConfig& c, std::vector<std::string>& warnings);
    // Writes BOTH files (transitional convenience). Single-writer callers
    // should prefer saveHost()/saveRig() so each file has exactly one writer
    // per platform (Qt owns host on PC; the web owns rig on both) - that is
    // what makes the cross-surface write-race structurally impossible.
    bool save(const std::string& anchorPath) const;
    bool saveHost(const std::string& anchorPath) const;   // host.json only
    bool saveRig(const std::string& anchorPath) const;    // rig.json only

    const AppConfig& get() const { return m_config; }
    AppConfig& get()             { return m_config; }

    std::string lastError() const { return m_lastError; }
    // What load() had to say about the files it read, one line each: the
    // haptics values it clamped to the range the strip offers (an amp of
    // 500 runs at 100) and every validate() error the set still has (it
    // runs as read). The files themselves are left as written: no save
    // from this code writes a clamped value (see load's forRun). The mains
    // log these once the logger is up; empty after a clean load.
    const std::vector<std::string>& loadWarnings() const { return m_loadWarnings; }

    // The haptics object as rig.json carries it, both ways. A haptics
    // profile is exactly this object (HapticsProfiles), so loading one is
    // readHapticsObject + saveRig and saving one is writeHapticsObject.
    static QJsonObject writeHapticsObject(const AppConfig& c);
    static void        readHapticsObject(const QJsonObject& h, AppConfig& c);
    // One shaker's shaping as rig.json and the web API carry it, both ways.
    // Reading: a missing key keeps what s has; a band type that is not one
    // of the names is set out of range and the answer is false (sanitize()
    // then puts the band's own type back, and validate() refuses it);
    // values are taken as they are (sanitize() or validate() judge them).
    static QJsonObject shapeToJson(const haptics::ShakerShape& s);
    static bool        shapeFromJson(const QJsonObject& o, haptics::ShakerShape& s);
    // The field that holds a tile's setting, by its config key (registry
    // order index, ParamSpec key or one of the keys every tile carries:
    // ampPct, freqHz, durMs, jitter, peakPct); nullptr when the tile has no
    // such key. The one map from key to storage: read and write go through
    // it, and a tile's object is exactly its common keys plus its registry
    // rows, so a new registry row needs one line here and nowhere else.
    static double*       hapticsField(AppConfig& c, int effect, const char* key);
    static const double* hapticsField(const AppConfig& c, int effect, const char* key);

    // Recompute derived fields (countsPerMm) for every drive.
    // Called by load() automatically; the dialog also calls this after
    // mutating ballscrewPitch / encoderCountsPerRev so downstream code
    // (EtherCATMaster, MotionController) reads a consistent value.
    static void recomputeDerivedFields(DriveConfig& d);

    // Validate a proposed rig.json / host.json body (string) against the OTHER
    // namespace already on disk, using the unified validator. The dir is taken
    // from anchorPath. Returns one string per error; empty = valid. Writes
    // nothing - used by the web /api/rig and /api/host endpoints before save.
    // Parse a rig body's axes (already validated) - device live-apply path.
    static bool parseRigBodyAxes(const std::string& rigJsonBody,
                                 std::vector<DriveConfig>& out);
    static std::vector<std::string> validateRigBody(const std::string& anchorPath,
                                                    const std::string& rigJsonBody);
    static std::vector<std::string> validateHostBody(const std::string& anchorPath,
                                                     const std::string& hostJsonBody);
    // The sound cards a host.json body names, each with its level
    // (AppConfig::shakerDevices() of it). Empty when the body is no object.
    static std::vector<AppConfig::AudioDevice> shakerCardsOfHostBody(const std::string& hostJsonBody);
    // Does going from one host.json body to another need a restart? Every
    // host setting is read once, at start, but the cards' levels: false
    // only when the two differ in nothing else (the same cards in the same
    // places, every other key the same). True when either is no object.
    static bool hostChangeNeedsRestart(const std::string& oldHostBody, const std::string& newHostBody);
    // ...the same for two configs, by their host settings as saveHost
    // writes them (the desktop's settings window, before and after OK).
    static bool hostChangeNeedsRestart(const AppConfig& before, const AppConfig& after);

    // Button-binding contract.
    // The bindable set is enforced SERVER-SIDE: a crafted POST can never bind
    // restart/shutdown/estop-release, regardless of what any UI offers.
    static bool isBindableCommand(const std::string& cmd);
    // Validate a proposed buttons.json body: {"configVersion":1,"bindings":
    // [{"cmd":"belts/tension","vendor":"16c0","product":"05e1","code":288,
    //   "label":"..."}]}. Returns one string per error; empty = valid.
    static std::vector<std::string> validateButtonsBody(const std::string& body);

private:
    AppConfig   m_config;
    std::string m_lastError;
    std::vector<std::string> m_loadWarnings;

    void setDefaults();
    static void seedDefaultDrive(AppConfig& c);
};
