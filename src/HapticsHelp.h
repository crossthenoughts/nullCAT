// SPDX-FileCopyrightText: 2026 Tim Palmgren (Ø Werks) <tim@zerowerks.co.nz>
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
// ============================================================
// HapticsHelp - the hover text for every haptic setting: what it does, a
// sensible range, and starting points for a road car, a GT3 car and a
// single-seater. Served with /api/haptics/schema (each param's "help"); the
// strip shows it when the pointer rests on a setting. Keyed by the tile's
// key and the setting's key; a setting many tiles share (amp %, jitter,
// peak %) has one common text under "*" unless a tile needs its own.
// Starting points, not answers: every rig and every driver differs.
// ============================================================

#include <cstring>

namespace haptics {

struct ParamHelp { const char* effect; const char* key; const char* text; };

namespace help_detail {

constexpr ParamHelp kHelp[] = {
    // ---- shared ----
    { "*", "ampPct",
      "How strong the effect is at full severity, 0 to 100 (0 = off). Set it by feel on your rig: start "
      "around 40 to 60 and raise it until the effect is clear without hiding the others." },
    { "*", "jitter",
      "Roughens the carrier so it reads as a texture, not a tone. 0 to 1; 0.2 to 0.5 suits most. The same "
      "for any car." },
    { "*", "peakPct",
      "For the single-channel fallback (skid, lockup, curbs, roadNoise) and the combined-slip path: the channel "
      "value that counts as full severity, 1 to 400. Drive a few laps, read the peak on the channel chip and set "
      "it there." },
    { "*", "freqHz",
      "The carrier: lower is a heavier, slower shake, higher a finer buzz. A seat actuator carries up to "
      "about 20 Hz well; belts and shakers go higher." },
    { "*", "durMs",
      "How long each burst lasts, 5 to 100 ms." },

    // ---- detent click ----
    { "detentClick", "freqHz", "The click's pitch, 10 to 500 Hz. 60 to 120 for a crisp click on a shifter." },
    { "detentClick", "durMs", "The click's length, 5 to 100 ms. 12 to 25 for a short, clean click." },

    // ---- gear shift ----
    { "gearShift", "freqHz",
      "The thunk's ring on a belt or shaker, 10 to 500 Hz (a seat actuator always gets one jolt). "
      "Road car: 40 to 60. GT3: 60 to 80. Single-seater: 70 to 100 (a sharper knock)." },
    { "gearShift", "durMs",
      "How long the thunk rings, 5 to 100 ms. Road car: 30 to 40 (a soft clunk). GT3: 20 to 30. "
      "Single-seater: 15 to 25." },

    // ---- engine ----
    { "rpmVibe", "cylinders",
      "Cylinders (or rotors for a Wankel), 1 to 16. Road car: 4. GT3: 6 (flat-six) or 8 (V8). "
      "Single-seater: 4 (F3, F4) or 6 (a modern F1 V6)." },
    { "rpmVibe", "litres",
      "Engine size, 0.1 to 30 litres: bigger cylinders thump harder. Road car: 1.6 to 2.5. GT3: 4.0 "
      "(flat-six) to 6.3 (V8). Single-seater: 1.6 (F1 V6) to 3.4 (F3)." },
    { "rpmVibe", "layout",
      "How the cylinders sit, which sets how smooth the engine is. Road car: inline. GT3: flat / boxer "
      "(Porsche) or V. Single-seater: V (F1) or inline (F3, F4)." },
    { "rpmVibe", "maxRpm",
      "The redline, 0 to 30000 (0 = learn it while you drive, which works well). Road car: 6000 to 7000. "
      "GT3: 7500 to 9500. Single-seater: 7500 (F3) to 15000 (F1)." },
    { "rpmVibe", "rock",
      "The block rocking at idle, a slow lumpy sway that fades by about 2500 rpm, 0 to 1. Road car: 0.4 to "
      "0.6. GT3: 0.6 to 0.9. Single-seater: 0.3 to 0.5 (they idle high)." },
    { "rpmVibe", "thump",
      "Each firing as a low thump, 0 to 1. Road car: 0.3 to 0.5. GT3: 0.6 to 0.9 (a V8 thumps hardest). "
      "Single-seater: 0.3 to 0.5." },
    { "rpmVibe", "buzz",
      "The high buzz above idle, rising with revs, 0 to 1. Road car: 0.3 to 0.5. GT3: 0.6 to 0.8. "
      "Single-seater: 0.7 to 1 (a screaming engine)." },
    { "rpmVibe", "order",
      "The buzz's pitch per engine revolution, 0 to 8 (0 = automatic). On the Pi, automatic suits most rigs; "
      "on a PC (500 Hz loop), about 0.75 usually does. Lower it (0.25 to 0.5) for a high-revving engine so "
      "the top of the range still fits what the actuator can carry. A setting of the rig, not the car: it "
      "stays as you set it when the car changes." },
    { "rpmVibe", "limHit",
      "How hard the rev limiter bounces, 0 to 2. Road car: 0.6 to 1 (a soft cut). GT3: 1 to 1.5. "
      "Single-seater: 1.2 to 2 (a hard cut)." },
    { "rpmVibe", "limHz",
      "How fast the limiter bounces, 4 to 30 Hz. Road car: 6 to 10. GT3: 10 to 15. Single-seater: 15 to 25." },
    { "rpmVibe", "limJit",
      "How uneven the limiter bounce is, 0 to 1. 0.2 to 0.4 for most; higher for a rough old car." },
    { "rpmVibe", "inertia",
      "The shake that stays when you lift at high revs and fades as they fall, 0 to 1. Road car: 0.2 to 0.4. "
      "GT3: 0.4 to 0.7. Single-seater: 0.5 to 0.8." },
    { "rpmVibe", "turbo",
      "Turbocharged: a lift-off is a blow-off whoosh and flutter instead of a pop. Road car: often yes. GT3: "
      "no for most (yes for some, like the Ferrari 296). Single-seater: yes for F1, no for F3 and F4." },
    { "rpmVibe", "liftoff",
      "The pop (or turbo whoosh) when you snap the throttle shut high in the revs, 0 to 2. Road car: 0.3 to "
      "0.6. GT3: 0.8 to 1.2. Single-seater: 0.6 to 1." },
    { "rpmVibe", "pops",
      "The crackle on the overrun, 0 to 1. Road car: 0 to 0.2. GT3: 0.4 to 0.8. Single-seater: 0.2 to 0.5." },
    { "rpmVibe", "tcCut",
      "How hard the engine stutters while the sim's traction control cuts, 0 to 1 (0 = not at all). A modern "
      "TC trims torque smoothly; an ignition-cut TC stutters. Road car: 0. GT3: 0 to 0.3. Single-seater: 0. "
      "Rally or an older car with a cut-based TC: 0.4 to 0.8. The TC tile plays the drive easing either way." },
    { "rpmVibe", "foldback",
      "What the firing thumps do once they come faster than the controller can play them: half its loop "
      "rate, 250 a second on a 500 Hz PC (a V8 from about 3750 rpm), 1000 on a 2 kHz Pi. Wrap: as before; "
      "past that point the firings fold back into a throb that falls as the revs climb. Stop: the thumps "
      "fade out before that point and the buzz carries the engine on. Keep rising: near that point every "
      "other firing takes over, then every fourth, so the pitch you feel keeps climbing and never falls "
      "back (up there it plays an octave or two below the real firing rate). Yours, not the car's: a car "
      "preset leaves it alone. Mostly matters on the PC." },
    { "rpmVibe", "freqHz",
      "The weight of each firing thump, 10 to 80 Hz: lower is heavier. Road car: 30 to 40. GT3: 22 to 30. "
      "Single-seater: 30 to 45." },
    { "rpmVibe", "jitter",
      "The idle lope, how uneven the idle is, 0 to 1. Road car: 0.05 to 0.15. GT3: 0.2 to 0.4 (a lumpy cam). "
      "Single-seater: 0.1 to 0.2." },

    // ---- ABS ----
    { "abs", "freqHz",
      "How many times a second each corner's valve dumps and rebuilds the pressure, 4 to 60 Hz. Road car: 8 to "
      "12 (older systems slower). GT3: 12 to 18. Single-seater: most have no ABS." },
    { "abs", "sharp",
      "The dump's edge, 0 to 1: 0 a round surge, 1 a hard knock. Road car: 0.2 to 0.4. GT3: 0.4 to 0.6. "
      "Single-seater: no ABS." },
    { "abs", "spread",
      "Each corner on its own rate and each cycle a little different, 0 to 1: the car grumbles rather than "
      "beats. 0.4 to 0.7 for most cars; 0 gives one regular pulse." },
    { "abs", "slow",
      "How far the cycle slows towards a stop, 0 to 1 (0.5 = half rate at a standstill). 0.4 to 0.6 for "
      "most cars." },
    { "abs", "buzz",
      "The pump and valves buzzing underneath, 0 to 1. Best on a belt or shaker. Road car: 0.3 to 0.5 (you "
      "hear and feel the pump). GT3: 0.1 to 0.3. Single-seater: no ABS." },
    { "abs", "buzzHz",
      "The pump buzz's pitch, 15 to 120 Hz. 35 to 50 for most cars." },
    { "abs", "brakeFull",
      "ABS pulses as hard as you brake: nothing at 10% pedal, full at this brake %, 10 to 100 (10 = always "
      "full). 70 to 85 for most; lower it if light trail braking should still be clearly felt." },
    { "abs", "holdMs",
      "Keeps the sim's ABS flag on over gaps this short, 0 to 500 ms (0 = off, the flag as sent). Some sims "
      "(Assetto Corsa) blip the flag through a stop, which chops the pulse into fragments; 100 to 200 joins "
      "them into one steady cycle. The same for any car: it depends on the sim." },
    { "abs", "fromWheels",
      "ABS also counts as working when the wheels show it: a wheel dipping towards a lock and spinning back up "
      "as its valve dumps, twice at an ABS rhythm. Each corner's pulse is then timed to its own wheel. On for "
      "sims that report ABS only now and then (Automobilista 2); the tile shows when it is detecting and at "
      "what rate. With the flag: only once the sim's own ABS flag has been on for this car (a flag that never "
      "comes on is the car's ABS switched off). On its own: the wheels alone, for a game that never sends the "
      "flag. With the flag for Assetto Corsa and Automobilista 2. Needs wheel speeds or slip ratios." },
    { "abs", "lowOff",
      "No ABS below 5 km/h, whatever the sim's flag says: a real ABS stops cycling before the car stops (some "
      "sims hold the flag on at a standstill with the brake down). On for most." },
    { "abs", "slipLink",
      "While ABS works, each corner's valve shapes that wheel's slip tiles (the lock texture held at the edge "
      "of locking, the lateral slip easing after each dump). ABS's amp at 0 turns this off too (a car without "
      "ABS); to feel ABS only through the tyres, keep its amp and take its routes away." },
    { "abs", "lockLink",
      "With slip link on: how much the lock texture surges with each valve cycle, 0 to 1. 0.5 to 0.8." },
    { "abs", "scrubLink",
      "With slip link on: how much the lateral slip eases after each dump, 0 to 1. 0.2 to 0.4." },

    // ---- longitudinal slip ----
    { "slipLon", "lock",
      "A wheel locking under braking, a heavy judder, 0 to 1. Road car: 0.8 to 1. GT3: 0.8 to 1. "
      "Single-seater: 1 (no ABS: lock-ups are part of driving it)." },
    { "slipLon", "lockHz",
      "The lock judder's pitch at 80 km/h (it falls as the car slows), 4 to 30 Hz. Road car: 8 to 12. GT3: "
      "12 to 18. Single-seater: 14 to 20." },
    { "slipLon", "spin",
      "A driven wheel spinning, the tread chattering, 0 to 1. Road car: 0.6 to 0.8. GT3: 0.8 to 1. "
      "Single-seater: 0.8 to 1." },
    { "slipLon", "spinHz",
      "The spin chatter's pitch, 4 to 30 Hz (a live axle tramps lower, around 10). Road car: 10 to 14. GT3: "
      "14 to 18. Single-seater: 16 to 20." },
    { "slipLon", "peakRatio",
      "The slip ratio that counts as a full lock or spin, 0.2 to 2 (nothing plays inside 0.15). Road car: 0.6 "
      "to 0.8. GT3: 0.4 to 0.6. Single-seater: 0.3 to 0.5 (slicks let go at less slip)." },
    { "slipLon", "learn",
      "Learn lock onset: nullCAT watches how hard this car brakes against how far its front tyres slip, finds "
      "where the braking stops growing (its grip limit), and starts the lock at 1.5 times that, never earlier "
      "than the usual 15 %. On tarmac the limit sits far below that, so nothing changes; on gravel and snow "
      "the tyres brake best with more slip, and the lock no longer plays through ordinary braking there. It "
      "learns from straight braking above 40 km/h and needs the car's g (a sim that sends it). The row shows "
      "the limit found. On for most." },
    { "slipLon", "edge",
      "The tyres working short of their limit, braking or driving: a fine grain that tells you the rear is "
      "putting the power down (or the fronts are near locking) before anything lets go, 0 to 1 (0 = off). 0.2 "
      "to 0.4 for most; more on a car whose traction control holds it at the edge." },
    { "slipLon", "edgePct",
      "Where the edge grain starts, as a slip ratio %, 0.5 to 14 (full at the 15 % limit). Lower feels the tyres "
      "working sooner. Road car: 4 to 6. GT3: 3 to 4. Single-seater: 2 to 3 (slicks work at less slip)." },
    { "slipLon", "edgeHz",
      "The edge grain's pitch, 10 to 120 Hz. 30 to 40 on a seat actuator, higher on a belt or shaker." },

    // ---- lateral slip ----
    { "slipLat", "scrub",
      "The fronts pushing wide (understeer), a fine texture, 0 to 1. 0.8 to 1 for most cars." },
    { "slipLat", "scrubHz",
      "The scrub texture's pitch, 8 to 60 Hz. A seat actuator carries 15 to 20 best; belts and shakers can "
      "go to 30. Road car: 15 to 20. GT3: 18 to 22. Single-seater: 20 to 25." },
    { "slipLat", "screech",
      "The fronts starting to squeal before they let go: a light texture from screech % of peak deg, full at "
      "peak deg, 0 to 1. The early cue that you are near the limit. 0.2 to 0.4 for most." },
    { "slipLat", "screechPct",
      "Where the screech starts, as a share of peak deg, 0 to 95%. 40 to 60 for most; lower it for an earlier "
      "warning." },
    { "slipLat", "screechHz",
      "The screech's pitch, 10 to 120 Hz: best above the scrub, on a belt or shaker (a seat actuator carries "
      "little of it). 25 to 40 for most." },
    { "slipLat", "pulse",
      "Fronts past the limit sticking and slipping in a slow, irregular shove, as strong as the scrub, 0 to "
      "1. Slow enough for a seat actuator to carry. 0.4 to 0.8 for most." },
    { "slipLat", "pulseHz",
      "How fast the understeer pulse comes, 2 to 15 Hz. Road car: 4 to 6 (soft tyres, slower). GT3: 5 to 7. "
      "Single-seater: 6 to 9." },
    { "slipLat", "slide",
      "The rears stepping out (oversteer), an irregular chatter, 0 to 1. 0.8 to 1 for most cars." },
    { "slipLat", "slideHz",
      "The rear slide chatter's pitch, 4 to 30 Hz. Road car: 9 to 12. GT3: 12 to 16. Single-seater: 14 to 18." },
    { "slipLat", "peakDeg",
      "The slip angle (degrees) that counts as a full slide, 2 to 20. Road car: 10 to 14 (street tyres slide "
      "progressively). GT3: 8 to 10. Single-seater: 6 to 8." },
    { "slipLat", "onsetPct",
      "Where a slide starts, as a share of peak deg, 0 to 90%, with learn onset off or in a game it cannot learn "
      "from (otherwise learned onset % sets it). 0 with a high ease gives the most progressive way in; 30 to 50 "
      "keeps ordinary cornering quiet. "
      "GT3 on a bench: 0 with ease 2 felt right." },
    { "slipLat", "learn",
      "Learn onset: the slide starts at learned onset % of this car's grip limit, front and rear apart, and is "
      "full at learned full x it, or where the tyre's grip falls away past its best if that is later. The limit "
      "starts at peak deg over learned full x (so a full slide at peak deg, the type of car's), and moves to the "
      "car's own as nullCAT sees its sideways g against how far its tyres slip: about half way after 5 s at or "
      "past the limit (a minute or so of driving), most of the way in a few minutes, without a jump. Every car and title "
      "has its own limit (2 to 13 degrees, and more on a combined slip), so one fixed onset plays too early in "
      "some and too late in others. Onset % is not used with it on. It needs the car's g and turn rate (a sim "
      "that sends them); a game without them, or whose sideways g does not match the car's turning, plays onset "
      "% and peak deg as with it off (the row says so). Kept while nullCAT runs, learned afresh for another car. "
      "On for most." },
    { "slipLat", "learnOnsetPct",
      "With learn onset: where a slide starts, as a share of this car's grip limit, 30 to 100 %. 80 plays a "
      "light scrub as the tyres reach the limit; lower starts earlier, 100 only once they are past it." },
    { "slipLat", "learnFullX",
      "With learn onset: a full slide at this many times the grip limit, 1.2 to 4, or later where the tyre's "
      "grip falls away past its best (a tyre with a long flat top). 2 for most; lower for a car that is quickly "
      "all or nothing, higher for a looser scrub. Peak deg over it is the starting limit." },
    { "slipLat", "ease",
      "The shape of the way in, 0 to 2: 0 rises straight to full, 1 starts gently (severity squared), 2 "
      "gentler still. 1 to 2 for most; 2 lets you feel the load come and go as you adjust your line." },
    { "slipLat", "smoothHz",
      "Smooths the slip angle each wheel reports (it arrives about 60 times a second and can jitter), 0 to 30 "
      "Hz (0 = off). Lower is calmer but lags; higher follows faster. 8 to 12 for most." },
    { "slipLat", "attackMs",
      "How fast a slide builds once it starts, 2 to 200 ms. 2 to 10 for a sharp, responsive feel; 30 to 60 "
      "for a softer one. Road car: 20 to 40. GT3: 2 to 15. Single-seater: 2 to 10." },
    { "slipLat", "budget",
      "Grip budget: a tyre has one grip for cornering and for braking or driving, so trail braking and power "
      "out of a corner slide earlier, as they do in a car. Never less than either tile alone. On for most." },
    { "slipLat", "baseMode",
      "For sims that give a tyre's sliding speed rather than its slip angle (Automobilista 2, Le Mans Ultimate): the small slip "
      "every tyre shows on a straight (its own creep along the road, and toe), taken off so only the corner "
      "plays. Below 25 km/h the slide fades out (gone by 10), where that sim's sliding speed says little. Learn: "
      "learned on the straights, and kept up to date. Learn once: learned once per car, then held, so a "
      "badly read straight later cannot move it. Fixed: base deg F and R as set, no learning (one value for "
      "every car). The tile shows each wheel's angle and baseline; relearn starts the learning over." },
    { "slipLat", "baseDegF",
      "With baseline fixed: the fronts' straight-line angle taken off, 0 to 6 deg. Read it off the tile after "
      "a learned run (the number after the slash on the front wheels)." },
    { "slipLat", "baseDegR",
      "With baseline fixed: the rears' straight-line angle taken off, 0 to 6 deg. Read it off the tile after "
      "a learned run (the number after the slash on the rear wheels)." },
    { "slipLat", "peakPct",
      "For sims without a slip angle (combined slip, the skid channel): the value that counts as a full slide, "
      "1 to 400. Read the chip's peak after a few laps." },

    // ---- road ----
    { "road", "model",
      "How the road is made. Suspension (the default) replays the sim's suspension and adds the road's fine "
      "roughness; tyre runs a model of each corner over the road; chassis plays the sim's own body movement. "
      "Suspension suits most sims." },
    { "road", "bodyMm",
      "Tyre and chassis models: the body movement (mm) that counts as 100%, 0.1 to 50. The body moves several "
      "mm over a road while a seat post's haptic range is about a mm, so this scales it down. 8 to 15 for the "
      "tyre model, 10 to 20 for chassis; raise it if the posts sit at their limits." },
    { "road", "hpHz",
      "Cut: road movement slower than this is left to the motion cue, 0.5 to 10 Hz. 1.5 to 3 for most; higher "
      "if the haptics fight your motion software." },
    { "road", "rough",
      "The road's fine roughness, laid out by distance so it rises with speed, 0 to 20 (1 = a smooth public "
      "road, 0 = the sim's road alone). Road car: 1.5 to 3. GT3: 1.5 to 2.5. Single-seater: 1 to 2. In the "
      "suspension model it goes through susp cut hz too, and always plays against full mm as set." },
    { "road", "suspPct",
      "Suspension and tyre models: how much of the sim's own movement plays (its suspension, or its road under "
      "the tyre) beside the roughness, 0 to 100 (0 = the roughness alone). 100 keeps it all. With susp cut hz "
      "set: road car 60 to 80 (long soft travel is mostly body), GT3 80 to 100, single-seater 100." },
    { "road", "suspHz",
      "A steep cut, 0 to 15 Hz (0 = off: cut hz only), on the sim's own movement and, in the suspension "
      "model, on the roughness too. Body movement well below it (dive, roll, crests, the motion's job) drops "
      "away fast; bumps above it stay. Set it above the car's body bounce: road car 3 to 4, GT3 5 to 7, "
      "single-seater 7 to 9." },
    { "road", "bodyHz",
      "The body's bounce on its springs, 0.8 to 8 Hz. Road car: 1.2 to 1.6. GT3: 3 to 4. Single-seater: 4 to 6." },
    { "road", "hopHz",
      "The wheel's hop on its tyre, 6 to 30 Hz. Road car: 10 to 13. GT3: 14 to 17. Single-seater: 18 to 22." },
    { "road", "damping",
      "How quickly the body settles after a bump, 0.05 to 1.5 (damping ratio). Road car: 0.2 to 0.3 (soft). "
      "GT3: 0.3 to 0.45. Single-seater: 0.4 to 0.6." },
    { "road", "fullMm",
      "Suspension model: the suspension travel (mm) that counts as 100%, 0.5 to 50. Road car: 40 to 50 (long "
      "travel). GT3: 25 to 35. Single-seater: 15 to 20 (stiff, short travel). The roughness always plays "
      "against this value, learned or not." },
    { "road", "fullLearn",
      "Suspension model: learn full mm for each car from how far its suspension moves while you drive, instead "
      "of the value above. It starts from the value above and moves to the car's own over the first minutes of "
      "driving above 30 km/h, and it is remembered for each car: the next drive in it starts where the last one "
      "ended. A change of cut hz or susp cut hz starts it over. While ticked, full mm is greyed and the learned "
      "value shows here; yours is kept for when it is off, plays until the car has been learned, and is what the "
      "roughness always plays against. A soft car then plays its long travel and a stiff one its short travel at "
      "a similar strength. Try it: it can change the feel a lot." },
    { "road", "surface",
      "The old tarmac grain, a texture rising with speed on top of the road, 0 to 1 (off by default: the "
      "roughness does its job). 0.2 to 0.5 if you want extra texture." },
    { "road", "surfaceHz", "The tarmac grain's pitch, 4 to 40 Hz. 10 to 16 for a seat actuator." },
    { "road", "surfaceKmh", "The speed by which the tarmac grain is at full, 20 to 300 km/h. 100 to 150 for most." },
    { "road", "shkBumpsPct",
      "Shaker routes only: how much of the bumps a shaker gets, 0 to 100: what the model plays, or the tone that "
      "stands in for it when the sim sends no per-corner road. 100 is all of it, 0 none. Most of the bumps are too "
      "slow for a shaker to play; posts and belts are not affected." },
    { "road", "shkGrainPct",
      "Shaker routes only: how much of the tarmac grain's tone (surface x) a shaker gets, 0 to 100. The grain is "
      "one steady tone, the same on every shaker; lower this if you want the texture below in its place. Posts "
      "and belts are not affected." },
    { "road", "tex",
      "Shaker routes only: the road's fine texture, the buzz of the road running under each tyre from about "
      "25 Hz up, 0 to 5 (0 = off). Each wheel plays its own, so route each corner's shaker with its part. Start "
      "at 1 and raise it until you feel the road at speed. The line under the wheels shows how much is going to "
      "the shakers and where it comes from. With it above 0, Test plays the texture alone on the shakers, as it "
      "would be at 80 km/h." },
    { "road", "texFrom",
      "Where the texture comes from. Auto: the sim's own suspension where its sender sends often enough to carry "
      "it (about 125 times a second or more), else made up from your road speed. Game: the sim's only (nothing "
      "plays if the sender is too slow, and nothing from a car slower than walking pace). Speed: made up only, "
      "rising with speed, rougher on gravel and dirt, smoother on a wet road." },
    { "road", "texLoHz",
      "The lowest pitch of the texture, 15 to 80 Hz. 25 keeps it clear of the bumps; raise it if the shakers "
      "thump on kerbs." },
    { "road", "texHiHz",
      "The highest pitch of the texture, 40 to 200 Hz. 80 to 100 for most shakers. The sim's own texture only "
      "reaches as high as its sender allows, whatever is set here." },
    { "road", "texKmh",
      "Made up from speed: the speed by which the texture is at full, 20 to 300 km/h. 150 to 250 for most." },
    { "road", "freqHz", "The roadNoise texture's pitch when the sim sends no per-corner road, 10 to 120 Hz. 14 to 20." },

    // ---- limiter ----
    { "limiter", "freqHz",
      "The extra hammer on the rev limiter, 10 to 120 Hz. Keep it slow: 10 to 15. Road car: 10. GT3: 12 to 15. "
      "Single-seater: 15 to 20." },

    // ---- TC ----
    { "tc", "freqHz",
      "How many traction-control cuts a second, 4 to 60 Hz. Road car: 5 to 10. GT3: 10 to 20. Single-seater: "
      "most have no TC." },
    { "tc", "sharp",
      "Each cut's edge, 0 to 1: 0 a round surge, 1 a hard knock. Road car: 0.1 to 0.3. GT3: 0.3 to 0.5." },
    { "tc", "spread",
      "Each cut a little different in timing and depth, 0 to 1. 0.3 to 0.6 for most." },
    { "tc", "holdMs",
      "Keeps the sim's TC flag on over gaps this short, 0 to 500 ms (0 = off, the flag as sent). The flag "
      "flickers as traction control cuts in and out, which plays as a stutter; 100 to 200 makes TC working "
      "one continuous effect. The same for any car: it depends on the sim." },

    // ---- kerb ----
    { "kerb", "pitchCm",
      "Rib spacing on the rumble strip, 5 to 100 cm: the hum's pitch is speed divided by this. Set by the "
      "track, not the car: 20 to 30 for most circuit kerbs, 40 to 60 for road rumble strips." },
    { "kerb", "ribMm", "Rib height, 0 to 20 mm. 2 to 5 for most circuit kerbs." },
    { "kerb", "fullMm",
      "Kerb movement (mm) that counts as 100% on a seat actuator, 0.5 to 50. Road car: 12 to 15 (soft, rides "
      "it out). GT3: 8 to 12. Single-seater: 5 to 8 (stiff, feels every rib)." },

    // ---- driveline ----
    { "driveline", "clutch",
      "A slipping clutch grabbing and releasing at a launch or a bad downshift, 0 to 1. Road car: 0.8 to 1. "
      "GT3: 0.5 to 0.8. Single-seater: 0.4 to 0.6 (only at the start)." },
    { "driveline", "clutchHz", "The clutch judder's pitch, 4 to 20 Hz. 8 to 12 for most." },
    { "driveline", "lug",
      "Full throttle at too few revs, the driveline winding up, 0 to 1. Road car: 0.8 to 1. GT3: 0.5 to 0.8. "
      "Single-seater: 0.3 to 0.5." },
    { "driveline", "lugHz", "The lugging wind-up's pitch, 3 to 15 Hz. 5 to 8 for most." },
    { "driveline", "gearbox",
      "Shapes the gear-shift thunk. Road car: synchro (a soft clunk). GT3: dog (a hard knock; a second knock "
      "on a shift under power). Single-seater: dog." },
    { "driveline", "ignoreN",
      "The Gear shift tile's knock: on, one knock per shift, as the box leaves its gear; the neutral a sim reports "
      "for a moment in every shift and the gear it lands in are the same shift (a dog box shifted under power adds "
      "its engagement knock as the new gear goes in). Off, going into neutral and into the next gear knock "
      "separately. On for most." },
    { "driveline", "diff",
      "The differential's plates clunking, 0 to 1 (0 = off: an open diff, as most road cars have). A clutch-type "
      "limited slip clunks when the driven wheels are made to turn apart at walking pace: full lock out of the "
      "pits or the paddock, turning round after an off, a hairpin taken at a crawl. Full below 8 km/h, gone by "
      "20. On a racing lap a healthy diff is silent: you feel it in how the car turns in and drives out, which "
      "the motion and the wheel already give you. It needs the sim to send wheel speeds. 0.4 to 0.8 for a race "
      "car with a plate diff; 0 for a road car or a helical diff." },
    { "driveline", "diffType",
      "What the car has. Limited slip: clutch plates that clunk as the wheels are made to turn apart at walking "
      "pace (most race cars). Spool: a locked axle; in a tight turn below about 30 km/h the inside tyre scrubs "
      "and hops (stock cars, drift cars, karts)." },
    { "driveline", "diffHz",
      "How fast the clunks come when the driven wheels turn apart briskly (a full-lock turn at a fast walk), 2 "
      "to 30 a second; fewer as they slow. 6 to 10." },
    { "driveline", "driven",
      "Which wheels the engine drives: rear, front or all. The diff watches that axle (a spool, the other). A "
      "front-driven car's diff is felt mostly as torque steer in the wheel; here only its walking-pace clunk." },
    { "driveline", "whine",
      "Straight-cut gears singing, rising with each gear, 0 to 1 (0 = quiet helical gears). Road car: 0. "
      "GT3: 0.3 to 0.6. Single-seater: 0.4 to 0.8." },
    { "driveline", "whinePitch",
      "Where the whine sits against the Engine tile's buzz, both rising with the revs. With the buzz: close to it, "
      "and in the top gears the two beat into a slow pulsing. Below the buzz: a little under it, no pulsing. "
      "Octave down: a deeper hum under the engine. Above the buzz: a finer tone over it (on a PC's slower control "
      "loop it plays an octave down: the loop cannot carry it). Below for most." },
    { "driveline", "shunt",
      "Backlash taking up when the throttle snaps open or shut, 0 to 1. Road car: 0.3 to 0.5. GT3: 0.4 to 0.7. "
      "Single-seater: 0.5 to 0.8." },
    { "driveline", "shuntHz", "The shunt knock's pitch, 20 to 80 Hz. 35 to 50 for most." },

    // ---- surface ----
    { "surface", "stones",
      "How hard the stones strike on gravel, sand and dirt, 0 to 1 (each one harder with speed, full from 40 "
      "km/h). 0.5 to 0.8 for most cars (rally: up to 1)." },
    { "surface", "stonesPerM",
      "How many stones a tyre strikes per metre of gravel, 0.05 to 2 (sand and dirt fewer, in proportion). "
      "Around 0.3 each stone is its own tick; past 1 they run together into a rumble at speed. None under 2 "
      "km/h." },
    { "surface", "tickHz",
      "The pitch the stones ring around on a shaker or belt, 30 to 250 Hz; each stone rings at its own, from 0.7 "
      "to 1.3 times this. The lower, the more of a thump; the higher, the more of a tick: raise it until a stone "
      "reads as a tick on your shakers, which depends on the shaker and where it is mounted. A post is not "
      "affected. A raised pitch needs a fast loop: a 500 Hz loop holds it to about 97." },
    { "surface", "loadFollow",
      "How far each stone follows how hard its tyre presses on the ground, 0 to 1. At 1 a stone in a "
      "compression strikes up to 1.6 times as hard, and one under a tyre going light over a crest as much "
      "lighter; a tyre in the air strikes none whatever this is. 0 is off. Taken from the tyre loads where the "
      "game sends them, else from the suspension travel: then until the car's first jump it never goes under "
      "half." },
    { "surface", "spinFollow",
      "How far wheelspin adds stones, 0 to 1: a spinning tyre turns over more ground than the car covers. "
      "Counted from a slip of 15 percent (plain traction on gravel stays under it), at 1 up to twice as many "
      "at 50 percent and more. 0 is off. Each tyre's own where the game sends wheel speeds or slip; in a game "
      "that sends neither, the driven wheels together from the engine's speed and the gear, and only on the "
      "throttle with the gear held a moment." },
    { "surface", "crunch", "Snow (and sand, mud) compacting under the tread, 0 to 1. 0.4 to 0.7." },
    { "surface", "studs", "Studded tyres buzzing on ice and snow. On only for rally cars on studs." },
    { "surface", "puddles",
      "The water dragging at a tyre into a puddle and biting coming out, 0 to 1. 0.5 to 0.8 for most." },
    { "surface", "aquaKmh",
      "The speed a tyre floats at in standing water, 40 to 250 km/h. Road car: 80 to 90. GT3 on wets: 120 to "
      "140. Single-seater on wets: 140 to 160. Any car on slicks: 60 to 70." },
    { "surface", "smooth",
      "How far water fills the road's texture under a tyre, 0 to 1. 0.6 to 0.8 for most." },
    { "surface", "assume",
      "The ground the tyres are on when the sim does not say (AC Rally, AC EVO, Assetto Corsa): gravel plays "
      "the stones and the gravel's texture all the time. The rally types of car set it: gravel for a gravel "
      "stage, tarmac for a tarmac one. Every other type sets tarmac. A sim that says what the ground is wins." },

    // ---- wheels ----
    { "wheels", "balance",
      "The wheel slightly out of balance, a shake growing with speed, 0 to 4 (1 = a typical wheel). Road car: "
      "1 to 1.5. GT3: 0.5 to 1. Single-seater: 0.3 to 0.6." },
    { "wheels", "flat",
      "Flat spots ground in by your lock-ups, a soft thump once a revolution, 0 to 4 (x their depth). 1 for "
      "most; raise it to feel lighter flats." },
    { "wheels", "judder",
      "Hot brake discs pulsing the braking force, 0 to 1. Fore and aft: route it to a belt, surge or a shaker. "
      "Road car: 0.4 to 0.7 (iron discs). GT3: 0.2 to 0.4. Single-seater: 0 to 0.2 (carbon brakes)." },
    { "wheels", "puncture",
      "A punctured tyre (when the sim says so) riding on its sidewall, a heavy thump once a revolution, 0 to "
      "2. 1 for most." },
    { "wheels", "bite",
      "The pads grabbing the disc as the brake goes on, or is squeezed harder: a coarse grain that swells and "
      "fades over a quarter second, 0 to 1 (0 = off). Stronger at speed and on the loaded tyre; nothing from a "
      "locked wheel. 0.3 to 0.6." },
    { "wheels", "drag",
      "The pads rubbing the disc while the brake stays on: a fine grain with the brake pressure, 0 to 1 (0 = "
      "off). Stronger at speed and on the loaded tyre; nothing from a locked wheel. 0.2 to 0.4." },
    { "wheels", "biteHz",
      "The grab's pitch at 100 km/h, 10 to 200 Hz; it follows each wheel's speed (half at 50 km/h), so it "
      "sinks as the car slows. 25 to 40 reaches a seat actuator; higher for a belt or shaker." },
    { "wheels", "dragHz",
      "The rub's pitch at 100 km/h, 10 to 200 Hz; it follows each wheel's speed. 50 to 80 on a belt or "
      "shaker; a seat actuator carries little of it." },
    { "wheels", "freshOnReset",
      "Fresh tyres on their own: when a restart takes the lap count back (a restart before the first lap is "
      "done is not seen), when you jump back to the pits or the garage, and when a stop changes the tyres "
      "(where the sim reports tyre wear). Driving into the pits "
      "keeps them, and so does a stop without new tyres. Works best with the SimHub plugin 1.9, which sends "
      "the pit flag, the lap and (Automobilista 2, Le Mans Ultimate) the tyre wear; with an older sender it goes by the car "
      "jumping from speed to a standstill and staying there. Off: only the fresh tyres button, a different car "
      "or ten minutes without the sim." },

    // ---- impacts ----
    { "impacts", "freqHz",
      "Ring hz: the knock's ring on a belt or shaker, 15 to 120 Hz. Road car: 30 to 40. GT3: 40 to 50. "
      "Single-seater: 50 to 60 (a stiffer chassis rings higher)." },
    { "impacts", "durMs",
      "Ring ms: how fast the knock dies, 10 to 200 ms. Road car: 60 to 80. GT3: 40 to 60. Single-seater: 30 "
      "to 50." },
    { "impacts", "fromMmS",
      "A sudden change in a corner's suspension speed (mm/s) that starts a knock, 100 to 3000. 400 by default; "
      "measured at 400: a prototype at Bathurst about 1 a minute, a GT car at Imola 6 to 16, a Group A car at "
      "Brands Hatch 19, a 1975 F1 car at Imola 30 to 40. Raise it if a stiff car knocks all the time, lower it "
      "if hits pass unnoticed." },
    { "impacts", "fullMmS",
      "The sudden change that is a full knock, 300 to 8000 mm/s. 1500 by default: a hit of 2 to 4 times the "
      "start plays strong." },
    { "impacts", "heaveG",
      "A sudden jump in the body's vertical g that knocks every corner (a landing, a heavy "
      "compression), 0 to 5 (0 = off), full at 3 times it. 0.5 by default: about 2 to 18 a minute on the "
      "tracks measured; 0.75 to 1 if it knocks on every bump." },
    { "impacts", "hitG",
      "A sudden jump in the body's g along and across the car (a wall, a contact with another "
      "car) that knocks every corner, 0 to 10 (0 = off), full at 3 times it. 2 by default; raise it if kerbs "
      "or gear shifts knock, lower it if light contacts pass unnoticed. Needs the SimHub plugin 1.9." },
};

} // namespace help_detail

// The hover text for a tile's setting: its own, else the shared one, else
// nullptr.
inline const char* paramHelp(const char* effect, const char* key)
{
    if (!effect || !key) return nullptr;
    const char* shared = nullptr;
    for (const ParamHelp& h : help_detail::kHelp)
    {
        if (std::strcmp(h.key, key) != 0) continue;
        if (std::strcmp(h.effect, effect) == 0) return h.text;
        if (h.effect[0] == '*' && h.effect[1] == '\0') shared = h.text;
    }
    return shared;
}

} // namespace haptics
