// SPDX-FileCopyrightText: 2026 Tim Palmgren (Ø Werks) <tim@zerowerks.co.nz>
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
// ============================================================
// NcxTokens - the sim channel token registry (Docs/PROTOCOL.md), the one
// table every consumer reads: the parser (NULLCATY key=value lines name
// tokens directly), the bindings (NULLCATX slot -> token), config
// validation, the status surface and the web (served, never copied).
//
// Order IS the protocol's recommended slot order and the status array
// order; append only.
// ============================================================

#include <cstring>

struct NcxTok
{
    enum Token
    {
        Rpm, SpeedKmh, Gear, ClutchPct, ThrottlePct,
        BrakePct, AbsActive, Skid, Lockup, RoadNoise,
        Limiter, TcActive, Curbs,
        // protocol 1.3
        MaxRpm,
        SlipAngleFL, SlipAngleFR, SlipAngleRL, SlipAngleRR,     // deg, signed
        SlipRatioFL, SlipRatioFR, SlipRatioRL, SlipRatioRR,     // ratio, signed (- locking, + spinning)
        WheelSpeedFL, WheelSpeedFR, WheelSpeedRL, WheelSpeedRR, // any unit; rolling factor learned
        LoadFL, LoadFR, LoadRL, LoadRR,                         // N (any unit; relative)
        SuspVelFL, SuspVelFR, SuspVelRL, SuspVelRR,             // mm/s, signed
        Boost,                                                  // bar, turbo boost (negative = vacuum)
        PitLimiter,                                             // 0 or 1; pit limiter engaged
        // protocol 1.4
        WheelSlipFL, WheelSlipFR, WheelSlipRL, WheelSlipRR,     // combined slip per wheel, 0..100 (100 = let go); lateral source where no slip angle exists
        SuspTravelFL, SuspTravelFR, SuspTravelRL, SuspTravelRR, // suspension travel, mm, signed (the road from sims that give position, not velocity)
        // protocol 1.5
        RoadHeightFL, RoadHeightFR, RoadHeightRL, RoadHeightRR, // height of the road under each tyre, mm, world (hills included; nullCAT filters them)
        SurfaceFL, SurfaceFR, SurfaceRL, SurfaceRR,             // surface class under each tyre (SurfaceClass below)
        AccHeave,                                               // body vertical acceleration, m/s^2, up positive
        PitchDeg, RollDeg,                                      // body pitch and roll, degrees
        Wheelbase, TrackWidth,                                  // car geometry, m (contact patch to contact patch)
        // protocol 1.6
        Rain,                                                   // rain falling, 0..1 (0 dry weather, 1 the heaviest)
        Wet,                                                    // water on the road, 0..1 (0 dry, 1 standing water), where the sim knows it
        WetFL, WetFR, WetRL, WetRR,                             // ...under each tyre, where the sim knows it (wins over wet)
        // protocol 1.7
        OnGroundFL, OnGroundFR, OnGroundRL, OnGroundRR,         // 1 the tyre touches the ground, 0 it is in the air
        DeflatedFL, DeflatedFR, DeflatedRL, DeflatedRR,         // 1 the tyre is punctured (flat), 0 inflated
        // protocol 1.8
        SlipSpeedFL, SlipSpeedFR, SlipSpeedRL, SlipSpeedRR,     // the contact patch slipping over the road, m/s (sideways and along together)
        // protocol 1.9
        InPit,                                                  // 1 the car is in its pit box or garage, 0 it is not
        Lap,                                                    // the current lap number (a restart takes it back)
        TyreWearFL, TyreWearFR, TyreWearRL, TyreWearRR,         // tread worn, 0..1 (0 new, 1 worn out), where the sim has it
        AccSurge, AccSway,                                      // body acceleration along and across the car, m/s^2, as the sim gives it
        YawRate, PitchRate, RollRate,                           // body rotation rates, deg/s, as the sim gives them
        // protocol 1.11: what the car is, where the sender knows it (the
        // car table, where it has the car, wins)
        EngCylinders,                                           // cylinders (or rotors), 1..16
        EngLayout,                                              // 0 inline, 1 V, 2 flat / boxer, 3 rotary, 4 two-stroke, 5 electric
        EngLitres,                                              // displacement, litres
        EngTurbo,                                               // 1 turbocharged, 0 not
        EngLimitHz,                                             // the rev limiter's cuts a second
        CarType,                                                // 0 road, 1 cup / track, 2 GT / race, 3 open wheeler, 4 rally gravel, 5 rally tarmac
        // protocol 1.12: the car's own velocity, for motion software that
        // reads a sender's line (a slide's angle), and for the Lateral slip
        // tile in a game that sends no tyre slip (SlideFromVelocity.h)
        VelSurge, VelSway,                                      // m/s in the car's frame: forward above 0, to the left above 0
        TokenCount
    };
};

// What the ground under a tyre is, as a sender reports it (protocol 1.5;
// snow to water since 1.6). Senders map their sim's own surface names onto
// these.
enum SurfaceClass { SurfTarmac = 0, SurfBumpy = 1, SurfKerb = 2, SurfGravel = 3, SurfGrass = 4,
                    SurfDirt = 5, SurfCobbles = 6, SurfSnow = 7, SurfIce = 8, SurfSand = 9,
                    SurfMud = 10, SurfWater = 11, SURFACE_CLASS_COUNT = 12 };

// Wheel order used by every per-wheel token group.
enum Wheel { WheelFL = 0, WheelFR = 1, WheelRL = 2, WheelRR = 3, WHEEL_COUNT = 4 };

inline const char* ncxTokenName(int t)
{
    static const char* const kNames[NcxTok::TokenCount] = {
        "rpm", "speedKmh", "gear", "clutchPct", "throttlePct",
        "brakePct", "absActive", "skid", "lockup", "roadNoise",
        "limiter", "tcActive", "curbs",
        "maxRpm",
        "slipAngleFL", "slipAngleFR", "slipAngleRL", "slipAngleRR",
        "slipRatioFL", "slipRatioFR", "slipRatioRL", "slipRatioRR",
        "wheelSpeedFL", "wheelSpeedFR", "wheelSpeedRL", "wheelSpeedRR",
        "loadFL", "loadFR", "loadRL", "loadRR",
        "suspVelFL", "suspVelFR", "suspVelRL", "suspVelRR",
        "boost", "pitLimiter",
        "wheelSlipFL", "wheelSlipFR", "wheelSlipRL", "wheelSlipRR",
        "suspTravelFL", "suspTravelFR", "suspTravelRL", "suspTravelRR",
        "roadHeightFL", "roadHeightFR", "roadHeightRL", "roadHeightRR",
        "surfaceFL", "surfaceFR", "surfaceRL", "surfaceRR",
        "accHeave", "pitchDeg", "rollDeg", "wheelbase", "trackWidth",
        "rain", "wet", "wetFL", "wetFR", "wetRL", "wetRR",
        "onGroundFL", "onGroundFR", "onGroundRL", "onGroundRR",
        "deflatedFL", "deflatedFR", "deflatedRL", "deflatedRR",
        "slipSpeedFL", "slipSpeedFR", "slipSpeedRL", "slipSpeedRR",
        "inPit", "lap",
        "tyreWearFL", "tyreWearFR", "tyreWearRL", "tyreWearRR",
        "accSurge", "accSway",
        "yawRate", "pitchRate", "rollRate",
        "engCylinders", "engLayout", "engLitres", "engTurbo", "engLimitHz", "carType",
        "velSurge", "velSway",
    };
    return (t >= 0 && t < NcxTok::TokenCount) ? kNames[t] : "";
}

// Token index for a name span (not NUL-terminated); -1 when unknown.
// Exact, case-sensitive: the names are the wire contract.
inline int ncxTokenIndexN(const char* s, int n)
{
    if (n <= 0) return -1;
    for (int t = 0; t < NcxTok::TokenCount; ++t)
    {
        const char* name = ncxTokenName(t);
        if (static_cast<int>(std::strlen(name)) == n && std::memcmp(name, s, static_cast<size_t>(n)) == 0)
            return t;
    }
    return -1;
}

// First token of each per-wheel group; the wheel index adds to it.
inline int ncxWheelToken(int group, int wheel) { return group + wheel; }
