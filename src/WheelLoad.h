// SPDX-FileCopyrightText: 2026 Tim Palmgren (Ø Werks) <tim@zerowerks.co.nz>
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
// ============================================================
// WheelLoad - each tyre's load as a share of its usual, and, from the
// suspension travel, which tyres are in the air: for the Surface tile's
// load follow, and the ground contact of a sim that sends neither
// on-ground flags nor tyre loads (Richard Burns Rally, DiRT Rally).
//
// The share: 1 as the tyre usually runs, 0 carrying nothing, more in a
// compression. From the tyre loads where the sim sends them (the load
// over the tyre's own usual load), else from the suspension travel (how
// far the wheel hangs above its droop stop over how far it usually does).
//
// The travel, per wheel:
//   usual       where the suspension runs: a slow average, rolling on the
//               ground;
//   droop stop  the fully extended end. Taken only from the travel holding
//               flat (within kFlatMm for kFlatSec) at least kStopSpanMm
//               beyond the usual level while the body falls all that time
//               (accHeave kFallMs2 or more under its own usual reading: the
//               car in the air; near free fall, so the -v^2/R of a fast
//               crest taken on the ground is not it, and the usual reading
//               takes out a sender that leaves gravity in). A wheel
//               extended on the ground keeps moving, and the inside wheel
//               of a long steady corner hangs with the body carried, not
//               falling.
//               Seen on Richard Burns Rally (Comb I, 2026-12-09): each
//               wheel's stop one value, held to within a millimetre every
//               time the wheel hung, and the body in free fall each time
//               all four did; in 173 s of driving a wheel came that close
//               to it only in the jumps;
//   in the air  at the stop (within kAirInMm; on the ground again past
//               kAirOutMm). A wheel "in the air" for kStopDoubtSec rolling
//               with the body not falling is on the ground on a stop that
//               is wrong (a setup changed, a car not named apart): the stop
//               is forgotten, to be learned again in the next jump.
// Until a wheel's stop is learned (the car's first jump), the share takes
// the most extended point seen rolling as its zero, once that is
// kSpanMinMm from the usual level, and never goes under kUnlearnedFloor:
// it cannot cut a tyre out by mistake.
//
// Unknown (no stream, nothing sent) = share 1, on the ground. Learned per
// car: LawsState starts it over with a new car, and with another game.
//
// RT-safe: fixed state, pure arithmetic, no allocation.
// ============================================================

#include "HapticsTypes.h"   // WHEEL_COUNT
#include <algorithm>
#include <cmath>

namespace haptics {

namespace wheelload_k {
    constexpr double kRollingMs   = 15.0 / 3.6;   // the usual level and the stop are learned rolling at least this fast
    constexpr double kMovingMs    = 1.0;          // a tyre is in the air only with the car moving
    constexpr double kUsualSec    = 5.0;          // the usual level's (and the usual load's) time constant
    constexpr double kFlatMm      = 1.5;          // the stop: the travel holding within this...
    constexpr double kFlatSec     = 0.05;         // ...for this long...
    constexpr double kFallMs2     = -8.5;         // ...the body falling all that time (accHeave this far under its usual: free fall is -9.8)...
    constexpr double kHeaveRefSec = 30.0;         // ...the usual reading's time constant (rolling, not falling)
    constexpr double kStopSpanMm  = 25.0;         // ...at least this far beyond the usual level
    constexpr double kAirInMm     = 3.0;          // in the air within this of the stop...
    constexpr double kAirOutMm    = 6.0;          // ...on the ground again past this
    constexpr double kSpanMinMm   = 25.0;         // before the stop is learned: the most extended point seen counts once this far from the usual level...
    constexpr double kUnlearnedFloor = 0.5;       // ...and the share goes no lower than this
    constexpr double kShareMax    = 3.0;          // a share is held to this
    constexpr double kStopDoubtSec = 3.0;         // "in the air" this long rolling, the body not falling: the stop is wrong
}

class WheelLoad
{
public:
    struct In
    {
        bool   live = false;
        double speedMs = 0.0;                      // the road speed
        bool   heaveSent = false;  double heaveMs2 = 0.0;
        bool   loadsSent = false;  double load[WHEEL_COUNT] = {};       // any unit
        bool   travelSent = false; double travelMm[WHEEL_COUNT] = {};   // compressing above zero
    };

    void step(double dtSec, const In& in)
    {
        using namespace wheelload_k;
        if (dtSec <= 0.0) return;
        const bool rolling = in.live && std::isfinite(in.speedMs) && in.speedMs >= kRollingMs;
        const bool moving  = in.live && std::isfinite(in.speedMs) && in.speedMs >= kMovingMs;
        // The body falling: its vertical acceleration well under its own
        // usual reading (learned rolling), for how long without a break.
        const bool heave = in.live && in.heaveSent && std::isfinite(in.heaveMs2);
        const bool falling = heave && m_heaveRefSeen && in.heaveMs2 - m_heaveRef < kFallMs2;
        if (heave && rolling && !falling)
        {
            if (!m_heaveRefSeen) { m_heaveRef = in.heaveMs2; m_heaveRefSeen = true; }
            else m_heaveRef += std::min(1.0, dtSec / kHeaveRefSec) * (in.heaveMs2 - m_heaveRef);
        }
        m_fallSec = falling ? m_fallSec + dtSec : 0.0;
        const double a = std::min(1.0, dtSec / kUsualSec);
        for (int i = 0; i < WHEEL_COUNT; ++i)
        {
            W& w = m_w[i];
            double share = 1.0;
            const bool travel = in.live && in.travelSent && std::isfinite(in.travelMm[i]);
            if (travel)
            {
                const double x = in.travelMm[i];
                if (w.flatOn && std::fabs(x - w.flatRef) <= kFlatMm) { w.flatSec += dtSec; w.flatLo = std::min(w.flatLo, x); }
                else { w.flatOn = true; w.flatRef = w.flatLo = x; w.flatSec = 0.0; }
                if (rolling && !w.air)
                {
                    if (!w.usualSeen) { w.usual = x; w.usualSeen = true; }
                    else w.usual += a * (x - w.usual);
                }
                if (rolling) { w.most = w.mostSeen ? std::min(w.most, x) : x; w.mostSeen = true; }
                // The stop: a flat hold well beyond the usual level, the car
                // falling (the hold's furthest point out). A later one further
                // out moves it out.
                if (rolling && m_fallSec >= kFlatSec && w.usualSeen && w.flatSec >= kFlatSec
                    && w.flatLo <= w.usual - kStopSpanMm && (!w.stopKnown || w.flatLo < w.stop))
                {
                    w.stop = w.flatLo;
                    w.stopKnown = true;
                }
                w.air = w.stopKnown && moving && (x <= w.stop + (w.air ? kAirOutMm : kAirInMm));
                // On the stop for long, rolling, the body carried: a wrong stop.
                w.airSec = (w.air && rolling && !falling) ? w.airSec + dtSec : 0.0;
                if (w.airSec >= kStopDoubtSec) { w.stopKnown = false; w.air = false; w.airSec = 0.0; }
                if (w.usualSeen)
                {
                    if (w.stopKnown && w.usual - w.stop > 1.0)
                        share = std::max(0.0, std::min(kShareMax, (x - w.stop) / (w.usual - w.stop)));
                    else if (!w.stopKnown && w.mostSeen && w.usual - w.most >= kSpanMinMm)
                        share = std::max(kUnlearnedFloor, std::min(kShareMax, (x - w.most) / (w.usual - w.most)));
                }
            }
            else { w.air = false; w.flatOn = false; w.airSec = 0.0; }
            // The tyre loads, where sent, win for the share.
            if (in.live && in.loadsSent && std::isfinite(in.load[i]))
            {
                const double l = std::max(0.0, in.load[i]);
                if (rolling && !w.air)
                {
                    if (!w.usualLoadSeen) { w.usualLoad = l; w.usualLoadSeen = true; }
                    else w.usualLoad += a * (l - w.usualLoad);
                }
                if (w.usualLoadSeen && w.usualLoad > 0.0) share = std::min(kShareMax, l / w.usualLoad);
            }
            w.share = share;
        }
    }

    // 1 = as usual (also unknown), 0 = carrying nothing, above 1 compressed.
    double share(int wheel) const     { return ok(wheel) ? m_w[wheel].share : 1.0; }
    // In the air by its suspension travel (false = on the ground or unknown).
    bool   air(int wheel) const       { return ok(wheel) && m_w[wheel].air; }
    bool   stopKnown(int wheel) const { return ok(wheel) && m_w[wheel].stopKnown; }
    double stopMm(int wheel) const    { return ok(wheel) ? m_w[wheel].stop : 0.0; }
    double usualMm(int wheel) const   { return ok(wheel) ? m_w[wheel].usual : 0.0; }
    void   reset()                    { *this = WheelLoad{}; }

private:
    static bool ok(int wheel) { return wheel >= 0 && wheel < WHEEL_COUNT; }
    struct W
    {
        double usual = 0.0;     bool usualSeen = false;
        double most = 0.0;      bool mostSeen = false;    // the most extended point seen rolling
        double stop = 0.0;      bool stopKnown = false;
        double flatRef = 0.0, flatLo = 0.0, flatSec = 0.0; bool flatOn = false;   // the hold in progress: where it began, its furthest point out, how long
        double usualLoad = 0.0; bool usualLoadSeen = false;
        bool   air = false;
        double airSec = 0.0;    // on the stop, rolling, the body not falling, without a break
        double share = 1.0;
    };
    W m_w[WHEEL_COUNT];
    double m_heaveRef = 0.0; bool m_heaveRefSeen = false;   // the body's usual vertical acceleration (rolling, not falling)
    double m_fallSec = 0.0;                                  // how long the body has been falling without a break
};

} // namespace haptics
