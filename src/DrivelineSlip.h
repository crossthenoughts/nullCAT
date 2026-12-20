// SPDX-FileCopyrightText: 2026 Tim Palmgren (Ø Werks) <tim@zerowerks.co.nz>
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
// ============================================================
// DrivelineSlip - how far the driven wheels run ahead of the car, from the
// engine's speed through the gear: for a sim that sends no wheel speeds and
// no slip ratio (Richard Burns Rally), the driven wheels' spin as one
// figure. The drivetrain turns them together; which wheel spins is not in
// it.
//
// Per gear it learns the forward speed one rpm makes with the wheels
// rolling (m/s per rpm), and only coasting or on light throttle (under
// kLearnThrottlePct, off the brake, the clutch up where it is sent), the
// gear held kLearnHoldSec, rolling near straight (within kLearnSideDeg
// where the sideways speed is sent) at kLearnMinMs or more, the engine at
// kLearnMinRpm or more (coasting with the clutch down, where the clutch is
// not sent, the engine idles while the car rolls on: an idle's samples
// agree with each other and would make a ratio several times too high),
// and no tyre in the air for kAirClearSec. Where the controller's own gear
// learner (GearRatioLearner: rpm against the road speed, steady driving of
// any kind) has the gear, a first value more than kRefTol from it is not
// taken. Under power the driven wheels on gravel always
// run a few percent ahead (Richard Burns Rally, Comb I: 5 to 12 percent at
// full throttle in a straight line), and a ratio learned there would take
// that for rolling. The first value is the median of kSeedSlots samples,
// one per kSeedEverySec of fit time, once kSeedAgree of them sit within
// kSeedTol of it; after that it tracks, a sample held to within kTrackStep
// of it. On that run each gear came out within 0.4 percent of the run's
// own coasting figure, fifth gear learned 27 s into the stage, fourth 42,
// third 75, second 81; first (used only off the line) never agreed and
// stays unknown. A gate on the car's own acceleration as well held second
// back to 121 s for no better figure, and one at 5 degrees never let
// fifth learn. Learned ratios last as long as the car does (stage after
// stage in the same car).
//
// The figure, (rpm x ratio - forward speed) / forward speed, is given
// only where it can be trusted: the gear's ratio learned, the gear held
// kHoldSec (at a gear change the sim's gear number moves before the revs
// do: a step in the figure that is no spin), on the throttle
// (kSpinThrottlePct or more: spin takes power; that run had no figure
// over 15 percent under braking), at kMinMs or more, no tyre in the air
// for kAirClearSec (a wheel in the air spins up freely), the clutch up
// where it is sent. Otherwise there is no figure: unknown, never 0.
//
// Learned per car: LawsState starts it over with a new car, and with
// another game.
//
// RT-safe: fixed state, pure arithmetic, no allocation.
// ============================================================

#include <algorithm>
#include <cmath>

namespace haptics {

namespace driveslip_k {
    constexpr int    kGears            = 9;       // gears 1..8
    constexpr double kLearnThrottlePct = 35.0;
    constexpr double kLearnBrakePct    = 5.0;
    constexpr double kClutchUpPct      = 20.0;
    constexpr double kLearnHoldSec     = 0.5;
    constexpr double kLearnMinMs       = 15.0 / 3.6;
    constexpr double kLearnSideDeg     = 10.0;
    constexpr double kMinRpm           = 500.0;
    constexpr double kLearnMinRpm      = 2000.0;
    constexpr double kRefTol           = 0.2;
    constexpr int    kSeedSlots        = 16;
    constexpr double kSeedEverySec     = 0.05;
    constexpr double kSeedAgree        = 0.75;
    constexpr double kSeedTol          = 0.03;
    constexpr double kTrackSec         = 2.0;
    constexpr double kTrackStep        = 0.03;
    constexpr double kHoldSec          = 0.3;
    constexpr double kSpinThrottlePct  = 50.0;
    constexpr double kMinMs            = 5.0;
    constexpr double kAirClearSec      = 0.3;
}

class DrivelineSlip
{
public:
    struct In
    {
        bool   live = false;
        bool   gearSent = false;     int    gear = 0;
        bool   rpmSent = false;      double rpm = 0.0;
        bool   vxSent = false;       double vxMs = 0.0;          // forward speed, the car's frame
        bool   vySent = false;       double vyMs = 0.0;          // sideways
        bool   throttleSent = false; double throttlePct = 0.0;
        bool   brakeSent = false;    double brakePct = 0.0;
        bool   clutchSent = false;   double clutchPct = 0.0;
        bool   anyAir = false;                                   // a tyre in the air this cycle
        bool   refKnown = false;     double refK = 0.0;          // this gear's m/s per rpm from the gear learner, where it has it
    };

    void step(double dtSec, const In& in)
    {
        using namespace driveslip_k;
        m_valid = false; m_slip = 0.0;
        if (dtSec <= 0.0) return;
        const auto fin = [](bool sent, double x) { return sent && std::isfinite(x); };
        const bool gearOk = in.live && in.gearSent && in.gear >= 1 && in.gear < kGears;
        if (!in.live || !in.gearSent || in.gear != m_gear) { m_heldSec = 0.0; m_gear = in.gearSent ? in.gear : -99; }
        else m_heldSec += dtSec;
        m_sinceAirSec = in.anyAir ? 0.0 : m_sinceAirSec + dtSec;
        if (!gearOk || !fin(in.rpmSent, in.rpm) || !fin(in.vxSent, in.vxMs) || in.rpm < kMinRpm) return;
        const double vx = in.vxMs, rpm = in.rpm;
        const bool clutchUp = !fin(in.clutchSent, in.clutchPct) || in.clutchPct < kClutchUpPct;
        const bool airClear = m_sinceAirSec >= kAirClearSec;
        G& g = m_g[in.gear];

        // Learning the rolling ratio.
        const bool coasting = fin(in.throttleSent, in.throttlePct) && in.throttlePct < kLearnThrottlePct
                           && (!fin(in.brakeSent, in.brakePct) || in.brakePct < kLearnBrakePct);
        const bool straight = !fin(in.vySent, in.vyMs) || std::fabs(std::atan2(in.vyMs, vx)) < kLearnSideDeg * 3.14159265358979 / 180.0;
        if (coasting && clutchUp && airClear && straight && m_heldSec >= kLearnHoldSec && vx >= kLearnMinMs && rpm >= kLearnMinRpm)
        {
            const double k = vx / rpm;
            if (!g.known)
            {
                g.fitSec += dtSec;
                if (g.fitSec >= g.nextSec)
                {
                    g.nextSec = g.fitSec + kSeedEverySec;
                    g.seed[g.seedAt] = k; g.seedAt = (g.seedAt + 1) % kSeedSlots;
                    if (g.seedN < kSeedSlots) ++g.seedN;
                    if (g.seedN == kSeedSlots)
                    {
                        double s[kSeedSlots];
                        std::copy(g.seed, g.seed + kSeedSlots, s);
                        std::nth_element(s, s + kSeedSlots / 2, s + kSeedSlots);
                        const double med = s[kSeedSlots / 2];
                        int agree = 0;
                        for (double x : g.seed) if (std::fabs(x / med - 1.0) <= kSeedTol) ++agree;
                        const bool fitsRef = !in.refKnown || !(in.refK > 0.0) || std::fabs(med / in.refK - 1.0) <= kRefTol;
                        if (agree >= kSeedAgree * kSeedSlots && fitsRef) { g.k = med; g.known = true; }
                    }
                }
            }
            else
            {
                const double held = std::max((1.0 - kTrackStep) * g.k, std::min((1.0 + kTrackStep) * g.k, k));
                g.k += std::min(1.0, dtSec / kTrackSec) * (held - g.k);
            }
        }

        // The figure.
        const bool onPower = fin(in.throttleSent, in.throttlePct) && in.throttlePct >= kSpinThrottlePct;
        if (g.known && onPower && clutchUp && airClear && m_heldSec >= kHoldSec && vx >= kMinMs)
        {
            m_slip = (rpm * g.k - vx) / vx;
            m_valid = std::isfinite(m_slip);
            if (!m_valid) m_slip = 0.0;
        }
    }

    bool   valid() const { return m_valid; }
    double slip() const  { return m_valid ? m_slip : 0.0; }   // above 0: the driven wheels ahead of the car
    bool   ratioKnown(int gear) const { return gear >= 1 && gear < driveslip_k::kGears && m_g[gear].known; }
    double ratio(int gear) const      { return ratioKnown(gear) ? m_g[gear].k : 0.0; }   // m/s per rpm
    void   reset() { *this = DrivelineSlip{}; }

private:
    struct G
    {
        bool   known = false;
        double k = 0.0;
        double fitSec = 0.0, nextSec = 0.0;
        double seed[driveslip_k::kSeedSlots] = {};
        int    seedN = 0, seedAt = 0;
    };
    G      m_g[driveslip_k::kGears];
    int    m_gear = -99;
    double m_heldSec = 0.0;
    double m_sinceAirSec = 1e9;
    bool   m_valid = false;
    double m_slip = 0.0;
};

} // namespace haptics
