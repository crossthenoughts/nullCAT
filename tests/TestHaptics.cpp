// SPDX-FileCopyrightText: 2026 Tim Palmgren (Ø Werks) <tim@zerowerks.co.nz>
// SPDX-License-Identifier: GPL-3.0-or-later
// ============================================================
// TestHaptics.cpp - unit tests for the haptic transient layer and the
// force model's detent-capture trigger.
//
// Pure-logic suite (no drives, no Qt Test). Pins: fire/step/overlay
// lifecycle, envelope boundedness (zero start and end, bounded middle),
// routing gains across explicit axes, amp-0 inertness,
// pool exhaustion behaviour (drop, never block), clearAll, and the
// edge-triggered detent capture in DeviceForceModel (fires once on entry,
// never on dwell, re-fires on re-entry, never on the seed step, and
// works with an empty detent CURVE - a pure-haptic gate).
// ============================================================

#include "../src/HapticsLayer.h"
#include "../src/DeviceForceModel.h"
#include "../src/HapticsRegistry.h"
#include "../src/HapticsHelp.h"
#include "../src/RoadFullMemory.h"
#include "../src/WheelLoad.h"
#include "../src/DrivelineSlip.h"
#include <cstdio>
#include <cstring>
#include <cmath>
#include <tuple>
#include <utility>
#include <vector>

static int g_pass = 0, g_fail = 0;
static void CHECK(bool ok, const char* what)
{
    if (ok) { ++g_pass; }
    else    { ++g_fail; std::printf("FAIL: %s\n", what); }
}
static void approx(double got, double want, double tol, const char* what)
{
    if (std::fabs(got - want) <= tol) { ++g_pass; }
    else { ++g_fail; std::printf("FAIL: %s (got %.5f, want %.5f +/- %.5f)\n", what, got, want, tol); }
}

using haptics::Layer;
using haptics::EffectParams;
using haptics::EngineParams;
// Engine tests bundle the shared params with the engine description.
// The existing engine checks measure the three firing components in
// isolation (silences, cut holes), so the bundle starts with the
// load-independent inertia OFF; its own block below turns it on.
struct EP : EffectParams { EngineParams eng; EP() { eng.inertia = 0.0; } };
using haptics::EventType;

static EffectParams click(double amp = 10.0, double freq = 100.0, double ms = 20.0)
{
    EffectParams p;
    p.ampPct = amp; p.freqHz = freq; p.durMs = ms;
    p.routes[0] = { 3, 1.0 };   // struct default is EMPTY routes: route to axis 3
    return p;
}

int main()
{
    const double DT = 0.0005;   // 2 kHz

    // ================= lifecycle + envelope =================
    {
        Layer L;
        L.configure(EventType::DetentClick, click());
        CHECK(!L.anyActive(), "fresh layer: nothing active");
        L.fire(EventType::DetentClick);
        CHECK(L.anyActive(), "fire activates an event");
        CHECK(L.fireCount() == 1, "fireCount counts");

        // First step: envelope is ~0 at t->0 (raised cosine), never a snap.
        L.step(DT);
        CHECK(std::fabs(L.overlayFor(3)) < 1.0, "no torque snap on the first cycle");

        // Mid-burst: overlay must actually appear, bounded by amp.
        double peak = 0.0;
        for (int i = 0; i < 40; ++i) { L.step(DT); peak = std::max(peak, std::fabs(L.overlayFor(3))); }
        CHECK(peak > 1.0, "burst produces torque mid-envelope");
        CHECK(peak <= 10.0 + 1e-9, "burst never exceeds configured amplitude");

        // After duration: inactive, overlay exactly zero.
        for (int i = 0; i < 40; ++i) L.step(DT);
        CHECK(!L.anyActive(), "event expires after durMs");
        CHECK(L.overlayFor(3) == 0.0, "expired event contributes exactly zero");
    }

    // ================= routing =================
    {
        Layer L;
        EffectParams p = click(20.0);
        p.routes[0] = { 2, 1.0 };                   // full gain
        p.routes[1] = { 5, 0.5 };                   // belt at half gain
        L.configure(EventType::DetentClick, p);
        L.fire(EventType::DetentClick);
        double own = 0.0, belt = 0.0;
        for (int i = 0; i < 30; ++i)
        {
            L.step(DT);
            own  = std::max(own,  std::fabs(L.overlayFor(2)));
            belt = std::max(belt, std::fabs(L.overlayFor(5)));
        }
        CHECK(own > 1.0,                        "full-gain route receives the burst");
        CHECK(belt > 0.5,                       "explicit route receives the burst");
        CHECK(std::fabs(belt - own * 0.5) < 0.2, "route gain scales the burst");
        CHECK(L.overlayFor(0) == 0.0,           "unrouted axis stays silent");
    }

    // ================= inertness + scale + bad input =================
    {
        Layer L;                                    // default config: amp 0
        L.fire(EventType::DetentClick);
        CHECK(!L.anyActive(), "amp 0 (the shipped default) is fully inert");

        L.configure(EventType::DetentClick, click());
        L.fire(EventType::DetentClick, 0.0);
        CHECK(!L.anyActive(), "scale 0 fires nothing");
        L.fire(EventType::DetentClick, 7.0);        // clamps to 1
        double peak = 0.0;
        for (int i = 0; i < 40; ++i) { L.step(DT); peak = std::max(peak, std::fabs(L.overlayFor(3))); }
        CHECK(peak > 1.0 && peak <= 10.0 + 1e-9, "scale clamps at 1.0");

        EffectParams unrouted = click();
        unrouted.routes[0] = { -1, 0.0 };
        Layer L2; L2.configure(EventType::DetentClick, unrouted);
        L2.fire(EventType::DetentClick);
        CHECK(!L2.anyActive(), "fully unrouted event never activates");

        CHECK(L.overlayFor(-1) == 0.0 && L.overlayFor(99) == 0.0,
              "out-of-range axis reads zero, no crash");
    }

    // ================= pool exhaustion + clearAll =================
    {
        Layer L;
        L.configure(EventType::DetentClick, click(10.0, 100.0, 50.0));
        for (int i = 0; i < 20; ++i) L.fire(EventType::DetentClick);
        CHECK(L.fireCount() == haptics::MAX_EVENTS,
              "pool full: extra fires drop (never block, never overwrite)");
        L.clearAll();
        CHECK(!L.anyActive(), "clearAll kills every event");
        L.step(DT);
        CHECK(L.overlayFor(1) == 0.0, "cleared pool contributes zero");
    }

    // ================= continuous effects =================
    {
        using haptics::FxType;
        Layer L;
        EffectParams p;
        p.ampPct = 10.0; p.freqHz = 35.0; p.jitter = 0.0;
        p.routes[0] = { 4, 1.0 };                    // explicit axis
        L.configureFx(FxType::Road, p);

        // Undriven: silent.
        L.step(DT);
        CHECK(L.overlayFor(4) == 0.0, "fx undriven: silent");

        // Driven at full level: ramps in (attack), reaches near amp.
        double peak = 0.0;
        for (int i = 0; i < 400; ++i)                // 200 ms at 2 kHz
        { L.driveFx(FxType::Road, 1.0, 0.0); L.step(DT); peak = std::max(peak, std::fabs(L.overlayFor(4))); }
        CHECK(peak > 8.0, "fx reaches near full amplitude when driven");
        CHECK(peak <= 10.0 + 1e-9, "fx never exceeds configured amplitude");

        // First cycles after drive start must be small (attack ramp).
        Layer L2; L2.configureFx(FxType::Road, p);
        L2.driveFx(FxType::Road, 1.0, 0.0); L2.step(DT);
        CHECK(std::fabs(L2.overlayFor(4)) < 1.0, "fx attack ramps, never snaps on");

        // Stop driving: release ramp decays to silence (fail-safe fade).
        for (int i = 0; i < 800; ++i) { L.driveFx(FxType::Road, 0.0, 0.0); L.step(DT); }
        CHECK(L.overlayFor(4) == 0.0 || std::fabs(L.overlayFor(4)) < 0.05,
              "fx released: fades to silence");

        // Half level scales.
        Layer L3; L3.configureFx(FxType::Road, p);
        double half = 0.0;
        for (int i = 0; i < 400; ++i)
        { L3.driveFx(FxType::Road, 0.5, 0.0); L3.step(DT); half = std::max(half, std::fabs(L3.overlayFor(4))); }
        CHECK(half > 3.0 && half < 6.0, "fx level scales amplitude");

        // Amp 0 config: driven or not, silent.
        Layer L4;                                     // defaults: amp 0
        L4.driveFx(FxType::Road, 1.0, 0.0); L4.step(DT);
        CHECK(!std::fabs(L4.overlayFor(4)), "fx amp 0 (shipped default) is inert");

        // No usable carrier (freq 0 config, none driven): silence, not DC.
        EffectParams pz = p; pz.freqHz = 0.0;
        Layer L5; L5.configureFx(FxType::Road, pz);
        for (int i = 0; i < 200; ++i) { L5.driveFx(FxType::Road, 1.0, 0.0); L5.step(DT); }
        CHECK(L5.overlayFor(4) == 0.0, "fx with no carrier is silent, never DC");

        // Driven frequency is honored (Limiter slot; the RpmVibe slot is
        // the pulse-train engine and ignores a driven carrier by design).
        EffectParams pr; pr.ampPct = 10.0; pr.freqHz = 0.0; pr.routes[0] = { 2, 1.0 };
        Layer L6; L6.configureFx(FxType::Limiter, pr);
        double vibe = 0.0;
        for (int i = 0; i < 400; ++i)
        { L6.driveFx(FxType::Limiter, 1.0, 120.0); L6.step(DT); vibe = std::max(vibe, std::fabs(L6.overlayFor(2))); }
        CHECK(vibe > 8.0, "driven carrier frequency is honored");
        L6.clearAll(); L6.step(DT);
        CHECK(L6.overlayFor(2) == 0.0, "clearAll silences continuous effects instantly");

        // A tile's mute: its output goes (axis and shaker), its level runs
        // on, the tile beside it plays; a muted transient plays nothing;
        // unmuted, straight back.
        {
            Layer M;
            EffectParams a; a.ampPct = 50.0; a.freqHz = 40.0; a.routes[0] = { 2, 1.0 }; a.routes[1].shaker = 0; a.routes[1].gain = 1.0;
            EffectParams b; b.ampPct = 50.0; b.freqHz = 30.0; b.routes[0] = { 3, 1.0 };
            M.configureFx(FxType::Limiter, a); M.configureFx(FxType::Road, b);
            EffectParams g; g.ampPct = 80.0; g.freqHz = 60.0; g.durMs = 40.0; g.routes[0] = { 4, 1.0 };
            M.configure(EventType::GearShift, g);
            double lim = 0.0, sh = 0.0, road = 0.0;
            auto run = [&](int n) { lim = sh = road = 0.0;
                for (int i = 0; i < n; ++i)
                {
                    M.driveFx(FxType::Limiter, 1.0, 0.0); M.driveFx(FxType::Road, 1.0, 0.0); M.step(DT);
                    lim = std::max(lim, std::fabs(M.overlayFor(2))); sh = std::max(sh, std::fabs(M.shakerSample(0)));
                    road = std::max(road, std::fabs(M.overlayFor(3)));
                } };
            run(400);
            CHECK(lim > 5.0 && sh > 0.05 && road > 5.0, "mute: both tiles play unmuted (the control)");
            M.setFxMuted(FxType::Limiter, true);
            run(400);
            CHECK(lim == 0.0 && sh == 0.0, "mute: a muted tile puts nothing on its axis or its shaker");
            CHECK(road > 5.0, "mute: the tile beside it plays on");
            CHECK(M.fxLevel(static_cast<int>(FxType::Limiter)) > 0.9 && M.fxOutputLevel(static_cast<int>(FxType::Limiter)) == 0.0,
                  "mute: its level runs on (readouts live), its felt level reads 0");
            M.setFxMuted(FxType::Limiter, false);
            run(10);
            CHECK(lim > 1.0, "mute: unmuted, straight back (no ramp up from silence)");
            double gk = 0.0;
            M.setEventMuted(EventType::GearShift, true);
            const uint64_t fired0 = M.fireCount(EventType::GearShift);
            M.fire(EventType::GearShift);
            for (int i = 0; i < 100; ++i) { M.step(DT); gk = std::max(gk, std::fabs(M.overlayFor(4))); }
            CHECK(gk == 0.0, "mute: a muted transient plays nothing");
            CHECK(M.fireCount(EventType::GearShift) == fired0, "mute: ...and does not count as played (the sim dot stays as it was)");
            M.setEventMuted(EventType::GearShift, false);
            M.fire(EventType::GearShift); gk = 0.0;
            for (int i = 0; i < 100; ++i) { M.step(DT); gk = std::max(gk, std::fabs(M.overlayFor(4))); }
            CHECK(gk > 5.0, "mute: unmuted, the transient plays");
        }

        // Jitter keeps the output bounded.
        EffectParams pj = p; pj.jitter = 1.0;
        Layer L7; L7.configureFx(FxType::Road, pj);
        double jp = 0.0;
        for (int i = 0; i < 400; ++i)
        { L7.driveFx(FxType::Road, 1.0, 0.0); L7.step(DT); jp = std::max(jp, std::fabs(L7.overlayFor(4))); }
        CHECK(jp > 5.0 && jp <= 10.0 + 1e-9, "full jitter stays bounded by amp");
    }

    // ================= pulse-train engine =================
    {
        using haptics::FxType;
        EP p;
        p.ampPct = 10.0; p.jitter = 0.0; p.eng.cylinders = 8.0; p.eng.litres = 4.0;   // 0.5 L/cyl = unit weight
        p.freqHz = 30.0;                                                   // the shipped thump carrier
        p.routes[0] = { 6, 1.0 };

        // Run one second of the engine at a firing rate (V8: fireHz =
        // rpm/60 x 4) and return the raw peak plus a 20 ms moving average,
        // which strips the 30 Hz thumps and leaves the crank-rate rock.
        struct Run { double peak = 0.0; std::vector<double> lp; };
        auto run = [&](double fireHz, double load, bool lim) {
            Layer L; L.configureFx(FxType::RpmVibe, p); L.configureEngine(p.eng);
            Run r; std::vector<double> raw;
            for (int i = 0; i < 2000; ++i)                  // 1 s at 2 kHz
            {
                L.driveEngine(1.0, fireHz, load, lim);
                L.step(DT);
                const double v = L.overlayFor(6);
                raw.push_back(v);
                r.peak = std::max(r.peak, std::fabs(v));
            }
            for (size_t i = 40; i < raw.size(); ++i)
            { double s = 0.0; for (size_t k = i - 40; k < i; ++k) s += raw[k]; r.lp.push_back(s / 40.0); }
            return r;
        };
        auto crossings = [](const std::vector<double>& x) {
            int n = 0; for (size_t i = 1; i < x.size(); ++i) if ((x[i] >= 0.0) != (x[i-1] >= 0.0)) ++n; return n; };
        auto lpEnergy = [](const std::vector<double>& x) {
            double e = 0.0; for (double v : x) e += std::fabs(v); return e; };

        // V8 idle, 800 rpm: fireHz 53.3, crank 13.3 Hz. The felt content is
        // the crank-rate rock: the low-passed signal crosses zero ~27 times
        // a second (2 per rev), not at the 53 Hz firing rate.
        const Run idle = run(53.3, 1.0, false);
        CHECK(idle.peak > 5.0,            "engine produces torque at idle");
        CHECK(idle.peak <= 10.0 + 1e-9,   "engine bounded by its own amp");
        const int xIdle = crossings(idle.lp);
        CHECK(xIdle >= 20 && xIdle <= 34, "idle rock runs at crank rate (~27 crossings/s), not firing rate");

        // 6000 rpm: fireHz 400, crank 100 Hz. The rock is gone, the thumps
        // merge into a continuous buzz with no long gaps, still bounded.
        const Run high = run(400.0, 1.0, false);
        CHECK(high.peak <= 10.0 + 1e-9,   "high rpm still bounded by amp (overlap normalised)");
        CHECK(lpEnergy(high.lp) < 0.3 * lpEnergy(idle.lp), "rock fades out by high rpm");
        {
            Layer Lh; Lh.configureFx(FxType::RpmVibe, p); Lh.configureEngine(p.eng);
            int g = 0, maxGap = 0;
            for (int i = 0; i < 2000; ++i)
            {
                Lh.driveEngine(1.0, 400.0, 1.0, false); Lh.step(DT);
                if (i > 200 && std::fabs(Lh.overlayFor(6)) < 0.01) { ++g; maxGap = std::max(maxGap, g); }
                else g = 0;
            }
            CHECK(maxGap <= 4, "high rpm: no long gaps - pulses merge into buzz");
        }

        // Fewer cylinders = sparser firings, same character: a 4-cyl at
        // 800 rpm (fireHz 26.7) still rocks at the same crank rate.
        {
            EP p4 = p; p4.eng.cylinders = 4.0;
            Layer L4; L4.configureFx(FxType::RpmVibe, p4); L4.configureEngine(p4.eng);
            std::vector<double> raw, lp;
            for (int i = 0; i < 2000; ++i) { L4.driveEngine(1.0, 26.7, 1.0, false); L4.step(DT); raw.push_back(L4.overlayFor(6)); }
            for (size_t i = 40; i < raw.size(); ++i)
            { double s = 0.0; for (size_t k = i - 40; k < i; ++k) s += raw[k]; lp.push_back(s / 40.0); }
            const int x4 = crossings(lp);
            CHECK(x4 >= 20 && x4 <= 34,   "4-cyl idle rocks at the same crank rate");
        }

        // Component mix: rock 0 leaves only thumps (low-passed signal
        // collapses), thump 0 leaves only the rock (no gaps, no 30 Hz
        // content), both 0 is silence. Set-by-feel on the tile.
        {
            auto lpOf = [&](const EP& q, double fireHz) {
                Layer L; L.configureFx(FxType::RpmVibe, q); L.configureEngine(q.eng);
                std::vector<double> raw, lp; double pk = 0.0;
                for (int i = 0; i < 2000; ++i) { L.driveEngine(1.0, fireHz, 1.0, false); L.step(DT);
                    raw.push_back(L.overlayFor(6)); pk = std::max(pk, std::fabs(raw.back())); }
                for (size_t i = 40; i < raw.size(); ++i)
                { double s = 0.0; for (size_t k = i - 40; k < i; ++k) s += raw[k]; lp.push_back(s / 40.0); }
                return std::make_pair(pk, lpEnergy(lp));
            };
            EP noRock = p;  noRock.eng.rock  = 0.0;
            EP noThump = p; noThump.eng.thump = 0.0;
            EP none = p;    none.eng.rock = 0.0; none.eng.thump = 0.0;
            const auto full = lpOf(p, 53.3), nr = lpOf(noRock, 53.3), nt = lpOf(noThump, 53.3), z = lpOf(none, 53.3);
            CHECK(nr.second < 0.15 * full.second, "rock x 0: crank-rate content gone, thumps remain");
            CHECK(nr.first > 2.0,                 "rock x 0: thumps still produce torque");
            CHECK(nt.second > 0.8 * full.second,  "thump x 0: the rock is untouched");
            CHECK(z.first == 0.0,                 "rock 0 + thump 0: silence");
        }

        // The rest of the rev range: at 4000 rpm (V8 fireHz 267, crank 67 Hz)
        // the buzz carries the engine - real level, carrier at crank x order
        // (order 1 here: 67 Hz, ~134 raw zero crossings/s), rising with
        // throttle; and it is silent at idle so the rock is untouched.
        {
            EP pb = p; pb.eng.order = 1.0; pb.eng.thump = 0.0; pb.eng.rock = 0.0;   // buzz alone
            auto buzzRun = [&](double fireHz, double load) {
                Layer L; L.configureFx(FxType::RpmVibe, pb); L.configureEngine(pb.eng);
                std::vector<double> raw; double pk = 0.0;
                for (int i = 0; i < 2000; ++i) { L.driveEngine(1.0, fireHz, load, false); L.step(DT);
                    raw.push_back(L.overlayFor(6)); pk = std::max(pk, std::fabs(raw.back())); }
                return std::make_pair(pk, crossings(raw));
            };
            const auto mid = buzzRun(266.7, 1.0), midCoast = buzzRun(266.7, 0.0), idleB = buzzRun(53.3, 1.0);
            CHECK(mid.first > 3.0,                       "4000 rpm: the buzz carries real level");
            CHECK(mid.second >= 110 && mid.second <= 160, "4000 rpm: carrier at crank x order (67 Hz)");
            CHECK(midCoast.first < mid.first * 0.7,      "buzz grows with throttle");
            CHECK(idleB.first < 0.5,                     "buzz is silent at idle (rock territory)");
            EP p2 = pb; p2.eng.order = 2.0;
            Layer L2; L2.configureFx(FxType::RpmVibe, p2); L2.configureEngine(p2.eng);
            std::vector<double> r2;
            for (int i = 0; i < 2000; ++i) { L2.driveEngine(1.0, 266.7, 1.0, false); L2.step(DT); r2.push_back(L2.overlayFor(6)); }
            const int x2 = crossings(r2);
            CHECK(x2 >= 230 && x2 <= 310,                "buzz order 2 doubles the carrier (133 Hz)");
        }

        // Redline scaling. Auto order puts the redline at the top of the
        // band whatever the engine revs to; max rpm is set on the tile or
        // LEARNED (peak hold, limiter snap); level keeps building to the top;
        // thumps fade out once firings cannot be resolved.
        {
            auto buzzOnly = [&](double cyl, double maxRpm, double order, double rpm, bool lim, int warmCycles) {
                EP q = p; q.eng.cylinders = cyl; q.eng.maxRpm = maxRpm; q.eng.order = order; q.eng.rock = 0.0; q.eng.thump = 0.0;
                Layer L; L.configureFx(FxType::RpmVibe, q); L.configureEngine(q.eng);
                const double fireHz = rpm / 60.0 * cyl / 2.0;
                for (int i = 0; i < warmCycles; ++i) { L.driveEngine(1.0, fireHz, 1.0, lim); L.step(DT); }
                std::vector<double> raw; double pk = 0.0;
                for (int i = 0; i < 2000; ++i) { L.driveEngine(1.0, fireHz, 1.0, false); L.step(DT);
                    raw.push_back(L.overlayFor(6)); pk = std::max(pk, std::fabs(raw.back())); }
                return std::make_pair(pk, crossings(raw));
            };
            // V8, manual redline 7000, 4000 rpm: auto order ~1.03 -> ~69 Hz.
            const auto v8mid = buzzOnly(8, 7000, 0, 4000, false, 0);
            CHECK(v8mid.second >= 115 && v8mid.second <= 160, "auto order: 7000 rpm V8 at 4000 rpm sits mid-band (~69 Hz)");
            // V12, manual redline 16000, 14000 rpm: auto order ~0.45 -> ~105 Hz,
            // not clamped at the top.
            const auto f1 = buzzOnly(12, 16000, 0, 14000, false, 0);
            CHECK(f1.second >= 190 && f1.second <= 232, "auto order: 16000 rpm V12 at 14000 rpm near the band top (~105 Hz)");
            CHECK(f1.first > 3.0,                        "16000 rpm V12 carries real level at 14000");
            // Learned: no redline set, seeded 7000; 14000 rpm seen -> the
            // peak hold raises it and the carrier lands at the band top.
            const auto learned = buzzOnly(12, 0, 0, 14000, false, 400);
            CHECK(learned.second >= 225 && learned.second <= 260, "learned redline: peak hold rescales the band (~120 Hz)");
            // Limiter snap: bouncing at 6000 on a 7000-seeded engine pulls
            // the redline DOWN to ~6090, so 6000 is now ~98% of it (band top).
            const auto snapped = buzzOnly(8, 0, 0, 6000, true, 400);
            CHECK(snapped.second >= 225 && snapped.second <= 260, "limiter snap: redline follows the limiter hit, down as well as up");
            // Top end builds: 95% of redline is stronger than 60%.
            const auto p60 = buzzOnly(8, 7000, 1, 4200, false, 0), p95 = buzzOnly(8, 7000, 1, 6650, false, 0);
            CHECK(p95.first > p60.first * 1.05,          "level keeps building to the redline");
            // Thumps fade: a V8 at 6000 rpm (400 firings/s) has no resolvable thumps.
            EP t = p; t.eng.rock = 0.0; t.eng.buzz = 0.0; t.eng.maxRpm = 7000;
            Layer Lt; Lt.configureFx(FxType::RpmVibe, t); Lt.configureEngine(t.eng);
            double tpk = 0.0;
            for (int i = 0; i < 2000; ++i) { Lt.driveEngine(1.0, 400.0, 1.0, false); Lt.step(DT); tpk = std::max(tpk, std::fabs(Lt.overlayFor(6))); }
            CHECK(tpk < 0.5,                             "thumps fade out where firings cannot be resolved");
        }

        // Limiter controls on the engine: limiter x scales the return hit,
        // limiter hz sets the cut rate (count of silent holes per second),
        // limiter jit makes the cut timing irregular.
        {
            auto limRun = [&](double hit, double hz, double jit) {
                EP q = p; q.eng.limHit = hit; q.eng.limHz = hz; q.eng.limJit = jit; q.eng.rock = 0.0; q.eng.buzz = 0.0;
                Layer L; L.configureFx(FxType::RpmVibe, q); L.configureEngine(q.eng);
                double e = 0.0; int holes = 0, g = 0; std::vector<int> lens;
                for (int i = 0; i < 4000; ++i)                    // 2 s
                { L.driveEngine(1.0, 60.0, 1.0, true); L.step(DT);
                  const double a = std::fabs(L.overlayFor(6)); e += a;
                  if (a < 0.01) ++g; else { if (g >= 40) { ++holes; lens.push_back(g); } g = 0; } }
                return std::make_tuple(e, holes, lens);
            };
            const auto base = limRun(1.0, 12.0, 0.0), hard = limRun(1.5, 12.0, 0.0), slow = limRun(1.0, 6.0, 0.0);
            CHECK(std::get<0>(hard) > std::get<0>(base) * 1.3, "limiter x scales the return hit");
            // Where the limiter actually lives: redline rpm on a V8 (467
            // firings/s, per-firing thumps faded out). limiter x must still
            // scale what is felt there - the buzz and the return hit.
            auto redline = [&](double hit) {
                EP q = p; q.eng.limHit = hit; q.eng.maxRpm = 7000;
                Layer L; L.configureFx(FxType::RpmVibe, q); L.configureEngine(q.eng);
                double e = 0.0;
                for (int i = 0; i < 4000; ++i) { L.driveEngine(1.0, 466.7, 1.0, true); L.step(DT); e += std::fabs(L.overlayFor(6)); }
                return e;
            };
            CHECK(redline(1.5) > redline(1.0) * 1.3, "limiter x scales the bounce at redline rpm too");
            CHECK(std::get<1>(base) >= 18 && std::get<1>(base) <= 26, "limiter hz 12: ~24 cuts in 2 s");
            CHECK(std::get<1>(slow) >= 8 && std::get<1>(slow) <= 13,  "limiter hz 6: ~12 cuts in 2 s");
            const auto rough = limRun(1.0, 12.0, 1.0);
            const auto& L = std::get<2>(rough);
            int mn = 1 << 30, mx = 0; for (int x : L) { mn = std::min(mn, x); mx = std::max(mx, x); }
            CHECK(!L.empty() && mx > mn + 20,       "limiter jit: cut lengths vary");
        }

        // Engine size and layout. Same 800 rpm idle, thumps only (rock and
        // buzz off), so the peak is the firing impulse: a 6.5 L V8 hits
        // harder than a 2.0 L four, which hits harder than a 1.0 L triple;
        // and the rock (alone) is strongest on the triple, weaker on the V8,
        // weakest on the V12 - a many-cylinder engine is smooth.
        {
            auto peakAt = [&](double cyl, double litres, double layout, bool thumpsOnly) {
                EP q = p; q.eng.cylinders = cyl; q.eng.litres = litres; q.eng.layout = layout;
                if (thumpsOnly) { q.eng.rock = 0.0; q.eng.buzz = 0.0; } else { q.eng.thump = 0.0; q.eng.buzz = 0.0; }
                Layer L; L.configureFx(FxType::RpmVibe, q); L.configureEngine(q.eng);
                const double fireHz = (layout > 2.5) ? 800.0 / 60.0 * cyl : 800.0 / 60.0 * cyl / 2.0;
                double pk = 0.0;
                for (int i = 0; i < 2000; ++i) { L.driveEngine(1.0, fireHz, 1.0, false); L.step(DT);
                    pk = std::max(pk, std::fabs(L.overlayFor(6))); }
                return pk;
            };
            // Same eight cylinders, three displacements: the impulse follows
            // litres per cylinder. And a 1.0 L triple hits softer than a big V8.
            const double big = peakAt(8, 6.5, 1, true), mid = peakAt(8, 4.0, 1, true), small = peakAt(8, 2.7, 1, true);
            CHECK(big > mid && mid > small,    "thump weight follows displacement per cylinder (6.5 > 4.0 > 2.7 L V8)");
            CHECK(peakAt(3, 1.0, 0, true) < big, "a 1.0 L triple hits softer than a 6.5 L V8");
            // Balance alone: equal 0.5 L per cylinder, inline layout.
            const double r3 = peakAt(3, 1.5, 0, false), r8 = peakAt(8, 4.0, 0, false), r12 = peakAt(12, 6.0, 0, false);
            CHECK(r3 > r8 && r8 > r12,         "rock follows inherent balance (triple > eight > twelve at equal size)");
            const double flat4 = peakAt(4, 2.0, 2, false), in4 = peakAt(4, 2.0, 0, false);
            CHECK(flat4 < in4,                 "a boxer rocks less than the inline of the same count");
        }

        // Wankel: cylinders = rotors, one firing per rotor per shaft rev (a
        // 2-rotor at 800 rpm fires at 26.7 Hz, like a four), near-zero rock,
        // and the idle beat: the thump peaks swell and fade at ~2.5 Hz.
        {
            EP w = p; w.eng.cylinders = 2; w.eng.litres = 1.3; w.eng.layout = 3; w.eng.rock = 1.0; w.eng.buzz = 0.0; w.eng.thump = 1.0;
            EP wr = w; wr.eng.thump = 0.0;                      // rock alone
            Layer Lr; Lr.configureFx(FxType::RpmVibe, wr); Lr.configureEngine(wr.eng);
            double rockPk = 0.0;
            for (int i = 0; i < 2000; ++i) { Lr.driveEngine(1.0, 26.7, 1.0, false); Lr.step(DT); rockPk = std::max(rockPk, std::fabs(Lr.overlayFor(6))); }
            CHECK(rockPk < 2.0,                "Wankel: almost no reciprocating rock");
            EP wt = w; wt.eng.rock = 0.0;                       // thumps alone: the beat
            Layer Lt; Lt.configureFx(FxType::RpmVibe, wt); Lt.configureEngine(wt.eng);
            double hi = 0.0, lo = 1e9;                                // peak per 100 ms window
            for (int win = 0; win < 20; ++win)
            {
                double pk = 0.0;
                for (int i = 0; i < 200; ++i) { Lt.driveEngine(1.0, 26.7, 1.0, false); Lt.step(DT); pk = std::max(pk, std::fabs(Lt.overlayFor(6))); }
                if (win >= 4) { hi = std::max(hi, pk); lo = std::min(lo, pk); }
            }
            CHECK(hi > lo * 1.5,               "Wankel idle beat: firing pulses swell and fade");
        }

        // Load: coasting hits softer than full load.
        const Run coast = run(53.3, 0.0, false);
        CHECK(coast.peak > 1.0 && coast.peak < idle.peak * 0.75, "coasting hits softer than full load");

        // Limiter: whole bursts are cut (~12 Hz gate, half off) and the engine
        // catches again with a lurch on each return. So the output has real
        // holes of >= 25 ms AND hits at least as hard as off the limiter.
        // Random single misfires never produce holes that long.
        auto limShape = [&](bool lim){
            Layer Le; Le.configureFx(FxType::RpmVibe, p); Le.configureEngine(p.eng);
            double pk = 0.0; int g = 0, maxGap = 0;
            for (int i = 0; i < 4000; ++i)
            { Le.driveEngine(1.0, 60.0, 1.0, lim); Le.step(DT);
              const double a = std::fabs(Le.overlayFor(6)); pk = std::max(pk, a);
              if (a < 0.01) { ++g; maxGap = std::max(maxGap, g); } else g = 0; }
            return std::make_pair(pk, maxGap);
        };
        const auto on = limShape(true), off = limShape(false);
        CHECK(on.second >= 50,             "limiter leaves holes of >= 25 ms (the bounce)");
        CHECK(off.second < 50,             "no such holes without the limiter");
        CHECK(on.first >= off.first * 0.9, "the return lurch hits at least as hard as normal running");

        // No firing rate = silence even when driven.
        Layer Lz; Lz.configureFx(FxType::RpmVibe, p); Lz.configureEngine(p.eng);
        for (int i = 0; i < 200; ++i) { Lz.driveEngine(1.0, 0.0, 1.0, false); Lz.step(DT); }
        CHECK(Lz.overlayFor(6) == 0.0, "engine with no rpm is silent");
    }

    // ================= position sinks: derating by carrier =================
    // A route to a position axis is mm at 100% amplitude, derated to what
    // the axis can follow at the effect's carrier: min(cap, vB/w, aB/w^2).
    {
        using haptics::FxType;
        using haptics::SinkKind;
        Layer L;
        L.setSinkKind(0, SinkKind::Position);
        L.setPositionLimits(0, 80.0, 800.0, 3.0);      // 0.4 x (200 mm/s, 2000 mm/s^2), cap 3 mm
        approx(L.positionAllowedMm(0, 5.0),  0.8106, 0.01, "allowed at 5 Hz = aB / w^2 (0.81 mm)");
        approx(L.positionAllowedMm(0, 35.0), 0.0165, 0.002, "allowed at 35 Hz = aB / w^2 (0.017 mm)");
        approx(L.positionAllowedMm(0, 0.1),  3.0,    1e-9, "allowed at 0.1 Hz = the cap (velocity and accel both allow more)");
        approx(L.positionAllowedMm(0, 0.0),  3.0,    1e-9, "no carrier = the cap");
        CHECK(L.sinkKind(1) == SinkKind::Torque, "axes default to torque sinks");

        // Skid at 5 Hz, amp 100, gain 2 mm asked -> overlay peak = 0.81 mm x 100.
        EffectParams p; p.ampPct = 100.0; p.freqHz = 5.0; p.jitter = 0.0; p.routes[0] = { 0, 2.0 };
        L.configureFx(FxType::Road, p);
        double pk = 0.0;
        for (int i = 0; i < 2000; ++i) { L.driveFx(FxType::Road, 1.0, 0.0); L.step(DT); pk = std::max(pk, std::fabs(L.overlayFor(0))); }
        approx(pk / 100.0, 0.81, 0.03, "position sink: 5 Hz skid derated from 2 mm to 0.81 mm");

        // The same route on a torque sink is not derated at all.
        Layer T; T.configureFx(FxType::Road, p);
        double tk = 0.0;
        for (int i = 0; i < 2000; ++i) { T.driveFx(FxType::Road, 1.0, 0.0); T.step(DT); tk = std::max(tk, std::fabs(T.overlayFor(0))); }
        approx(tk, 200.0, 2.0, "torque sink: the same route is amp x gain, undetrated");

        // Engine on a vertical: the 13 Hz idle rock survives (crank-rate
        // crossings still there) while the 30 Hz thumps are derated hard.
        EP e; e.ampPct = 10.0; e.jitter = 0.0; e.eng.cylinders = 8.0; e.eng.litres = 4.0; e.freqHz = 30.0;
        e.routes[0] = { 0, 3.0 };
        Layer V; V.setSinkKind(0, SinkKind::Position); V.setPositionLimits(0, 80.0, 800.0, 3.0);
        V.configureFx(FxType::RpmVibe, e); V.configureEngine(e.eng);
        std::vector<double> raw, lp;
        for (int i = 0; i < 2000; ++i) { V.driveEngine(1.0, 53.3, 1.0, false); V.step(DT); raw.push_back(V.overlayFor(0)); }
        for (size_t i = 40; i < raw.size(); ++i) { double s = 0.0; for (size_t k = i - 40; k < i; ++k) s += raw[k]; lp.push_back(s / 40.0); }
        int xr = 0; for (size_t i = 1; i < lp.size(); ++i) if ((lp[i] >= 0.0) != (lp[i-1] >= 0.0)) ++xr;
        CHECK(xr >= 20 && xr <= 34, "engine on a position sink: the crank-rate rock survives the derating");
        double peakMm = 0.0; for (double v : raw) peakMm = std::max(peakMm, std::fabs(v) / 100.0);
        // Asked 0.3 mm (10% x 3 mm); the rock at 13 Hz is allowed ~0.115 mm and
        // is ~a third of the effect, so a few hundredths of a mm come through.
        CHECK(peakMm <= 0.3 + 1e-9 && peakMm > 0.02, "engine on a position sink: inside the asked 0.3 mm, not silent");
    }

    // ================= per-wheel slip model (Lateral / Longitudinal) =================
    {
        using haptics::FxType; using haptics::Part; using haptics::SlipParams; using haptics::SinkKind;
        // Lateral tile: scrub (fronts) and slide (rears). Only FL driven:
        // a route for the FL corner carries it, the FR corner and the rear
        // axle carry nothing, "front" and "all" carry it (strongest wheel).
        EffectParams p; p.ampPct = 100.0; p.jitter = 0.0;
        p.routes[0] = { 0, 1.0, Part::FL };
        p.routes[1] = { 1, 1.0, Part::FR };
        p.routes[2] = { 2, 1.0, Part::Rear };
        p.routes[3] = { 3, 1.0, Part::Front };
        p.routes[4] = { 4, 1.0, Part::All };
        SlipParams sp{ 1.0, 25.0, 1.0, 11.0, 7.0 };
        Layer L; L.configureFx(FxType::Skid, p); L.configureSlip(FxType::Skid, sp);
        double pk[5] = {};
        for (int i = 0; i < 1000; ++i)
        {
            L.driveSlip(FxType::Skid, WheelFL, 1.0, 0.0);
            L.step(DT);
            for (int a = 0; a < 5; ++a) pk[a] = std::max(pk[a], std::fabs(L.overlayFor(a)));
        }
        CHECK(pk[0] > 90.0, "slip: the FL corner route carries the FL wheel at full amp");
        CHECK(pk[1] < 1e-9,  "slip: the FR corner route carries nothing when only FL slips");
        CHECK(pk[2] < 1e-9,  "slip: the rear axle route carries nothing when only a front slips");
        CHECK(pk[3] > 90.0, "slip: the front axle route carries its strongest wheel");
        CHECK(pk[4] > 90.0, "slip: the all route carries the strongest wheel anywhere");
        CHECK(L.fxLevel(static_cast<int>(FxType::Skid)) > 0.99, "slip: tile level follows the strongest wheel");

        // Abrupt onset: full within ~10 ms of the drive starting (a tyre lets
        // go in milliseconds), release on the usual fade.
        Layer A; A.configureFx(FxType::Skid, p); A.configureSlip(FxType::Skid, sp);
        int cyclesToFull = -1;
        for (int i = 0; i < 200; ++i)
        {
            A.driveSlip(FxType::Skid, WheelRL, 0.0, 1.0); A.step(DT);
            if (cyclesToFull < 0 && A.slipWheelLevel(FxType::Skid, WheelRL) > 0.95) cyclesToFull = i;
        }
        CHECK(cyclesToFull >= 0 && cyclesToFull * DT <= 0.012, "slip: onset reaches full inside ~10 ms");
        int cyclesToGone = -1;
        for (int i = 0; i < 1000; ++i)
        {
            A.step(DT);   // not driven = releasing
            if (cyclesToGone < 0 && A.slipWheelLevel(FxType::Skid, WheelRL) < 0.05) cyclesToGone = i;
        }
        CHECK(cyclesToGone > 0 && cyclesToGone * DT > 0.08 && cyclesToGone * DT < 0.2, "slip: release fades over ~120 ms");

        // Severity staging: the carrier at full severity is (1 - 0.35) x set hz.
        // Count zero crossings of a rear slide at 11 Hz over 2 s: ~7.15 Hz -> ~28-29.
        Layer S; S.configureFx(FxType::Skid, p); S.configureSlip(FxType::Skid, sp);
        std::vector<double> o;
        for (int i = 0; i < 4000; ++i) { S.driveSlip(FxType::Skid, WheelRR, 0.0, 1.0); S.step(DT); if (i >= 200) o.push_back(S.overlayFor(2)); }
        int xr = 0; for (size_t i = 1; i < o.size(); ++i) if ((o[i] >= 0.0) != (o[i-1] >= 0.0)) ++xr;
        const double hzSeen = xr / 2.0 / ((o.size()) * DT);
        approx(hzSeen, 11.0 * 0.65, 0.6, "slip: carrier at full severity slows to 65% of set hz (staging)");
        Layer H; H.configureFx(FxType::Skid, p); H.configureSlip(FxType::Skid, sp);
        o.clear();
        for (int i = 0; i < 4000; ++i) { H.driveSlip(FxType::Skid, WheelRR, 0.0, 0.2); H.step(DT); if (i >= 200) o.push_back(H.overlayFor(2)); }
        xr = 0; for (size_t i = 1; i < o.size(); ++i) if ((o[i] >= 0.0) != (o[i-1] >= 0.0)) ++xr;
        approx(xr / 2.0 / (o.size() * DT), 11.0 * 0.93, 0.6, "slip: light severity keeps most of the set hz");

        // Mix knobs: slide x 0 silences the rears, scrub still plays.
        SlipParams noSlide = sp; noSlide.bMix = 0.0;
        Layer M; M.configureFx(FxType::Skid, p); M.configureSlip(FxType::Skid, noSlide);
        double rear = 0.0, front = 0.0;
        for (int i = 0; i < 500; ++i)
        {
            M.driveSlip(FxType::Skid, WheelRR, 0.0, 1.0); M.driveSlip(FxType::Skid, WheelFL, 1.0, 0.0); M.step(DT);
            rear = std::max(rear, std::fabs(M.overlayFor(2))); front = std::max(front, std::fabs(M.overlayFor(3)));
        }
        CHECK(rear < 1e-9 && front > 90.0, "slip: slide x 0 silences the rears only");

        // Longitudinal: lock (a) and spin (b) on the same wheel are two
        // carriers; the lock carrier scale follows road speed.
        EffectParams q; q.ampPct = 100.0; q.jitter = 0.0; q.routes[0] = { 0, 1.0, Part::All };
        SlipParams lon{ 1.0, 9.0, 0.0, 10.0, 0.8 };
        Layer K; K.configureFx(FxType::Lockup, q); K.configureSlip(FxType::Lockup, lon);
        K.setSlipCarrierScale(FxType::Lockup, 0.5, 1.0);
        o.clear();
        for (int i = 0; i < 4000; ++i) { K.driveSlip(FxType::Lockup, WheelFL, 1.0, 0.0); K.step(DT); if (i >= 200) o.push_back(K.overlayFor(0)); }
        xr = 0; for (size_t i = 1; i < o.size(); ++i) if ((o[i] >= 0.0) != (o[i-1] >= 0.0)) ++xr;
        approx(xr / 2.0 / (o.size() * DT), 9.0 * 0.5 * 0.65, 0.5, "slip: lock carrier = set hz x speed scale x staging");

        // Position sink: each component derated at ITS carrier. A 25 Hz
        // scrub asked at 2 mm on the 80 mm/s / 800 mm/s^2 axis is allowed
        // 800/w^2 at the staged carrier (~16 Hz) = ~0.08 mm.
        Layer P; P.setSinkKind(0, SinkKind::Position); P.setPositionLimits(0, 80.0, 800.0, 3.0);
        EffectParams r; r.ampPct = 100.0; r.jitter = 0.0; r.routes[0] = { 0, 2.0, Part::All };
        P.configureFx(FxType::Skid, r); P.configureSlip(FxType::Skid, sp);
        double pmm = 0.0;
        for (int i = 0; i < 2000; ++i) { P.driveSlip(FxType::Skid, WheelFL, 1.0, 0.0); P.step(DT); pmm = std::max(pmm, std::fabs(P.overlayFor(0)) / 100.0); }
        const double wS = 2.0 * 3.14159265358979 * 25.0 * 0.65;
        approx(pmm, 800.0 / (wS * wS), 0.01, "slip: position sink derates the scrub at its staged carrier");

        // amp 0 = the model is cleared and nothing plays.
        EffectParams z = p; z.ampPct = 0.0;
        Layer Z; Z.configureFx(FxType::Skid, z); Z.configureSlip(FxType::Skid, sp);
        double zk = 0.0;
        for (int i = 0; i < 200; ++i) { Z.driveSlip(FxType::Skid, WheelFL, 1.0, 1.0); Z.step(DT); zk = std::max(zk, std::fabs(Z.overlayFor(0))); }
        CHECK(zk < 1e-9 && Z.fxLevel(static_cast<int>(FxType::Skid)) == 0.0, "slip: amp 0 plays nothing and reports level 0");

        // The fronts' screech and pulse. Screech: a rough texture at its own
        // fixed pitch. Pulse: a slow shove around pulse hz, each cycle a
        // little different. Neither exists where its mix is 0 (Longitudinal).
        {
            SlipParams sq = sp; sq.screech = 1.0; sq.screechHz = 30.0; sq.pulse = 1.0; sq.pulseHz = 6.0;
            auto run = [&](const SlipParams& prm, FxType t, double screech, double pulse, std::vector<double>& out) {
                Layer X; X.configureFx(t, p); X.configureSlip(t, prm);
                for (int i = 0; i < 8000; ++i)
                {
                    X.driveSlip(t, WheelFL, 0.0, 0.0); X.driveSlipExtra(t, WheelFL, screech, pulse);
                    X.step(DT); if (i >= 1000) out.push_back(X.overlayFor(0));
                }
            };
            auto rms = [](const std::vector<double>& v, size_t from) {
                double s = 0.0; size_t n = 0; for (size_t i = from; i < v.size(); ++i) { s += v[i] * v[i]; ++n; } return n ? std::sqrt(s / n) : 0.0; };
            auto hzOf = [DT](const std::vector<double>& v) {
                int xr = 0; for (size_t i = 1; i < v.size(); ++i) if ((v[i] >= 0.0) != (v[i - 1] >= 0.0)) ++xr;
                return xr / 2.0 / (v.size() * DT); };
            std::vector<double> sc; run(sq, FxType::Skid, 1.0, 0.0, sc);
            approx(hzOf(sc), 30.0, 3.0, "slip screech: at its own pitch, not slowed by the slide");
            CHECK(rms(sc, 0) > 40.0, "slip screech: plays on the FL route");
            std::vector<double> pu; run(sq, FxType::Skid, 0.0, 1.0, pu);
            approx(hzOf(pu), 6.0, 0.6, "slip pulse: a slow shove around pulse hz");
            // Irregular: the time between rising zero crossings varies.
            std::vector<double> per; size_t last = 0;
            for (size_t i = 1; i < pu.size(); ++i) if (pu[i - 1] < 0.0 && pu[i] >= 0.0) { if (last) per.push_back((i - last) * DT); last = i; }
            double mean = 0.0; for (double x : per) mean += x; mean /= std::max<size_t>(1, per.size());
            double var = 0.0; for (double x : per) var += (x - mean) * (x - mean); var /= std::max<size_t>(1, per.size());
            std::printf("  slip pulse: %zu cycles, mean %.4f s, sd %.4f s\n", per.size(), mean, std::sqrt(var));
            CHECK(per.size() >= 15 && std::sqrt(var) > 0.05 * mean, "slip pulse: each cycle a little different (not a metronome)");
            std::vector<double> lon; run(sp, FxType::Lockup, 1.0, 1.0, lon);
            CHECK(rms(lon, 0) < 1e-9, "slip: no screech or pulse where their mix is 0 (Longitudinal)");
            // On a position axis the pulse, slow, gets far more travel than
            // the scrub at its staged carrier (0.08 mm above).
            Layer Q; Q.setSinkKind(0, SinkKind::Position); Q.setPositionLimits(0, 80.0, 800.0, 3.0);
            EffectParams r2; r2.ampPct = 100.0; r2.jitter = 0.0; r2.routes[0] = { 0, 2.0, Part::All };
            Q.configureFx(FxType::Skid, r2); Q.configureSlip(FxType::Skid, sq);
            double qmm = 0.0;
            for (int i = 0; i < 4000; ++i) { Q.driveSlip(FxType::Skid, WheelFL, 0.0, 0.0); Q.driveSlipExtra(FxType::Skid, WheelFL, 0.0, 1.0); Q.step(DT); qmm = std::max(qmm, std::fabs(Q.overlayFor(0)) / 100.0); }
            CHECK(qmm > 0.3, "slip pulse: a seat actuator carries the slow pulse far better than the scrub");
        }
    }

    // ================= engine: lift-off, inertia, boost, pops =================
    {
        using haptics::EngineModel; using haptics::EngineOut;
        const double pi = 3.14159265358979;
        auto rms = [](const std::vector<double>& v, size_t a, size_t b) {
            double s = 0.0; for (size_t i = a; i < b && i < v.size(); ++i) s += v[i] * v[i];
            return std::sqrt(s / std::max<size_t>(1, std::min(b, v.size()) - a)); };
        // A V8 at 7000 rpm full throttle, then the throttle snaps shut and
        // the revs fall linearly to 3500 over 2 s.
        // boostAt(t): the boost sent at t (negative = none); topRpm: the
        // revs the lift happens at (the redline is 7000).
        auto runF = [&](EngineParams e, bool liftThenDescend, auto boostAt, std::vector<double>& thumps, std::vector<double>& buzz, double topRpm = 7000.0) {
            EngineModel m; uint64_t rng = 7;
            EffectParams p; p.ampPct = 100.0; p.freqHz = 30.0; p.jitter = 0.0;
            e.cylinders = 8.0; e.litres = 5.0; e.maxRpm = 7000.0;
            double t = 0.0;
            for (int i = 0; i < 6000; ++i, t += DT)
            {
                double rpm = topRpm, load = 1.0;
                if (liftThenDescend && t >= 1.0) { load = 0.0; rpm = topRpm - topRpm / 2.0 * std::min(1.0, (t - 1.0) / 2.0); }
                m.drive(rpm / 60.0 * 4.0, load, false, boostAt(t));
                const EngineOut eo = m.step(DT, p, e, 1.0, rng);
                thumps.push_back(eo.thumps); buzz.push_back(eo.buzz);
            }
            return m.liftOffCount();
        };
        // The same boost all the way (a steady one never moves: it counts as none).
        auto run = [&](EngineParams e, bool liftThenDescend, double boost, std::vector<double>& thumps, std::vector<double>& buzz) {
            return runF(e, liftThenDescend, [boost](double) { return boost; }, thumps, buzz);
        };
        // A turbo spooling up: 0 for the first 0.1 s, then this boost.
        auto spooled = [](double boost) { return [boost](double t) { return t < 0.1 ? 0.0 : boost; }; };
        std::vector<double> th, bz;
        // Inertia: with buzz off, the buzz-band output after the lift is the
        // inertia alone; it is there at 7000 and ~1/4 of that at 3500.
        EngineParams e; e.buzz = 0.0; e.inertia = 1.0; e.liftoff = 0.0;
        run(e, true, -1.0, th, bz);
        const double atTop = rms(bz, 2200, 2600), atHalf = rms(bz, 5700, 6000);
        CHECK(atTop > 10.0, "engine: inertia carries the high-rpm shake after the lift (buzz off)");
        approx(atHalf / std::max(1e-9, atTop), 0.25, 0.08, "engine: inertia fades with rpm^2 as the revs fall");
        // Inertia off: the buzz band is silent on the lift with buzz off.
        th.clear(); bz.clear(); e.inertia = 0.0;
        run(e, true, -1.0, th, bz);
        CHECK(rms(bz, 2200, 2600) < 1e-9, "engine: no inertia = nothing in the band after a lift with buzz off");

        // Lift-off, naturally aspirated: exactly one event on the edge, a
        // pop in the thump pool right after the lift, none without a lift.
        th.clear(); bz.clear();
        EngineParams na; na.inertia = 0.0; na.liftoff = 1.0; na.turbo = 0.0; na.thump = 0.0;
        const uint64_t lifts = run(na, true, -1.0, th, bz);
        CHECK(lifts == 1, "engine: one lift-off event per throttle drop edge");
        CHECK(rms(th, 2000, 2200) > 2.0 && rms(th, 3000, 3400) < 1e-9, "engine: NA lift-off is one pop, then silence (thumps off)");
        th.clear(); bz.clear();
        CHECK(run(na, false, -1.0, th, bz) == 0 && rms(th, 2000, 2400) < 1e-9, "engine: no lift, no pop");
        // A sim sends 0 boost for a naturally aspirated car: the pop is the
        // same as with no boost at all (it used to be silenced).
        {
            std::vector<double> thU, bzU, th0, bz0;
            run(na, true, -1.0, thU, bzU); run(na, true, 0.0, th0, bz0);
            approx(rms(th0, 2000, 2200), rms(thU, 2000, 2200), 1e-9, "engine: NA lift-off pop with 0 boost reported = with none");
        }
        // Turbo: the whoosh plus a flutter train lasting ~0.4 s, heavier than the pop.
        th.clear(); bz.clear();
        EngineParams tb = na; tb.turbo = 1.0;
        runF(tb, true, spooled(1.0), th, bz);
        CHECK(rms(th, 2000, 2200) > 6.0 && rms(th, 2500, 2800) > 0.5 && rms(th, 4000, 4400) < 1e-9,
              "engine: turbo lift-off is a whoosh and ~0.4 s of flutter, then silence");
        // Lift-off strength follows boost when the sim sends it: 0.3 bar is
        // 0.3 of 1 bar.
        std::vector<double> th2, bz2;
        runF(tb, true, spooled(0.3), th2, bz2);
        approx(rms(th2, 2000, 2200) / std::max(1e-9, rms(th, 2000, 2200)), 0.3, 0.05, "engine: lift-off scales with reported boost");
        // AMS2: the boost collapses on the same sample the throttle shuts
        // (1.75 bar the 0.3 s before, 0.07 at the edge). The whoosh is sized
        // by the boost before the lift, as if it had held. Breaks with the
        // edge's own boost (about 0.05 of it).
        {
            std::vector<double> thC, bzC;
            runF(tb, true, [](double t) { return t < 0.1 ? 0.0 : t < 1.0 ? 1.0 : 0.05; }, thC, bzC);
            approx(rms(thC, 2000, 2200) / std::max(1e-9, rms(th, 2000, 2200)), 1.0, 0.05,
                   "engine: boost collapsing on the lift's own sample: the whoosh as for the boost before it");
            // ...but only the last 0.3 s: boost gone 0.4 s before the lift
            // (off boost, then a lift from part load up top) is a light whoosh.
            std::vector<double> thO, bzO;
            runF(tb, true, [](double t) { return t < 0.1 ? 0.0 : t < 0.6 ? 1.0 : 0.05; }, thO, bzO);
            approx(rms(thO, 2000, 2200) / std::max(1e-9, rms(th, 2000, 2200)), 0.05, 0.03,
                   "engine: boost gone 0.4 s before the lift: the whoosh as for the boost at the lift");
        }
        // LMU publishes the atmosphere for every car: a boost that never
        // moves (0 relative, or 1.03 bar absolute) is no boost, so a turbo's
        // whoosh goes by the revs as with none sent. Lifting at 5000 of 7000
        // rpm, where the revs give 0.71 and 1.03 bar would give 1.0. Breaks
        // with the range test gone (a steady 0 silenced the whoosh).
        {
            std::vector<double> thN, bzN, th0, bz0, thA, bzA;
            const auto none = [](double) { return -1.0; };
            const auto zero = [](double) { return 0.0; };
            const auto atm  = [](double) { return 1.03; };
            runF(tb, true, none, thN, bzN, 5000.0); runF(tb, true, zero, th0, bz0, 5000.0); runF(tb, true, atm, thA, bzA, 5000.0);
            CHECK(rms(thN, 2000, 2200) > 4.0, "engine: a turbo with no boost sent whooshes by the revs");
            approx(rms(th0, 2000, 2200), rms(thN, 2000, 2200), 1e-9, "engine: a turbo's boost steady at 0 = none sent (the whoosh by the revs)");
            approx(rms(thA, 2000, 2200), rms(thN, 2000, 2200), 1e-9, "engine: a turbo's boost steady at 1.03 (the atmosphere) = none sent");
        }

        // Boost makes each firing heavier on throttle: at 1500 rpm (where the
        // thumps are still resolved) 1 bar reads 1.6x the no-boost hit.
        // spool: 0 boost for the first 0.05 s (the boost has moved).
        auto thumpRms = [&](double boost, double turbo, bool spool) {
            EngineModel m; uint64_t rng = 3;
            EffectParams p; p.ampPct = 100.0; p.freqHz = 30.0; p.jitter = 0.0;
            EngineParams bt; bt.inertia = 0.0; bt.liftoff = 0.0; bt.cylinders = 8.0; bt.litres = 5.0; bt.maxRpm = 7000.0; bt.turbo = turbo;
            std::vector<double> v;
            for (int i = 0; i < 4000; ++i) { m.drive(1500.0 / 60.0 * 4.0, 1.0, false, (spool && i < 100) ? 0.0 : boost); v.push_back(m.step(DT, p, bt, 1.0, rng).thumps); }
            return rms(v, 1000, 4000); };
        approx(thumpRms(1.0, 1.0, true) / std::max(1e-9, thumpRms(0.0, 1.0, false)), 1.6, 0.1, "engine: 1 bar of boost = 1.6x heavier firings (turbo)");
        approx(thumpRms(1.0, 0.0, true) / std::max(1e-9, thumpRms(0.0, 0.0, false)), 1.0, 1e-9,
               "engine: a naturally aspirated car's reported ~1 bar (manifold pressure) changes nothing");
        approx(thumpRms(1.03, 1.0, false) / std::max(1e-9, thumpRms(-1.0, 1.0, false)), 1.0, 1e-9,
               "engine: a turbo's boost steady at 1.03 (LMU's atmosphere) adds no weight to the firings");
        // A new car starts over: car A's boost moved; car B's steady
        // atmosphere is no boost. Breaks with forgetCar keeping the range.
        {
            EngineModel m; uint64_t rng = 5;
            EffectParams p; p.ampPct = 100.0; p.freqHz = 30.0; p.jitter = 0.0;
            EngineParams bt; bt.turbo = 1.0;
            for (int i = 0; i < 400; ++i) { m.drive(100.0, 1.0, false, i < 100 ? 0.0 : 1.2); m.step(DT, p, bt, 1.0, rng); }
            const bool aMoved = m.boostMoves();
            m.forgetCar();
            for (int i = 0; i < 400; ++i) { m.drive(100.0, 1.0, false, 1.03 + 0.01 * (i & 1)); m.step(DT, p, bt, 1.0, rng); }
            CHECK(aMoved && !m.boostMoves(), "engine: car A's boost moved; car B's steady atmosphere after forgetCar is no boost");
        }

        // TC cut x: 0 (the default) leaves the engine alone while the sim's
        // TC cuts (it felt like a fault in the rig); 1 drops firings in bursts.
        auto tcDrops = [&](double cut) {
            EngineModel m; uint64_t rng = 5;
            EffectParams p; p.ampPct = 100.0; p.freqHz = 30.0; p.jitter = 0.0;
            EngineParams te; te.inertia = 0.0; te.liftoff = 0.0; te.maxRpm = 7000.0; te.tcCut = cut;
            for (int i = 0; i < 4000; ++i) { m.drive(4000.0 / 60.0 * 2.0, 1.0, false, -1.0, false, false, true); m.step(DT, p, te, 1.0, rng); }
            return m.tcDropCount(); };
        CHECK(EngineParams{}.tcCut == 0.0 && tcDrops(0.0) == 0, "engine: TC cut 0 (the default): the sim's TC leaves the engine alone");
        CHECK(tcDrops(1.0) > 20, "engine: TC cut 1: TC drops firings in bursts");

        // Pops: with pops on, the overrun carries sparse pulses; on throttle none extra.
        EngineParams pp; pp.inertia = 0.0; pp.liftoff = 0.0; pp.thump = 0.0; pp.pops = 1.0;
        th.clear(); bz.clear(); run(pp, true, -1.0, th, bz);
        CHECK(rms(th, 400, 1800) < 1e-9, "engine: no pops on throttle");
        CHECK(rms(th, 2400, 5600) > 1.0, "engine: pops crackle on the overrun");
        int bursts = 0; for (size_t i = 2401; i < 5600; ++i) if (std::fabs(th[i]) > 1e-9 && std::fabs(th[i-1]) <= 1e-9) ++bursts;
        CHECK(bursts >= 4 && bursts <= 40, "engine: pops are sparse separate events, not a tone");
    }

    // ================= engine: cranking, catch, stall, pit limiter, overrun =================
    {
        using haptics::EngineModel; using haptics::EngineOut;
        auto rms = [](const std::vector<double>& v, size_t a, size_t b) {
            double s = 0.0; for (size_t i = a; i < b && i < v.size(); ++i) s += v[i] * v[i];
            return std::sqrt(s / std::max<size_t>(1, std::min(b, v.size()) - a)); };
        EffectParams p; p.ampPct = 100.0; p.freqHz = 30.0; p.jitter = 0.0;
        EngineParams e; e.inertia = 0.0; e.liftoff = 0.0; e.cylinders = 4.0; e.litres = 2.0; e.maxRpm = 7000.0;
        const double perRev = 2.0;   // 4-stroke four: firings per rev

        // Start: 1.5 s on the starter at 250 rpm (slow lumps, no combustion),
        // then the catch at 1200 rpm, then idle. Running state and one catch.
        {
            EngineModel m; uint64_t rng = 5; std::vector<double> th, rk;
            for (int i = 0; i < 6000; ++i)
            {
                const double t = i * DT;
                const double rpm = t < 1.5 ? 250.0 : (t < 1.8 ? 1200.0 : 850.0);
                m.drive(rpm / 60.0 * perRev, 0.0, false);
                const EngineOut eo = m.step(DT, p, e, 1.0, rng);
                th.push_back(eo.thumps); rk.push_back(eo.rock);
                if (i == 2000) CHECK(!m.running(), "engine: cranking at 250 rpm is not running yet");
            }
            CHECK(rms(th, 400, 2800) > 1.0, "engine: cranking produces compression lumps");
            int lumps = 0; for (size_t i = 401; i < 2800; ++i) if (std::fabs(th[i]) > 1e-9 && std::fabs(th[i-1]) <= 1e-9) ++lumps;
            // 250 rpm x 2 firings/rev = 8.3 lumps/s over 1.2 s = ~10, each the
            // 33 ms thump apart, so they read as separate events.
            CHECK(lumps >= 7 && lumps <= 13, "engine: cranking lumps come at the compression rate (~8 per second)");
            CHECK(m.running() && m.catchCount() == 1, "engine: the engine catches once as the revs rise through 500");
            CHECK(rms(th, 3000, 3200) > rms(th, 1000, 1200) * 1.5, "engine: the catch is a heavier lurch than a cranking lump");
        }

        // Stall: running at idle, the revs collapse over 1 s to zero. The
        // thumps get heavier as it dies, one last kick lands at the stop,
        // and the model reads stopped; a restart later catches again.
        {
            EngineModel m; uint64_t rng = 9; std::vector<double> th;
            auto at = [&](double rpm, int cycles) { for (int c = 0; c < cycles; ++c) { m.drive(rpm / 60.0 * perRev, 0.0, false); th.push_back(m.step(DT, p, e, 1.0, rng).thumps); } };
            at(250.0, 400); at(1200.0, 400); at(850.0, 1600);                   // crank, catch, idle
            size_t stopAt = 0;
            for (int i = 0; i < 2000; ++i)                                       // dying over 1 s
            {
                at(850.0 * (1.0 - i / 2000.0), 1);
                if (!stopAt && m.stallCount() == 1) stopAt = th.size() - 1;
            }
            // Down to 250 rpm it is dying (heavier than idle); the stop (and
            // the kick) land when the revs fall through 250.
            auto peak = [&](size_t a, size_t b) { double m2 = 0.0; for (size_t i = a; i < b && i < th.size(); ++i) m2 = std::max(m2, std::fabs(th[i])); return m2; };
            CHECK(peak(3400, std::min<size_t>(3700, stopAt)) > peak(1400, 2400) * 1.3, "engine: a dying engine's shudders hit harder than its idle thumps");
            CHECK(m.stallCount() == 1 && !m.running() && stopAt > 3600, "engine: it stops once as the revs fall through 250");
            CHECK(rms(th, stopAt, stopAt + 150) > rms(th, stopAt + 400, stopAt + 600) + 1.0, "engine: the stall kick lands at the stop, then silence");
            at(0.0, 400); at(250.0, 600); at(1000.0, 400);
            CHECK(m.catchCount() == 2 && m.running(), "engine: a restart catches again");
            // An engine already running when the stream begins just runs:
            // no catch lurch out of nowhere.
            EngineModel j; uint64_t rj = 2; std::vector<double> tj;
            for (int i = 0; i < 400; ++i) { j.drive(3000.0 / 60.0 * perRev, 0.3, false); tj.push_back(j.step(DT, p, e, 1.0, rj).thumps); }
            CHECK(j.running() && j.catchCount() == 0, "engine: joining a running engine is not a catch event");
        }

        // Pit limiter: cuts like the rev limiter but never teaches the redline.
        {
            EngineModel a, b; uint64_t rng = 11; std::vector<double> va, vb;
            EngineParams le = e; le.maxRpm = 0.0;   // learning
            for (int i = 0; i < 2000; ++i)
            {
                a.drive(1500.0 / 60.0 * perRev, 0.5, false, -1.0, true,  false);  // pit limiter at 1500
                b.drive(1500.0 / 60.0 * perRev, 0.5, false, -1.0, false, false);  // plain 1500
                va.push_back(a.step(DT, p, le, 1.0, rng).thumps);
                vb.push_back(b.step(DT, p, le, 1.0, rng).thumps);
            }
            int holes = 0; bool inHole = false;
            for (size_t i = 400; i < va.size(); ++i) { const bool z = std::fabs(va[i]) <= 1e-9; if (z && !inHole) ++holes; inHole = z; }
            CHECK(holes >= 8, "engine: the pit limiter cuts firings in bursts");
            approx(a.learnedMaxRpm(), b.learnedMaxRpm(), 1e-9, "engine: the pit limiter teaches nothing about the redline");
            CHECK(a.learnedMaxRpm() >= 7000.0 - 1e-9, "engine: the learned redline stays at its seed under a pit limiter");
        }

        // Overrun: throttle shut at 4000 rpm, in gear and rolling is heavier
        // than the same in neutral (the wheels pump the engine).
        {
            auto overrun = [&](bool inGear) {
                EngineModel m; uint64_t rng = 13; std::vector<double> th;
                for (int i = 0; i < 3000; ++i) { m.drive(4000.0 / 60.0 * perRev, 0.0, false, -1.0, false, inGear); th.push_back(m.step(DT, p, e, 1.0, rng).thumps); }
                return rms(th, 1000, 3000); };
            const double gear = overrun(true), neutral = overrun(false);
            CHECK(gear > neutral * 1.3 && neutral > 0.0, "engine: overrun in gear is distinctly heavier than a neutral coast-down");
        }
    }

    // ================= driveline model =================
    {
        using haptics::FxType; using haptics::DrivelineParams; using haptics::SinkKind;
        EffectParams p; p.ampPct = 100.0; p.jitter = 0.0; p.routes[0] = { 0, 1.0 };
        DrivelineParams d{ 1.0, 10.0, 1.0, 7.0 };
        // Judder alone at 10 Hz: count the cycles; lug alone at 7 Hz.
        auto hzOf = [&](double judder, double lug) {
            Layer L; L.configureFx(FxType::Driveline, p); L.configureDriveline(d);
            std::vector<double> o;
            for (int i = 0; i < 4200; ++i) { L.driveDriveline(judder, lug); L.step(DT); if (i >= 200) o.push_back(L.overlayFor(0)); }
            int xr = 0; for (size_t i = 1; i < o.size(); ++i) if ((o[i] >= 0.0) != (o[i-1] >= 0.0)) ++xr;
            double pk = 0.0; for (double v : o) pk = std::max(pk, std::fabs(v));
            return std::make_pair(xr / 2.0 / (o.size() * DT), pk); };
        auto j = hzOf(1.0, 0.0), l = hzOf(0.0, 1.0);
        approx(j.first, 10.0, 0.3, "driveline: judder plays at clutch hz");
        approx(l.first, 7.0, 0.3,  "driveline: lug plays at lug hz");
        CHECK(j.second > 95.0 && l.second > 95.0, "driveline: each component reaches amp x mix at full severity");
        CHECK(hzOf(0.0, 0.0).second < 1e-9, "driveline: nothing when neither is driven");
        DrivelineParams noLug = d; noLug.lug = 0.0;
        { Layer L; L.configureFx(FxType::Driveline, p); L.configureDriveline(noLug); double pk = 0.0;
          for (int i = 0; i < 1000; ++i) { L.driveDriveline(0.0, 1.0); L.step(DT); pk = std::max(pk, std::fabs(L.overlayFor(0))); }
          CHECK(pk < 1e-9, "driveline: lug x 0 silences the lug"); }
        // Position sink: the 10 Hz judder is derated at 10 Hz.
        { Layer P; P.setSinkKind(0, SinkKind::Position); P.setPositionLimits(0, 80.0, 800.0, 3.0);
          EffectParams r = p; r.routes[0] = { 0, 2.0 };
          P.configureFx(FxType::Driveline, r); P.configureDriveline(d);
          double pk = 0.0; for (int i = 0; i < 2000; ++i) { P.driveDriveline(1.0, 0.0); P.step(DT); pk = std::max(pk, std::fabs(P.overlayFor(0)) / 100.0); }
          const double w = 2.0 * 3.14159265358979 * 10.0;
          approx(pk, std::min(2.0, 800.0 / (w * w)), 0.02, "driveline: position sink derates the judder at its carrier"); }
    }

    // ================= engine layouts: two-stroke, electric =================
    {
        using haptics::EngineModel; using haptics::EngineOut;
        auto rms = [](const std::vector<double>& v, size_t a, size_t b) {
            double s = 0.0; for (size_t i = a; i < b && i < v.size(); ++i) s += v[i] * v[i];
            return std::sqrt(s / std::max<size_t>(1, std::min(b, v.size()) - a)); };
        EffectParams p; p.ampPct = 100.0; p.freqHz = 30.0; p.jitter = 0.3;
        // Two-stroke single (a kart) at 3000 rpm fires once per rev: twice as
        // many thumps as a four-stroke single, and no half-order content in
        // the rock (count rock zero crossings: crank rate only).
        auto thumpsPerSec = [&](double layout, double perRev) {
            EngineModel m; uint64_t rng = 4; EffectParams q = p; q.jitter = 0.0; q.freqHz = 80.0;   // 12.5 ms thumps: 50/s still leaves gaps
            EngineParams e; e.cylinders = 1.0; e.litres = 0.125; e.layout = layout; e.maxRpm = 14000.0; e.inertia = 0.0; e.liftoff = 0.0;
            std::vector<double> th;
            for (int i = 0; i < 4000; ++i) { m.drive(3000.0 / 60.0 * perRev, 0.8, false); th.push_back(m.step(DT, q, e, 1.0, rng).thumps); }
            int bursts = 0; for (size_t i = 2001; i < th.size(); ++i) if (std::fabs(th[i]) > 1e-9 && std::fabs(th[i-1]) <= 1e-9) ++bursts;
            return bursts / 1.0; };
        // (the law supplies fireHz = rpm/60 x perRev: four-stroke single 0.5, two-stroke 1)
        const double four = thumpsPerSec(0.0, 0.5), two = thumpsPerSec(4.0, 1.0);
        approx(four, 25.0, 3.0, "engine: a four-stroke single at 3000 rpm thumps 25 times a second");
        approx(two,  50.0, 4.0, "engine: a two-stroke single at 3000 rpm thumps 50 times a second");
        {
            auto rockHalfOrder = [&](double layout, double perRev) {
                EngineModel m; uint64_t rng = 6;
                EngineParams e; e.cylinders = 1.0; e.litres = 0.125; e.layout = layout; e.maxRpm = 14000.0; e.thump = 0.0; e.buzz = 0.0; e.inertia = 0.0;
                EffectParams q = p; q.jitter = 1.0;   // full lope: the half-order term is at its largest
                std::vector<double> rk;
                for (int i = 0; i < 4000; ++i) { m.drive(700.0 / 60.0 * perRev, 0.5, false); rk.push_back(m.step(DT, q, e, 1.0, rng).rock); }
                // Crank rate 11.7 Hz: a pure crank-rate rock crosses zero ~23/s;
                // half-order content shifts crossings off the even spacing.
                // Measure the spread of crossing intervals instead.
                std::vector<double> gaps; double last = -1;
                for (size_t i = 2001; i < rk.size(); ++i) if ((rk[i] >= 0.0) != (rk[i-1] >= 0.0)) { if (last >= 0) gaps.push_back((i - last) * DT); last = i; }
                double mean = 0; for (double g : gaps) mean += g; mean /= std::max<size_t>(1, gaps.size());
                double var = 0; for (double g : gaps) var += (g - mean) * (g - mean); var /= std::max<size_t>(1, gaps.size());
                return std::sqrt(var) / mean; };
            const double fourSpread = rockHalfOrder(0.0, 0.5), twoSpread = rockHalfOrder(4.0, 1.0);
            CHECK(fourSpread > 0.08, "engine: a four-stroke at full lope has half-order unevenness in its rock");
            CHECK(twoSpread < fourSpread * 0.5, "engine: a two-stroke has no half-order lope (every rev alike)");
        }
        // Electric: no thumps, no rock, no inertia; a whine from the first
        // turn that rises with load, no cuts under a limiter flag, no
        // lift-off burst, and no cranking machinery.
        {
            EngineModel m; uint64_t rng = 8;
            EngineParams e; e.layout = 5.0; e.maxRpm = 20000.0; e.inertia = 1.0; e.liftoff = 1.0; e.turbo = 1.0; e.pops = 1.0;
            std::vector<double> th, rk, bz;
            auto run = [&](double rpm, double load, bool lim, int n) { for (int i = 0; i < n; ++i) { m.drive(rpm / 60.0, load, lim); const EngineOut eo = m.step(DT, p, e, 1.0, rng); th.push_back(eo.thumps); rk.push_back(eo.rock); bz.push_back(eo.buzz); } };
            run(250.0, 0.5, false, 1000);        // what would be cranking on a piston engine
            run(2000.0, 0.2, false, 2000);       // light load
            run(2000.0, 1.0, false, 2000);       // full load
            run(20000.0, 1.0, true, 2000);       // "limiter" flag at max rpm
            run(20000.0, 0.0, false, 2000);      // lift from max
            CHECK(rms(th, 0, th.size()) < 1e-9 && rms(rk, 0, rk.size()) < 1e-9, "engine: electric has no thumps and no rock, ever");
            CHECK(rms(bz, 200, 1000) > 0.5, "engine: electric whines from the first turn (250 rpm)");
            CHECK(rms(bz, 3500, 5000) > rms(bz, 1500, 3000) * 2.0, "engine: the whine rises with load");
            // A cut = a run of silence longer than a carrier cycle (a sine's own
            // zero crossings are single samples).
            int holes = 0, run0 = 0;
            for (size_t i = 5200; i < 7000; ++i) { if (std::fabs(bz[i]) <= 1e-6) { if (++run0 == 10) ++holes; } else run0 = 0; }
            CHECK(holes == 0, "engine: electric has a soft limiter, no cut bursts");
            CHECK(rms(th, 7000, 7400) < 1e-9, "engine: no blow-off or pops on an electric lift");
            CHECK(rms(bz, 7400, 9000) > 0.2 && rms(bz, 7400, 9000) < rms(bz, 5200, 7000), "engine: regen whine on the lift, quieter than under load");
            CHECK(m.catchCount() == 0 && m.stallCount() == 0, "engine: electric never catches or stalls");
        }
    }

    // ================= shaker routes: scale, harmonic, tone, delay =================
    {
        using haptics::FxType; using haptics::Route; using haptics::MAX_SHAKER_OUT;
        auto hzOf = [](const std::vector<double>& v, double dt) {
            int xr = 0; for (size_t i = 1; i < v.size(); ++i) if ((v[i] >= 0.0) != (v[i-1] >= 0.0)) ++xr;
            return xr / 2.0 / (v.size() * dt); };
        auto pk = [](const std::vector<double>& v) { double m = 0; for (double x : v) m = std::max(m, std::fabs(x)); return m; };
        // A 9 Hz continuous effect at amp 100: the belt route gets 100% and
        // shaker 0 (gain 1) gets a full-scale 1.0 sample at 9 Hz; shaker 1
        // at harm 2 plays 18 Hz, phase-locked (zero crossings of the
        // fundamental are zero crossings of the harmonic).
        EffectParams p; p.ampPct = 100.0; p.freqHz = 9.0; p.jitter = 0.0;
        p.routes[0] = { 0, 1.0 };
        Route s0; s0.shaker = 0; s0.gain = 1.0; s0.harm = 1; p.routes[1] = s0;
        Route s1; s1.shaker = 1; s1.gain = 0.5; s1.harm = 2; p.routes[2] = s1;
        Layer L; L.configureFx(FxType::Limiter, p);
        std::vector<double> belt, sh0, sh1;
        for (int i = 0; i < 4000; ++i)
        {
            L.driveFx(FxType::Limiter, 1.0, 0.0); L.step(DT);
            if (i >= 400) { belt.push_back(L.overlayFor(0)); sh0.push_back(L.shakerSample(0)); sh1.push_back(L.shakerSample(1)); }
        }
        approx(pk(belt), 100.0, 1.0, "shaker: the belt route is unchanged (amp x gain, % of rated)");
        approx(pk(sh0), 1.0, 0.01, "shaker: 100% amp x gain 1 is a full-scale 1.0 sample");
        approx(hzOf(sh0, DT), 9.0, 0.3, "shaker: harm 1 plays the effect's carrier");
        approx(hzOf(sh1, DT), 18.0, 0.4, "shaker: harm 2 plays twice the carrier");
        approx(pk(sh1), 0.5, 0.01, "shaker: the route gain scales the sample");
        int locked = 0, cross = 0;
        for (size_t i = 1; i < sh0.size(); ++i)
            if ((sh0[i] >= 0.0) != (sh0[i-1] >= 0.0)) { ++cross; if (std::fabs(sh1[i]) < 0.08) ++locked; }
        CHECK(cross > 30 && locked >= cross - 2, "shaker: the harmonic is phase-locked to the fundamental");
        CHECK(L.shakerSample(2) == 0.0 && L.shakerSample(MAX_SHAKER_OUT) == 0.0, "shaker: unrouted channels are silent, out-of-range reads 0");
        CHECK(Layer::hasRoute(p), "shaker: a shaker-only route counts as routed");
        EffectParams onlyShaker = p; onlyShaker.routes[0] = {};
        CHECK(Layer::hasRoute(onlyShaker), "shaker: an effect routed to shakers alone is routed");

        // Slip: the rear slide on a shaker at harm 3 plays three times the
        // staged carrier (11 x 0.65 = 7.15 Hz -> 21.5 Hz).
        {
            EffectParams q; q.ampPct = 100.0; q.jitter = 0.0;
            Route r; r.shaker = 0; r.gain = 1.0; r.harm = 3; r.part = haptics::Part::Rear; q.routes[0] = r;
            Layer S; S.configureFx(FxType::Skid, q); S.configureSlip(FxType::Skid, { 1.0, 25.0, 1.0, 11.0, 7.0 });
            std::vector<double> o;
            for (int i = 0; i < 4200; ++i) { S.driveSlip(FxType::Skid, WheelRR, 0.0, 1.0); S.step(DT); if (i >= 200) o.push_back(S.shakerSample(0)); }
            approx(hzOf(o, DT), 11.0 * 0.65 * 3.0, 1.0, "shaker: a slip component plays at its staged carrier x harm");
            approx(pk(o), 1.0, 0.02, "shaker: full severity x mix 1 = full scale");
        }
        // Engine: rock on a shaker at harm 2 doubles the crank-rate rock.
        {
            EP e; e.ampPct = 100.0; e.jitter = 0.0; e.eng.cylinders = 8.0; e.eng.litres = 5.0; e.eng.thump = 0.0; e.eng.buzz = 0.0; e.eng.rock = 1.0;
            Route r1; r1.shaker = 0; r1.gain = 1.0; r1.harm = 1; e.routes[0] = r1;
            Route r2; r2.shaker = 1; r2.gain = 1.0; r2.harm = 2; e.routes[1] = r2;
            Layer G; G.configureFx(FxType::RpmVibe, e); G.configureEngine(e.eng);
            std::vector<double> a, b;
            for (int i = 0; i < 4000; ++i) { G.driveEngine(1.0, 800.0 / 60.0 * 4.0, 0.5, false); G.step(DT); if (i >= 1000) { a.push_back(G.shakerSample(0)); b.push_back(G.shakerSample(1)); } }
            approx(hzOf(a, DT), 13.33, 1.0, "shaker: engine rock at harm 1 is the crank rate");
            approx(hzOf(b, DT), 26.67, 1.5, "shaker: engine rock at harm 2 is twice the crank rate");
        }
        // ABS on a shaker at harm 3: its 12 Hz cycle at 36 Hz, locked to it
        // (it played 12 Hz whatever the selector said).
        {
            EffectParams a; a.ampPct = 100.0; a.freqHz = 12.0; a.jitter = 0.0;
            Route r1; r1.shaker = 0; r1.gain = 1.0; r1.harm = 1; a.routes[0] = r1;
            Route r3; r3.shaker = 1; r3.gain = 1.0; r3.harm = 3; a.routes[1] = r3;
            haptics::PulseParams q; q.sharp = 0.0; q.spread = 0.0; q.slow = 0.0; q.buzz = 0.0;
            Layer B; B.configureFx(FxType::AbsPulse, a); B.configurePulse(FxType::AbsPulse, q);
            std::vector<double> x1, x3;
            for (int i = 0; i < 4000; ++i)
            {
                B.driveAbsSpeed(-1.0); B.driveFx(FxType::AbsPulse, 1.0, 0.0); B.step(DT);
                if (i >= 400) { x1.push_back(B.shakerSample(0)); x3.push_back(B.shakerSample(1)); }
            }
            approx(hzOf(x1, DT), 12.0, 0.6, "shaker: ABS at harm 1 plays its cycle rate");
            approx(hzOf(x3, DT), 36.0, 1.5, "shaker: ABS at harm 3 plays three times it");
        }
        // The Lateral slip pulse (the slow stick-slip shove) on a shaker at
        // harm 2: twice its rate (it played as is).
        {
            EffectParams q; q.ampPct = 100.0; q.jitter = 0.0;
            Route r1; r1.shaker = 0; r1.gain = 1.0; r1.harm = 1; r1.part = haptics::Part::Front; q.routes[0] = r1;
            Route r2 = r1; r2.shaker = 1; r2.harm = 2; q.routes[1] = r2;
            haptics::SlipParams sp = haptics::effectInfo(haptics::Effect::Skid).slipDefaults;
            sp.aMix = 0.0; sp.bMix = 0.0; sp.screech = 0.0; sp.pulse = 1.0; sp.pulseHz = 6.0;
            Layer S; S.configureFx(FxType::Skid, q); S.configureSlip(FxType::Skid, sp);
            std::vector<double> a, b;
            for (int i = 0; i < 8000; ++i)
            {
                S.driveSlip(FxType::Skid, WheelFL, 0.0, 0.0); S.driveSlipExtra(FxType::Skid, WheelFL, 0.0, 1.0); S.step(DT);
                if (i >= 400) { a.push_back(S.shakerSample(0)); b.push_back(S.shakerSample(1)); }
            }
            const double h1 = hzOf(a, DT), h2 = hzOf(b, DT);
            std::printf("  shaker slip pulse: harm 1 %.2f Hz, harm 2 %.2f Hz\n", h1, h2);
            CHECK(h1 > 3.0 && std::fabs(h2 / h1 - 2.0) < 0.15, "shaker: the slip pulse plays at its harmonic too (x2 = twice its rate)");
        }
        // A corner per shaker: a kerb under FL alone plays on FL's shaker,
        // not FR's; a shaker on ALL carries it too.
        {
            EffectParams k; k.ampPct = 100.0; k.jitter = 0.0;
            Route a; a.shaker = 0; a.gain = 1.0; a.part = haptics::Part::FL; k.routes[0] = a;
            Route b = a; b.shaker = 1; b.part = haptics::Part::FR; k.routes[1] = b;
            Route c = a; c.shaker = 2; c.part = haptics::Part::All; k.routes[2] = c;
            Layer K; K.configureFx(FxType::Kerb, k); K.configureKerb(haptics::KerbParams{});
            std::vector<double> fl, fr, all;
            for (int i = 0; i < 4000; ++i)
            {
                K.driveKerbSpeed(25.0); for (int w = 0; w < 4; ++w) K.driveKerb(w, w == WheelFL ? 1.0 : 0.0); K.step(DT);
                if (i >= 400) { fl.push_back(K.shakerSample(0)); fr.push_back(K.shakerSample(1)); all.push_back(K.shakerSample(2)); }
            }
            CHECK(pk(fl) > 0.05 && pk(fr) < 1e-9 && pk(all) > 0.05, "shaker: a corner per shaker (FL's kerb on FL's shaker only; ALL carries it too)");
        }
        // Tone test: 40 Hz at 0.5 on one channel for the asked time, then gone.
        {
            Layer T; std::vector<double> o;
            T.startShakerTone(3, 0.5);
            for (int i = 0; i < 2000; ++i) { T.step(DT); if (i < 1000) o.push_back(T.shakerSample(3)); }
            approx(hzOf(o, DT), 40.0, 1.0, "shaker: the tone test plays 40 Hz on the channel");
            approx(pk(o), 0.5, 0.01, "shaker: ...at half scale");
            CHECK(!T.shakerToneActive() && T.shakerSample(3) == 0.0 && T.shakerSample(0) == 0.0, "shaker: the tone stops after its time and touched no other channel");
        }
        // Alignment delay: 10 cycles of delay shift the axis overlay by 10
        // cycles and leave the shaker sample where it was.
        {
            EffectParams d; d.ampPct = 100.0; d.freqHz = 20.0; d.jitter = 0.0;
            d.routes[0] = { 0, 1.0 }; Route sr; sr.shaker = 0; sr.gain = 1.0; d.routes[1] = sr;
            Layer A; A.configureFx(FxType::Limiter, d); A.setAxisDelayCycles(10);
            std::vector<double> ax, sh;
            for (int i = 0; i < 2000; ++i) { A.driveFx(FxType::Limiter, 1.0, 0.0); A.step(DT); ax.push_back(A.overlayFor(0) / 100.0); sh.push_back(A.shakerSample(0)); }
            double best = 1e9; int bestLag = -1;
            for (int lag = 0; lag < 40; ++lag) { double err = 0; for (size_t i = 500; i < 1900; ++i) err += std::fabs(ax[i] - sh[i - lag]); if (err < best) { best = err; bestLag = lag; } }
            CHECK(bestLag == 10, "shaker: the axis alignment delay holds the axis overlay back by the set cycles");
            A.setAxisDelayCycles(0);
            A.driveFx(FxType::Limiter, 1.0, 0.0); A.step(DT);
            approx(A.overlayFor(0) / 100.0, A.shakerSample(0), 1e-9, "shaker: delay 0 = the axis and the shaker see the same sample");
        }
    }

    // ================= engine buzz band vs loop rate =================
    {
        // The automatic buzz order aims the redline at 120 Hz on a 2 kHz
        // loop but at loopHz/8 on slower loops (62.5 Hz at 500 Hz), so a
        // PC build never synthesises a carrier with 4 samples per cycle.
        auto buzzAtRedline = [](double dt) {
            haptics::EngineModel m; uint64_t rng = 1;
            EffectParams p; p.ampPct = 50.0; p.freqHz = 30.0; p.jitter = 0.0;
            EngineParams e; e.cylinders = 8.0; e.litres = 5.0; e.maxRpm = 7000.0;
            double hz = 0.0;
            for (int i = 0; i < 400; ++i)
            {
                m.drive(7000.0 / 60.0 * 4.0, 1.0, false);     // 7000 rpm, V8: 466.7 firings/s
                hz = m.step(dt, p, e, 1.0, rng).buzzHz;
            }
            return hz;
        };
        approx(buzzAtRedline(0.0005), 120.0, 1.0, "engine: auto buzz band tops at 120 Hz on a 2 kHz loop");
        approx(buzzAtRedline(0.002),  62.5,  1.0, "engine: auto buzz band tops at loopHz/8 on a 500 Hz loop");
    }

    // ================= engine foldback: firings past the loop's limit =================
    {
        // A V8, thumps only, steady revs on a 500 Hz loop (a PC). Measured:
        // the strongest frequency 4..250 Hz in the thumps, and the share of
        // their energy below 60 Hz (a throb the firing rate does not have).
        struct Spec { double rms, peakHz, lowShare; };
        auto thumpsAt = [](double rpm, double fold, double loopHz) {
            haptics::EngineModel m; uint64_t rng = 7;
            EffectParams p; p.ampPct = 100.0; p.freqHz = 30.0; p.jitter = 0.0;
            EngineParams e; e.cylinders = 8.0; e.litres = 4.0; e.layout = 1.0; e.maxRpm = 8000.0;
            e.rock = 0.0; e.buzz = 0.0; e.inertia = 0.0; e.foldback = fold;
            const double dt = 1.0 / loopHz;
            const int warm = static_cast<int>(0.3 * loopHz), n = static_cast<int>(2.0 * loopHz);
            std::vector<double> x;
            for (int i = 0; i < warm + n; ++i)
            {
                m.drive(rpm / 60.0 * 4.0, 1.0, false);
                const double v = m.step(dt, p, e, 1.0, rng).thumps;
                if (i >= warm) x.push_back(v);
            }
            Spec s{ 0.0, 0.0, 0.0 };
            double tot = 0.0; for (double v : x) tot += v * v;
            s.rms = std::sqrt(tot / x.size());
            if (tot < 1e-12) return s;
            double best = 0.0, low = 0.0, all = 0.0;
            for (double f = 4.0; f <= 250.0; f += 0.5)
            {
                double re = 0.0, im = 0.0;
                for (size_t k = 0; k < x.size(); ++k) { const double ph = 2.0 * 3.14159265358979 * f * k * dt; re += x[k] * std::cos(ph); im += x[k] * std::sin(ph); }
                const double pw = re * re + im * im;
                all += pw; if (f < 60.0) low += pw;
                if (pw > best) { best = pw; s.peakHz = f; }
            }
            s.lowShare = low / all;
            return s;
        };
        // Wrap (the default, as before): past 250 firings a second the
        // thumps fold back, their strongest line at 500 - the firing rate,
        // falling as the revs climb; at 2000 rpm, on the cycle, a throb.
        CHECK(std::fabs(thumpsAt(4750.0, 0.0, 500.0).peakHz - 183.5) <= 1.0, "foldback wrap: 317 firings/s read as 183 Hz on a 500 Hz loop (the fold)");
        CHECK(thumpsAt(2000.0, 0.0, 500.0).lowShare > 0.4, "foldback wrap: a V8 at 2000 rpm throbs below 60 Hz on a 500 Hz loop");
        // Stop and keep rising: each thump starts at its true instant, so
        // the throb is gone; under the limit they play like a 2 kHz loop.
        for (double fold : { 1.0, 2.0 })
        {
            const Spec a = thumpsAt(2000.0, fold, 500.0), ref = thumpsAt(2000.0, 0.0, 2000.0);
            CHECK(a.lowShare < 0.05 && std::fabs(a.peakHz - ref.peakHz) <= 1.0, "foldback stop / keep rising: no throb at 2000 rpm, the firing rate as on a 2 kHz loop");
            CHECK(std::fabs(a.rms - ref.rms) <= 0.25 * ref.rms, "foldback stop / keep rising: as strong as on a 2 kHz loop under the limit");
        }
        // Stop: nothing past 0.45 x the loop rate (225 firings/s here).
        bool silent = true;
        for (double rpm = 3500.0; rpm <= 8000.0; rpm += 500.0) silent = silent && thumpsAt(rpm, 1.0, 500.0).rms < 1e-9;
        CHECK(silent, "foldback stop: no thumps from 3500 rpm on a 500 Hz loop (nothing left to fold)");
        // Keep rising: the strongest line climbs with the revs, the half
        // order (every other firing) from about 3500 rpm and the quarter
        // from about 6750, and never falls back within either.
        bool halfOk = true, quarterOk = true;
        double last = 0.0;
        for (double rpm = 3500.0; rpm <= 6500.0; rpm += 250.0)
        {
            const double hz = thumpsAt(rpm, 2.0, 500.0).peakHz;
            halfOk = halfOk && std::fabs(hz - rpm / 30.0) <= 1.0 && hz > last; last = hz;
        }
        last = 0.0;
        for (double rpm = 6750.0; rpm <= 8000.0; rpm += 250.0)
        {
            const double hz = thumpsAt(rpm, 2.0, 500.0).peakHz;
            quarterOk = quarterOk && std::fabs(hz - rpm / 60.0) <= 1.0 && hz > last; last = hz;
        }
        CHECK(halfOk, "foldback keep rising: 3500 to 6500 rpm the half order, rising with the revs");
        CHECK(quarterOk, "foldback keep rising: 6750 to 8000 rpm (more than a firing a cycle) the quarter order, rising");
        // A firing with no share takes no pool slot: on stop, past the
        // limit, a lift-off pop (one 33 ms thump) rings out whole instead
        // of being pushed out of the pool by silent firings 3 ms apart.
        {
            haptics::EngineModel m; uint64_t rng = 3;
            EffectParams p; p.ampPct = 100.0; p.freqHz = 30.0; p.jitter = 0.0;
            EngineParams e; e.cylinders = 8.0; e.litres = 4.0; e.layout = 1.0; e.maxRpm = 8000.0;
            e.rock = 0.0; e.buzz = 0.0; e.inertia = 0.0; e.liftoff = 1.0; e.foldback = 1.0;
            int ringing = 0;
            for (int i = 0; i < 400; ++i)
            {
                m.drive(5000.0 / 60.0 * 4.0, i < 200 ? 1.0 : 0.0, false);   // 333 firings/s, then a lift
                const double v = m.step(0.002, p, e, 1.0, rng).thumps;
                if (i >= 200 && std::fabs(v) > 1e-9) ++ringing;
            }
            CHECK(m.liftOffCount() == 1 && ringing >= 14, "foldback stop: a pop past the limit rings its whole length (silent firings take no pool slot)");
        }
        CHECK(EngineParams{}.foldback == 0.0, "foldback: wrap (as before) is the default");
    }

    // ================= per-corner road replay =================
    {
        using haptics::FxType; using haptics::Part; using haptics::RoadParams; using haptics::SinkKind;
        // A 10 Hz, 500 mm/s peak suspension velocity on FL is a travel of
        // V/sqrt(w^2 + wc^2) = 500/(2 pi sqrt(10^2 + 2^2)) = 7.80 mm peak
        // through the 2 Hz leaky integrator; with full mm 16 that is 0.49 of
        // full, inside the knee (linear), and the 20 Hz smoothing passes
        // 1/sqrt(1 + (10/20)^2) = 0.894 of it.
        EffectParams p; p.ampPct = 100.0; p.jitter = 0.0;
        p.routes[0] = { 0, 1.0, Part::FL };
        p.routes[1] = { 1, 1.0, Part::RR };
        p.routes[2] = { 2, 1.0, Part::All };
        RoadParams rp{ 16.0, 2.0 }; rp.model = 0;   // the suspension replay
        const double kTravel = 500.0 / (2.0 * 3.14159265358979 * std::sqrt(104.0));
        const double kSmooth10 = 1.0 / std::sqrt(1.0 + 0.25);
        Layer L; L.configureFx(FxType::Road, p); L.configureRoad(rp);
        double pk[3] = {}; double t = 0.0;
        for (int i = 0; i < 4000; ++i, t += DT)
        {
            for (int w = 0; w < 4; ++w) L.driveRoad(w, w == WheelFL ? 500.0 * std::sin(2.0 * 3.14159265358979 * 10.0 * t) : 0.0);
            L.step(DT);
            if (i >= 2000) for (int a = 0; a < 3; ++a) pk[a] = std::max(pk[a], std::fabs(L.overlayFor(a)));
        }
        approx(pk[0], 100.0 * kTravel / 16.0 * kSmooth10, 3.0, "road: FL corner replays FL travel (full mm scaled, smoothed)");
        CHECK(pk[1] < 1e-9, "road: the RR corner route carries nothing when only FL moves");
        approx(pk[2], pk[0] / 4.0, 1e-9, "road: the all route carries the mean of the four corners (one moving: a quarter of it)");
        CHECK(L.roadReplaying(), "road: replay is active while corners are driven");

        // The high-pass removes slow body motion: a steady 50 mm/s (the
        // cue's heave) settles to a bounded travel of V/(2 pi hp) = 4 mm,
        // not a runaway integral; at 10 Hz the same velocity gives far less.
        Layer H; H.configureFx(FxType::Road, p); H.configureRoad(rp);
        double steady = 0.0;
        for (int i = 0; i < 8000; ++i)
        {
            for (int w = 0; w < 4; ++w) H.driveRoad(w, 50.0);
            H.step(DT);
            steady = H.roadWheelTravelMm(WheelFL);
        }
        approx(steady, 50.0 / (2.0 * 3.14159265358979 * 2.0), 0.2, "road: a constant velocity settles at V/(2 pi cut hz), never runs away");

        // Not driven = the replay releases and the texture path is back:
        // after the gate fades, driveFx on the Road slot plays the oscillator.
        Layer R; R.configureFx(FxType::Road, p); R.configureRoad(rp);
        for (int i = 0; i < 400; ++i) { for (int w = 0; w < 4; ++w) R.driveRoad(w, 300.0 * std::sin(i * 0.3)); R.step(DT); }
        for (int i = 0; i < 1000; ++i) R.step(DT);
        CHECK(!R.roadReplaying(), "road: replay releases when corners stop arriving");
        EffectParams q = p; q.freqHz = 28.0; q.routes[0] = { 0, 1.0 };
        R.configureFx(FxType::Road, q);
        double tex = 0.0;
        for (int i = 0; i < 1000; ++i) { R.driveFx(FxType::Road, 1.0, 0.0); R.step(DT); tex = std::max(tex, std::fabs(R.overlayFor(0))); }
        CHECK(tex > 90.0, "road: the roadNoise texture plays when no corners are sent");

        // Position sink: the FL replay asked at 2 mm is derated at the
        // representative 8 Hz: allowed = 800/(2 pi 8)^2 = 0.317 mm.
        Layer P; P.setSinkKind(0, SinkKind::Position); P.setPositionLimits(0, 80.0, 800.0, 3.0);
        EffectParams r; r.ampPct = 100.0; r.jitter = 0.0; r.routes[0] = { 0, 2.0, Part::FL };
        P.configureFx(FxType::Road, r); P.configureRoad(rp);
        double pmm = 0.0; t = 0.0;
        for (int i = 0; i < 4000; ++i, t += DT)
        {
            for (int w = 0; w < 4; ++w) P.driveRoad(w, 500.0 * std::sin(2.0 * 3.14159265358979 * 10.0 * t));
            P.step(DT);
            if (i >= 2000) pmm = std::max(pmm, std::fabs(P.overlayFor(0)) / 100.0);
        }
        const double w8 = 2.0 * 3.14159265358979 * 8.0;
        approx(pmm, (kTravel / 16.0 * kSmooth10) * std::min(2.0, 800.0 / (w8 * w8)), 0.02, "road: position sink derates the replay at the bump rate");

        // The knee: linear to 0.6 of full, then bending towards 1 with the
        // same slope at the knee; never a clip, never past 1.
        using haptics::RoadModel;
        approx(RoadModel::softKnee(0.5),  0.5,   1e-12, "road knee: linear below 0.6 of full");
        approx(RoadModel::softKnee(1.0),  0.6 + 0.4 * std::tanh(1.0), 1e-9, "road knee: a full-mm bump plays at 0.905, not clipped flat");
        approx(RoadModel::softKnee(-1.0), -(0.6 + 0.4 * std::tanh(1.0)), 1e-9, "road knee: symmetric");
        CHECK(RoadModel::softKnee(4.0) < 1.0 && RoadModel::softKnee(4.0) > 0.999, "road knee: a 4x bump approaches 1, never past it");
        CHECK(std::fabs(RoadModel::softKnee(0.6001) - RoadModel::softKnee(0.5999)) < 3e-4, "road knee: continuous at the knee");

        // amp 0 plays nothing and clears.
        EffectParams z = p; z.ampPct = 0.0;
        Layer Z; Z.configureFx(FxType::Road, z); Z.configureRoad(rp);
        double zk = 0.0;
        for (int i = 0; i < 200; ++i) { for (int w = 0; w < 4; ++w) Z.driveRoad(w, 400.0); Z.step(DT); zk = std::max(zk, std::fabs(Z.overlayFor(0))); }
        CHECK(zk < 1e-9 && Z.fxLevel(static_cast<int>(FxType::Road)) == 0.0, "road: amp 0 plays nothing");
    }

    // ================= road: the sim's own movement apart (susp %, susp cut hz) =================
    {
        using haptics::RoadModel; using haptics::RoadParams;
        const double PI = 3.14159265358979, dt = 0.0005;
        // FL's suspension travel a 10 mm sine at f (the others still), at
        // 25 m/s; FL's played mm, rms once settled.
        auto played = [&](const RoadParams& q, double f, double amp) {
            RoadModel m; m.driveGeometry(2.5, 1.6); double s = 0.0; int n = 0; const int N = static_cast<int>(8.0 / dt);
            for (int i = 0; i < N; ++i)
            {
                for (int w = 0; w < 4; ++w) m.driveTravel(w, w == WheelFL ? amp * std::sin(2.0 * PI * f * i * dt) : 0.0);
                m.driveSpeed(25.0);
                m.step(dt, q);
                if (i > N / 2) { s += m.wheelTravelMm(WheelFL) * m.wheelTravelMm(WheelFL); ++n; }
            }
            return std::sqrt(s / n); };
        RoadParams base; base.model = 0; base.rough = 0.0; base.hpHz = 2.0;   // the sim's travel alone, cut 2 Hz
        RoadParams steep = base; steep.suspHz = 6.0;
        const double b1 = played(base, 1.0, 10.0), s1 = played(steep, 1.0, 10.0);
        const double b12 = played(base, 12.0, 10.0), s12 = played(steep, 12.0, 10.0);
        std::printf("  road susp cut 6 Hz: 1 Hz body %.2f -> %.2f mm rms, 12 Hz bumps %.2f -> %.2f\n", b1, s1, b12, s12);
        CHECK(s1 < 0.1 * b1, "road susp cut 6 Hz: a 1 Hz body movement drops to under a tenth");
        CHECK(s12 > 0.85 * b12, "road susp cut 6 Hz: 12 Hz bumps pass (over 85%)");
        RoadParams half = base; half.suspPct = 50.0;
        approx(played(half, 12.0, 10.0) / b12, 0.5, 0.02, "road susp %: 50 plays half the sim's movement");
        RoadParams none = base; none.suspPct = 0.0;
        CHECK(played(none, 12.0, 10.0) < 1e-9, "road susp %: 0 plays none of it");
        // The roughness is not the sim's movement: susp % 0 leaves it whole.
        RoadParams tex = base; tex.rough = 2.0;
        RoadParams texOnly = tex; texOnly.suspPct = 0.0;
        const double withSim = played(texOnly, 12.0, 10.0), alone = played(tex, 12.0, 0.0);
        approx(withSim, alone, 1e-9, "road susp %: 0 leaves the roughness exactly as it was");
        CHECK(alone > 0.01, "road susp %: ...and the roughness plays");
        // The steep cut takes the roughness's slow part too (its quarter car
        // bounces at body hz, below the cut: the motion's job, as the sim's
        // own slow movement is); what is above the cut stays.
        // The same road both times (the generator starts from one seed), so
        // what FL plays at one frequency, with the cut against without, is
        // the cut's own gain there: 0.11 at 2 Hz, 0.24 at 3, 0.996 at 20.
        {
            auto tones = [&](const RoadParams& q, double out[3]) {
                RoadModel m; m.driveGeometry(2.5, 1.6);
                const double f[3] = { 2.0, 3.0, 20.0 }; double re[3] = {}, im[3] = {};
                const int N = static_cast<int>(40.0 / dt);
                for (int i = 0; i < N; ++i)
                {
                    for (int w = 0; w < 4; ++w) m.driveTravel(w, 0.0);
                    m.driveSpeed(40.0);
                    m.step(dt, q);
                    const double x = m.wheelTravelMm(WheelFL) * 0.5 * (1.0 - std::cos(2.0 * PI * i / (N - 1)));   // Hann
                    for (int k = 0; k < 3; ++k) { re[k] += x * std::cos(2.0 * PI * f[k] * i * dt); im[k] += x * std::sin(2.0 * PI * f[k] * i * dt); }
                }
                for (int k = 0; k < 3; ++k) out[k] = std::hypot(re[k], im[k]); };
            RoadParams rough = base; rough.rough = 2.0; rough.suspPct = 0.0; rough.bodyHz = 3.0; rough.hpHz = 3.0;
            RoadParams roughSteep = rough; roughSteep.suspHz = 6.0;
            double a[3], b[3];
            tones(rough, a); tones(roughSteep, b);
            std::printf("  road susp cut 6 Hz on the roughness: 2 Hz x %.3f, 3 Hz x %.3f, 20 Hz x %.3f\n", b[0] / a[0], b[1] / a[1], b[2] / a[2]);
            CHECK(a[0] > 1.0 && a[1] > 1.0 && a[2] > 1.0, "road susp cut: the roughness plays at 2, 3 and 20 Hz");
            CHECK(b[0] < 0.2 * a[0] && b[1] < 0.35 * a[1], "road susp cut: the roughness's slow bounce (below the cut) drops away too");
            CHECK(b[2] > 0.95 * a[2], "road susp cut: ...and its texture above the cut stays");
        }
        // The tyre model: the steep cut acts on its road input the same way.
        RoadParams tyre; tyre.model = 1; tyre.rough = 0.0; tyre.bodyMm = 50.0;
        RoadParams tyreSteep = tyre; tyreSteep.suspHz = 6.0;
        const double t2 = played(tyre, 2.0, 10.0), t2s = played(tyreSteep, 2.0, 10.0);
        CHECK(t2s < 0.25 * t2, "road susp cut, tyre model: a 2 Hz road movement drops away");
    }

    // ================= road: full mm learned per car (learn full mm) =================
    {
        using haptics::RoadModel; using haptics::RoadParams;
        const double PI = 3.14159265358979, dt = 0.0005;
        // Every corner's travel a 12 Hz sine of amp mm at kmh: what is learned,
        // and the strongest corner's position peak over the last second.
        struct Run { double learned = 0.0, sec = 0.0, peak = 0.0; };
        // speed < 0: the road speed is not sent (a reset's hold); ground 0:
        // every tyre in the air.
        auto drive = [&](RoadModel& m, const RoadParams& q, double amp, double kmh, double secs, double ground = 1.0)
        {
            Run r; const int N = static_cast<int>(secs / dt);
            for (int i = 0; i < N; ++i)
            {
                for (int w = 0; w < 4; ++w) { m.driveTravel(w, amp * std::sin(2.0 * PI * 12.0 * i * dt)); m.driveGround(w, ground); }
                if (kmh >= 0.0) m.driveSpeed(kmh / 3.6);
                m.step(dt, q);
                if (i > N - static_cast<int>(1.0 / dt)) r.peak = std::max(r.peak, std::fabs(m.outputFor(haptics::Part::All).pos));
            }
            r.learned = m.learnedFullMm(); r.sec = m.learnedFullSec();
            return r;
        };
        RoadParams q; q.model = 0; q.rough = 0.0; q.hpHz = 2.0; q.fullMm = 25.0;
        { RoadModel m; const Run a = drive(m, q, 2.0, 100.0, 10.0);
          CHECK(a.learned == 0.0 && a.sec > 9.0, "road learn full: nothing before 20 s of driving"); }
        { RoadModel m; const Run a = drive(m, q, 2.0, 25.0, 30.0);
          CHECK(a.learned == 0.0 && a.sec == 0.0, "road learn full: nothing learned below 30 km/h"); }
        // Learns whether or not it is ticked: off, the full mm as set plays.
        RoadModel m1, m2;
        const Run a1 = drive(m1, q, 2.0, 100.0, 30.0);
        const double expect = 2.0 * 12.0 / std::hypot(12.0, 2.0) / 0.09;   // the sine's peak through the 2 Hz cut, at the 9 % share
        std::printf("  road learn full: 2 mm of travel: the car's own %.1f mm (expected %.1f), in use %.1f\n", m1.carFullMm(), expect, a1.learned);
        CHECK(std::fabs(m1.carFullMm() / expect - 1.0) < 0.1, "road learn full: the car's travel at the 99th percentile, over the share");
        // The value in use starts from the full mm as set (60 s of weight)
        // and leaves it as the driving comes in (30 s so far).
        approx(a1.learned, std::exp((60.0 * std::log(q.fullMm) + 30.0 * std::log(m1.carFullMm())) / 90.0), 0.3,
               "road learn full: in use, the set full mm and the car's own by the seconds behind each");
        // Ticked: the same car plays against what it learned (eased in over
        // about a second).
        RoadParams on = q; on.fullLearn = 1.0;
        const Run b1 = drive(m1, on, 2.0, 100.0, 5.0);
        approx(b1.peak / a1.peak, q.fullMm / m1.learnedFullMm(), 0.03, "road learn full: ticked, the learned full mm plays instead of the set one");
        // A car whose suspension moves twice as far learns twice the full...
        drive(m2, on, 4.0, 100.0, 35.0);
        approx(m2.carFullMm() / m1.carFullMm(), 2.0, 0.1, "road learn full: twice the travel learns twice the full mm");
        // ...so after ten minutes in each both play at nearly the same
        // strength (the set value still counts for a tenth).
        const Run c1long = drive(m1, on, 2.0, 100.0, 600.0), c2long = drive(m2, on, 4.0, 100.0, 600.0);
        approx(c2long.peak / c1long.peak, 1.0, 0.1, "road learn full: ...so both cars come to play at the same strength");
        // A new car starts over, and the set full mm plays until it has learned.
        m1.forgetFull();
        CHECK(m1.learnedFullMm() == 0.0 && m1.learnedFullSec() == 0.0, "road learn full: a new car starts over");
        const Run c1 = drive(m1, on, 2.0, 100.0, 5.0);
        approx(c1.peak / a1.peak, 1.0, 0.03, "road learn full: ...and plays the set full mm until it has learned");
        // Nothing is learned while the road speed is not sent (a reset's
        // hold: its jolt, against the speed from before, taught 50 mm), in
        // the air, or in the tyre and chassis models.
        { RoadModel m; drive(m, q, 2.0, 100.0, 2.0); const double s0 = m.learnedFullSec();
          drive(m, q, 30.0, -1.0, 2.0);
          CHECK(std::fabs(m.learnedFullSec() - s0) < 1e-9, "road learn full: nothing while the road speed is not sent"); }
        { RoadModel m; const Run a = drive(m, q, 2.0, 100.0, 5.0, 0.0);
          CHECK(a.sec < 0.05, "road learn full: nothing with the tyres in the air"); }
        for (const double model : { 1.0, 2.0 })
        { RoadModel m; RoadParams t = q; t.model = model; const Run a = drive(m, t, 2.0, 100.0, 5.0);
          CHECK(a.sec == 0.0, "road learn full: nothing in the tyre or chassis model"); }
        // The ends: a car that barely moves, one that moves past the range.
        { RoadModel m; drive(m, q, 0.01, 100.0, 25.0);
          CHECK(m.carFullMm() >= 0.5 && m.carFullMm() < 1.0, "road learn full: a car that barely moves learns the 0.5 mm floor"); }
        { RoadModel m; drive(m, q, 300.0, 100.0, 25.0);
          approx(m.carFullMm(), 50.0, 1e-9, "road learn full: one moving past the range learns the 50 mm ceiling"); }
        // The roughness keeps the full mm as set whatever was learned: a car
        // whose suspension barely moves (a small learned full) does not play
        // its roughness louder (it did, by set / learned).
        {
            RoadParams r = q; r.rough = 2.0; r.fullLearn = 1.0;
            auto roughRms = [&](RoadModel& m, double amp) {
                drive(m, r, amp, 100.0, 300.0);
                double s = 0.0; const int N = static_cast<int>(20.0 / dt);
                for (int i = 0; i < N; ++i)
                {
                    for (int w = 0; w < 4; ++w) m.driveTravel(w, 0.0);   // the suspension still: the roughness alone
                    m.driveSpeed(100.0 / 3.6); m.step(dt, r);
                    if (i > N / 4) s += m.outputFor(haptics::Part::FL).pos * m.outputFor(haptics::Part::FL).pos;
                }
                return std::sqrt(s / (N - N / 4 - 1)); };
            RoadModel small, big;
            const double rs = roughRms(small, 0.3), rb = roughRms(big, 3.0);
            std::printf("  road learn full: learned %.1f and %.1f mm, the roughness plays %.4f and %.4f\n", small.learnedFullMm(), big.learnedFullMm(), rs, rb);
            CHECK(big.learnedFullMm() > 3.0 * small.learnedFullMm(), "road learn full: the two cars learn full mm far apart");
            approx(rs / rb, 1.0, 0.02, "road learn full: the roughness plays the same in both (over the set full mm)");
        }
        // Through the layer: a new car, or new cuts, start it over.
        {
            haptics::Layer L;
            EffectParams rp; rp.ampPct = 100.0; rp.routes[0] = { 0, 1.0 };
            L.configureFx(haptics::FxType::Road, rp); L.configureRoad(q);
            for (int i = 0; i < static_cast<int>(2.0 / dt); ++i)
            {
                for (int w = 0; w < 4; ++w) L.driveRoadTravel(w, 2.0 * std::sin(2.0 * PI * 12.0 * i * dt));
                L.driveRoadSpeed(100.0 / 3.6); L.step(dt);
            }
            CHECK(L.roadModel().learnedFullSec() > 1.5, "road learn full: the layer learns");
            L.newCar();
            CHECK(L.roadModel().learnedFullSec() == 0.0, "road learn full: a new car starts it over");
            for (int i = 0; i < static_cast<int>(1.0 / dt); ++i)
            {
                for (int w = 0; w < 4; ++w) L.driveRoadTravel(w, 2.0 * std::sin(2.0 * PI * 12.0 * i * dt));
                L.driveRoadSpeed(100.0 / 3.6); L.step(dt);
            }
            RoadParams same = q; L.configureRoad(same);
            CHECK(L.roadModel().learnedFullSec() > 0.5, "road learn full: the same cuts saved again keep it");
            RoadParams cut = q; cut.suspHz = 6.0; L.configureRoad(cut);
            CHECK(L.roadModel().learnedFullSec() == 0.0, "road learn full: new cuts start it over (its mm are after them)");
        }
    }

    // ================= road: full mm, the learner on its own and its memory per car =================
    {
        using haptics::RoadFullLearner; using haptics::RoadFullMemory; using haptics::RoadFullEntry;
        const double PI = 3.14159265358979, share = 0.09;
        // Every corner's travel a 12 Hz sine of amp mm, for secs of driving,
        // with the full mm set to `set`.
        auto feed = [&](RoadFullLearner& L, double amp, double secs, double set)
        {
            const double dt = 0.005; const int N = static_cast<int>(secs / dt + 0.5);
            for (int i = 0; i < N; ++i)
            {
                const double x = amp * std::sin(2.0 * PI * 12.0 * i * dt + 0.1);
                for (int w = 0; w < 4; ++w) L.add(x, dt);
                L.update(set);
            }
        };
        // A car it does not know: nothing for 20 s, then from the set value
        // towards its own as the driving comes in.
        {
            RoadFullLearner L; feed(L, 2.0, 19.0, 30.0);
            CHECK(L.valueMm() == 0.0 && L.carMm() == 0.0, "full learner: nothing before 20 s of driving in a car it does not know");
            feed(L, 2.0, 2.0, 30.0);
            approx(L.carMm(), 2.0 / share, 1.5, "full learner: the car's own is its travel at the 99th percentile, over the share");
            approx(L.valueMm(), std::exp((60.0 * std::log(30.0) + 21.0 * std::log(L.carMm())) / 81.0), 0.2,
                   "full learner: in use, the set value (60 s) and the car's own by the seconds behind each");
            CHECK(L.valueMm() > 0.85 * 30.0, "full learner: 20 s of driving barely moves it off the set value (it jumped straight to the car's own)");
            feed(L, 2.0, 1800.0, 30.0);
            approx(L.valueMm(), 2.0 / share, 1.5, "full learner: half an hour in, the car's own");
            L.forget();
            CHECK(L.valueMm() == 0.0 && L.carMm() == 0.0 && L.carSec() == 0.0 && L.drivenSec() == 0.0 && !L.seeded(),
                  "full learner: another car starts over");
        }
        // A car that is remembered: its value at once, and a rough minute
        // (the session's 99th percentile doubles) moves it by under a third.
        {
            RoadFullLearner L; L.seed(22.0, 1800.0); L.update(30.0);
            approx(L.carMm(), 22.0, 1e-9, "full learner: a remembered car has its value at once");
            approx(L.valueMm(), std::exp((60.0 * std::log(30.0) + 1800.0 * std::log(22.0)) / 1860.0), 1e-6,
                   "full learner: ...the set value counting for little beside it");
            approx(L.carSec(), 1800.0, 1e-9, "full learner: ...and the seconds behind it");
            feed(L, 2.0, 600.0, 30.0);
            const double before = L.valueMm();
            feed(L, 4.0, 60.0, 30.0);
            std::printf("  full learner: remembered 22, ten minutes at 2 mm %.1f, then a minute at 4 mm %.1f\n", before, L.valueMm());
            CHECK(L.valueMm() > before && L.valueMm() < 1.3 * before, "full learner: a rough minute moves a remembered car's value by under a third (it doubled)");
        }
        // What was remembered counts as half an hour of driving at most,
        // however long it stood for; nonsense is not taken.
        {
            RoadFullLearner L; L.seed(40.0, 1e9); feed(L, 2.0, 1800.0, 30.0);
            const double wr = 1800.0 * (1.0 - std::exp(-1.0));   // what half an hour of driving weighs after its own fading
            approx(L.carMm(), std::exp((1800.0 * std::log(40.0) + wr * std::log(2.0 / share)) / (1800.0 + wr)), 1.5,
                   "full learner: what was remembered counts as half an hour at most");
            RoadFullLearner N; N.seed(-3.0, 100.0); N.seed(20.0, 0.0); N.seed(std::nan(""), 5.0); N.update(30.0);
            CHECK(!N.seeded() && N.valueMm() == 0.0, "full learner: a remembered value that is no value is not taken");
        }
        // Driving older than its memory fades out.
        {
            RoadFullLearner L; feed(L, 4.0, 120.0, 30.0); feed(L, 2.0, 3.0 * 3600.0, 30.0);
            approx(L.carMm(), 2.0 / share, 1.5, "full learner: driving older than its memory fades out");
        }
        // The full mm as set is one of the three the value is made of: set
        // anew with the car standing, the value follows at once (it waited
        // for the next half second of driving).
        {
            RoadFullLearner L; L.seed(20.0, 120.0); L.update(30.0);
            const double at30 = L.valueMm();
            L.update(10.0);
            approx(L.valueMm(), std::exp((60.0 * std::log(10.0) + 120.0 * std::log(20.0)) / 180.0), 1e-6,
                   "full learner: a new full mm as set counts at once, the car standing");
            CHECK(L.valueMm() < at30 - 1.0 && std::fabs(L.carMm() - 20.0) < 1e-9, "full learner: ...and the car's own evidence is not touched by it");
        }

        // The memory per car. Car A learns, Car B starts with nothing and
        // Car A is published as finished; back in Car A its value is there.
        {
            const uint64_t A = carIdentityKey("Game", "Car A", "id1"), B = carIdentityKey("Game", "Car B", "");
            CHECK(A != 0 && B != 0 && A != B && A == carIdentityKey("Game", "Car A", "id1")
                  && A != carIdentityKey("Game", "Car A", "id2") && A != carIdentityKey("Other", "Car A", "id1")
                  && carIdentityKey("ab", "c", "") != carIdentityKey("a", "bc", ""),
                  "full memory: one key per game, car and id");
            RoadFullMemory M;
            RoadFullMemory::Seed s = M.step(A, "Car A", 0.0, 0.0, 3.0, 6.0);
            CHECK(s.changed && !s.any && M.find(A) == nullptr, "full memory: a car never driven has nothing");
            CHECK(!M.step(A, "Car A", 0.0, 0.0, 3.0, 6.0).changed, "full memory: the same car a cycle on is no change");
            for (int i = 0; i < 10; ++i) M.step(A, "Car A", 20.0, 300.0, 3.0, 6.0);
            CHECK(M.current().key == A && M.current().mm == 20.0 && M.finishedSeq() == 0, "full memory: the car being driven is kept as it learns");
            s = M.step(B, "Car B", 0.0, 0.0, 3.0, 6.0);
            CHECK(s.changed && !s.any && M.finishedSeq() == 1 && M.finished().key == A && M.finished().mm == 20.0 && M.finished().sec == 300.0
                  && std::strcmp(M.finished().car, "Car A") == 0 && M.current().key == B && M.current().mm == 0.0,
                  "full memory: Car A to Car B: A is published as finished, B starts with nothing");
            M.step(B, "Car B", 35.0, 100.0, 3.0, 6.0);
            s = M.step(A, "Car A", 0.0, 0.0, 3.0, 6.0);
            CHECK(s.changed && s.any && s.mm == 20.0 && s.sec == 300.0 && M.finishedSeq() == 2 && M.finished().key == B && M.finished().mm == 35.0,
                  "full memory: ...and back in Car A its value is there (B published in turn)");
            // Under other cuts what was learned says nothing; learning under
            // them replaces the entry.
            s = M.step(B, "Car B", 0.0, 0.0, 3.0, 8.0);
            CHECK(s.changed && !s.any && M.current().mm == 0.0, "full memory: a value learned under other cuts is not used");
            M.step(B, "Car B", 28.0, 60.0, 3.0, 8.0);
            CHECK(M.find(B) != nullptr && M.find(B)->mm == 28.0 && M.find(B)->suspHz == 8.0, "full memory: ...and what is learned under the new cuts takes its place");
            // Cuts changed and put back with the car standing: what was
            // remembered under the first cuts is there again (it was lost:
            // the learner started over and 20 s of driving replaced it).
            {
                RoadFullMemory C;
                C.step(A, "Car A", 0.0, 0.0, 3.0, 6.0);
                for (int i = 0; i < 5; ++i) C.step(A, "Car A", 22.0, 1800.0, 3.0, 6.0);
                RoadFullMemory::Seed c = C.step(A, "Car A", 0.0, 0.0, 3.0, 7.0);
                CHECK(c.changed && !c.any && C.finishedSeq() == 0 && C.find(A) != nullptr && C.find(A)->mm == 22.0 && C.find(A)->suspHz == 6.0,
                      "full memory: other cuts in the same car: the learner starts over, what was remembered is kept, nothing is published");
                CHECK(!C.step(A, "Car A", 0.0, 0.0, 3.0, 7.0).changed, "full memory: ...once, not every cycle");
                c = C.step(A, "Car A", 0.0, 0.0, 3.0, 6.0);
                CHECK(c.changed && c.any && c.mm == 22.0 && c.sec == 1800.0, "full memory: the cuts put back: the car's value is there again");
            }
            // No car named: nothing kept. A car that has learned nothing is
            // never published.
            RoadFullMemory Z;
            Z.step(0, "", 20.0, 300.0, 3.0, 6.0);
            Z.step(A, "Car A", 0.0, 0.0, 3.0, 6.0); Z.step(B, "Car B", 0.0, 0.0, 3.0, 6.0);
            CHECK(Z.find(A) == nullptr && Z.finishedSeq() == 0, "full memory: no car named, or nothing learned: nothing kept or published");
            // Start-up: what the file held is there for the first car named.
            RoadFullEntry e[3]; e[0].key = A; e[0].mm = 18.0; e[0].sec = 900.0; e[0].hpHz = 3.0; e[0].suspHz = 6.0;
            e[1].key = B; e[1].mm = 0.0; e[1].sec = 50.0; e[2].key = 0; e[2].mm = 9.0; e[2].sec = 9.0;
            RoadFullMemory S; S.load(e, 3);
            s = S.step(A, "Car A", 0.0, 0.0, 3.0, 6.0);
            CHECK(s.any && s.mm == 18.0 && s.sec == 900.0 && S.find(B) == nullptr, "full memory: loaded at start-up, the car has its value from its first frame (entries that say nothing left out)");
            // More cars than it holds: the ones driven longest ago go.
            RoadFullMemory F;
            char name[32];
            for (int c = 0; c < RoadFullMemory::kCars + 5; ++c)
            {
                std::snprintf(name, sizeof name, "Car %d", c);
                const uint64_t k = carIdentityKey("Game", name, "");
                F.step(k, name, 0.0, 0.0, 3.0, 6.0); F.step(k, name, 10.0 + c, 100.0, 3.0, 6.0);
            }
            CHECK(F.find(carIdentityKey("Game", "Car 0", "")) == nullptr && F.find(carIdentityKey("Game", "Car 4", "")) == nullptr
                  && F.find(carIdentityKey("Game", "Car 5", "")) != nullptr
                  && F.find(carIdentityKey("Game", "Car 68", "")) != nullptr && F.find(carIdentityKey("Game", "Car 68", ""))->mm == 78.0,
                  "full memory: full, the cars driven longest ago make room");
        }
    }

    // ================= road: a route on more than one wheel =================
    {
        using haptics::RoadModel; using haptics::RoadParams; using haptics::Part; using haptics::RoadOut;
        const double PI = 3.14159265358979, dt = 0.0005;
        RoadParams q; q.model = 0; q.rough = 0.0; q.hpHz = 2.0; q.fullMm = 10.0;
        RoadModel m;
        // The left wheels over one train of bumps, the right over another:
        // opposite in sign half the time, each the stronger in turn.
        double stepFront = 0.0, stepFL = 0.0, stepFR = 0.0, prevF = 0.0, prevL = 0.0, prevR = 0.0;
        double errFront = 0.0, errRear = 0.0, errAll = 0.0, errForce = 0.0, errCorner = 0.0;
        for (int i = 0; i < 8000; ++i)
        {
            const double t = i * dt;
            const double l = 3.0 * std::sin(2.0 * PI * 9.0 * t), r = -2.6 * std::sin(2.0 * PI * 7.0 * t + 0.4);
            m.driveTravel(WheelFL, l); m.driveTravel(WheelFR, r); m.driveTravel(WheelRL, 0.5 * l); m.driveTravel(WheelRR, 0.7 * r);
            m.driveSpeed(100.0 / 3.6); m.step(dt, q);
            const RoadOut fl = m.outputFor(Part::FL), fr = m.outputFor(Part::FR), rl = m.outputFor(Part::RL), rr = m.outputFor(Part::RR);
            const RoadOut f = m.outputFor(Part::Front), b = m.outputFor(Part::Rear), a = m.outputFor(Part::All);
            if (i > 2000)
            {
                stepFront = std::max(stepFront, std::fabs(f.pos - prevF));
                stepFL    = std::max(stepFL, std::fabs(fl.pos - prevL));
                stepFR    = std::max(stepFR, std::fabs(fr.pos - prevR));
                errFront  = std::max(errFront, std::fabs(f.pos - 0.5 * (fl.pos + fr.pos)));
                errRear   = std::max(errRear,  std::fabs(b.pos - 0.5 * (rl.pos + rr.pos)));
                errAll    = std::max(errAll,   std::fabs(a.pos - 0.25 * (fl.pos + fr.pos + rl.pos + rr.pos)));
                errForce  = std::max(errForce, std::fabs(a.force - 0.25 * (fl.force + fr.force + rl.force + rr.force)));
                // RL moves half as far as FL, RR 0.7 of FR (all inside the knee).
                errCorner = std::max(errCorner, std::max(std::fabs(rl.pos - 0.5 * fl.pos), std::fabs(rr.pos - 0.7 * fr.pos)));
            }
            prevF = f.pos; prevL = fl.pos; prevR = fr.pos;
        }
        CHECK(stepFL > 0.001 && stepFR > 0.001 && stepFront > 0.001, "road part: the two front wheels move, and the front part with them");
        CHECK(errFront < 1e-12 && errRear < 1e-12 && errAll < 1e-12 && errForce < 1e-12,
              "road part: front, rear and all play the mean of their wheels");
        CHECK(stepFront <= std::max(stepFL, stepFR) + 1e-12,
              "road part: no step from one wheel to the other (the stronger corner jumped wherever the two disagreed)");
        // What the wheels do together plays as one of them does: four
        // wheels over one bump are that bump, not twice or four times it.
        {
            RoadModel k; double errSame = 0.0, corner = 0.0;
            for (int i = 0; i < 8000; ++i)
            {
                for (int w = 0; w < 4; ++w) k.driveTravel(w, 30.0 * std::sin(2.0 * PI * 9.0 * i * dt));
                k.driveSpeed(100.0 / 3.6); k.step(dt, q);
                if (i > 2000)
                {
                    corner  = std::max(corner, std::fabs(k.outputFor(Part::FL).pos));
                    errSame = std::max(errSame, std::max(std::fabs(k.outputFor(Part::All).pos - k.outputFor(Part::FL).pos),
                                                         std::fabs(k.outputFor(Part::Rear).pos - k.outputFor(Part::FL).pos)));
                }
            }
            CHECK(corner > 0.9 && errSame < 1e-12, "road part: four wheels over one big bump play as one corner does (the sum over the root of the count doubled it)");
        }
        CHECK(errCorner < 1e-9, "road part: a single corner plays that wheel alone");
    }

    // ================= road: the texture for shakers (RoadTexture) =================
    {
        using haptics::RoadTexture; using haptics::RoadParams; using haptics::Part;
        const double PI = 3.14159265358979, dt = 0.0005;
        // A sender giving fs samples a second: what is fed each cycle is the
        // signal as it was at its last sample (held).
        const auto heldT = [](double t, double fs) { return std::floor(t * fs) / fs; };
        const auto rmsOf = [](const std::vector<double>& y) { double s = 0.0; for (double v : y) s += v * v; return y.empty() ? 0.0 : std::sqrt(s / y.size()); };
        const auto peakOf = [](const std::vector<double>& y) { double m = 0.0; for (double v : y) m = std::max(m, std::fabs(v)); return m; };
        RoadParams q; q.tex = 1.0;   // auto, 25 to 90 Hz, full by 200 km/h

        // The sim's own: 30 mm/s at 50 Hz on FL from a sender at 216 samples
        // a second. Through the band (0.94 at the bottom cut, 0.90 at the
        // top one, which sits at 0.4 x 216 = 86 Hz) and the sender's held
        // samples (0.91 at 50 Hz): 0.3 x 0.77 = 0.23 peak, 0.164 rms.
        {
            RoadTexture T; std::vector<double> fl; double other = 0.0;
            for (int i = 0; i < 4000; ++i)
            {
                const double t = i * dt;
                for (int w = 0; w < 4; ++w) T.drive(w, w == WheelFL ? 30.0 * std::sin(2.0 * PI * 50.0 * heldT(t, 216.0)) : 0.0);
                T.step(dt, q);
                if (i >= 2000) { fl.push_back(T.wheelOut(WheelFL)); for (int w = 1; w < 4; ++w) other = std::max(other, std::fabs(T.wheelOut(w))); }
            }
            approx(rmsOf(fl), 0.164, 0.03, "road texture: the sim's suspension speed in the band plays (30 mm/s at 50 Hz = 0.16 rms at x 1)");
            CHECK(other == 0.0, "road texture: each wheel plays its own (the still corners play nothing)");
            CHECK(T.source() == RoadTexture::Game && T.gameUsable(), "road texture: a sender at 216 samples a second carries it (the game's own plays)");
            approx(T.rateHz(), 216.0, 12.0, "road texture: the sender's rate is read from how often the corners change");
            approx(T.outputFor(Part::Front), 0.5 * (T.wheelOut(WheelFL) + T.wheelOut(WheelFR)), 1e-15, "road texture: a part plays the mean of its wheels");
            CHECK(T.active() && T.level() > 0.0, "road texture: active while it plays");
        }
        // The same at a 500 Hz loop (a PC): the loop sees each sample up to
        // 2 ms late, so the level is as it was within a quarter.
        {
            RoadTexture T; std::vector<double> fl; const double slow = 0.002;
            for (int i = 0; i < 2000; ++i)
            {
                for (int w = 0; w < 4; ++w) T.drive(w, w == WheelFL ? 30.0 * std::sin(2.0 * PI * 50.0 * heldT(i * slow, 216.0)) : 0.0);
                T.step(slow, q);
                if (i >= 1000) fl.push_back(T.wheelOut(WheelFL));
            }
            approx(rmsOf(fl), 0.164, 0.045, "road texture: the sim's own plays at a 500 Hz loop as at 2 kHz");
            CHECK(T.source() == RoadTexture::Game, "road texture: a 216 a second sender is carried at a 500 Hz loop");
        }
        // Only from a rolling car: a car dropped onto its suspension as it
        // loads in is not road. Nothing standing, half at 10 km/h, all of it
        // from 15; a sender with no road speed is not gated.
        {
            const auto at = [&](double kmh)
            {
                RoadTexture T; std::vector<double> fl;
                for (int i = 0; i < 4000; ++i)
                {
                    for (int w = 0; w < 4; ++w) T.drive(w, 30.0 * std::sin(2.0 * PI * 50.0 * heldT(i * dt, 216.0)));
                    if (kmh >= 0.0) T.driveSpeed(kmh / 3.6);
                    RoadParams game = q; game.texFrom = 1.0;
                    T.step(dt, game);
                    if (i >= 2000) fl.push_back(T.wheelOut(WheelFL));
                }
                return rmsOf(fl);
            };
            const double none = at(-1.0), stand = at(0.0), walk = at(10.0), roll = at(30.0);
            CHECK(stand == 0.0, "road texture: the sim's own, nothing from a standing car (a load-in drop is not road)");
            approx(walk / roll, 0.5, 0.05, "road texture: the sim's own, half of it at 10 km/h");
            approx(roll, none, 1e-12, "road texture: the sim's own, all of it from 15 km/h, as from a sender with no road speed");
        }
        // Auto after a fast sender: when the suspension stops arriving and
        // the speed goes on (another sender, a game without it), the made-up
        // one takes over; another game reads its sender's rate afresh.
        {
            RoadTexture T; std::vector<double> late; int srcMid = -1;
            for (int i = 0; i < 8000; ++i)
            {
                if (i < 3000) for (int w = 0; w < 4; ++w) T.drive(w, 30.0 * std::sin(2.0 * PI * 50.0 * heldT(i * dt, 216.0)));
                T.driveSpeed(200.0 / 3.6);
                T.step(dt, q);
                if (i == 2999) srcMid = T.source();
                if (i >= 4000 && i < 5000) late.push_back(T.wheelOut(WheelFL));
            }
            CHECK(srcMid == RoadTexture::Game && rmsOf(late) > 0.08, "road texture: auto, the suspension gone and the speed still arriving: made up takes over");
            CHECK(T.source() == RoadTexture::Made && T.rateHz() == 0.0, "road texture: no suspension for two seconds: the sender's rate is read afresh");
            RoadTexture F;
            for (int i = 0; i < 2000; ++i) { for (int w = 0; w < 4; ++w) F.drive(w, 30.0 * std::sin(2.0 * PI * 50.0 * heldT(i * dt, 216.0))); F.step(dt, q); }
            const double before = F.rateHz(); F.forgetSender();
            CHECK(before > 200.0 && F.rateHz() == 0.0 && !F.gameUsable(), "road texture: another game: the sender's rate is read afresh");
        }
        // A travel sender across a gap: back 30 mm from where it left (a
        // reset), the jump is not a speed. No click on a quiet road at x 5.
        {
            RoadParams loud = q; loud.tex = 5.0;
            RoadTexture T; std::vector<double> play, back;
            for (int i = 0; i < 6000; ++i)
            {
                const bool live = (i < 2000) || (i >= 3000);
                if (live) for (int w = 0; w < 4; ++w) T.driveTravel(w, (i >= 3000 ? 30.0 : 0.0) + 0.01 * std::sin(2.0 * PI * 50.0 * heldT(i * dt, 216.0)));
                T.step(dt, loud);
                if (i >= 1000 && i < 2000) play.push_back(T.wheelOut(WheelFL));
                if (i >= 3000 && i < 3400) back.push_back(T.wheelOut(WheelFL));
            }
            CHECK(peakOf(play) > 0.03 && peakOf(back) <= 1.3 * peakOf(play), "road texture: a travel sender back 30 mm away after a gap: the jump is not a speed (no click)");
        }
        // The names the status carries (the page reads them).
        CHECK(std::strcmp(RoadTexture::sourceName(RoadTexture::Off), "off") == 0 && std::strcmp(RoadTexture::sourceName(RoadTexture::Game), "game") == 0
              && std::strcmp(RoadTexture::sourceName(RoadTexture::Made), "made") == 0 && std::strcmp(RoadTexture::sourceName(RoadTexture::Waiting), "waiting") == 0,
              "road texture: the source's names, as the page reads them");
        // The rate the help quotes for the game's own: an octave above the
        // default low hz, at the share of the rate that is taken.
        {
            const double need = haptics::roadtex_k::kMinTopRatio * RoadParams().texLoHz / haptics::roadtex_k::kRateShare;
            char num[16]; std::snprintf(num, sizeof num, "%.0f times a second", need);
            const char* help = haptics::paramHelp("road", "texFrom");
            CHECK(need == 125.0 && help && std::strstr(help, num) != nullptr, "road texture: the help quotes the rate the game's own needs (125 times a second)");
        }
        // A bump is not texture: 300 mm/s at 6 Hz, ten times the speed and
        // three times full if it played, leaves under 0.05 in the band:
        // 0.01 through the cut, the rest hash from the loop seeing each of
        // the sender's samples up to a cycle late.
        {
            RoadTexture T; std::vector<double> fl;
            for (int i = 0; i < 4000; ++i)
            {
                for (int w = 0; w < 4; ++w) T.drive(w, w == WheelFL ? 300.0 * std::sin(2.0 * PI * 6.0 * heldT(i * dt, 216.0)) : 0.0);
                T.step(dt, q);
                if (i >= 2000) fl.push_back(T.wheelOut(WheelFL));
            }
            CHECK(peakOf(fl) < 0.05, "road texture: a slow bump (6 Hz) is left to the models");
        }
        // A travel sender: the speed between one change and the next.
        // 0.1 mm at 50 Hz is 31.4 mm/s; the difference of two samples takes
        // another 0.91 of it: 0.15 rms.
        {
            RoadTexture T; std::vector<double> fl;
            for (int i = 0; i < 4000; ++i)
            {
                for (int w = 0; w < 4; ++w) T.driveTravel(w, w == WheelFL ? 0.1 * std::sin(2.0 * PI * 50.0 * heldT(i * dt, 216.0)) : 0.0);
                T.step(dt, q);
                if (i >= 2000) fl.push_back(T.wheelOut(WheelFL));
            }
            approx(rmsOf(fl), 0.150, 0.04, "road texture: a sender of travel alone plays the same band from its changes");
        }
        // A slow sender (60 samples a second) cannot hold 25 Hz and up: the
        // game's own gives nothing rather than its aliases, auto makes it up
        // from the road speed.
        {
            RoadParams game = q; game.texFrom = 1.0;
            RoadTexture G, A; double g = 0.0; std::vector<double> a;
            for (int i = 0; i < 6000; ++i)
            {
                const double v = 30.0 * std::sin(2.0 * PI * 7.0 * heldT(i * dt, 60.0));
                for (int w = 0; w < 4; ++w) { G.drive(w, v); A.drive(w, v); }
                G.driveSpeed(200.0 / 3.6); A.driveSpeed(200.0 / 3.6);
                G.step(dt, game); A.step(dt, q);
                if (i >= 2000) { g = std::max(g, G.level()); a.push_back(A.wheelOut(WheelFL)); }
            }
            approx(G.rateHz(), 60.0, 5.0, "road texture: a sender at 60 samples a second reads as 60");
            CHECK(g == 0.0 && G.source() == RoadTexture::Waiting && !G.gameUsable(), "road texture: too slow a sender, texture from game: nothing plays (waiting)");
            CHECK(A.source() == RoadTexture::Made && rmsOf(a) > 0.08, "road texture: too slow a sender, auto: made up from the road speed");
            // 110 samples a second hold 25 to 44 Hz, not an octave of the
            // band: made up as well (senders near 90 sat on the edge of a
            // lower bar and the source kept changing). Asked for no more
            // than 25 to 40 Hz, the same sender carries all of it.
            RoadParams narrow = q; narrow.texHiHz = 40.0;
            RoadTexture M, N;
            for (int i = 0; i < 6000; ++i)
            {
                const double v = 30.0 * std::sin(2.0 * PI * 30.0 * heldT(i * dt, 110.0));
                for (int w = 0; w < 4; ++w) { M.drive(w, v); N.drive(w, v); }
                M.driveSpeed(200.0 / 3.6); N.driveSpeed(200.0 / 3.6);
                M.step(dt, q); N.step(dt, narrow);
            }
            approx(M.rateHz(), 110.0, 8.0, "road texture: a sender at 110 samples a second reads as 110");
            CHECK(!M.gameUsable() && M.source() == RoadTexture::Made, "road texture: a sender that holds less than an octave of the band: made up");
            CHECK(N.gameUsable() && N.source() == RoadTexture::Game, "road texture: the same sender with a band it can hold all of: the game's own");
            // Once taken, the game's own stays until the rate falls under 0.8
            // of what it needs: 216 a second, then 110 (kept), then 90 (dropped).
            RoadTexture H; bool at216 = false, at110 = false, at90 = true; double tH = 0.0;
            for (int i = 0; i < 24000; ++i)
            {
                const double fs = i < 6000 ? 216.0 : i < 14000 ? 110.0 : 90.0;
                tH += dt * fs;   // the sender's sample count so far, whatever its rate
                for (int w = 0; w < 4; ++w) H.drive(w, 30.0 * std::sin(0.9 * std::floor(tH) + w));
                H.step(dt, q);
                if (i == 5999) at216 = H.gameUsable(); if (i == 13999) at110 = H.gameUsable(); if (i == 23999) at90 = H.gameUsable();
            }
            CHECK(at216 && at110 && !at90, "road texture: once taken, the game's own stays until the rate falls under 0.8 of what it needs");
        }
        // Made up from speed: 0.12 rms at full speed on tarmac, half at half
        // the speed, nothing standing; each wheel its own; in the band; the
        // same at another loop rate; rougher on gravel; nothing from a tyre
        // in the air.
        {
            RoadParams sp = q; sp.texFrom = 2.0;
            const auto run = [&](double kmh, double step, int surface, bool flInAir, std::vector<double>& fl, std::vector<double>& fr)
            {
                RoadTexture T; const int n = static_cast<int>(6.0 / step);
                for (int i = 0; i < n; ++i)
                {
                    T.driveSpeed(kmh / 3.6);
                    for (int w = 0; w < 4; ++w) T.driveSurface(w, surface);
                    if (flInAir) T.driveGround(WheelFL, 0.0);
                    T.step(step, sp);
                    if (i * step >= 0.5) { fl.push_back(T.wheelOut(WheelFL)); fr.push_back(T.wheelOut(WheelFR)); }
                }
                return T.source();
            };
            std::vector<double> fl, fr, hl, hr, sl, sr, kl, kr, gl, gr, al, ar;
            const int src = run(200.0, dt, SurfTarmac, false, fl, fr);
            run(100.0, dt, SurfTarmac, false, hl, hr); run(0.0, dt, SurfTarmac, false, sl, sr);
            run(200.0, 0.002, SurfTarmac, false, kl, kr); run(200.0, dt, SurfGravel, false, gl, gr); run(200.0, dt, SurfTarmac, true, al, ar);
            std::printf("  road texture made up: rms %.3f at 200 km/h, %.3f at 100, %.3f at a 500 Hz loop, %.3f on gravel\n", rmsOf(fl), rmsOf(hl), rmsOf(kl), rmsOf(gl));
            CHECK(src == RoadTexture::Made, "road texture: texture from speed is the made-up one");
            approx(rmsOf(fl), 0.12, 0.03, "road texture: made up, 0.12 rms at full speed on tarmac at x 1");
            approx(rmsOf(hl) / rmsOf(fl), 0.5, 0.1, "road texture: made up, half the level at half the full speed");
            CHECK(peakOf(sl) == 0.0, "road texture: made up, nothing from a standing car");
            approx(rmsOf(kl), 0.12, 0.035, "road texture: made up, the same level at a 500 Hz loop");
            CHECK(rmsOf(gl) > 1.8 * rmsOf(fl), "road texture: made up, rougher on gravel than on tarmac");
            CHECK(peakOf(al) < 1e-6 && rmsOf(ar) > 0.08, "road texture: made up, nothing from a tyre in the air while the others play");
            double sxy = 0.0; for (size_t i = 0; i < fl.size(); ++i) sxy += fl[i] * fr[i];
            const double rho = sxy / (fl.size() * rmsOf(fl) * rmsOf(fr));
            CHECK(std::fabs(rho) < 0.15, "road texture: made up, each wheel its own noise (left and right not in step)");
            // Where its power sits: 50 Hz against 8 Hz and against 300 Hz.
            const auto power = [&](const std::vector<double>& y, double f0)
            {
                const int N = static_cast<int>(y.size()); double p = 0.0;
                for (int k = -4; k <= 4; ++k)
                {
                    const double f = f0 + 2.0 * k / (N * dt); double re = 0.0, im = 0.0;
                    for (int i = 0; i < N; ++i) { const double ph = 2.0 * PI * f * i * dt; re += y[i] * std::cos(ph); im += y[i] * std::sin(ph); }
                    p += re * re + im * im;
                }
                return p;
            };
            const double pIn = power(fl, 50.0), pLow = power(fl, 8.0), pHigh = power(fl, 300.0);
            CHECK(pIn > 10.0 * pLow && pIn > 10.0 * pHigh, "road texture: made up, its power is in the band (not under 25 Hz, not far above 90)");
            // A band asked for the wrong way round (80 up to 40) plays 80 to
            // 96 Hz at the same level: the level is set from the two cuts'
            // own bandwidth, which a narrow band has less of than hi - lo.
            {
                RoadParams odd = sp; odd.texLoHz = 80.0; odd.texHiHz = 40.0;
                RoadTexture T; std::vector<double> y;
                for (int i = 0; i < 16000; ++i) { T.driveSpeed(200.0 / 3.6); T.step(dt, odd); if (i >= 1000) y.push_back(T.wheelOut(WheelFL)); }
                approx(rmsOf(y), 0.12, 0.03, "road texture: made up, a narrow band (80 to 96 Hz) plays at the same level");
            }
            // Water fills the texture (smooth x water), and a tyre floating
            // on it has no road under it.
            {
                RoadTexture T; std::vector<double> dry, wet, afloat;
                T.setWaterSmooth(0.5);
                for (int i = 0; i < 12000; ++i)
                {
                    T.driveSpeed(200.0 / 3.6);
                    T.driveWater(WheelFR, 1.0, 0.0); T.driveWater(WheelRL, 1.0, 1.0);
                    T.step(dt, sp);
                    if (i >= 1000) { dry.push_back(T.wheelOut(WheelFL)); wet.push_back(T.wheelOut(WheelFR)); }
                    if (i >= 6000) afloat.push_back(T.wheelOut(WheelRL));   // (the surface eases in over a tenth of a second)
                }
                approx(rmsOf(wet) / rmsOf(dry), std::sqrt(0.5), 0.1, "road texture: made up, standing water smooths it (smooth 0.5: 0.71 of it)");
                CHECK(peakOf(afloat) < 1e-6, "road texture: made up, nothing from a tyre floating on water");
            }
            // The speed no longer arriving (the stream stopped, a Test over):
            // a fade, then nothing.
            {
                RoadTexture T; double prev = 0.0, stepPlay = 0.0, stepFade = 0.0, tail = 0.0;
                for (int i = 0; i < 5000; ++i)
                {
                    if (i < 3000) T.driveSpeed(200.0 / 3.6);
                    T.step(dt, sp);
                    const double o = T.wheelOut(WheelFL);
                    if (i >= 1000 && i < 3000) stepPlay = std::max(stepPlay, std::fabs(o - prev));
                    if (i >= 3000) stepFade = std::max(stepFade, std::fabs(o - prev));
                    if (i >= 3400) tail = std::max(tail, std::fabs(o));
                    prev = o;
                }
                CHECK(stepPlay > 0.0 && stepFade <= 1.5 * stepPlay && tail == 0.0, "road texture: made up, the speed no longer arriving: a fade, then nothing");
            }
        }
        // The stream stopping: it fades out over the release and is gone (not
        // held, not cut); coming back it starts without a burst, and the
        // pause does not count as a sample period.
        {
            RoadTexture T; std::vector<double> play, back; double prev = 0.0, stepPlay = 0.0, stepFade = 0.0, tail = 0.0, rateBack = 0.0; bool pausedActive = true;
            for (int i = 0; i < 6000; ++i)
            {
                const double t = i * dt;
                const bool live = (i < 2000) || (i >= 3000);
                // (back 200 mm/s away from where it left: a jump across the gap is not road)
                if (live) for (int w = 0; w < 4; ++w) T.drive(w, (i >= 3000 ? 200.0 : 0.0) + 30.0 * std::sin(2.0 * PI * 50.0 * heldT(t, 216.0)));
                T.step(dt, q);
                const double o = T.wheelOut(WheelFL);
                if (i >= 1000 && i < 2000) { play.push_back(o); stepPlay = std::max(stepPlay, std::fabs(o - prev)); }
                if (i >= 2000 && i < 3000) stepFade = std::max(stepFade, std::fabs(o - prev));
                if (i >= 2400 && i < 3000) tail = std::max(tail, std::fabs(o));
                if (i == 2999) pausedActive = T.active();
                if (i == 3040) rateBack = T.rateHz();   // 20 ms after it is back
                if (i >= 3000 && i < 3400) back.push_back(o);
                prev = o;
            }
            CHECK(peakOf(play) > 0.15, "road texture: playing before the stream stops");
            CHECK(tail == 0.0 && !pausedActive, "road texture: the stream stopped: gone within the release (0.2 s after, nothing)");
            CHECK(stepFade <= 1.5 * stepPlay, "road texture: the stream stopped: a fade, not a cut");
            CHECK(peakOf(back) <= 1.3 * peakOf(play), "road texture: the stream back, even somewhere else: no burst in the first 200 ms");
            approx(rateBack, 216.0, 12.0, "road texture: a pause in the stream is not taken as a sample period");
        }
        // A Test preview: made up at the preview speed whatever is set, even
        // with texture from game and no suspension arriving.
        {
            RoadParams game = q; game.texFrom = 1.0;
            RoadTexture T; std::vector<double> fl;
            for (int i = 0; i < 6000; ++i) { T.drivePreview(80.0 / 3.6); T.step(dt, game); if (i >= 1000) fl.push_back(T.wheelOut(WheelFL)); }
            CHECK(T.source() == RoadTexture::Made, "road texture: a Test plays the made-up one");
            approx(rmsOf(fl), 0.12 * 80.0 / 200.0, 0.015, "road texture: a Test plays it at the preview speed's level");
        }
        // Off is off (and still reads the sender's rate); what cannot be a
        // number is not taken; it never passes full.
        {
            RoadParams off = q; off.tex = 0.0;
            RoadTexture T; double pk = 0.0;
            for (int i = 0; i < 2000; ++i)
            {
                for (int w = 0; w < 4; ++w) T.drive(w, 30.0 * std::sin(2.0 * PI * 50.0 * heldT(i * dt, 216.0)));
                T.driveSpeed(200.0 / 3.6); T.step(dt, off); pk = std::max(pk, T.level());
            }
            CHECK(pk == 0.0 && T.source() == RoadTexture::Off && !T.active(), "road texture: texture x 0 plays nothing");
            approx(T.rateHz(), 216.0, 12.0, "road texture: off, the sender's rate is still read (the tile can say what it could carry)");
            CHECK(T.gameUsable(), "road texture: off, whether the sender could carry the band is still answered");
            RoadParams loud = q; loud.tex = 5.0;
            RoadTexture B; double top = 0.0; bool finite = true;
            for (int i = 0; i < 4000; ++i)
            {
                for (int w = 0; w < 4; ++w) B.drive(w, 2000.0 * std::sin(2.0 * PI * 50.0 * heldT(i * dt, 216.0)));

                B.step(dt, loud);
                for (int w = 0; w < 4; ++w) { finite = finite && std::isfinite(B.wheelOut(w)); top = std::max(top, std::fabs(B.wheelOut(w))); }
            }
            CHECK(finite && top > 0.9 && top <= 1.0, "road texture: a huge input at x 5 bends to full, never past it");
            // What is not a number is not there: a cycle whose only values
            // are NaN is a cycle without them (and no NaN comes out), and a
            // road speed that is no number is no speed.
            RoadTexture C; std::vector<double> c; bool cFinite = true;
            for (int i = 0; i < 6000; ++i)
            {
                const double v = 30.0 * std::sin(2.0 * PI * 50.0 * heldT(i * dt, 216.0));
                for (int w = 0; w < 4; ++w) C.drive(w, (i % 7 == 0) ? std::nan("") : v);
                C.step(dt, q);
                cFinite = cFinite && std::isfinite(C.wheelOut(WheelFL));
                if (i >= 2000) c.push_back(C.wheelOut(WheelFL));
            }
            CHECK(cFinite && rmsOf(c) > 0.12 && rmsOf(c) < 0.20, "road texture: a cycle of NaN on every wheel is a cycle without them, and no NaN comes out");
            RoadParams sp = q; sp.texFrom = 2.0;
            RoadTexture D; double dPk = 0.0;
            for (int i = 0; i < 2000; ++i) { D.driveSpeed(std::nan("")); D.step(dt, sp); dPk = std::max(dPk, D.level()); }
            CHECK(dPk == 0.0, "road texture: a road speed that is no number is no speed (nothing made up)");
        }
    }

    // ================= road: what a shaker route gets (bumps %, grain %, the texture) =================
    {
        using haptics::FxType; using haptics::Part; using haptics::RoadParams; using haptics::Route; using haptics::RoadTexture;
        const double PI = 3.14159265358979;
        const int ROAD = static_cast<int>(FxType::Road);
        // Road on a post (FL) and on the four corners' shakers.
        const auto roadFx = [](bool shakers)
        {
            EffectParams p; p.ampPct = 100.0; p.jitter = 0.0;
            p.routes[0] = { 0, 1.0, Part::FL };
            const Part parts[4] = { Part::FL, Part::FR, Part::RL, Part::RR };
            if (shakers) for (int s = 0; s < 4; ++s) { Route r; r.shaker = s; r.gain = 1.0; r.part = parts[s]; p.routes[1 + s] = r; }
            return p;
        };
        // A car at 150 km/h whose suspension works at 9 Hz (the bumps) with
        // a 50 Hz buzz on top (the texture), from a sender at 216 samples a
        // second.
        const auto feed = [&](Layer& L, int i)
        {
            const double t = std::floor(i * DT * 216.0) / 216.0;
            for (int w = 0; w < 4; ++w) L.driveRoad(w, 200.0 * std::sin(2.0 * PI * 9.0 * t + w) + 30.0 * std::sin(2.0 * PI * 50.0 * t + 2.0 * w));
            L.driveRoadSpeed(150.0 / 3.6);
            L.driveRoadGrain(0.5);
        };
        RoadParams base; base.model = 0; base.rough = 0.0; base.fullMm = 10.0; base.hpHz = 2.0;

        // As it was: nothing new is on by default, and the texture's own
        // settings do nothing while texture x is 0.
        {
            RoadParams odd = base; odd.texFrom = 2.0; odd.texLoHz = 40.0; odd.texHiHz = 120.0; odd.texKmh = 50.0;
            Layer A, B; A.configureFx(FxType::Road, roadFx(true)); A.configureRoad(base); B.configureFx(FxType::Road, roadFx(true)); B.configureRoad(odd);
            bool same = true; double errBumps = 0.0, sh = 0.0;
            for (int i = 0; i < 4000; ++i)
            {
                feed(A, i); feed(B, i); A.step(DT); B.step(DT);
                same = same && A.overlayFor(0) == B.overlayFor(0);
                for (int s = 0; s < 4; ++s) same = same && A.shakerSample(s) == B.shakerSample(s);
                sh = std::max(sh, std::fabs(A.shakerSample(0)));
            }
            CHECK(base.tex == 0.0 && base.shkBumpsPct == 100.0 && base.shkGrainPct == 100.0 && sh > 0.2,
                  "road shakers: by default the texture is off and a shaker route gets all of the bumps and the grain");
            CHECK(same, "road shakers: with texture x 0 its other settings change nothing, on a shaker or a post");
            // With no grain driven, a shaker's sample is the model's force
            // sample and nothing else.
            Layer C; C.configureFx(FxType::Road, roadFx(true)); C.configureRoad(base);
            for (int i = 0; i < 2000; ++i)
            {
                const double t = std::floor(i * DT * 216.0) / 216.0;
                for (int w = 0; w < 4; ++w) C.driveRoad(w, 200.0 * std::sin(2.0 * PI * 9.0 * t + w));
                C.step(DT);
                errBumps = std::max(errBumps, std::fabs(C.shakerSample(0) - C.roadModel().outputFor(Part::FL).force));
            }
            CHECK(errBumps < 1e-15, "road shakers: at 100 % a shaker gets the model's sample as it is");
        }
        // Each part by itself on a shaker; the post keeps all of it.
        {
            RoadParams noBumps = base; noBumps.shkBumpsPct = 0.0;
            RoadParams half = base; half.shkBumpsPct = 50.0;
            RoadParams noGrain = base; noGrain.shkGrainPct = 0.0;
            RoadParams neither = base; neither.shkBumpsPct = 0.0; neither.shkGrainPct = 0.0;
            Layer A, NB, H, NG, N;
            const RoadParams* rp[5] = { &base, &noBumps, &half, &noGrain, &neither }; Layer* L[5] = { &A, &NB, &H, &NG, &N };
            for (int k = 0; k < 5; ++k) { L[k]->configureFx(FxType::Road, roadFx(true)); L[k]->configureRoad(*rp[k]); }
            bool postSame = true; double errHalf = 0.0, errGrainOnly = 0.0, errBumpsOnly = 0.0, none = 0.0, grainPk = 0.0, bumpsPk = 0.0;
            for (int i = 0; i < 4000; ++i)
            {
                for (int k = 0; k < 5; ++k) { feed(*L[k], i); L[k]->step(DT); postSame = postSame && L[k]->overlayFor(0) == A.overlayFor(0); }
                if (i < 1000) continue;
                const double all = A.shakerSample(0), grain = NB.shakerSample(0), bumps = NG.shakerSample(0);
                errGrainOnly = std::max(errGrainOnly, std::fabs(all - grain - bumps));           // the two parts add up to the whole
                errHalf      = std::max(errHalf, std::fabs(H.shakerSample(0) - (grain + 0.5 * bumps)));
                errBumpsOnly = std::max(errBumpsOnly, std::fabs(bumps - NG.roadModel().outputFor(Part::FL).force));
                none = std::max(none, std::fabs(N.shakerSample(0)));
                grainPk = std::max(grainPk, std::fabs(grain)); bumpsPk = std::max(bumpsPk, std::fabs(bumps));
            }
            CHECK(grainPk > 0.3 && bumpsPk > 0.2, "road shakers: the grain and the bumps both reach a shaker here");
            CHECK(errGrainOnly < 1e-12 && errBumpsOnly < 1e-12, "road shakers: shaker bumps % 0 leaves the grain alone, shaker grain % 0 the bumps alone");
            CHECK(errHalf < 1e-12, "road shakers: shaker bumps % 50 is half the bumps");
            // ...and shaker grain % 50 half the grain.
            {
                RoadParams g100 = base; g100.shkBumpsPct = 0.0; RoadParams g50 = g100; g50.shkGrainPct = 50.0;
                Layer G1, G5; G1.configureFx(FxType::Road, roadFx(true)); G1.configureRoad(g100); G5.configureFx(FxType::Road, roadFx(true)); G5.configureRoad(g50);
                double errG = 0.0, pkG = 0.0;
                for (int i = 0; i < 3000; ++i)
                {
                    feed(G1, i); feed(G5, i); G1.step(DT); G5.step(DT);
                    errG = std::max(errG, std::fabs(G5.shakerSample(1) - 0.5 * G1.shakerSample(1))); pkG = std::max(pkG, std::fabs(G1.shakerSample(1)));
                }
                CHECK(pkG > 0.3 && errG < 1e-12, "road shakers: shaker grain % 50 is half the grain");
            }
            // The tone that stands in for the bumps when the model has nothing
            // to run on (the roadNoise fallback) is the bumps on a shaker too:
            // all of it at 100, half at 50, none at 0, and on the tile's line.
            {
                EffectParams tone = roadFx(true); tone.freqHz = 28.0;
                RoadParams b100 = base, b50 = base, b0 = base; b50.shkBumpsPct = 50.0; b0.shkBumpsPct = 0.0;
                Layer F1, F5, F0; F1.configureFx(FxType::Road, tone); F1.configureRoad(b100); F5.configureFx(FxType::Road, tone); F5.configureRoad(b50);
                F0.configureFx(FxType::Road, tone); F0.configureRoad(b0);
                double pk1 = 0.0, pk0 = 0.0, errF = 0.0; bool postSameF = true;
                for (int i = 0; i < 2000; ++i)
                {
                    F1.driveFx(FxType::Road, 1.0, 0.0); F5.driveFx(FxType::Road, 1.0, 0.0); F0.driveFx(FxType::Road, 1.0, 0.0);
                    F1.step(DT); F5.step(DT); F0.step(DT);
                    pk1 = std::max(pk1, std::fabs(F1.shakerSample(0))); pk0 = std::max(pk0, std::fabs(F0.shakerSample(0)));
                    errF = std::max(errF, std::fabs(F5.shakerSample(0) - 0.5 * F1.shakerSample(0)));
                    postSameF = postSameF && F0.overlayFor(0) == F1.overlayFor(0) && F5.overlayFor(0) == F1.overlayFor(0);
                }
                CHECK(pk1 > 0.9 && errF < 1e-12 && pk0 == 0.0 && postSameF, "road shakers: the fallback tone takes shaker bumps % on a shaker (the post keeps all of it)");
                CHECK(F1.roadShakerSent(0) > 0.9 && F0.roadShakerSent(0) == 0.0, "road shakers: the fallback tone reads as bumps on the tile's line");
            }
            CHECK(none == 0.0, "road shakers: both at 0, a shaker gets nothing from the tile");
            CHECK(postSame, "road shakers: the post plays the same whatever the shaker shares are");
            // The tile's line: each part's level, and how many shaker routes.
            CHECK(A.roadShakerRoutes() == 4 && A.roadShakerSent(0) > 0.2 && A.roadShakerSent(1) > 0.3 && A.roadShakerSent(2) == 0.0,
                  "road shakers: the tile's line reads the bumps and the grain going out, no texture");
            CHECK(NB.roadShakerSent(0) == 0.0 && NG.roadShakerSent(1) == 0.0, "road shakers: a part at 0 % reads 0 on the line");
        }
        // The texture: on the shakers only, each its own wheel; the post
        // plays what it played; the line says where it comes from; it falls
        // away when the tile is muted, has no shaker route or the car stops.
        {
            RoadParams tex = base; tex.shkBumpsPct = 0.0; tex.shkGrainPct = 0.0; tex.tex = 1.0;
            Layer A, T, M, P;
            A.configureFx(FxType::Road, roadFx(true)); A.configureRoad(base);
            T.configureFx(FxType::Road, roadFx(true)); T.configureRoad(tex);
            M.configureFx(FxType::Road, roadFx(true)); M.configureRoad(tex); M.setFxMuted(FxType::Road, true);
            P.configureFx(FxType::Road, roadFx(false)); P.configureRoad(tex);
            Layer P0; P0.configureFx(FxType::Road, roadFx(false)); P0.configureRoad(base);
            bool postSame = true, levelSame = true; double sum2 = 0.0, pkM = 0.0, cross = 0.0, s1 = 0.0; int n = 0;
            for (int i = 0; i < 4000; ++i)
            {
                feed(A, i); feed(T, i); feed(M, i); feed(P, i); feed(P0, i);
                A.step(DT); T.step(DT); M.step(DT); P.step(DT); P0.step(DT);
                postSame = postSame && T.overlayFor(0) == A.overlayFor(0) && P.overlayFor(0) == A.overlayFor(0);
                levelSame = levelSame && P.fxLevel(ROAD) == P0.fxLevel(ROAD);
                pkM = std::max(pkM, std::fabs(M.shakerSample(0)));
                if (i >= 2000) { sum2 += T.shakerSample(0) * T.shakerSample(0); s1 += T.shakerSample(1) * T.shakerSample(1); cross += T.shakerSample(0) * T.shakerSample(1); ++n; }
            }
            // The same with no grain and next to no bumps, so the texture
            // would be the tile's level if it counted without a route.
            Layer Q1, Q0; Q1.configureFx(FxType::Road, roadFx(false)); Q1.configureRoad(tex); Q0.configureFx(FxType::Road, roadFx(false)); Q0.configureRoad(base);
            bool quiet = true;
            for (int i = 0; i < 2000; ++i)
            {
                const double t = std::floor(i * DT * 216.0) / 216.0;
                for (int w = 0; w < 4; ++w) { const double v = 30.0 * std::sin(2.0 * PI * 50.0 * t + w); Q1.driveRoad(w, v); Q0.driveRoad(w, v); }
                Q1.step(DT); Q0.step(DT);
                quiet = quiet && Q1.fxLevel(ROAD) == Q0.fxLevel(ROAD);
            }
            const double rms0 = std::sqrt(sum2 / n), rms1 = std::sqrt(s1 / n);
            approx(rms0, 0.164, 0.03, "road shakers: the texture reaches a corner's shaker (the 50 Hz buzz, 0.16 rms)");
            approx(cross / (n * rms0 * rms1), std::cos(2.0), 0.1, "road shakers: each corner's shaker plays its own wheel (FL and FR as far out of step as their wheels)");
            CHECK(postSame, "road shakers: the texture never reaches a post");
            CHECK(T.roadTexture().source() == RoadTexture::Game && T.roadShakerSent(2) > 0.15 && T.roadShakerSent(0) == 0.0,
                  "road shakers: the tile's line reads the texture going out, from the game");
            CHECK(pkM == 0.0 && M.roadShakerSent(2) == 0.0, "road shakers: a muted tile sends no texture and its line reads 0");
            CHECK(P.roadShakerRoutes() == 0 && P.roadShakerSent(2) == 0.0 && levelSame && quiet,
                  "road shakers: with no shaker route the texture goes nowhere and the tile's level does not show it");
            // The stream stops: the line falls away with it (0.5 s hold).
            for (int i = 0; i < 8000; ++i) T.step(DT);
            CHECK(T.roadShakerSent(2) < 0.001 && T.shakerSample(0) == 0.0, "road shakers: the stream stopped: no texture, and the line falls to nothing");
            // A Test: the made-up one at the preview speed on the shakers.
            Layer V; V.configureFx(FxType::Road, roadFx(true)); V.configureRoad(tex);
            double pv = 0.0;
            for (int i = 0; i < 2000; ++i) { V.driveRoadTexturePreview(80.0 / 3.6); V.step(DT); pv = std::max(pv, std::fabs(V.shakerSample(2))); }
            CHECK(pv > 0.05 && V.roadTexture().source() == RoadTexture::Made, "road shakers: a Test plays the made-up texture on every corner's shaker");
            // A Test's own tone stays off the shakers while it plays the
            // texture (so the Test shows what texture x gives); with texture
            // x 0 the tone is there as before; the post has it either way.
            {
                EffectParams tone = roadFx(true); tone.freqHz = 28.0;
                RoadParams texAll = base; texAll.tex = 1.0;   // (all of the bumps to the shakers: only the Test rule keeps the tone off)
                Layer W1, W0; W1.configureFx(FxType::Road, tone); W1.configureRoad(texAll); W0.configureFx(FxType::Road, tone); W0.configureRoad(base);
                double s1 = 0.0, s0 = 0.0, p1 = 0.0; bool postSameW = true;
                for (int i = 0; i < 2000; ++i)
                {
                    W1.driveRoadTexturePreview(80.0 / 3.6); W1.driveFx(FxType::Road, 1.0, 0.0); W0.driveRoadTexturePreview(80.0 / 3.6); W0.driveFx(FxType::Road, 1.0, 0.0);
                    W1.step(DT); W0.step(DT);
                    if (i >= 400) { s1 = std::max(s1, std::fabs(W1.shakerSample(0))); s0 = std::max(s0, std::fabs(W0.shakerSample(0))); p1 = std::max(p1, std::fabs(W1.overlayFor(0))); }
                    postSameW = postSameW && W1.overlayFor(0) == W0.overlayFor(0);
                }
                CHECK(s1 > 0.05 && s1 < 0.5 && s0 > 0.9 && p1 > 1.0 && postSameW, "road shakers: a Test that plays the texture keeps its own tone off the shakers (the post has it)");
            }
            double lvMin = 1.0;
            for (int i = 0; i < 2000; ++i) { V.driveRoadTexturePreview(80.0 / 3.6); V.step(DT); lvMin = std::min(lvMin, V.fxLevel(ROAD)); }
            CHECK(lvMin > 0.03, "road shakers: with a shaker route the tile's level shows the texture, held (it does not flicker with the signal)");
            // Loop stop, park, e-stop: gone at once.
            V.clearAll(); V.step(DT);
            CHECK(V.shakerSample(2) == 0.0 && V.roadShakerSent(2) == 0.0 && !V.roadTexture().active(), "road shakers: clearAll stops the texture and its line");
        }
    }

    // ================= road: the tyre and chassis models; the kerb =================
    {
        using haptics::Part; using haptics::RoadParams; using haptics::KerbParams; using haptics::RoadOut;
        using haptics::RoadModel; using haptics::KerbModel; using haptics::QuarterCar;
        const double PI = 3.14159265358979;
        auto rms = [](const std::vector<double>& v, size_t from)
        { double s = 0.0; size_t n = 0; for (size_t i = from; i < v.size(); ++i) { s += v[i] * v[i]; ++n; } return n ? std::sqrt(s / n) : 0.0; };

        // Quarter car: the body resonates at body hz and is isolated from a
        // fast bump; the wheel follows a slow road and not a fast one.
        {
            const QuarterCar::K k = QuarterCar::params(3.0, 16.0, 0.3);
            auto gain = [&](double f, bool body) {
                QuarterCar q; double pk = 0.0; const double dt = 0.0005; const int n = static_cast<int>(6.0 / dt);
                for (int i = 0; i < n; ++i) { q.step(dt, std::sin(2.0 * PI * f * i * dt), k); if (i > n / 2) pk = std::max(pk, std::fabs(body ? q.zs : q.zu)); }
                return pk; };
            double bestF = 0.0, best = 0.0;
            for (double f = 1.0; f <= 8.0; f += 0.25) { const double g = gain(f, true); if (g > best) { best = g; bestF = f; } }
            approx(bestF, 3.0, 0.5, "road tyre: the body resonates at body hz");
            CHECK(best > 1.3, "road tyre: ...lifting more than the road does there (damping 0.3)");
            CHECK(best < 3.0, "road tyre: ...and settling: damping 0.3 is the bounce's own, not floaty");
            CHECK(gain(30.0, true) < 0.2, "road tyre: the body is isolated from a fast bump");
            CHECK(std::fabs(gain(1.0, false) - 1.0) < 0.15 && gain(60.0, false) < 0.5, "road tyre: the wheel follows a slow road, not a fast one");
        }

        // Tyre model, its own road: laid out by distance, so the rears meet
        // the fronts' road a wheelbase / speed later; rough x scales it, so
        // does the surface class under the tyre; it stands still with the car.
        {
            RoadParams rp; rp.model = 1; rp.rough = 2.0; rp.bodyMm = 50.0;   // a big full scale: the raw mm are linear
            const double dt = 0.0005, v = 25.0;
            auto run = [&](RoadModel& m, double speed, int n, std::vector<double>* fl, std::vector<double>* rl) {
                for (int i = 0; i < n; ++i)
                {
                    m.driveSpeed(speed); m.step(dt, rp);
                    if (fl) fl->push_back(m.wheelTravelMm(WheelFL));
                    if (rl) rl->push_back(m.wheelTravelMm(WheelRL));
                } };
            RoadModel m; m.driveGeometry(2.5, 1.6);
            std::vector<double> fl, rl; run(m, v, 8000, &fl, &rl);
            int bestLag = -1; double bestErr = 1e18;
            for (int lag = 150; lag < 250; ++lag)
            { double e = 0.0; for (size_t i = 4000; i < 7900; ++i) e += std::fabs(rl[i] - fl[i - lag]); if (e < bestErr) { bestErr = e; bestLag = lag; } }
            approx(bestLag * dt, 2.5 / v, 0.002, "road tyre: the rears meet the fronts' road a wheelbase / speed later");
            CHECK(rms(fl, 4000) > 0.01, "road tyre: its own road moves the body");
            CHECK(m.distance() > 99.0 && m.distance() < 101.0, "road tyre: the road moves by the distance the car covers");

            RoadParams r4 = rp; r4.rough = 4.0;
            RoadModel a, b; a.driveGeometry(2.5, 1.6); b.driveGeometry(2.5, 1.6);
            std::vector<double> fa, fb;
            for (int i = 0; i < 6000; ++i)
            { a.driveSpeed(v); a.step(dt, rp); b.driveSpeed(v); b.step(dt, r4); fa.push_back(a.wheelTravelMm(WheelFL)); fb.push_back(b.wheelTravelMm(WheelFL)); }
            approx(rms(fb, 2000) / rms(fa, 2000), 2.0, 0.01, "road tyre: rough x 2 is twice the road");

            std::vector<double> still; run(m, 0.0, 8000, &still, nullptr);
            CHECK(rms(still, 6000) < 0.01 * rms(fl, 4000), "road tyre: the road stands still with the car");

            // The tile's wave draws what is felt: a playing model counts.
            EffectParams fp; fp.ampPct = 100.0; fp.routes[0] = { 0, 1.0 };
            Layer F; F.configureFx(haptics::FxType::Road, fp); F.configureRoad(rp);
            for (int i = 0; i < 4000; ++i) { F.driveRoadSpeed(v); F.step(DT); }
            CHECK(F.fxOutputLevel(static_cast<int>(haptics::FxType::Road)) > 0.0, "road tyre: the felt level counts the model, not only the texture");
        }

        // Suspension model's roughness: the sim's travel plus the road's fine
        // roughness through the corner (the wheel against the body). rough 0
        // = the travel alone, exactly; it rises with speed, stops with the
        // car, reaches the rears a wheelbase later, is rougher on gravel
        // (the short wavelengths only), and a change of surface does not
        // thump, in this model or the tyre model.
        {
            const double dt = 0.0005;
            RoadParams sp; sp.model = 0; sp.rough = 2.0; sp.fullMm = 200.0;   // a big full scale: the raw mm are linear
            auto rough = [&](double speed, double roughX, int surface, int n, std::vector<double>* fl, std::vector<double>* rl) {
                RoadModel m; m.driveGeometry(2.5, 1.6); RoadParams q = sp; q.rough = roughX;
                for (int i = 0; i < n; ++i)
                {
                    for (int w = 0; w < 4; ++w) { m.driveTravel(w, 0.0); m.driveSurface(w, surface); }
                    m.driveSpeed(speed); m.step(dt, q);
                    if (fl) fl->push_back(m.wheelTravelMm(WheelFL));
                    if (rl) rl->push_back(m.wheelTravelMm(WheelRL));
                }
            };
            std::vector<double> none, slow, fast, fastRl, gravel, stopped;
            rough(25.0, 0.0, SurfTarmac, 6000, &none, nullptr);
            rough(8.0,  2.0, SurfTarmac, 8000, &slow, nullptr);
            rough(25.0, 2.0, SurfTarmac, 8000, &fast, &fastRl);
            rough(25.0, 2.0, SurfGravel, 8000, &gravel, nullptr);
            rough(0.0,  2.0, SurfTarmac, 6000, &stopped, nullptr);
            double noneMax = 0.0; for (double x : none) noneMax = std::max(noneMax, std::fabs(x));
            CHECK(noneMax == 0.0, "road suspension: rough x 0 = the sim's travel alone, nothing added");
            CHECK(rms(fast, 3000) > 0.05, "road suspension: the road's roughness moves the suspension at speed");
            CHECK(rms(fast, 3000) > 1.5 * rms(slow, 3000), "road suspension: rougher with speed");
            CHECK(rms(stopped, 2000) < 1e-9, "road suspension: nothing from the road while the car stands still");
            CHECK(rms(gravel, 3000) > 1.5 * rms(fast, 3000), "road suspension: gravel under the tyre is clearly rougher");
            int bestLag = -1; double bestErr = 1e18;
            for (int lag = 150; lag < 250; ++lag)
            { double e = 0.0; for (size_t i = 4000; i < 7900; ++i) e += std::fabs(fastRl[i] - fast[i - lag]); if (e < bestErr) { bestErr = e; bestLag = lag; } }
            approx(bestLag * dt, 2.5 / 25.0, 0.002, "road suspension: the rears meet the fronts' roughness a wheelbase / speed later");

            // Onto gravel at speed: no thump at the change, in either model.
            for (int model : { 0, 1 })
            {
                RoadParams q = sp; q.model = model; q.bodyMm = 200.0;
                RoadModel m; m.driveGeometry(2.5, 1.6);
                double atChange = 0.0, onGravel = 0.0;
                for (int i = 0; i < 16000; ++i)
                {
                    const int s = (i >= 8000) ? SurfGravel : SurfTarmac;
                    for (int w = 0; w < 4; ++w) { m.driveTravel(w, 0.0); m.driveSurface(w, s); }
                    m.driveSpeed(25.0); m.step(dt, q);
                    const double a = std::fabs(m.wheelTravelMm(WheelFL));
                    if (i >= 8000 && i < 8600) atChange = std::max(atChange, a);
                    if (i >= 10000) onGravel = std::max(onGravel, a);
                }
                CHECK(atChange <= 1.5 * onGravel, model == 0 ? "road suspension: onto gravel without a thump"
                                                             : "road tyre: onto gravel without a thump");
            }
        }

        // Tyre model, the sim's road: a 10 mm step under FL lifts the FL
        // body (rough 0: nothing else); a steady climb is not a bump.
        {
            RoadParams rp; rp.model = 1; rp.rough = 0.0; rp.bodyMm = 50.0;
            const double dt = 0.0005;
            RoadModel m; double pkFL = 0.0, pkRR = 0.0;
            for (int i = 0; i < 6000; ++i)
            {
                for (int w = 0; w < 4; ++w) m.driveHeight(w, (w == WheelFL && i >= 2000) ? 10.0 : 0.0);
                m.driveSpeed(20.0); m.step(dt, rp);
                pkFL = std::max(pkFL, std::fabs(m.wheelTravelMm(WheelFL)));
                pkRR = std::max(pkRR, std::fabs(m.wheelTravelMm(WheelRR)));
            }
            CHECK(pkFL > 2.0, "road tyre: a step in the road under FL moves the FL body");
            CHECK(pkRR < 1e-9, "road tyre: ...and nothing at RR");
            RoadModel h; double pkH = 0.0;
            for (int i = 0; i < 20000; ++i)
            {
                for (int w = 0; w < 4; ++w) h.driveHeight(w, 100.0 * i * dt);   // climbing 100 mm/s
                h.driveSpeed(20.0); h.step(dt, rp);
                if (i >= 10000) pkH = std::max(pkH, std::fabs(h.wheelTravelMm(WheelFL)));
            }
            CHECK(pkH < 0.05, "road tyre: a steady climb is a hill, not a bump");
        }

        // Chassis model: the body's heave acceleration integrated twice above
        // cut hz. A 6 Hz, 2 m/s^2 heave is 2000 / (2 pi 6)^2 = 1.41 mm, less
        // the filters' share at 6 Hz (0.986 x 0.949^2 x 0.972 = 0.863).
        {
            RoadParams rp; rp.model = 2; rp.bodyMm = 50.0; rp.hpHz = 2.0;
            const double dt = 0.0005, w6 = 2.0 * PI * 6.0;
            RoadModel m; double pk = 0.0, pkRR = 0.0;
            for (int i = 0; i < 12000; ++i)
            {
                m.driveChassis(2.0 * std::sin(w6 * i * dt), 0.0, 0.0); m.step(dt, rp);
                if (i > 6000) { pk = std::max(pk, std::fabs(m.wheelTravelMm(WheelFL))); pkRR = std::max(pkRR, std::fabs(m.wheelTravelMm(WheelRR))); }
            }
            approx(pk, 2000.0 / (w6 * w6) * 0.863, 0.06, "road chassis: heave acceleration integrates to the body's movement");
            approx(pkRR, pk, 1e-9, "road chassis: signs not learned yet = heave only, every corner the same");

            // Which way the sender's roll and pitch turn, from the suspension
            // (RoadChassisSigns.h; compression positive, the protocol). What
            // is checked each time is the truth, whatever the convention:
            // the model's left corners rise when the body's left side does,
            // its front corners when the nose does (the sums over the last
            // two seconds are positive).
            struct Seen { double apartLR = 0.0, withLR = 0.0, withFB = 0.0; };
            // A body on a flat road (heave 5 Hz, roll 4 Hz, pitch 3.3 Hz):
            // each corner of it moves exactly against its spring.
            auto flat = [&](RoadModel& c, double rollSign, double pitchSign, double secs, double kmh = 100.0, bool byVelocity = false) {
                RoadParams cp = rp; Seen s;
                const double w5 = 2.0 * PI * 5.0, w4 = 2.0 * PI * 4.0, w3 = 2.0 * PI * 3.3;
                const int N = static_cast<int>(secs / dt);
                for (int i = 0; i < N; ++i)
                {
                    const double t = i * dt;
                    const double z = 1.0 * std::sin(w5 * t);                    // body heave, mm
                    const double r = 0.3 * std::sin(w4 * t);                    // body roll, deg, left up
                    const double q = 0.2 * std::sin(w3 * t);                    // body pitch, deg, nose up
                    const double side = r * PI / 180.0 * 800.0;                 // the left corners up, mm
                    const double end  = q * PI / 180.0 * 1350.0;                // the front corners up, mm
                    const double body[4] = { z + side + end, z - side + end, z + side - end, z - side - end };   // FL FR RL RR
                    if (byVelocity)
                    {
                        // The same body as a sender of suspension velocity has it (mm/s, compressing positive).
                        const double dz = w5 * std::cos(w5 * t), dside = 0.3 * w4 * std::cos(w4 * t) * PI / 180.0 * 800.0,
                                     dend = 0.2 * w3 * std::cos(w3 * t) * PI / 180.0 * 1350.0;
                        const double dbody[4] = { dz + dside + dend, dz - dside + dend, dz + dside - dend, dz - dside - dend };
                        for (int w = 0; w < 4; ++w) c.drive(w, -dbody[w]);
                    }
                    else for (int w = 0; w < 4; ++w) c.driveTravel(w, -body[w]);
                    c.driveChassis(-w5 * w5 * z / 1000.0, pitchSign * q, rollSign * r);
                    if (kmh >= 0.0) c.driveSpeed(kmh / 3.6);
                    c.step(dt, cp);
                    if (i >= N - 4000)
                    {
                        const double lr = c.wheelTravelMm(WheelFL) - c.wheelTravelMm(WheelFR), fb = c.wheelTravelMm(WheelFL) - c.wheelTravelMm(WheelRL);
                        s.apartLR = std::max(s.apartLR, std::fabs(lr)); s.withLR += lr * side; s.withFB += fb * end;
                    }
                }
                return s; };
            {
                RoadModel c;
                Seen s = flat(c, 1.0, 1.0, 12.0);
                CHECK(c.learnedRollSign() == 0 && c.learnedPitchSign() == 0 && s.apartLR < 1e-9,
                      "road chassis: no sign before 20 s of evidence (heave only, the corners together)");
                s = flat(c, 1.0, 1.0, 13.0);
                CHECK(c.learnedRollSign() == 1 && c.learnedPitchSign() == 1, "road chassis: left-up roll and nose-up pitch are learned as such");
                CHECK(s.apartLR > 2.0 && s.withLR > 0.0 && s.withFB > 0.0,
                      "road chassis: once learned, the corners move with the body's own (left with left, front with front)");
                // A sign stands against a stretch that says otherwise (20 s
                // against the 25 behind it: the mean of the two is under the
                // 0.1 that would turn it)...
                flat(c, -1.0, 1.0, 20.0);
                CHECK(c.learnedRollSign() == 1 && c.learnedPitchSign() == 1,
                      "road chassis: a sign once taken stands against 20 s that say otherwise (the old one turned round within seconds)");
                // ...and turns round only when the whole drive says so.
                flat(c, -1.0, 1.0, 45.0);
                CHECK(c.learnedRollSign() == -1 && c.learnedPitchSign() == 1, "road chassis: ...and turns round once the whole drive says so");
                c.clear();
                CHECK(c.learnedRollSign() == -1 && c.learnedPitchSign() == 1, "road chassis: the signs are the sender's convention: a clear (amp 0, an e-stop) keeps them");
                c.forgetSigns();
                CHECK(c.learnedRollSign() == 0 && c.learnedPitchSign() == 0, "road chassis: another game: found again");
            }
            {
                RoadModel c; const Seen s = flat(c, -1.0, -1.0, 25.0);
                CHECK(c.learnedRollSign() == -1 && c.learnedPitchSign() == -1 && s.withLR > 0.0 && s.withFB > 0.0,
                      "road chassis: a sender whose roll is right-up and pitch nose-down positive is turned round");
            }
            // Evidence only from a car that rolls: standing, crawling or with
            // no road speed sent it says nothing, however long (and a wrong
            // way round fed in there does not count against the driving).
            {
                RoadModel c;
                flat(c, -1.0, -1.0, 30.0, 0.0); flat(c, -1.0, -1.0, 30.0, 20.0); flat(c, -1.0, -1.0, 30.0, -1.0);
                CHECK(c.learnedRollSign() == 0 && c.learnedPitchSign() == 0 && c.chassisSigns().rollSec() == 0.0 && c.chassisSigns().pitchSec() == 0.0,
                      "road chassis: no evidence from a car standing, crawling or with no road speed sent");
                flat(c, 1.0, 1.0, 25.0);
                CHECK(c.learnedRollSign() == 1 && c.learnedPitchSign() == 1, "road chassis: ...and the driving is then learned as it is");
            }
            // A pitch that is not sent (0) takes no sign, however long: the
            // roll is learned, the pitch term stays out. (A threshold of 0
            // would take +1 from no evidence at all.)
            {
                RoadModel c; flat(c, 1.0, 0.0, 60.0);
                CHECK(c.learnedRollSign() == 1 && c.learnedPitchSign() == 0 && c.chassisSigns().pitchSec() == 0.0 && c.chassisSigns().rollSec() > 59.0,
                      "road chassis: a pitch that is not sent takes no sign, and counts for no seconds");
            }
            // A roll that has nothing to do with the suspension (it moves at
            // 4 Hz, the sides at 5.5 Hz, a minute of both) takes no sign:
            // the correlation has to be there, not just the seconds.
            {
                RoadModel c; RoadParams cp = rp;
                for (int i = 0; i < static_cast<int>(60.0 / dt); ++i)
                {
                    const double side = 2.0 * std::sin(2.0 * PI * 5.5 * i * dt);
                    c.driveTravel(WheelFL, -side); c.driveTravel(WheelRL, -side); c.driveTravel(WheelFR, side); c.driveTravel(WheelRR, side);
                    c.driveChassis(0.0, 0.0, 0.3 * std::sin(2.0 * PI * 4.0 * i * dt)); c.driveSpeed(100.0 / 3.6); c.step(dt, cp);
                }
                CHECK(c.chassisSigns().rollSec() > 55.0 && std::fabs(c.chassisSigns().rollCorr()) < 0.05 && c.learnedRollSign() == 0,
                      "road chassis: a roll that has nothing to do with the suspension takes no sign");
            }
            // Seconds count only while both sides move: 3 s of driving, then
            // everything held as it was for a minute at speed (a sender
            // repeating its last frame): no sign from 3 s of evidence.
            {
                RoadModel c; RoadParams cp = rp; flat(c, 1.0, 1.0, 3.0);
                for (int i = 0; i < static_cast<int>(60.0 / dt); ++i)
                {
                    for (int w = 0; w < 4; ++w) c.driveTravel(w, 0.4);
                    c.driveChassis(0.0, 0.1, 0.1); c.driveSpeed(100.0 / 3.6); c.step(dt, cp);
                }
                CHECK(c.learnedRollSign() == 0 && c.learnedPitchSign() == 0 && c.chassisSigns().rollSec() < 6.0,
                      "road chassis: values held for a minute count for no evidence (3 s of driving took a sign)");
            }
            // Each 2 s stretch counts once, whatever its size: a violent
            // moment the wrong way round (the roll and the sides thirty
            // times their usual size for 4 s, a rollover) is two stretches
            // against the twelve before it, and the sign stands. Summed by
            // size it outweighed the whole drive nine hundred times over.
            {
                RoadModel c; RoadParams cp = rp; flat(c, 1.0, 1.0, 25.0);
                for (int i = 0; i < static_cast<int>(4.0 / dt); ++i)
                {
                    const double r = 9.0 * std::sin(2.0 * PI * 4.0 * i * dt), side = r * PI / 180.0 * 800.0;
                    c.driveTravel(WheelFL, side); c.driveTravel(WheelRL, side); c.driveTravel(WheelFR, -side); c.driveTravel(WheelRR, -side);
                    c.driveChassis(0.0, 0.0, r); c.driveSpeed(100.0 / 3.6); c.step(dt, cp);
                }
                std::printf("  road chassis: 25 s of driving then a 4 s rollover the wrong way: roll evidence %.2f over %.0f s\n", c.chassisSigns().rollCorr(), c.chassisSigns().rollSec());
                CHECK(c.learnedRollSign() == 1 && c.chassisSigns().rollCorr() < -0.5, "road chassis: one violent moment does not outweigh the drive");
            }
            // A sender of suspension velocity (Automobilista 2): the same,
            // from the velocity added up. And one that goes from travel to
            // velocity with no gap between is followed (its compression
            // stood still at the last travel).
            {
                RoadModel c; const Seen s = flat(c, -1.0, 1.0, 25.0, 100.0, true);
                CHECK(c.learnedRollSign() == -1 && c.learnedPitchSign() == 1 && s.withLR > 0.0 && s.withFB > 0.0,
                      "road chassis: learned from suspension velocity as from travel");
                RoadModel d; flat(d, 1.0, 1.0, 5.0); flat(d, 1.0, 1.0, 25.0, 100.0, true);
                CHECK(d.learnedRollSign() == 1 && d.learnedPitchSign() == 1 && d.chassisSigns().rollSec() > 29.0,
                      "road chassis: a sender going from travel to velocity is followed");
            }
            // Another model run in between: the chassis model starts afresh
            // when it comes back. The roll has moved 20 degrees meanwhile;
            // stepped onto the old filter state that was a jolt of some 280
            // mm between the sides (and evidence for a sign).
            {
                RoadModel c; flat(c, 1.0, 1.0, 25.0);
                RoadParams other = rp; other.model = 0.0;
                for (int i = 0; i < 2000; ++i)
                {
                    for (int w = 0; w < 4; ++w) c.driveTravel(w, 0.0);
                    c.driveChassis(0.0, 0.0, 20.0); c.driveSpeed(100.0 / 3.6); c.step(dt, other);
                }
                const double secBefore = c.chassisSigns().rollSec(); double jolt = 0.0;
                for (int i = 0; i < 2000; ++i)
                {
                    for (int w = 0; w < 4; ++w) c.driveTravel(w, 0.0);
                    c.driveChassis(0.0, 0.0, 20.0); c.driveSpeed(100.0 / 3.6); c.step(dt, rp);
                    jolt = std::max(jolt, std::fabs(c.wheelTravelMm(WheelFL) - c.wheelTravelMm(WheelFR)));
                }
                CHECK(jolt < 1.0, "road chassis: back from another model, no jolt from the roll that moved meanwhile");
                // (the roll coming back from its 20 degrees is one rough stretch of the fourteen)
                flat(c, 1.0, 1.0, 2.5);
                CHECK(c.learnedRollSign() == 1 && c.chassisSigns().rollSec() > secBefore + 1.5 && c.chassisSigns().rollCorr() < -0.8,
                      "road chassis: ...the signs kept, the evidence going on");
            }
            // In the air (any tyre off the ground) nothing counts as evidence.
            {
                RoadModel c; RoadParams cp = rp;
                for (int i = 0; i < static_cast<int>(30.0 / dt); ++i)
                {
                    const double side = 0.3 * std::sin(2.0 * PI * 4.0 * i * dt) * PI / 180.0 * 800.0;
                    c.driveTravel(WheelFL, -side); c.driveTravel(WheelRL, -side); c.driveTravel(WheelFR, side); c.driveTravel(WheelRR, side);
                    c.driveGround(WheelRR, 0.0);
                    c.driveChassis(0.0, 0.0, 0.3 * std::sin(2.0 * PI * 4.0 * i * dt)); c.driveSpeed(100.0 / 3.6); c.step(dt, cp);
                }
                CHECK(c.learnedRollSign() == 0 && c.chassisSigns().rollSec() < 0.1, "road chassis: no evidence with a tyre in the air");
            }
            // A route on several wheels in the chassis model: the body at
            // the middle. Every corner pushes with the same heave, so all
            // plays as one corner pushes; in its movement the roll cancels
            // on an axle and on all, the pitch on all.
            {
                RoadModel c; flat(c, 1.0, 1.0, 25.0);
                RoadParams cp = rp; double errForce = 0.0, errAll = 0.0, errFront = 0.0, force = 0.0, apart = 0.0;
                const double w5 = 2.0 * PI * 5.0, w4 = 2.0 * PI * 4.0, w3 = 2.0 * PI * 3.3;
                for (int i = 0; i < 8000; ++i)
                {
                    const double t = 25.0 + i * dt;
                    const double z = 1.0 * std::sin(w5 * t), r = 0.3 * std::sin(w4 * t), q2 = 0.2 * std::sin(w3 * t);
                    const double side = r * PI / 180.0 * 800.0, end = q2 * PI / 180.0 * 1350.0;
                    const double body[4] = { z + side + end, z - side + end, z + side - end, z - side - end };
                    for (int w = 0; w < 4; ++w) c.driveTravel(w, -body[w]);
                    c.driveChassis(-w5 * w5 * z / 1000.0, q2, r); c.driveSpeed(100.0 / 3.6); c.step(dt, cp);
                    if (i < 4000) continue;
                    const haptics::RoadOut fl = c.outputFor(Part::FL), fr = c.outputFor(Part::FR), rl = c.outputFor(Part::RL), rr = c.outputFor(Part::RR);
                    const haptics::RoadOut a = c.outputFor(Part::All), f = c.outputFor(Part::Front);
                    force    = std::max(force, std::fabs(fl.force));
                    apart    = std::max(apart, std::fabs(fl.pos - rr.pos));
                    errForce = std::max(errForce, std::max(std::fabs(a.force - fl.force), std::fabs(f.force - fl.force)));
                    errAll   = std::max(errAll,   std::fabs(a.pos - 0.25 * (fl.pos + fr.pos + rl.pos + rr.pos)));
                    errFront = std::max(errFront, std::fabs(f.pos - 0.5 * (fl.pos + fr.pos)));
                }
                CHECK(force > 0.001 && apart > 0.01, "road chassis part: the corners push and move apart");
                CHECK(errForce < 1e-12, "road chassis part: all and front push as one corner does (not twice as hard)");
                CHECK(errAll < 1e-12 && errFront < 1e-12, "road chassis part: all and front move as the middle of their corners");
            }
            // A body driven over bumps through its springs and dampers, left
            // and right over different bumps: the compression then leads the
            // body's movement by up to a quarter cycle (the old learner read
            // the suspension's polarity backwards here and played the roll
            // upside down). Lightly and heavily damped.
            auto bumps = [&](RoadModel& c, double zeta, double rollSign, double secs) {
                RoadParams cp = rp; Seen s;
                const double w1 = 2.0 * PI * 3.0;   // the body's bounce
                const double fL[3] = { 4.0, 5.7, 8.1 }, fR[3] = { 4.6, 6.4, 9.0 };
                const int N = static_cast<int>(secs / dt);
                for (int i = 0; i < N; ++i)
                {
                    const double t = i * dt;
                    double d[2] = { 0.0, 0.0 }, z[2] = { 0.0, 0.0 }, a[2] = { 0.0, 0.0 };   // compression, body movement, body acceleration; left, right
                    for (int side = 0; side < 2; ++side)
                        for (int k = 0; k < 3; ++k)
                        {
                            const double w = 2.0 * PI * (side == 0 ? fL[k] : fR[k]), th = w * t + 0.7 * k + side;
                            d[side] += 2.0 * std::sin(th);
                            z[side] += -(w1 * w1 / (w * w)) * 2.0 * std::sin(th) - (2.0 * zeta * w1 / w) * 2.0 * std::cos(th);
                            a[side] += w1 * w1 * 2.0 * std::sin(th) + 2.0 * zeta * w1 * w * 2.0 * std::cos(th);
                        }
                    const double rollDeg = (z[0] - z[1]) / 1600.0 * 180.0 / PI;   // left up
                    c.driveTravel(WheelFL, d[0]); c.driveTravel(WheelRL, d[0]); c.driveTravel(WheelFR, d[1]); c.driveTravel(WheelRR, d[1]);
                    c.driveChassis(0.5 * (a[0] + a[1]) / 1000.0, 0.0, rollSign * rollDeg);
                    c.driveSpeed(100.0 / 3.6);
                    c.step(dt, cp);
                    if (i >= N - 4000) s.withLR += (c.wheelTravelMm(WheelFL) - c.wheelTravelMm(WheelFR)) * (z[0] - z[1]);
                }
                return s; };
            for (const double zeta : { 0.3, 0.7 })
            {
                RoadModel c; Seen s = bumps(c, zeta, 1.0, 30.0);
                std::printf("  road chassis: over bumps, damping %.1f: roll against the suspension %.2f over %.0f s, sign %d\n", zeta, c.chassisSigns().rollCorr(), c.chassisSigns().rollSec(), c.learnedRollSign());
                CHECK(c.learnedRollSign() == 1 && s.withLR > 0.0, "road chassis: over bumps (spring and damper) a left-up roll is learned as such");
                RoadModel o; s = bumps(o, zeta, -1.0, 30.0);
                CHECK(o.learnedRollSign() == -1 && s.withLR > 0.0, "road chassis: ...and a right-up one turned round");
            }
            // Through the layer: another game forgets the signs.
            {
                haptics::Layer L;
                EffectParams ep; ep.ampPct = 100.0; ep.routes[0] = { 0, 1.0 };
                L.configureFx(haptics::FxType::Road, ep); L.configureRoad(rp);
                const double w4 = 2.0 * PI * 4.0;
                for (int i = 0; i < static_cast<int>(25.0 / dt); ++i)
                {
                    const double side = 0.3 * std::sin(w4 * i * dt) * PI / 180.0 * 800.0;
                    L.driveRoadTravel(WheelFL, -side); L.driveRoadTravel(WheelRL, -side); L.driveRoadTravel(WheelFR, side); L.driveRoadTravel(WheelRR, side);
                    L.driveChassis(0.0, 0.0, 0.3 * std::sin(w4 * i * dt));
                    L.driveRoadSpeed(100.0 / 3.6);
                    L.step(dt);
                }
                CHECK(L.roadModel().learnedRollSign() == 1, "road chassis: the layer learns the roll's sign");
                L.newCar();
                CHECK(L.roadModel().learnedRollSign() == 1, "road chassis: another car in the same game keeps it");
                L.newGame();
                CHECK(L.roadModel().learnedRollSign() == 0, "road chassis: another game: found again");
            }

            // A real braking dive (1.5 deg building over a quarter second)
            // through the steep cut: the front corner moves a few mm, about
            // half of what the old gentle cut let through, and at the
            // default body mm (12) it stays under the knee.
            {
                RoadModel c; RoadParams cp; cp.model = 2; cp.hpHz = 2.0;   // body mm: the default
                const double w5 = 2.0 * PI * 5.0, w3 = 2.0 * PI * 3.0;
                auto ss = [](double x) { x = std::max(0.0, std::min(1.0, x)); return x * x * (3.0 - 2.0 * x); };
                double pkMm = 0.0, pkPos = 0.0, gentle = 0.0, gPrev = 0.0, gpk = 0.0;
                const double ga = std::exp(-2.0 * PI * cp.hpHz * dt);
                for (int i = 0; i < 52000; ++i)
                {
                    const double t = i * dt;
                    // 22 s learning the signs (heave 5 Hz, pitch 3 Hz, nose down
                    // positive), then the dive at 23 s.
                    const bool learning = t < 22.0;
                    const double z = learning ? 1.0 * std::sin(w5 * t) : 0.0;
                    const double q = learning ? 0.3 * std::sin(w3 * t) : 1.5 * ss((t - 23.0) / 0.25);
                    const double end = q * PI / 180.0 * 1250.0;                  // front corner down, mm
                    const double comp[4] = { -(z - end), -(z - end), -(z + end), -(z + end) };
                    for (int w = 0; w < 4; ++w) c.driveTravel(w, comp[w]);
                    c.driveChassis(learning ? -w5 * w5 * z / 1000.0 : 0.0, q, 0.0);
                    c.driveSpeed(100.0 / 3.6);
                    c.step(dt, cp);
                    if (t > 22.5)
                    {
                        pkMm  = std::max(pkMm, std::fabs(c.wheelTravelMm(WheelFL)));
                        pkPos = std::max(pkPos, std::fabs(c.outputFor(Part::FL).pos));
                        gentle = ga * (gentle + end - gPrev); gPrev = end; gpk = std::max(gpk, std::fabs(gentle));
                    }
                    else gPrev = end;
                }
                std::printf("  chassis braking dive at FL: steep cut %.2f mm (gentle %.2f mm), post %.2f of full\n", pkMm, gpk, pkPos);
                CHECK(pkMm > 1.0 && pkMm < 0.65 * gpk, "road chassis: a braking dive is cut steeply (about half the gentle cut's)");
                CHECK(pkPos < 0.6, "road chassis: at the default body mm the dive stays under the knee");
            }
            // The body's bounce (0.15 g at 1.5 Hz, 0.1 g at 5 Hz, held at
            // 60 Hz) at the default body mm: never past the knee.
            {
                RoadModel c; RoadParams cp; cp.model = 2;
                double held = 0.0, next = 0.0; int past = 0, n = 0;
                for (int i = 0; i < 24000; ++i)
                {
                    const double t = i * dt;
                    if (t >= next) { held = 9.81 + 0.15 * 9.81 * std::sin(2.0 * PI * 1.5 * t) + 0.1 * 9.81 * std::sin(2.0 * PI * 5.0 * t); next += 1.0 / 60.0; }
                    c.driveChassis(held, 0.0, 0.0); c.step(dt, cp);
                    if (t > 3.0) { ++n; if (std::fabs(c.outputFor(Part::FL).pos) > 0.6) ++past; }
                }
                CHECK(past == 0, "road chassis: a body's ordinary bounce sits under the knee at the default body mm");
            }
        }

        // Tyre model at the default body mm (12): over a rough-2 road the
        // body moves several mm, mostly under the knee (at 1 mm it sat at
        // full 80 to 90 % of the time).
        {
            const double dt = 0.0005;
            auto pastKnee = [&](double kmh) {
                RoadParams rp; rp.model = 1;
                RoadModel m; m.driveGeometry(2.5, 1.6); int past = 0, n = 0;
                for (int i = 0; i < 24000; ++i)
                {
                    m.driveSpeed(kmh / 3.6); m.step(dt, rp);
                    if (i > 6000) { ++n; if (std::fabs(m.outputFor(Part::FL).pos) > 0.6) ++past; }
                }
                return 100.0 * past / n; };
            const double k54 = pastKnee(54.0), k108 = pastKnee(108.0);
            std::printf("  road tyre, default body mm, rough 2: past the knee %.1f%% at 54 km/h, %.1f%% at 108 km/h\n", k54, k108);
            CHECK(k54 < 5.0 && k108 < 25.0, "road tyre: at the default body mm the road plays mostly under the knee");
        }

        // The sim's samples joined by straight lines: a 60 Hz staircase
        // becomes a ramp (no jolt at each step) and its rate is known; a
        // 333 Hz feed reads as 333 Hz (its road passes four times finer).
        {
            using haptics::SampleRamp;
            const double dt = 0.0005;
            auto feed = [&](double fs, double& maxStep, double& rate) {
                SampleRamp r; double held = 0.0, next = 0.0, prev = 0.0; maxStep = 0.0;
                for (int i = 0; i < 8000; ++i)
                {
                    const double t = i * dt; bool fresh = false;
                    if (t >= next) { held = 10.0 * std::sin(2.0 * PI * 2.0 * t); next += 1.0 / fs; fresh = true; }
                    const double o = r.step(held, fresh, dt);
                    if (i > 100) maxStep = std::max(maxStep, std::fabs(o - prev));
                    prev = o;
                }
                rate = r.rateHz(); };
            double s60 = 0.0, r60 = 0.0, s333 = 0.0, r333 = 0.0;
            feed(60.0, s60, r60); feed(333.0, s333, r333);
            CHECK(std::fabs(r60 - 60.0) < 3.0 && std::fabs(r333 - 333.0) < 20.0, "road tyre: the sample rate is measured (60 Hz, 333 Hz)");
            CHECK(s60 < 0.1, "road tyre: a 60 Hz staircase (steps up to 2 mm) is joined by a ramp");
        }

        // Kerb: ribs every pitch hum at speed / pitch on a force sink; on
        // and off within a few ms; a post gets a small bump on and off (the
        // ribs' mean height; the car riding up is the motion's), never a held
        // lift; other corners nothing; stronger with speed.
        {
            EffectParams p; p.ampPct = 100.0; p.jitter = 0.0;
            const KerbParams k;   // pitch 25 cm, rib 3, full 10
            const double dt = 0.0005;
            auto run = [&](double speed, std::vector<double>& f, std::vector<double>& pos, std::vector<double>& lvl, double& rr) {
                KerbModel m; rr = 0.0;
                for (int i = 0; i < 6000; ++i)   // 3 s: FL on the kerb from 0.5 to 2.0 s
                {
                    const double t = i * dt;
                    m.driveSpeed(speed);
                    m.drive(WheelFL, (t >= 0.5 && t < 2.0) ? 1.0 : 0.0);
                    m.step(dt, p, k);
                    const RoadOut o = m.outputFor(Part::FL);
                    f.push_back(o.force); pos.push_back(o.pos); lvl.push_back(m.wheelLevel(WheelFL));
                    const RoadOut q = m.outputFor(Part::RR);
                    rr = std::max(rr, std::max(std::fabs(q.force), std::fabs(q.pos)));
                }
            };
            std::vector<double> f, pos, lvl; double rr = 0.0;
            run(20.0, f, pos, lvl, rr);
            int xr = 0; for (size_t i = 1601; i < 3600; ++i) if ((f[i] >= 0.0) != (f[i - 1] >= 0.0)) ++xr;
            approx(xr / 2.0, 20.0 / 0.25, 3.0, "kerb: the ribs hum at speed / pitch (80 Hz at 20 m/s, 25 cm)");
            CHECK(lvl[1020] > 0.99 && lvl[4060] < 1e-9, "kerb: on within 10 ms, off within 30 ms");
            double on = 0.0, mid = 0.0, off = 0.0;
            for (size_t i = 1000; i < 1400; ++i) on  = std::max(on,  pos[i]);
            for (size_t i = 3000; i < 3990; ++i) mid = std::max(mid, std::fabs(pos[i]));
            for (size_t i = 4000; i < 4400; ++i) off = std::min(off, pos[i]);
            CHECK(on > 0.05 && on < 0.3 && off < -0.05, "kerb post: a small bump up as the tyre goes on, one down as it comes off (no step: the motion's)");
            CHECK(mid < 0.3 * on, "kerb post: not a held lift while riding along it");
            CHECK(rr < 1e-9, "kerb: the corners off the kerb carry nothing");
            std::vector<double> fs, ps, ls; double rs = 0.0;
            run(8.0, fs, ps, ls, rs);
            CHECK(rms(f, 1600) > 2.0 * rms(fs, 1600), "kerb: the ribs are stronger at speed");
        }
    }

    // ================= Surface: stones, crunch, studs, puddles =================
    {
        using haptics::SurfaceModel; using haptics::SurfaceParams; using haptics::Part; using haptics::RoadModel;
        using haptics::RoadParams;
        const double dt = 0.0005;
        auto rmsOf = [](const std::vector<double>& v, size_t from)
        { double s = 0.0; size_t n = 0; for (size_t i = from; i < v.size(); ++i) { s += v[i] * v[i]; ++n; } return n ? std::sqrt(s / n) : 0.0; };
        // Run the model on one surface for every wheel; FL's force trace.
        auto runS = [&](SurfaceModel& m, int cls, double wet, double speed, const SurfaceParams& q, int n, std::vector<double>* force) {
            for (int i = 0; i < n; ++i)
            {
                for (int w = 0; w < 4; ++w) { m.driveSurface(w, cls); m.driveWet(w, wet); }
                if (speed >= 0.0) m.driveSpeed(speed);
                m.step(dt, q);
                if (force) force->push_back(m.outputFor(Part::FL).force);
            }
        };
        const SurfaceParams q;   // stones 0.6, 0.35 per m, crunch 0.5, studs off, puddles 0.6, aqua 90, smooth 0.7

        // Stones: so many per metre (the setting), so more with speed; none
        // on tarmac, none at a standstill or once the speed stops arriving.
        {
            SurfaceModel g; runS(g, SurfGravel, 0.0, 20.0, q, 8000, nullptr);       // 4 s at 20 m/s: 80 m
            approx(static_cast<double>(g.stonesStruck(WheelFL)), 0.35 * 80.0, 12.0, "surface stones: 0.35 per metre of gravel under a tyre (the default)");
            SurfaceParams q2 = q; q2.stonesPerM = 2.0;
            SurfaceModel g2; runS(g2, SurfGravel, 0.0, 20.0, q2, 8000, nullptr);
            approx(static_cast<double>(g2.stonesStruck(WheelFL)), 2.0 * 80.0, 40.0, "surface stones: stones per m 2, two per metre");
            SurfaceModel sa; runS(sa, SurfSand, 0.0, 20.0, q2, 8000, nullptr);
            approx(static_cast<double>(sa.stonesStruck(WheelFL)), 0.6 * 80.0, 22.0, "surface stones: sand in proportion (0.3 x gravel's)");
            // Parked: AC Rally sends 0.1 km/h standing still. Under 2 km/h no
            // stones at all; at 2.5 km/h a few.
            SurfaceModel cr; runS(cr, SurfGravel, 0.0, 0.1 / 3.6, q2, 40000, nullptr);   // 20 s
            CHECK(cr.stonesStruck(WheelFL) == 0, "surface stones: none while creeping at 0.1 km/h (a parked car)");
            SurfaceModel cr2; runS(cr2, SurfGravel, 0.0, 1.9 / 3.6, q2, 40000, nullptr);
            CHECK(cr2.stonesStruck(WheelFL) == 0, "surface stones: none under 2 km/h");
            SurfaceModel sl; runS(sl, SurfGravel, 0.0, 2.5 / 3.6, q2, 40000, nullptr);
            CHECK(sl.stonesStruck(WheelFL) > 5, "surface stones: rolling at 2.5 km/h, some");
            // Each stone harder with speed, full from 40 km/h: the energy a
            // stone carries at 5 m/s (18 km/h) about a fifth of one at 20 m/s.
            auto perStone = [&](double speed) {
                SurfaceModel m; std::vector<double> fv; runS(m, SurfGravel, 0.0, speed, q2, 40000, &fv);
                double e = 0.0; for (double x : fv) e += x * x;
                return e / std::max<uint64_t>(1, m.stonesStruck(WheelFL));
            };
            const double eSlow = perStone(5.0), eFast = perStone(20.0);
            std::printf("  surface stones: energy per stone at 18 km/h %.2f of one at 72 km/h\n", eSlow / eFast);
            CHECK(eSlow < 0.35 * eFast && eSlow > 0.08 * eFast, "surface stones: a stone at 18 km/h about a fifth the energy of one at 72 (strength rising to 40 km/h)");
            SurfaceModel s; runS(s, SurfGravel, 0.0, 5.0, q, 8000, nullptr);
            CHECK(s.stonesStruck(WheelFL) < g.stonesStruck(WheelFL) / 2, "surface stones: fewer at walking pace");
            SurfaceModel t; std::vector<double> ft; runS(t, SurfTarmac, 0.0, 20.0, q, 4000, &ft);
            CHECK(t.stonesStruck(WheelFL) == 0 && rmsOf(ft, 0) == 0.0, "surface: dry tarmac has nothing for this tile");
            SurfaceModel u; runS(u, SurfGravel, 0.0, -1.0, q, 4000, nullptr);
            CHECK(u.stonesStruck(WheelFL) == 0, "surface stones: no speed arriving, no stones");
            SurfaceModel z; std::vector<double> fz; SurfaceParams q0 = q; q0.stones = 0.0;
            runS(z, SurfGravel, 0.0, 20.0, q0, 4000, &fz);
            CHECK(rmsOf(fz, 0) < 0.05, "surface stones: stones x 0, (almost) nothing on gravel");
        }
        // tick hz: the pitch the stones ring around on a shaker or belt.
        // Each stone's own pitch (stoneHz) across the spread; the model
        // plays it; a post is not affected; a slow loop holds a high pitch
        // down. The figures are the ones the help text quotes.
        {
            // The default is where the stones always rang: 60 to 110 Hz, to
            // the bit, at every loop rate the config allows (100 Hz to 4 kHz):
            // the loop hold below never touches a pitch that was not raised.
            bool same = true;
            for (double r : { 0.0, 0.125, 0.37, 0.5, 0.93, 1.0 })
                for (double d : { 1.0 / 100.0, 1.0 / 250.0, 1.0 / 400.0, 1.0 / 500.0, 1.0 / 1000.0, 1.0 / 2000.0, 1.0 / 4000.0 })
                    same = same && SurfaceModel::stoneHz(85.0, r, d) == 60.0 + (110.0 - 60.0) * r;
            CHECK(same, "surface tick hz: at 85 a stone rings where it always did (60 to 110 Hz), bit for bit, at 100 Hz to 4 kHz loops");
            approx(SurfaceModel::stoneHz(40.0, 0.5, 1.0 / 250.0), 40.0, 0.01, "surface tick hz: a pitch under the default is never held");
            approx(SurfaceModel::stoneHz(200.0, 0.5, 1.0 / 250.0), 85.0, 0.01, "surface tick hz: on a loop too slow for any more, a raised pitch stays at the default, not under it");
            CHECK(SurfaceParams().tickHz == 85.0, "surface tick hz: the default is 85");
            // The spread around another pitch: 0.7 to 1.3 times it.
            approx(SurfaceModel::stoneHz(200.0, 0.0, dt) / 200.0, 0.7, 0.01, "surface tick hz: the lowest stone at 0.7 of the pitch");
            approx(SurfaceModel::stoneHz(200.0, 1.0, dt) / 200.0, 1.3, 0.01, "surface tick hz: the highest at 1.3 of it");
            approx(SurfaceModel::stoneHz(200.0, 0.5, dt), 200.0, 0.01, "surface tick hz: the middle stone at the pitch itself");
            // A slow loop: the whole spread under a quarter of the loop rate.
            approx(SurfaceModel::stoneHz(250.0, 1.0, 1.0 / 500.0), 125.0, 0.01, "surface tick hz: at a 500 Hz loop the highest stone is held to 125 Hz");
            approx(SurfaceModel::stoneHz(250.0, 0.5, 1.0 / 500.0), 96.6, 0.1, "surface tick hz: ...and the pitch to about 97");
            approx(SurfaceModel::stoneHz(250.0, 0.5, 1.0 / 2000.0), 250.0, 0.01, "surface tick hz: at 2 kHz a pitch of 250 is not held");
            CHECK(SurfaceModel::stoneHz(std::nan(""), 0.5, dt) == 85.0, "surface tick hz: not a number rings at the default");
            CHECK(SurfaceModel::stoneHz(1.0e9, 1.0, 1.0e-6) <= 400.0 * 110.0 / 85.0 + 1e-9
                  && SurfaceModel::stoneHz(-5.0, 0.0, dt) >= 20.0 * 60.0 / 85.0 - 1e-9,
                  "surface tick hz: an absurd pitch stays inside what the model will ring at");

            // The model plays it: the share of the force's energy above
            // 130 Hz, at 85 and at 200. Force and post position of FL.
            auto runBoth = [&](const SurfaceParams& p, std::vector<double>& force, std::vector<double>& pos, uint64_t& struck) {
                SurfaceModel m;
                for (int i = 0; i < 20000; ++i)   // 10 s at 20 m/s
                {
                    for (int w = 0; w < 4; ++w) { m.driveSurface(w, SurfGravel); m.driveWet(w, 0.0); }
                    m.driveSpeed(20.0);
                    m.step(dt, p);
                    const SurfaceModel::Out o = m.outputFor(Part::FL);
                    force.push_back(o.force); pos.push_back(o.pos);
                }
                struck = m.stonesStruck(WheelFL);
            };
            auto shareAbove = [&](const std::vector<double>& v, double splitHz) {
                double below = 0.0, above = 0.0;
                for (double f = 10.0; f <= 500.0; f += 10.0)
                {
                    double re = 0.0, im = 0.0;
                    for (size_t i = 0; i < v.size(); ++i)
                    { const double ph = 2.0 * 3.14159265358979323846 * f * static_cast<double>(i) * dt; re += v[i] * std::cos(ph); im += v[i] * std::sin(ph); }
                    ((f > splitHz) ? above : below) += re * re + im * im;
                }
                return above / std::max(1e-30, above + below);
            };
            SurfaceParams ql = q; ql.stonesPerM = 0.3;
            SurfaceParams qh = ql; qh.tickHz = 200.0;
            std::vector<double> fl, pl, fh, ph; uint64_t nl = 0, nh = 0;
            runBoth(ql, fl, pl, nl); runBoth(qh, fh, ph, nh);
            const double sl = shareAbove(fl, 130.0), sh = shareAbove(fh, 130.0);
            std::printf("  surface tick hz: share of a stone's energy above 130 Hz: %.2f at 85, %.2f at 200\n", sl, sh);
            CHECK(sl < 0.25, "surface tick hz: at 85 nearly all of a stone's energy sits under 130 Hz (a thump)");
            CHECK(sh > 0.60, "surface tick hz: at 200 most of it sits above 130 Hz (a tick)");
            CHECK(nl > 20 && nl == nh, "surface tick hz: the same stones are struck, only their pitch moves");
            CHECK(pl == ph, "surface tick hz: what a post is told is the same, sample for sample");

            // The loop hold through the model itself: a 500 Hz loop asked for
            // 250 plays exactly what it plays when asked for the pitch whose
            // highest stone is a quarter of the loop rate (125 Hz, so a
            // pitch of 125 x 85 / 110, about 97), and not what it plays
            // asked for 97 on a loop fast enough for 250. (A share of
            // energy does not tell these apart: a 500 Hz loop cannot draw
            // 176 to 323 Hz, most of it folds away.)
            const double dtSlow = 1.0 / 500.0;
            auto runSlow = [&](double pitch, std::vector<double>& force) {
                SurfaceParams p = ql; p.tickHz = pitch;
                SurfaceModel m;
                for (int i = 0; i < 5000; ++i)   // 10 s at 20 m/s
                {
                    for (int w = 0; w < 4; ++w) { m.driveSurface(w, SurfGravel); m.driveWet(w, 0.0); }
                    m.driveSpeed(20.0);
                    m.step(dtSlow, p);
                    force.push_back(m.outputFor(Part::FL).force);
                }
                return m.stonesStruck(WheelFL);
            };
            auto maxDiff = [](const std::vector<double>& a, const std::vector<double>& b) {
                double d = 0.0;
                for (size_t i = 0; i < a.size() && i < b.size(); ++i) d = std::max(d, std::fabs(a[i] - b[i]));
                return d;
            };
            std::vector<double> fAsked, fHeld, fLower;
            const uint64_t nAsked = runSlow(250.0, fAsked);
            runSlow(125.0 * 85.0 / 110.0, fHeld);
            runSlow(150.0, fLower);
            double peak = 0.0; for (double x : fAsked) peak = std::max(peak, std::fabs(x));
            std::printf("  surface tick hz: 500 Hz loop, asked 250 against asked 97: largest difference %.2e of a peak of %.2f\n", maxDiff(fAsked, fHeld), peak);
            CHECK(nAsked > 20 && peak > 0.1 && maxDiff(fAsked, fHeld) < 1e-6 * peak,
                  "surface tick hz: through the model, a 500 Hz loop asked for 250 plays the pitch whose highest stone is a quarter of the loop rate");
            CHECK(maxDiff(fAsked, fLower) < 1e-6 * peak, "surface tick hz: ...as it does asked for 150: every pitch past the hold is the same on that loop");
        }
        // Crunch on snow, studs on ice.
        {
            SurfaceModel sn; std::vector<double> fs; runS(sn, SurfSnow, 0.0, 20.0, q, 6000, &fs);
            CHECK(rmsOf(fs, 2000) > 0.03, "surface crunch: snow crunches under the tread");
            SurfaceParams qs = q; qs.studs = 1.0;
            SurfaceModel ice; std::vector<double> fi; runS(ice, SurfIce, 0.0, 20.0, q, 4000, &fi);
            SurfaceModel st;  std::vector<double> fst; runS(st, SurfIce, 0.0, 20.0, qs, 4000, &fst);
            CHECK(rmsOf(fi, 0) == 0.0, "surface: ice without studs is silent here");
            CHECK(rmsOf(fst, 1000) > 0.1, "surface studs: studded tyres buzz on ice");
        }
        // Puddles: laid out along the road, the same puddle every pass; a
        // dry road has none; wet, about a third of the road.
        {
            int wetCells = 0, n = 0;
            for (double x = 0.0; x < 2000.0; x += 0.1, ++n)
            {
                if (SurfaceModel::puddleDepth(0, x, 1.0) > 0.0) ++wetCells;
                if (SurfaceModel::puddleDepth(0, x, 0.0) > 0.0) { wetCells = -100000; break; }
            }
            const double cover = static_cast<double>(wetCells) / n;
            CHECK(cover > 0.15 && cover < 0.5, "surface puddles: a wet road is puddled about a third of the way");
            CHECK(SurfaceModel::puddleDepth(1, 123.4, 0.8) == SurfaceModel::puddleDepth(1, 123.4, 0.8), "surface puddles: the same puddle every pass");

            // The rears meet a puddle a wheelbase after the fronts.
            SurfaceModel m; m.driveGeometry(2.5);
            std::vector<double> wf, wr;
            for (int i = 0; i < 12000; ++i)
            {
                for (int w = 0; w < 4; ++w) { m.driveSurface(w, SurfTarmac); m.driveWet(w, 1.0); }
                m.driveSpeed(20.0); m.step(dt, q);
                wf.push_back(m.water(WheelFL)); wr.push_back(m.water(WheelRL));
            }
            int bestLag = -1; double bestErr = 1e18;
            for (int lag = 200; lag < 300; ++lag)
            { double e = 0.0; for (size_t i = 6000; i < 11900; ++i) e += std::fabs(wr[i] - wf[i - lag]); if (e < bestErr) { bestErr = e; bestLag = lag; } }
            approx(bestLag * dt, 2.5 / 20.0, 0.002, "surface puddles: the rears meet the fronts' puddles a wheelbase later");

            // Into a puddle the water drags (a tug); none with puddle x 0.
            SurfaceModel a; std::vector<double> fa; runS(a, SurfTarmac, 1.0, 20.0, q, 8000, &fa);
            SurfaceParams qn = q; qn.puddles = 0.0;
            SurfaceModel b; std::vector<double> fb; runS(b, SurfTarmac, 1.0, 20.0, qn, 8000, &fb);
            double minA = 0.0; for (double x : fa) minA = std::min(minA, x);
            CHECK(minA < -0.1 && rmsOf(fb, 0) == 0.0, "surface puddles: a tug as a tyre enters a puddle at speed; none at puddle x 0");

            // Aquaplaning: above aqua km/h in deep water the tyre floats, at
            // a slow pace it never does.
            auto floated = [&](double speed) {
                SurfaceModel f; double most = 0.0;
                for (int i = 0; i < 16000; ++i)
                {
                    for (int w = 0; w < 4; ++w) { f.driveSurface(w, SurfTarmac); f.driveWet(w, 1.0); }
                    f.driveSpeed(speed); f.step(dt, q);
                    most = std::max(most, f.floating(WheelFL));
                }
                return most; };
            CHECK(floated(32.0) > 0.99, "surface aquaplaning: at 115 km/h a deep puddle floats the tyre");
            CHECK(floated(15.0) == 0.0, "surface aquaplaning: at 54 km/h it never does");
        }
        // The Road tile's roughness follows the surface: ice glassy, water
        // smoothing the texture, a floating tyre with no road under it.
        {
            RoadParams rp; rp.model = 0; rp.rough = 2.0; rp.fullMm = 200.0;
            auto travel = [&](int cls, double water, double floating) {
                RoadModel m; m.driveGeometry(2.5, 1.6); std::vector<double> v;
                for (int i = 0; i < 8000; ++i)
                {
                    for (int w = 0; w < 4; ++w) { m.driveTravel(w, 0.0); m.driveSurface(w, cls); m.driveWater(w, water, floating); }
                    m.driveSpeed(25.0); m.step(dt, rp);
                    v.push_back(m.wheelTravelMm(WheelFL));
                }
                return rmsOf(v, 3000); };
            const double tar = travel(SurfTarmac, 0.0, 0.0);
            CHECK(travel(SurfIce, 0.0, 0.0) < 0.6 * tar, "road surface: ice is smoother than tarmac");
            CHECK(travel(SurfTarmac, 1.0, 0.0) < tar, "road surface: standing water smooths the texture");
            CHECK(travel(SurfTarmac, 1.0, 1.0) < 0.05 * tar, "road surface: a floating tyre has no road under it");
        }
        // A tyre in the air: no roughness through its corner, no stones; the
        // other corners carry on; back on the ground it picks the road up.
        {
            RoadParams rp; rp.model = 0; rp.rough = 2.0; rp.fullMm = 200.0;
            RoadModel m; m.driveGeometry(2.5, 1.6);
            SurfaceModel s; const SurfaceParams sq;
            std::vector<double> fl, fr;
            uint64_t stonesAir = 0;
            for (int i = 0; i < 12000; ++i)
            {
                const bool air = (i >= 4000 && i < 8000);   // FL airborne from 2 s to 4 s
                for (int w = 0; w < 4; ++w)
                {
                    m.driveTravel(w, 0.0); m.driveSurface(w, SurfTarmac);
                    s.driveSurface(w, SurfGravel); s.driveWet(w, 0.0);
                }
                if (air) { m.driveGround(WheelFL, 0.0); s.driveGround(WheelFL, 0.0); }
                m.driveSpeed(25.0); m.step(dt, rp);
                s.driveSpeed(25.0);
                const uint64_t before = s.stonesStruck(WheelFL);
                s.step(dt, sq);
                if (air && i > 4100) stonesAir += s.stonesStruck(WheelFL) - before;
                fl.push_back(m.wheelTravelMm(WheelFL)); fr.push_back(m.wheelTravelMm(WheelFR));
            }
            auto win = [&](const std::vector<double>& v, size_t a, size_t b) { std::vector<double> x(v.begin() + static_cast<long>(a), v.begin() + static_cast<long>(b)); return rmsOf(x, 0); };
            const double flGround = win(fl, 1000, 4000), flAir = win(fl, 5500, 8000), flBack = win(fl, 9000, 12000);
            CHECK(flAir < 0.05 * flGround, "road airborne: a tyre in the air has no road through its corner");
            CHECK(win(fr, 5500, 8000) > 0.5 * flGround, "road airborne: the corners on the ground carry on");
            CHECK(flBack > 0.5 * flGround, "road airborne: back on the ground the road returns");
            CHECK(stonesAir == 0 && s.stonesStruck(WheelFR) > 20, "surface airborne: no stones under a tyre in the air (the grounded one strikes them)");
        }
    }

    // ================= Wheels: out of round, flat spots, brake judder =================
    {
        using haptics::WheelsModel; using haptics::WheelsParams; using haptics::RoadParams; using haptics::Part;
        const double dt = 0.0005;
        const RoadParams rp;   // body 3 Hz, hop 16 Hz, damping 0.3, cut 2 Hz
        auto rmsOf = [](const std::vector<double>& v, size_t from)
        { double s = 0.0; size_t n = 0; for (size_t i = from; i < v.size(); ++i) { s += v[i] * v[i]; ++n; } return n ? std::sqrt(s / n) : 0.0; };
        // Roll every wheel at speed x (1 + spread[w]), brake b; a part's force trace.
        auto roll = [&](WheelsModel& m, const WheelsParams& q, double speed, const double spread[4], double brake,
                        int n, Part part, std::vector<double>* force) {
            for (int i = 0; i < n; ++i)
            {
                for (int w = 0; w < 4; ++w) { m.driveWheelSpeed(w, speed * (1.0 + spread[w])); m.driveLock(w, speed, 0.0, 1.0); }
                m.driveBrake(brake);
                m.step(dt, q, rp);
                if (force) force->push_back(m.outputFor(part).force);
            }
        };
        const double same[4] = { 0.0, 0.0, 0.0, 0.0 };
        WheelsParams balOnly; balOnly.flat = 0.0; balOnly.judder = 0.0;   // balance 1

        // Out of balance: grows steadily with speed (the imbalance's force
        // with the wheel's rate squared), through the hop (16 Hz: 32 m/s).
        {
            const double v[6] = { 10.0, 20.0, 27.0, 32.0, 45.0, 60.0 };
            double r[6] = {}, p[6] = {};
            for (int k = 0; k < 6; ++k)
            {
                WheelsModel m; std::vector<double> f, pp;
                for (int i = 0; i < 12000; ++i)
                {
                    for (int w = 0; w < 4; ++w) { m.driveWheelSpeed(w, v[k]); m.driveLock(w, v[k], 0.0, 1.0); }
                    m.step(dt, balOnly, rp);
                    f.push_back(m.outputFor(Part::FL).force); pp.push_back(m.outputFor(Part::FL).pos);
                }
                r[k] = rmsOf(f, 6000); p[k] = rmsOf(pp, 6000);
            }
            std::printf("  wheels balance x1, force rms / pos rms by km/h:");
            for (int k = 0; k < 6; ++k) std::printf(" %.0f %.3f/%.3f", v[k] * 3.6, r[k], p[k]);
            std::printf("\n");
            bool rising = true; for (int k = 1; k < 6; ++k) rising = rising && r[k] > r[k - 1];
            CHECK(rising && r[5] > 6.0 * r[0], "wheels balance: stronger and stronger with speed");
            CHECK(r[1] > 0.02 && r[5] < 0.6, "wheels balance x 1: subtle in town, clear at speed, not pinned");
        }
        // The corners drift in and out of step: all four together beat, one
        // corner on its own is steady.
        {
            const double apart[4] = { 0.0, 0.02, 0.04, 0.06 };
            WheelsModel a; std::vector<double> fa; roll(a, balOnly, 30.0, apart, 0.0, 24000, Part::All, &fa);
            WheelsModel c; std::vector<double> fc; roll(c, balOnly, 30.0, apart, 0.0, 24000, Part::FL, &fc);
            auto swing = [&](const std::vector<double>& f) {
                double lo = 1e9, hi = 0.0;
                for (size_t s = 8000; s + 400 <= f.size(); s += 400)
                { std::vector<double> win(f.begin() + static_cast<long>(s), f.begin() + static_cast<long>(s + 400)); const double x = rmsOf(win, 0); lo = std::min(lo, x); hi = std::max(hi, x); }
                return hi / std::max(1e-9, lo); };
            CHECK(swing(fa) > 2.0, "wheels: the four corners together beat as they drift in and out of step");
            CHECK(swing(fc) < 1.3, "wheels: one corner on its own is steady");
        }
        // Flat spots: a locked, sliding wheel grinds a flat, deeper with the
        // distance slid; a wheel at the edge of locking (ABS) does not.
        {
            WheelsParams q; q.balance = 0.0; q.judder = 0.0;
            WheelsModel m;
            for (int i = 0; i < 2000; ++i)   // FL locked for 1 s at 20 m/s
            {
                for (int w = 0; w < 4; ++w) { m.driveWheelSpeed(w, w == WheelFL ? 0.0 : 20.0); m.driveLock(w, 20.0, w == WheelFL ? -1.0 : 0.0, 1.0); }
                m.step(dt, q, rp);
            }
            approx(m.flatMm(WheelFL), 0.02 * 20.0 * 0.9, 0.01, "wheels flat: 1 s locked at 20 m/s grinds 0.36 mm (from 0.1 s locked)");
            CHECK(m.flatMm(WheelFR) == 0.0, "wheels flat: only the locked wheel");
            const double flat0 = m.flatMm(WheelFL);
            std::vector<double> f, fr; WheelsModel* pm = &m;
            for (int i = 0; i < 8000; ++i)
            {
                for (int w = 0; w < 4; ++w) { pm->driveWheelSpeed(w, 20.0); pm->driveLock(w, 20.0, 0.0, 1.0); }
                pm->step(dt, q, rp);
                f.push_back(pm->outputFor(Part::FL).force); fr.push_back(pm->outputFor(Part::FR).force);
            }
            approx(m.flatMm(WheelFL), flat0, 0.01, "wheels flat: rolling on does not deepen it");
            // Once a revolution: at 20 m/s a 2 m tyre turns every 0.1 s (200 samples).
            std::vector<double> diff; for (size_t i = 4000; i + 200 < f.size(); ++i) diff.push_back(f[i] - f[i + 200]);
            const double flatRms = rmsOf(f, 4000);
            std::printf("  wheels flat 0.4 mm at 72 km/h: force rms %.3f, peak", flatRms);
            double pk = 0.0; for (size_t i = 4000; i < f.size(); ++i) pk = std::max(pk, std::fabs(f[i])); std::printf(" %.3f\n", pk);
            CHECK(flatRms > 0.02, "wheels flat: a flat spot is felt");
            CHECK(rmsOf(diff, 0) < 0.1 * flatRms, "wheels flat: once a revolution, the same thump every time round");
            CHECK(rmsOf(fr, 4000) < 1e-9, "wheels flat: the round tyres carry nothing");

            WheelsModel abs;
            for (int i = 0; i < 4000; ++i)
            {
                for (int w = 0; w < 4; ++w) { abs.driveWheelSpeed(w, 17.0); abs.driveLock(w, 20.0, -0.15, 1.0); }
                abs.step(dt, q, rp);
            }
            CHECK(abs.flatMm(WheelFL) == 0.0, "wheels flat: a wheel kept at the edge of locking grinds no flat");

            // A bad sample or two (a jump to the pits read as four locked
            // wheels: 50 ms) grinds nothing; a stream that stops mid lock-up
            // (the sim paused under braking) grinds nothing more while it is
            // gone, and the brake it last sent heats no disc.
            WheelsModel blip;
            for (int i = 0; i < 4000; ++i)
            {
                const bool bad = i >= 1000 && i < 1100;
                for (int w = 0; w < 4; ++w) { blip.driveWheelSpeed(w, 20.0); blip.driveLock(w, bad ? 160.0 : 20.0, bad ? -0.9 : 0.0, 1.0); }
                blip.step(dt, q, rp);
            }
            CHECK(blip.flatMm(WheelFL) == 0.0 && blip.flatMm(WheelRR) == 0.0, "wheels flat: 50 ms of four locked wheels (a glitch) grinds nothing");
            WheelsModel stop;
            for (int i = 0; i < 1000; ++i)   // 0.5 s locked, braking hard
            {
                for (int w = 0; w < 4; ++w) { stop.driveWheelSpeed(w, w == WheelFL ? 0.0 : 20.0); stop.driveLock(w, 20.0, w == WheelFL ? -1.0 : 0.0, 1.0); }
                stop.driveBrake(1.0);
                stop.step(dt, q, rp);
            }
            const double flatAtStop = stop.flatMm(WheelFL), heatAtStop = stop.discHeat(WheelFL);
            for (int i = 0; i < 20000; ++i) stop.step(dt, q, rp);   // 10 s with nothing arriving
            approx(stop.flatMm(WheelFL), flatAtStop, 1e-9, "wheels flat: a stream stopped mid lock-up grinds nothing more");
            CHECK(stop.discHeat(WheelFL) <= heatAtStop, "wheels heat: a stream stopped under braking heats nothing more");
        }
        // Brake judder: only with hot discs, only under braking, twice a
        // revolution.
        {
            WheelsParams q; q.balance = 0.0; q.flat = 0.0; q.bite = 0.0; q.drag = 0.0;   // judder 0.5 alone (the pads: I-19)
            WheelsModel cold; std::vector<double> fc; roll(cold, q, 30.0, same, 1.0, 2000, Part::FL, &fc);
            CHECK(rmsOf(fc, 0) < 1e-9, "wheels judder: cold discs do not judder");
            WheelsModel hot; roll(hot, q, 50.0, same, 1.0, 20000, Part::FL, nullptr);   // 10 s hard on the brakes at 180 km/h
            CHECK(hot.discHeat(WheelFL) > 0.35, "wheels judder: long hard braking heats the discs");
            std::vector<double> fh; roll(hot, q, 30.0, same, 1.0, 2000, Part::FL, &fh);
            int xr = 0; for (size_t i = 1; i < fh.size(); ++i) if ((fh[i] >= 0.0) != (fh[i - 1] >= 0.0)) ++xr;
            CHECK(rmsOf(fh, 0) > 0.02, "wheels judder: hot discs pulse the braking force");
            approx(xr / 2.0, 2.0 * 30.0 / 2.0 * 1.0, 3.0, "wheels judder: twice a revolution (30 Hz at 30 m/s)");
            std::vector<double> fo; roll(hot, q, 30.0, same, 0.0, 2000, Part::FL, &fo);
            CHECK(rmsOf(fo, 200) < 1e-6, "wheels judder: off the brake, nothing");
        }
        // Nothing turning, nothing felt; a Test preview leaves the tyres as
        // they were.
        {
            WheelsParams q;
            WheelsModel m; std::vector<double> f;
            for (int i = 0; i < 4000; ++i) { m.step(dt, q, rp); f.push_back(m.outputFor(Part::All).force); }
            CHECK(rmsOf(f, 0) == 0.0 && m.level() == 0.0, "wheels: no speed arriving, nothing");
            for (int i = 0; i < 2000; ++i)
            {
                for (int w = 0; w < 4; ++w) m.driveWheelSpeed(w, 22.0);
                m.driveBrake(0.6); m.drivePreview(0.3, 1.0); m.step(dt, q, rp);
            }
            CHECK(m.level() > 0.05, "wheels preview: a flat and hot discs play");
            CHECK(m.flatMm(WheelFL) == 0.0 && m.discHeat(WheelFL) < 0.01, "wheels preview: the tyres' own flat and heat untouched");
        }
        // A puncture thumps once a revolution, heavily; a wheel in the air
        // does nothing (and grinds no flat however locked).
        {
            WheelsParams q; q.balance = 0.0; q.flat = 0.0; q.judder = 0.0;   // puncture 1
            WheelsModel p; std::vector<double> fp, fo;
            for (int i = 0; i < 8000; ++i)
            {
                for (int w = 0; w < 4; ++w) { p.driveWheelSpeed(w, 20.0); p.driveLock(w, 20.0, 0.0, 1.0); }
                p.driveDeflated(WheelFR, 1.0);
                p.step(dt, q, rp);
                fp.push_back(p.outputFor(Part::FR).force); fo.push_back(p.outputFor(Part::FL).force);
            }
            std::vector<double> diff; for (size_t i = 4000; i + 200 < fp.size(); ++i) diff.push_back(fp[i] - fp[i + 200]);
            const double punct = rmsOf(fp, 4000);
            std::printf("  wheels puncture x1 at 72 km/h: force rms %.3f\n", punct);
            CHECK(punct > 0.15, "wheels puncture: a punctured tyre is felt clearly");
            CHECK(rmsOf(diff, 0) < 0.1 * punct, "wheels puncture: once a revolution, every time round");
            CHECK(rmsOf(fo, 4000) < 1e-9, "wheels puncture: the inflated tyres carry nothing");

            // FL leaves the ground rolling (0.2 s), then locks and punctures
            // in the air.
            WheelsParams qa;   // everything on, balance 1, flat 1, judder 0.5
            WheelsModel a; std::vector<double> fa;
            for (int i = 0; i < 8000; ++i)
            {
                const bool locked = i >= 400;
                for (int w = 0; w < 4; ++w)
                {
                    const bool fl = (w == WheelFL);
                    a.driveWheelSpeed(w, (fl && locked) ? 0.0 : 30.0);
                    a.driveLock(w, 30.0, (fl && locked) ? -1.0 : 0.0, 1.0);
                }
                a.driveGround(WheelFL, 0.0); a.driveDeflated(WheelFL, locked ? 1.0 : 0.0);
                a.step(dt, qa, rp);
                fa.push_back(a.outputFor(Part::FL).force);
            }
            CHECK(a.flatMm(WheelFL) == 0.0, "wheels airborne: a locked wheel in the air grinds no flat");
            CHECK(rmsOf(fa, 2400) < 1e-3, "wheels airborne: a wheel in the air does nothing, punctured or not");
        }
    }

    // ================= Impacts: the edge of a hit through the suspension =================
    {
        using haptics::ImpactModel; using haptics::ImpactParams; using haptics::EffectParams; using haptics::Part;
        const double dt = 0.0005;
        EffectParams ep; ep.freqHz = 40.0; ep.durMs = 50.0;
        // The model's arithmetic at fixed thresholds (not the defaults,
        // which are measured and may move): from 500, full 2500 mm/s,
        // heave 1.5 g.
        ImpactParams q; q.fromMmS = 500.0; q.fullMmS = 2500.0; q.heaveG = 1.5;
        // FL's suspension velocity held between sim samples 1/60 s apart;
        // vel(t) gives each sample. Traces of FL's force and post outputs.
        auto run = [&](ImpactModel& m, double (*vel)(double), double secs, std::vector<double>* f, std::vector<double>* p) {
            const int n = static_cast<int>(secs / dt);
            for (int i = 0; i < n; ++i)
            {
                const double t = i * dt, held = std::floor(t * 60.0) / 60.0;
                for (int w = 0; w < 4; ++w) m.driveVelocity(w, w == WheelFL ? vel(held) : 0.0);
                m.step(dt, ep, q);
                if (f) f->push_back(m.outputFor(Part::FL).force);
                if (p) p->push_back(m.outputFor(Part::FL).pos);
            }
        };
        // A bump stop at 0.5 s: compressing at 1500 mm/s, stopped dead.
        {
            ImpactModel m; std::vector<double> f, p;
            run(m, [](double t) { return (t < 0.3) ? 100.0 * std::sin(20.0 * t) : (t < 0.5 ? 1500.0 : 0.0); }, 0.9, &f, &p);
            CHECK(m.knocks(WheelFL) == 2, "impacts: the sudden compression and its stop are two knocks");
            approx(m.lastSeverity(WheelFL), (1500.0 - 500.0) / 2000.0, 0.01, "impacts: a 1500 mm/s jump is a half knock");
            CHECK(m.knocks(WheelFR) == 0, "impacts: the still corners do not knock");
            const size_t at = static_cast<size_t>(std::ceil(0.5 * 60.0) / 60.0 / dt);   // the stop's sample
            double pk = 0.0; size_t pkAt = 0;
            for (size_t i = at; i < at + 200; ++i) if (std::fabs(f[i]) > pk) { pk = std::fabs(f[i]); pkAt = i; }
            CHECK(std::fabs(f[at]) < 0.2 * pk && (pkAt - at) * dt < 0.25 / 40.0 + 0.002, "impacts: the knock rises from nothing within a quarter cycle (the edge)");
            double late = 0.0; for (size_t i = at + 400; i < at + 500; ++i) late = std::max(late, std::fabs(f[i]));
            CHECK(late < 0.03 * pk, "impacts: and dies within ring ms x 4");
            // Ring frequency from the spacing of its zero crossings.
            size_t first = 0, last = 0; int xr = 0;
            for (size_t i = at + 2; i < at + 400; ++i)
                if ((f[i] >= 0.0) != (f[i - 1] >= 0.0)) { if (!xr) first = i; last = i; ++xr; }
            approx((xr - 1) / 2.0 / ((last - first) * dt), 40.0, 1.0, "impacts: the knock rings at ring hz");
            double up = 0.0; for (size_t i = at; i < at + 140; ++i) up = std::max(up, p[i]);
            CHECK(up > 0.45 && std::fabs(p[at + 140]) < 1e-9, "impacts: the post jolts up for the bump stop and is back by 1/15 s");
        }
        // Topping out: an extension stopped dead jolts the post down.
        {
            std::vector<double> p;
            ImpactModel n; run(n, [](double t) { return (t < 0.2) ? -2000.0 : 0.0; }, 0.4, nullptr, &p);
            double dn = 0.0; for (double x : p) dn = std::min(dn, x);
            CHECK(n.knocks(WheelFL) == 1 && dn < -0.5, "impacts: topping out jolts the post down");
            // A small change is no knock: a 100 mm/s extension stopping dead
            // sits under from mm/s (400). (The old version of this stopped its
            // run before the step it meant to play, so it tested nothing.)
            ImpactModel m;
            run(m, [](double t) { return (t < 0.2) ? -100.0 : 0.0; }, 0.4, nullptr, nullptr);
            CHECK(m.knocks(WheelFL) == 0, "impacts: a small change (100 mm/s stopping) is no knock");
            // A slow ramp (no sudden change) never knocks however far it travels.
            ImpactModel r;
            run(r, [](double t) { return -3000.0 * t; }, 1.0, nullptr, nullptr);
            CHECK(r.knocks(WheelFL) == 0, "impacts: a steady ramp to 3 m/s is no knock");
            // Equal hits 100 ms apart each knock; one 20 ms pulse (a start and a
            // stop 20 ms apart, equal hits) knocks once: the second is held off
            // by the 80 ms gap.
            ImpactModel g2; run(g2, [](double t) { const double u = std::fmod(t, 0.1); return (u < 0.02) ? 2000.0 : 0.0; }, 0.25, nullptr, nullptr);
            ImpactModel g1; run(g1, [](double t) { return (t < 0.02) ? 2000.0 : 0.0; }, 0.12, nullptr, nullptr);
            CHECK(g2.knocks(WheelFL) >= 2, "impacts: equal hits 100 ms apart each knock");
            CHECK(g1.knocks(WheelFL) == 1, "impacts: ...20 ms apart, the second is held off (80 ms gap)");
        }
        // A harder hit straight after breaks through; an equal one does not.
        {
            ImpactModel m;
            run(m, [](double t) { return (t < 0.2) ? 0.0 : (t < 0.2 + 0.5 / 60.0 ? 1500.0 : 3500.0); }, 0.4, nullptr, nullptr);
            CHECK(m.knocks(WheelFL) == 2, "impacts: a much harder hit one sample later knocks again");
            ImpactModel n;
            run(n, [](double t) { return (t < 0.2) ? 0.0 : (t < 0.2 + 0.5 / 60.0 ? 1500.0 : 0.0); }, 0.4, nullptr, nullptr);
            CHECK(n.knocks(WheelFL) == 1, "impacts: an equal one one sample later does not");
        }
        // Travel (Assetto Corsa): the velocity is worked out per sample.
        {
            ImpactModel m;
            for (int i = 0; i < 1600; ++i)
            {
                const double t = i * dt, held = std::floor(t * 60.0) / 60.0;
                const double x = (held < 0.4) ? 30.0 * std::sin(3.0 * held) : (held < 0.6 ? 30.0 * std::sin(1.2) + 1800.0 * (held - 0.4) : 30.0 * std::sin(1.2) + 360.0);
                for (int w = 0; w < 4; ++w) m.driveTravel(w, w == WheelRR ? x : 0.0);
                m.step(dt, ep, q);
            }
            CHECK(m.knocks(WheelRR) == 2 && m.knocks(WheelFL) == 0, "impacts travel: a corner starting and stopping dead knocks twice");
            approx(m.lastSeverity(WheelRR), (1800.0 - 500.0) / 2000.0, 0.05, "impacts travel: 1800 mm/s stopped (travel held still) = 0.65");
            // One dropped frame mid-compression is not a stop.
            ImpactModel d;
            for (int i = 0; i < 1600; ++i)
            {
                const double t = i * dt; double held = std::floor(t * 60.0) / 60.0;
                if (held > 0.45 && held < 0.47) held -= 1.0 / 60.0;   // the sample at 28/60 never arrives
                for (int w = 0; w < 4; ++w) d.driveTravel(w, w == WheelRR ? 900.0 * held : 0.0);
                d.step(dt, ep, q);
            }
            CHECK(d.knocks(WheelRR) == 0, "impacts travel: a dropped frame mid-compression is no knock");
        }
        // The body: a vertical g jump knocks every corner.
        {
            ImpactModel m;
            for (int i = 0; i < 1600; ++i)
            {
                const double t = i * dt, held = std::floor(t * 60.0) / 60.0;
                m.driveHeave(held < 0.4 ? 9.8 : 9.8 + 3.0 * 9.80665);   // a 3 g landing
                m.step(dt, ep, q);
            }
            approx(m.lastSeverity(WheelRL), (3.0 - 1.5) / 3.0, 0.01, "impacts body: a 3 g jump at heave 1.5 g is a half knock on every corner");
            CHECK(m.knocks(WheelFL) == 1 && m.knocks(WheelRR) == 1, "impacts body: one knock each");
            ImpactParams off = q; off.heaveG = 0.0; ImpactModel z;
            for (int i = 0; i < 1600; ++i) { z.driveHeave(i < 800 ? 0.0 : 40.0); z.step(dt, ep, off); }
            CHECK(z.knocks(WheelFL) == 0, "impacts body: heave g 0 = off");
        }
        // The body's g along and across the car (a wall, a contact): hit g
        // 2, full at 6 g. feed() runs 0.8 s of a held feed at hz samples a
        // second; surge, sway (and heave, if given) in g against time.
        {
            const double G = 9.80665;
            ImpactParams h = q; h.hitG = 2.0;
            auto feed = [&](ImpactModel& m, const ImpactParams& p, double hz,
                            double (*surge)(double), double (*sway)(double), double (*heave)(double)) {
                for (int i = 0; i < 1600; ++i)
                {
                    const double t = i * dt, held = std::floor(t * hz) / hz;
                    m.driveHorizontal(surge(held) * G, sway(held) * G);
                    if (heave) m.driveHeave(heave(held) * G);
                    m.step(dt, ep, p);
                }
            };
            auto zero = [](double) { return 0.0; };
            // A hair of change on every 333 Hz sample (a live feed never
            // repeats a float), so its rate is known before the edge.
            static double (*const dither)(double) = [](double t) { return (static_cast<int>(t * 333.0) % 2) ? 1e-4 : 0.0; };
            {
                ImpactModel m;
                feed(m, h, 60.0, [](double t) { return t < 0.4 ? 0.0 : -6.0; }, zero, nullptr);
                CHECK(m.knocks(WheelFL) == 1 && m.knocks(WheelRR) == 1, "impacts hit: a 6 g jump along the car (a wall) knocks every corner once");
                approx(m.lastSeverity(WheelRL), 1.0, 0.01, "impacts hit: 6 g at hit g 2 is a full knock");
            }
            {
                ImpactModel m;
                feed(m, h, 60.0, zero, [](double t) { return t < 0.4 ? 0.0 : 4.0; }, nullptr);
                approx(m.lastSeverity(WheelFR), 0.5, 0.01, "impacts hit: 4 g across the car is a half knock");
                ImpactModel c;
                feed(c, h, 60.0, [](double t) { return t < 0.4 ? 0.0 : 3.0; }, [](double t) { return t < 0.4 ? 0.0 : 3.0; }, nullptr);
                approx(c.lastSeverity(WheelFL), (std::sqrt(18.0) - 2.0) / 4.0, 0.01, "impacts hit: 3 g along and 3 g across together are one 4.24 g jump");
            }
            {
                ImpactModel s;
                feed(s, h, 60.0, [](double t) { return t < 0.4 ? 0.0 : 1.5; }, zero, nullptr);
                CHECK(s.knocks(WheelFL) == 0, "impacts hit: a 1.5 g jump (a gear shift's kick) is no knock");
                ImpactParams off = h; off.hitG = 0.0; ImpactModel z;
                feed(z, off, 60.0, [](double t) { return t < 0.4 ? 0.0 : -9.0; }, zero, nullptr);
                CHECK(z.knocks(WheelFL) == 0, "impacts hit: hit g 0 = off");
            }
            {
                // A 333 Hz feed: the same 6 g wall spread over 9 ms (three
                // physics steps) is one full knock (the jump over the
                // window, not its 2 g steps, and not a knock restarted on
                // every sample); a 6 g change over 200 ms is none.
                ImpactModel m;
                feed(m, h, 333.0, [](double t) { return t < 0.4 ? dither(t) : (t < 0.409 ? -6.0 * (t - 0.4) / 0.009 : -6.0); }, zero, nullptr);
                CHECK(m.knocks(WheelFL) == 1, "impacts hit 333 Hz: a wall over 9 ms is one knock");
                approx(m.lastSeverity(WheelFL), 1.0, 0.1, "impacts hit 333 Hz: ...a full one, as at 60 Hz");
                ImpactModel r;
                feed(r, h, 333.0, [](double t) { return t < 0.4 ? dither(t) : (t < 0.6 ? -6.0 * (t - 0.4) / 0.2 : -6.0); }, zero, nullptr);
                CHECK(r.knocks(WheelFL) == 0, "impacts hit 333 Hz: 6 g over 200 ms (hard braking coming on) is no knock");
                ImpactModel a;
                feed(a, h, 333.0, zero, zero, [](double t) { return t < 0.4 ? 1.0 + dither(t) : (t < 0.409 ? 1.0 + 3.0 * (t - 0.4) / 0.009 : 4.0); });
                CHECK(a.knocks(WheelFL) == 1, "impacts heave 333 Hz: a 3 g landing over 9 ms is one knock");
                approx(a.lastSeverity(WheelFL), (3.0 - 1.5) / 3.0, 0.1, "impacts heave 333 Hz: ...the same as at 60 Hz");
                // The same landing while the feed's rate is not yet known
                // (nothing changed before it): sample to sample, as at 60
                // Hz, so smaller (the 333 Hz window is for a feed known to
                // be fast).
                ImpactModel u;
                feed(u, h, 333.0, zero, zero, [](double t) { return t < 0.4 ? 1.0 : (t < 0.409 ? 1.0 + 3.0 * (t - 0.4) / 0.009 : 4.0); });
                CHECK(u.lastSeverity(WheelFL) < 0.2, "impacts heave: a feed of unknown rate is taken sample to sample");
            }
            {
                // A 60 Hz feed whose samples arrive in pairs 6 ms apart (a
                // late tick, then an on-time one): still sample to sample.
                // Heave climbs 1 g a sample for six samples: no jump of 1.5 g
                // (two samples' worth would knock).
                ImpactModel m;
                const auto sampleAt = [](int n) { return (n / 2) * (1.0 / 30.0) + ((n % 2) ? 0.006 : 0.0); };
                int n = 0;
                for (int i = 0; i < 1600; ++i)
                {
                    const double t = i * dt;
                    while (sampleAt(n + 1) <= t) ++n;
                    const int k = n - 24;   // the climb starts at the 24th sample (0.4 s)
                    const double gH = (k < 0) ? 1.0 + 0.001 * (n % 2) : 1.0 + std::min(6, k + 1);
                    m.driveHeave(gH * G);
                    m.step(dt, ep, h);
                }
                CHECK(m.knocks(WheelFL) == 0, "impacts heave: a 60 Hz feed arriving in pairs 6 ms apart is still sample to sample");
            }
            {
                // A corner's own knock in the same sample as the body's is
                // left alone when a faster feed grows the body's knock: FL
                // knocks at 0.3 over the body's 0.1, the body's grows to 0.5
                // on the other corners only.
                ImpactModel m;
                for (int i = 0; i < 1600; ++i)
                {
                    const double t = i * dt, held = std::floor(t * 333.0) / 333.0;
                    for (int w = 0; w < 4; ++w) m.driveVelocity(w, (w == WheelFL && held >= 0.405) ? 1100.0 : 0.0);
                    m.driveHeave((held < 0.4 ? 1.0 + dither(held) : (held < 0.409 ? 1.0 + 3.0 * (held - 0.4) / 0.009 : 4.0)) * G);
                    m.step(dt, ep, h);
                }
                approx(m.lastSeverity(WheelFR), 0.5, 0.05, "impacts: a faster feed grows the body's own knock");
                approx(m.lastSeverity(WheelFL), 0.3, 0.01, "impacts: ...and leaves a corner's own knock as it was");
                CHECK(m.knocks(WheelFL) == 1, "impacts: ...one knock on that corner");
            }
            {
                // A hit and a landing in the same sample: one knock each
                // corner, the stronger of the two.
                ImpactModel m;
                feed(m, h, 60.0, [](double t) { return t < 0.4 ? 0.0 : -6.0; }, zero,
                     [](double t) { return t < 0.4 ? 1.0 : 4.0; });
                CHECK(m.knocks(WheelFL) == 1, "impacts: a hit and a landing in one sample are one knock");
                approx(m.lastSeverity(WheelFL), 1.0, 0.01, "impacts: ...the stronger (the hit's)");
                // The body and a corner in the same sample: one knock, the
                // stronger whichever came first.
                ImpactModel c;
                for (int i = 0; i < 1600; ++i)
                {
                    const double t = i * dt, held = std::floor(t * 60.0) / 60.0;
                    for (int w = 0; w < 4; ++w) c.driveVelocity(w, (w == WheelFL && held >= 0.4) ? 2500.0 : 0.0);
                    c.driveHeave((held < 0.4 ? 1.0 : 4.0) * G);
                    c.step(dt, ep, h);
                }
                CHECK(c.knocks(WheelFL) == 1 && c.knocks(WheelFR) == 1, "impacts: the body and a corner in one sample are one knock");
                approx(c.lastSeverity(WheelFL), 1.0, 0.01, "impacts: ...the corner's, the stronger");
                approx(c.lastSeverity(WheelFR), 0.5, 0.01, "impacts: ...the body's on the others");
            }
            {
                // Standing still: nothing knocks.
                ImpactModel m;
                for (int i = 0; i < 1600; ++i)
                {
                    const double t = i * dt, held = std::floor(t * 60.0) / 60.0;
                    m.driveHorizontal(held < 0.4 ? 0.0 : -9.0 * G, 0.0);
                    m.still();
                    m.step(dt, ep, h);
                }
                CHECK(m.knocks(WheelFL) == 0, "impacts hit: nothing knocks with the car standing");
            }
        }
    }

    // ================= model trigger: detent capture =================
    {
        DeviceParams p;
        p.springCurve  = { {0.0, 0.0}, {0.07, 50.0} };
        p.detentCurve  = { {-0.02, 60.0}, {0.0, 0.0}, {0.02, -60.0} };
        p.detents      = { 0.05 };
        p.stopMinRev   = -0.07;
        p.stopMaxRev   =  0.07;
        p.velLpfHz     = 0.0;
        p.slewPctPerSec = 1e9;
        p.maxForcePct  = 300.0;

        DeviceForceModel m; m.configure(p, 0.0005);
        DeviceStateMods inert;
        HapticTriggers t;

        // Seed step INSIDE the gate: must not fire (engaged in-gate).
        m.reset(0.05);
        t = {}; m.step(0.05, inert, &t);
        CHECK(!t.detentEnter, "seed step never fires, even inside the gate");

        // Leave, then re-enter: exactly one edge.
        t = {}; m.step(0.02, inert, &t);
        CHECK(!t.detentEnter, "outside the capture radius: no trigger");
        t = {}; m.step(0.046, inert, &t);
        CHECK(t.detentEnter, "entering the capture radius fires");
        CHECK(t.detentVel > 0.99, "fast entry saturates the velocity scale");
        t = {}; m.step(0.05, inert, &t);
        CHECK(!t.detentEnter, "dwelling in the gate never re-fires");

        // Null-sink cycles still advance the edge state: step out with no
        // sink, back in with one - the entry must still read as an edge.
        m.step(0.0, inert);                       // leave, nobody listening
        t = {}; m.step(0.05, inert, &t);
        CHECK(t.detentEnter, "edge state advances through null-sink cycles");

        // Slow entry scales down.
        m.step(0.02, inert);
        t = {};
        for (double x = 0.02; !t.detentEnter && x < 0.06; x += 0.0002)
            m.step(x, inert, &t);
        CHECK(t.detentEnter && t.detentVel < 0.5, "gentle entry gets a gentle scale");

        // Pure-haptic gate: empty detent CURVE still triggers.
        DeviceParams ph = p; ph.detentCurve.clear();
        DeviceForceModel mh; mh.configure(ph, 0.0005);
        mh.reset(0.0); mh.step(0.0, inert);
        t = {}; mh.step(0.05, inert, &t);
        CHECK(t.detentEnter, "gates with no holding force still click");

        // No detents at all: never triggers.
        DeviceParams pn = p; pn.detents.clear();
        DeviceForceModel mn; mn.configure(pn, 0.0005);
        mn.reset(0.0); mn.step(0.0, inert);
        t = {}; mn.step(0.05, inert, &t);
        CHECK(!t.detentEnter, "no detents: no trigger, ever");
    }

    // ================= bench pass 2: what a rig can actually feel =================
    {
        using haptics::FxType; using haptics::Part; using haptics::SinkKind;

        // Axle phase lock: FL locking hard and FR half as hard, each on its
        // own post, must move the two posts TOGETHER (same sign every cycle,
        // FR at half), never against each other, even with a rough carrier.
        {
            Layer L;
            EffectParams p; p.ampPct = 100.0; p.jitter = 0.5;
            p.routes[0] = { 0, 1.0, Part::FL };
            p.routes[1] = { 1, 1.0, Part::FR };
            L.configureFx(FxType::Lockup, p); L.configureSlip(FxType::Lockup, { 1.0, 12.0, 1.0, 16.0, 0.8 });
            int against = 0, both = 0; double ratioSum = 0.0;
            for (int i = 0; i < 6000; ++i)
            {
                L.driveSlip(FxType::Lockup, WheelFL, 1.0, 0.0);
                L.driveSlip(FxType::Lockup, WheelFR, 0.5, 0.0);
                L.step(DT);
                const double a = L.overlayFor(0), b = L.overlayFor(1);
                if (i > 400 && std::fabs(a) > 5.0 && std::fabs(b) > 1.0)
                {
                    ++both; ratioSum += b / a;
                    if ((a > 0.0) != (b > 0.0)) ++against;
                }
            }
            CHECK(both > 1000 && against == 0, "axle lock: the two front posts never move against each other");
            approx(both ? ratioSum / both : 0.0, 0.5, 0.02, "axle lock: the lighter corner plays the same wave at its own level");
        }

        // A transient on a position axis is one thud it can carry (about
        // 12 hz, ~83 ms), not the 60 hz burst a belt gets; a shaker route
        // now plays it too (fire() used to drop shaker routes).
        {
            Layer L;
            L.setSinkKind(0, SinkKind::Position); L.setPositionLimits(0, 125.0, 10000.0, 3.0);
            EffectParams g; g.ampPct = 100.0; g.freqHz = 60.0; g.durMs = 25.0;
            g.routes[0] = { 0, 1.0 };           // position axis, 1 mm at 100 %
            g.routes[1] = { 1, 1.0 };           // torque axis
            haptics::Route sh; sh.axis = -1; sh.shaker = 0; sh.gain = 1.0; g.routes[2] = sh;
            L.configure(haptics::EventType::GearShift, g);
            L.fire(haptics::EventType::GearShift);
            double pos = 0.0, tq = 0.0, shk = 0.0; int lastPos = -1, lastTq = -1;
            for (int i = 0; i < 400; ++i)
            {
                L.step(DT);
                if (std::fabs(L.overlayFor(0)) > 1e-6) { pos = std::max(pos, std::fabs(L.overlayFor(0)) / 100.0); lastPos = i; }
                if (std::fabs(L.overlayFor(1)) > 1e-6) { tq = std::max(tq, std::fabs(L.overlayFor(1))); lastTq = i; }
                shk = std::max(shk, std::fabs(L.shakerSample(0)));
            }
            CHECK(pos > 0.9 && pos <= 1.0001, "thud: the gear shift moves a position axis its full 1 mm (a 60 hz burst would get 0.07)");
            approx((lastPos + 1) * DT * 1000.0, 1000.0 / 12.0, 2.0, "thud: one cycle at 12 hz on the position axis");
            CHECK(tq > 90.0 && (lastTq + 1) * DT * 1000.0 <= 25.5, "thud: the torque axis still gets the 25 ms burst");
            CHECK(shk > 0.5, "thud: a shaker route plays the transient");
        }

        // ABS and TC are a fast drop and a slower recovery each cycle,
        // averaging to zero (a position axis does not drift).
        {
            using haptics::Layer;
            approx(Layer::dropRecover(0.0, 0.25), 1.0, 1e-12, "abs shape: a cycle starts at the top");
            approx(Layer::dropRecover(2.0 * 3.14159265358979 * 0.25, 0.25), -1.0, 1e-9, "abs shape: at the bottom a quarter of the way through");
            approx(Layer::dropRecover(2.0 * 3.14159265358979 * 0.625, 0.25), 0.0, 1e-9, "abs shape: half way back up at five eighths");
            for (FxType t : { FxType::AbsPulse, FxType::TcPulse })
            {
                Layer L; EffectParams p; p.ampPct = 100.0; p.freqHz = 10.0; p.routes[0] = { 0, 1.0 };
                L.configureFx(t, p);
                L.configurePulse(t, { 1.0, 0.0, 0.0, 0.0, 40.0 });   // the knock, no spread, no buzz: one clean pulse
                double sum = 0.0, pk = 0.0, prev = 0.0; int falling = 0, n = 0;
                for (int i = 0; i < 8000; ++i)
                {
                    L.driveFx(t, 1.0, 0.0); L.step(DT);
                    const double x = L.overlayFor(0);
                    if (i >= 4000) { sum += x; pk = std::max(pk, std::fabs(x)); if (x < prev) ++falling; ++n; }
                    prev = x;
                }
                const double share = static_cast<double>(falling) / n;
                const bool abs = (t == FxType::AbsPulse);
                CHECK(std::fabs(sum / n) < 0.02 * pk, abs ? "abs shape: averages to zero" : "tc shape: averages to zero");
                approx(share, abs ? 0.25 : 0.33, 0.02, abs ? "abs shape: falls in a quarter of each cycle" : "tc shape: falls in a third of each cycle");
            }
        }

        // ABS and TC: sharp, spread, slow x, buzz (PulseModel.h).
        {
            using haptics::Layer; using haptics::PulseParams; using haptics::Part; using haptics::Route;
            // Run a pulse tile with one torque route per given part; return
            // each route's output trace.
            auto runPulse = [&](FxType t, const PulseParams& q, double kmh, std::vector<Part> parts, int n) {
                Layer L; EffectParams p; p.ampPct = 100.0; p.freqHz = 10.0;
                for (size_t k = 0; k < parts.size(); ++k) { Route r; r.axis = static_cast<int>(k); r.gain = 1.0; r.part = parts[k]; p.routes[k] = r; }
                L.configureFx(t, p); L.configurePulse(t, q);
                std::vector<std::vector<double>> out(parts.size());
                for (int i = 0; i < n; ++i)
                {
                    L.driveFx(t, 1.0, 0.0); if (t == FxType::AbsPulse) L.driveAbsSpeed(kmh); L.step(DT);
                    if (i >= 2000) for (size_t k = 0; k < parts.size(); ++k) out[k].push_back(L.overlayFor(static_cast<int>(k)));
                }
                return out;
            };
            auto fallShare = [](const std::vector<double>& v) {
                int falling = 0; for (size_t i = 1; i < v.size(); ++i) if (v[i] < v[i - 1]) ++falling;
                return static_cast<double>(falling) / (v.size() - 1); };
            auto crossings = [](const std::vector<double>& v) {
                std::vector<int> at; for (size_t i = 1; i < v.size(); ++i) if (v[i - 1] < 0.0 && v[i] >= 0.0) at.push_back(static_cast<int>(i));
                return at; };
            auto mean = [](const std::vector<double>& v) { double s = 0.0; for (double x : v) s += x; return s / v.size(); };

            // sharp: 0 round (falls in half the cycle), 1 the knock.
            approx(fallShare(runPulse(FxType::AbsPulse, { 0.0, 0.0, 0.0, 0.0, 40.0 }, -1.0, { Part::All }, 10000)[0]), 0.5, 0.02,
                   "abs sharp 0: a round wave, falling half of each cycle");
            approx(fallShare(runPulse(FxType::AbsPulse, { 0.5, 0.0, 0.0, 0.0, 40.0 }, -1.0, { Part::All }, 10000)[0]), 0.375, 0.02,
                   "abs sharp 0.5: between round and the knock");
            approx(fallShare(runPulse(FxType::TcPulse, { 0.0, 0.0, 0.0, 0.0, 40.0 }, -1.0, { Part::All }, 10000)[0]), 0.5, 0.02,
                   "tc sharp 0: a round wave too");

            // spread: 0 = every cycle the same length; 1 = they vary.
            auto cycleVar = [&](double spread) {
                const auto c = crossings(runPulse(FxType::TcPulse, { 1.0, spread, 0.0, 0.0, 40.0 }, -1.0, { Part::All }, 16000)[0]);
                std::vector<double> len; for (size_t i = 1; i < c.size(); ++i) len.push_back(c[i] - c[i - 1]);
                const double m = mean(len); double s = 0.0; for (double x : len) s += (x - m) * (x - m);
                return std::sqrt(s / len.size()) / m; };
            CHECK(cycleVar(0.0) < 0.02, "tc spread 0: every cut the same length");
            CHECK(cycleVar(1.0) > 0.08, "tc spread 1: each cut a little different");

            // ABS corners: spread 0 in step (a corner = the whole car);
            // spread 1 each on its own rate, so they drift in and out of step.
            auto corr = [&](const std::vector<double>& a, const std::vector<double>& b) {
                double ab = 0.0, aa = 0.0, bb = 0.0;
                for (size_t i = 0; i < a.size(); ++i) { ab += a[i] * b[i]; aa += a[i] * a[i]; bb += b[i] * b[i]; }
                return ab / std::sqrt(aa * bb); };
            const auto inStep = runPulse(FxType::AbsPulse, { 1.0, 0.0, 0.0, 0.0, 40.0 }, -1.0, { Part::FL, Part::FR, Part::All }, 10000);
            const auto apart  = runPulse(FxType::AbsPulse, { 1.0, 1.0, 0.0, 0.0, 40.0 }, -1.0, { Part::FL, Part::FR, Part::All }, 10000);
            CHECK(corr(inStep[0], inStep[1]) > 0.999 && corr(inStep[0], inStep[2]) > 0.999, "abs spread 0: the corners in step, one pulse");
            CHECK(std::fabs(corr(apart[0], apart[1])) < 0.5, "abs spread 1: FL and FR drift in and out of step");
            double pkCorner = 0.0, pkAll = 0.0;
            for (double x : apart[0]) pkCorner = std::max(pkCorner, std::fabs(x));
            for (double x : apart[2]) pkAll    = std::max(pkAll,    std::fabs(x));
            CHECK(pkAll <= 100.0 + 1e-9 && pkCorner > 90.0, "abs: all plays the corners together, never more than one full pulse");
            CHECK(std::fabs(mean(apart[0])) < 0.03 * pkCorner && std::fabs(mean(apart[2])) < 0.03 * pkCorner,
                  "abs: each corner and the sum average to zero (a post does not drift)");

            // slow x: the cycle slows towards a stop; unknown speed = full rate.
            auto rate = [&](double kmh) {
                return static_cast<double>(crossings(runPulse(FxType::AbsPulse, { 1.0, 0.0, 0.5, 0.0, 40.0 }, kmh, { Part::FL }, 22000)[0]).size()) / 10.0; };
            approx(rate(100.0), 10.0, 0.3, "abs slow: full rate at speed");
            approx(rate(20.0), 10.0 * 0.625, 0.3, "abs slow 0.5: 20 km/h runs at 62.5% (half rate at a standstill)");
            approx(rate(-1.0), 10.0, 0.3, "abs slow: speed unknown, full rate");

            // buzz: the pump and valves under the pulse, at buzz hz.
            const auto withBuzz = runPulse(FxType::AbsPulse, { 1.0, 0.0, 0.0, 1.0, 40.0 }, -1.0, { Part::All }, 10000);
            std::vector<double> diff(withBuzz[0].size());
            for (size_t i = 0; i < diff.size(); ++i) diff[i] = withBuzz[0][i] - inStep[2][i];
            approx(static_cast<double>(crossings(diff).size()) / 4.0, 40.0, 4.0, "abs buzz: a buzz at buzz hz under the pulse");

            // Slip link: while ABS works each corner's valve shapes that
            // wheel's slip tiles. ABS felt only through the slip tiles: its
            // amp kept, no routes of its own (amp 0 is no ABS at all, in the
            // laws); the sim shows no lock on FL, a full scrub on FL, full
            // spin on RR.
            auto linked = [&](double link, double simLock, std::vector<double>& lockFL, std::vector<double>& scrubFL,
                              std::vector<double>& spinRR, std::vector<double>& valveFL) {
                Layer L; EffectParams a; a.ampPct = 100.0; a.freqHz = 10.0;
                EffectParams s; s.ampPct = 100.0; s.routes[0] = { 0, 1.0 };
                L.configureFx(FxType::AbsPulse, a); L.configureFx(FxType::Lockup, s); L.configureFx(FxType::Skid, s);
                PulseParams q{ 1.0, 0.0, 0.0, 0.0, 40.0 }; q.slipLink = link; q.lockLink = 0.7; q.scrubLink = 0.3;
                L.configurePulse(FxType::AbsPulse, q);
                for (int i = 0; i < 6000; ++i)
                {
                    L.driveFx(FxType::AbsPulse, 1.0, 0.0);
                    for (int w = 0; w < 4; ++w) L.driveSlip(FxType::Lockup, w, w == WheelFL ? simLock : 0.0, w == WheelRR ? 1.0 : 0.0);
                    L.driveSlip(FxType::Skid, WheelFL, 1.0, 0.0);
                    L.step(DT);
                    if (i >= 2000)
                    {
                        lockFL.push_back(L.slipWheelLevel(FxType::Lockup, WheelFL));
                        scrubFL.push_back(L.slipWheelLevel(FxType::Skid, WheelFL));
                        spinRR.push_back(L.slipWheelLevel(FxType::Lockup, WheelRR));
                        valveFL.push_back(L.absModel().channel(WheelFL));
                    }
                }
            };
            auto lo = [](const std::vector<double>& v) { double m = 1e9; for (double x : v) m = std::min(m, x); return m; };
            auto hi = [](const std::vector<double>& v) { double m = -1e9; for (double x : v) m = std::max(m, x); return m; };
            std::vector<double> lk, sc, sp, vf;
            linked(1.0, 0.0, lk, sc, sp, vf);
            CHECK(hi(lk) > 0.4 && hi(lk) <= 0.6 + 1e-9 && lo(lk) < 0.3, "abs slip link: the lock texture surges each cycle at the edge of locking, never locked");
            auto ccorr = [&](const std::vector<double>& a, const std::vector<double>& b) {
                const double ma = mean(a), mb = mean(b); double ab = 0.0, aa = 0.0, bb = 0.0;
                for (size_t i = 0; i < a.size(); ++i) { ab += (a[i] - ma) * (b[i] - mb); aa += (a[i] - ma) * (a[i] - ma); bb += (b[i] - mb) * (b[i] - mb); }
                return ab / std::sqrt(aa * bb); };
            CHECK(ccorr(lk, vf) > 0.5, "abs slip link: ...in step with that corner's valve");
            CHECK(hi(sc) > 0.95 && lo(sc) < 0.85, "abs slip link: the scrub eases after each dump and returns");
            CHECK(lo(sp) > 0.95, "abs slip link: spin is untouched");
            std::vector<double> lk2, sc2, sp2, vf2;
            linked(1.0, 1.0, lk2, sc2, sp2, vf2);
            CHECK(hi(lk2) <= 0.6 + 1e-9, "abs slip link: a wheel the sim shows locked stays at the edge while ABS works");
            std::vector<double> lk0, sc0, sp0, vf0;
            linked(0.0, 0.0, lk0, sc0, sp0, vf0);
            CHECK(hi(lk0) < 1e-9 && lo(sc0) > 0.95, "abs slip link off: the slip tiles are the sim's alone");
        }

        // Traction control (TC cut x 1, an ignition-cut TC) cuts a share of
        // the engine's firings, more with throttle; nothing without it.
        {
            auto drops = [&](bool tc, double load) {
                Layer L; EffectParams e; e.ampPct = 100.0; e.freqHz = 30.0; e.routes[0] = { 0, 1.0 };
                haptics::EngineParams ep; ep.cylinders = 4; ep.maxRpm = 8000; ep.tcCut = 1.0;
                L.configureFx(FxType::RpmVibe, e); L.configureEngine(ep);
                for (int i = 0; i < 4000; ++i) { L.driveEngine(1.0, 200.0, load, false, -1.0, false, false, tc); L.step(DT); }
                return static_cast<double>(L.engineTcDrops());
            };
            const double none = drops(false, 1.0), hard = drops(true, 1.0), light = drops(true, 0.1);
            CHECK(none == 0.0, "tc: no traction control, no dropped firings");
            // 2 s at 200 firings/s, half of each burst cycle cutting: 200 at
            // risk; full throttle drops 85 % of those, light throttle ~35 %.
            approx(hard, 200.0 * 0.85, 40.0, "tc: full throttle drops most of the firings inside a burst");
            CHECK(light > 20.0 && light < hard * 0.6, "tc: light throttle cuts shallower");
        }
    }

    // ---- The hover help covers the registry: every setting a tile shows has
    // its text (its own or the shared one), and every text names a setting
    // that exists (a misspelt key would never show, silently). ----
    {
        int missing = 0, orphans = 0;
        for (int i = 0; i < haptics::EFFECT_COUNT; ++i)
        {
            const haptics::EffectInfo& info = haptics::effectInfo(i);
            for (int p = 0; p < info.paramCount; ++p)
                if (!haptics::paramHelp(info.key, info.params[p].key))
                { ++missing; std::printf("  no help text: %s.%s\n", info.key, info.params[p].key); }
        }
        for (const haptics::ParamHelp& h : haptics::help_detail::kHelp)
        {
            const bool shared = h.effect[0] == '*' && h.effect[1] == '\0';
            bool found = false;
            for (int i = 0; i < haptics::EFFECT_COUNT && !found; ++i)
            {
                const haptics::EffectInfo& info = haptics::effectInfo(i);
                if (!shared && std::strcmp(h.effect, info.key) != 0) continue;
                for (int p = 0; p < info.paramCount && !found; ++p)
                    found = std::strcmp(h.key, info.params[p].key) == 0;
            }
            if (!found) { ++orphans; std::printf("  help text for no setting: %s.%s\n", h.effect, h.key); }
        }
        CHECK(missing == 0, "help: every setting in the registry has its hover text");
        CHECK(orphans == 0, "help: every hover text names a setting that exists");
    }

    // ================= Surface: load follow and spin follow =================
    // WheelLoad (each tyre's load share; in the air by its suspension
    // travel), DrivelineSlip (the driven wheels' spin from the engine's
    // speed through the gear) and the Surface model's two factors. The
    // figures are the ones the help text quotes; the travel figures are
    // Richard Burns Rally's (Comb I: the droop stop at -397.4 mm, the car
    // running around -280).
    {
        using haptics::WheelLoad; using haptics::DrivelineSlip; using haptics::SurfaceModel;
        using haptics::SurfaceParams; using haptics::Part;
        const double dt = 0.0005, kPi2 = 2.0 * 3.14159265358979;

        // ---- the Surface model's factors ----
        CHECK(SurfaceModel::loadFactor(0.0, 2.5) == 1.0 && SurfaceModel::loadFactor(0.0, 0.0) == 1.0,
              "surface load follow: at 0 a stone strikes as it always did, whatever the load");
        approx(SurfaceModel::loadFactor(1.0, 2.5), 1.6, 1e-12, "surface load follow: at 1 a compression strikes up to 1.6 times as hard");
        approx(SurfaceModel::loadFactor(1.0, 0.4), 0.4, 1e-12, "surface load follow: at 1 a tyre carrying 0.4 of its usual load strikes at 0.4");
        approx(SurfaceModel::loadFactor(0.5, 0.4), 0.7, 1e-12, "surface load follow: at 0.5, half the way");
        CHECK(SurfaceModel::loadFactor(std::nan(""), 0.4) == 1.0 && SurfaceModel::loadFactor(1.0, std::nan("")) == 1.0,
              "surface load follow: a follow or a share that is not a number changes nothing");
        CHECK(SurfaceModel::spinFactor(0.0, 0.9) == 1.0, "surface spin follow: at 0 no stone is added, whatever the spin");
        CHECK(SurfaceModel::spinFactor(1.0, 0.15) == 1.0 && SurfaceModel::spinFactor(1.0, 0.10) == 1.0 && SurfaceModel::spinFactor(1.0, -0.4) == 1.0,
              "surface spin follow: none at a slip of 15 percent or under (plain traction), nor locking");
        approx(SurfaceModel::spinFactor(1.0, 0.5), 2.0, 1e-12, "surface spin follow: at 1 twice as many at 50 percent");
        approx(SurfaceModel::spinFactor(1.0, 3.0), 2.0, 1e-12, "surface spin follow: ...and no more past it");
        approx(SurfaceModel::spinFactor(1.0, 0.325), 1.5, 1e-12, "surface spin follow: half way there, half as many again");
        CHECK(SurfaceParams().loadFollow == 0.0 && SurfaceParams().spinFollow == 0.0, "surface load follow, spin follow: both off by default");

        // ---- the model plays them ----
        {
            // FL's force and post traces over 20 s of gravel at 20 m/s; each
            // cycle's load share and spin given by the callers (none: not driven).
            struct Trace { std::vector<double> f, p; uint64_t struck = 0; };
            auto runM = [&](const SurfaceParams& q, double share, double spin, int stopDrivingAt) {
                Trace tr; SurfaceModel m;
                for (int i = 0; i < 40000; ++i)
                {
                    for (int w = 0; w < 4; ++w)
                    {
                        m.driveSurface(w, SurfGravel); m.driveWet(w, 0.0);
                        if (i < stopDrivingAt) { if (share >= 0.0) m.driveLoad(w, share); m.driveSpin(w, spin); }
                    }
                    m.driveSpeed(20.0);
                    m.step(dt, q);
                    const SurfaceModel::Out o = m.outputFor(Part::FL);
                    tr.f.push_back(o.force); tr.p.push_back(o.pos);
                }
                tr.struck = m.stonesStruck(WheelFL);
                return tr;
            };
            SurfaceParams q; q.stones = 0.1; q.crunch = 0.0;   // quiet stones and nothing else: the output stays on the straight part of its knee
            const Trace base = runM(q, -1.0, 0.0, 0);
            const Trace off  = runM(q, 2.0, 0.9, 40000);
            CHECK(off.f == base.f && off.p == base.p, "surface: with load follow and spin follow at 0, a load and a spin driven change not a bit");
            double peak = 0.0; for (double x : base.f) peak = std::max(peak, std::fabs(x));
            CHECK(peak < 0.6 / 1.6, "surface (setup: the stones stay on the straight part of the knee, under 0.375)");
            SurfaceParams ql = q; ql.loadFollow = 1.0;
            const Trace hard = runM(ql, 1.6, 0.0, 40000), light = runM(ql, 0.4, 0.0, 40000);
            double eh = 0.0, el = 0.0, ep = 0.0;
            for (size_t i = 0; i < base.f.size(); ++i)
            {
                eh = std::max(eh, std::fabs(hard.f[i] - 1.6 * base.f[i]));
                el = std::max(el, std::fabs(light.f[i] - 0.4 * base.f[i]));
                ep = std::max(ep, std::fabs(hard.p[i] - 1.6 * base.p[i]));
            }
            CHECK(hard.struck == base.struck && eh < 1e-12 && ep < 1e-12,
                  "surface load follow 1: a tyre at 1.6 of its load strikes the same stones 1.6 times as hard (shaker and post)");
            CHECK(el < 1e-12, "surface load follow 1: ...one at 0.4 of it, 0.4 as hard");
            // Driven only for the first 10 s: from a moment past then (the
            // last stones rung out) it plays as if never driven.
            const Trace half = runM(ql, 1.6, 0.0, 20000);
            bool after = true;
            for (size_t i = 20000 + 400; i < base.f.size(); ++i) after = after && half.f[i] == base.f[i];
            CHECK(after, "surface load follow: a share not driven this cycle is the usual (1), not the last one driven");
            SurfaceParams qs = q; qs.spinFollow = 1.0;
            const Trace grip = runM(qs, -1.0, 0.12, 40000);
            CHECK(grip.f == base.f, "surface spin follow 1: a slip of 12 percent (plain traction) adds none, to the bit");
            // 200 s of gravel (about 1400 stones off, 2800 on): the count
            // is a random draw, so long enough that twice is twice.
            auto count = [&](const SurfaceParams& p, double spin) {
                SurfaceModel m;
                for (int i = 0; i < 400000; ++i)
                {
                    for (int w = 0; w < 4; ++w) { m.driveSurface(w, SurfGravel); m.driveWet(w, 0.0); m.driveSpin(w, spin); }
                    m.driveSpeed(20.0);
                    m.step(dt, p);
                }
                return static_cast<double>(m.stonesStruck(WheelFL));
            };
            const double c0 = count(q, 0.5), c1 = count(qs, 0.5);
            std::printf("  surface spin follow 1: %.0f stones on FL in 200 s with the tyre spinning at 50 percent, %.0f with spin follow off\n", c1, c0);
            CHECK(c1 > 1.85 * c0 && c1 < 2.15 * c0, "surface spin follow 1: twice as many stones at 50 percent spin");
        }

        // ---- WheelLoad: the travel only, a rally car on a stage ----
        {
            WheelLoad wl;
            WheelLoad::In in; in.live = true; in.speedMs = 25.0; in.travelSent = true; in.heaveSent = true;
            bool everAir = false;
            auto run = [&](double sec, double heave, auto travelAt) {
                const int n = static_cast<int>(std::lround(sec / dt));
                for (int i = 0; i < n; ++i)
                {
                    for (int w = 0; w < 4; ++w) in.travelMm[w] = travelAt(w, i * dt);
                    in.heaveMs2 = heave;
                    wl.step(dt, in);
                    for (int w = 0; w < 4; ++w) everAir = everAir || wl.air(w);
                }
            };
            // 20 s of a rough stage, never more than 55 mm out from where it runs.
            run(20.0, 0.0, [&](int w, double t) { return -280.0 + 40.0 * std::sin(kPi2 * 1.3 * t + w) + 15.0 * std::sin(kPi2 * 7.1 * t); });
            approx(wl.usualMm(WheelFL), -280.0, 3.0, "wheel load: the usual level learned on a rough stage");
            CHECK(!everAir && !wl.stopKnown(WheelFL) && !wl.stopKnown(WheelRR), "wheel load: a rough stage teaches no droop stop and puts no tyre in the air");
            // The inside wheel of a long steady corner: flat 45 mm out for
            // 2 s, the body carried, not falling.
            run(2.0, 0.0, [](int w, double) { return w == WheelFL ? -325.0 : -260.0; });
            CHECK(!wl.stopKnown(WheelFL) && !wl.air(WheelFL), "wheel load: a wheel hanging flat in a long corner, the body carried, is no stop");
            approx(wl.share(WheelFL), 0.5, 1e-9, "wheel load: before the car's first jump a share never goes under half");
            // A crest: the body falling, the wheels running out but never
            // holding flat.
            run(0.3, -9.8, [](int, double t) { return -280.0 - 110.0 * (t / 0.3); });
            CHECK(!wl.stopKnown(WheelFL), "wheel load: wheels running out with the body falling, never flat, are no stop");
            // A fast crest taken on the ground: the body reading -v^2/R
            // (25 m/s over a 100 m radius: -6.25), the wheels hanging flat
            // 60 mm out for a second. Not in the air: no stop.
            run(1.0, -6.5, [](int, double) { return -340.0; });
            CHECK(!wl.stopKnown(WheelFL), "wheel load: a fast crest on the ground (-6.5 m/s2, wheels flat 60 mm out) is no stop");
            // A flat hold with the body carried, falling for one moment at its end.
            run(1.0, 0.0, [](int, double) { return -340.0; });
            run(0.002, -9.8, [](int, double) { return -340.0; });
            CHECK(!wl.stopKnown(WheelFL), "wheel load: the body falling for a moment at the end of a flat hold is no stop (it falls all the hold)");
            // A flat hold with the body falling, only 10 mm out.
            run(0.2, -9.8, [](int, double) { return -290.0; });
            CHECK(!wl.stopKnown(WheelFL), "wheel load: a flat hold near where the suspension runs is no stop, the body falling or not");
            // Standing still, flat well out, the body reading a fall.
            in.speedMs = 0.0;
            run(1.0, -9.8, [](int, double) { return -340.0; });
            CHECK(!wl.stopKnown(WheelFL), "wheel load: nothing is learned standing still");
            in.speedMs = 25.0;
            // The jump: out towards the stop, settling onto it (the first 20 ms
            // a millimetre above), hanging there 0.4 s, the body falling.
            run(0.3, -8.0, [](int, double t) { return -280.0 - 100.0 * (t / 0.3); });
            run(0.4, -9.8, [](int, double t) { return t < 0.02 ? -396.2 : -397.4; });
            bool all = true;
            for (int w = 0; w < 4; ++w) all = all && wl.stopKnown(w) && wl.air(w);
            CHECK(all, "wheel load: the jump, each wheel hanging flat on its stop with the body falling: the stop learned, the tyre in the air");
            bool at = true;
            for (int w = 0; w < 4; ++w) at = at && std::fabs(wl.stopMm(w) + 397.4) < 0.05;
            CHECK(at, "wheel load: ...the stop where the wheel hangs furthest out, not where the hold began");
            approx(wl.share(WheelFL), 0.0, 0.02, "wheel load: a tyre hanging on its stop carries nothing");
            run(0.05, 20.0, [](int, double) { return -200.0; });
            CHECK(!wl.air(WheelFL) && wl.share(WheelFL) > 1.5, "wheel load: landed, on the ground and pressing hard");
            // In the air within 3 mm of the stop, on the ground again past 6.
            run(0.01, 0.0, [](int, double) { return -393.4; });
            CHECK(!wl.air(WheelFL), "wheel load: 4 mm above the stop from the ground: on the ground");
            run(0.01, 0.0, [](int, double) { return -397.0; });
            CHECK(wl.air(WheelFL), "wheel load: at the stop: in the air (one wheel, the body not falling: the stop once learned is enough)");
            run(0.01, 0.0, [](int, double) { return -392.4; });
            CHECK(wl.air(WheelFL), "wheel load: 5 mm above it from the air: still in the air");
            run(0.01, 0.0, [](int, double) { return -390.4; });
            CHECK(!wl.air(WheelFL), "wheel load: 7 mm above it: on the ground again");
            // The stream gone: unknown is on the ground, as usual; the stop kept.
            run(0.01, 0.0, [](int, double) { return -397.4; });
            in.live = false;
            run(0.01, 0.0, [](int, double) { return -397.4; });
            CHECK(!wl.air(WheelFL) && wl.share(WheelFL) == 1.0 && wl.stopKnown(WheelFL),
                  "wheel load: the stream gone, a tyre is on the ground and as usual (unknown), its stop kept");
            in.live = true;
            wl.reset();
            CHECK(!wl.stopKnown(WheelFL) && wl.share(WheelFL) == 1.0, "wheel load: reset forgets the car");
        }
        // ---- WheelLoad: a sender that leaves gravity in its accHeave (1 g
        // reading at rest), and a stop that turns out wrong ----
        {
            WheelLoad wl;
            WheelLoad::In in; in.live = true; in.speedMs = 25.0; in.travelSent = true; in.heaveSent = true;
            auto run = [&](double sec, double heave, auto travelAt) {
                for (int i = 0; i < static_cast<int>(std::lround(sec / dt)); ++i)
                { for (int w = 0; w < 4; ++w) in.travelMm[w] = travelAt(w, i * dt); in.heaveMs2 = heave; wl.step(dt, in); }
            };
            run(10.0, -9.8, [&](int w, double t) { return -280.0 + 40.0 * std::sin(kPi2 * 1.3 * t + w); });
            run(2.0, -9.8, [](int w, double) { return w == WheelFL ? -325.0 : -260.0; });
            CHECK(!wl.stopKnown(WheelFL), "wheel load, gravity in accHeave: a wheel hanging flat in a long corner at the usual reading is no stop");
            run(0.3, -17.0, [](int, double t) { return -280.0 - 100.0 * (t / 0.3); });
            run(0.4, -19.6, [](int, double) { return -397.4; });
            CHECK(wl.stopKnown(WheelFL) && wl.air(WheelFL), "wheel load, gravity in accHeave: ...the jump, 1 g under it, teaches the stop");
            // On the stop, rolling, the body carried, for 2.9 s: still in the
            // air; past 3 s the stop is taken for wrong and forgotten.
            run(2.9, -9.8, [](int, double) { return -397.4; });
            CHECK(wl.stopKnown(WheelFL) && wl.air(WheelFL), "wheel load: on the stop 2.9 s with the body carried: still in the air");
            run(0.2, -9.8, [](int, double) { return -397.4; });
            CHECK(!wl.stopKnown(WheelFL) && !wl.air(WheelFL), "wheel load: ...past 3 s the stop is taken for wrong and forgotten (on the ground)");
        }
        // ---- WheelLoad: the tyre loads, where sent, win for the share ----
        {
            WheelLoad wl;
            WheelLoad::In in; in.live = true; in.speedMs = 25.0; in.loadsSent = true; in.travelSent = true;
            auto run = [&](double sec, double load) {
                for (int i = 0; i < static_cast<int>(sec / dt); ++i)
                { for (int w = 0; w < 4; ++w) { in.load[w] = load; in.travelMm[w] = -280.0 + 30.0 * std::sin(i * dt * 9.0); } wl.step(dt, in); }
            };
            run(10.0, 3000.0);
            approx(wl.share(WheelRL), 1.0, 0.01, "wheel load, loads: as usual, 1");
            run(0.01, 4500.0);
            approx(wl.share(WheelRL), 1.5, 0.01, "wheel load, loads: half as much again, 1.5 (the travel not taken)");
            run(0.01, 0.0);
            CHECK(wl.share(WheelRL) == 0.0, "wheel load, loads: carrying nothing, 0");
        }

        // ---- DrivelineSlip: third gear's ratio, then the figure ----
        {
            DrivelineSlip ds;
            DrivelineSlip::In in;
            in.live = in.gearSent = in.rpmSent = in.vxSent = in.vySent = in.throttleSent = in.brakeSent = true;
            const double k3 = 4.88e-3, k4 = 6.02e-3;   // m/s per rpm (that run's third and fourth: 4.88 and 6.02 m/s per 1000 rpm)
            auto run = [&](double sec, int gear, double rpm, double vx, double thr) {
                for (int i = 0; i < static_cast<int>(std::lround(sec / dt)); ++i)
                { in.gear = gear; in.rpm = rpm; in.vxMs = vx; in.throttlePct = thr; ds.step(dt, in); }
            };
            // The gear number flipping every 0.3 s, the revs third gear's
            // all along: never held half a second, nothing learned.
            for (int k = 0; k < 20; ++k) run(0.3, (k & 1) ? 4 : 3, 20.0 / k3, 20.0, 0.0);
            CHECK(!ds.ratioKnown(3) && !ds.ratioKnown(4), "driveline slip: a gear never held half a second teaches nothing");
            run(0.4, 3, 20.0 / k3, 20.0, 0.0);
            CHECK(!ds.ratioKnown(3), "driveline slip: not learned before the gear has been held half a second");
            run(2.0, 3, 20.0 / k3, 20.0, 0.0);
            CHECK(ds.ratioKnown(3) && std::fabs(ds.ratio(3) / k3 - 1.0) < 1e-9, "driveline slip: third's ratio learned coasting");
            CHECK(!ds.valid(), "driveline slip: coasting, no figure (spin takes power)");
            run(0.5, 3, 1.3 * 20.0 / k3, 20.0, 100.0);
            CHECK(ds.valid() && std::fabs(ds.slip() - 0.30) < 1e-9, "driveline slip: on the throttle, the driven wheels 30 percent ahead read 0.30");
            run(0.1, 3, 1.3 * 20.0 / k3, 20.0, 40.0);
            CHECK(!ds.valid() && ds.slip() == 0.0, "driveline slip: under half throttle, no figure");
            // A gear change: the gear number moves before the revs do.
            run(0.1, 4, 1.3 * 20.0 / k3, 20.0, 100.0);
            CHECK(!ds.valid(), "driveline slip: in a gear not learned yet, no figure");
            run(0.2, 3, 1.3 * 20.0 / k3, 20.0, 100.0);
            CHECK(!ds.valid(), "driveline slip: back in third, none for 0.3 s (a gear change)");
            run(0.15, 3, 1.3 * 20.0 / k3, 20.0, 100.0);
            CHECK(ds.valid(), "driveline slip: ...then the figure again");
            in.anyAir = true; run(0.05, 3, 1.3 * 20.0 / k3, 20.0, 100.0); in.anyAir = false;
            CHECK(!ds.valid(), "driveline slip: a tyre in the air, no figure (it spins up freely)");
            run(0.2, 3, 1.3 * 20.0 / k3, 20.0, 100.0);
            CHECK(!ds.valid(), "driveline slip: ...nor for 0.3 s after it lands");
            run(0.15, 3, 1.3 * 20.0 / k3, 20.0, 100.0);
            CHECK(ds.valid(), "driveline slip: ...then again");
            in.clutchSent = true; in.clutchPct = 60.0; run(0.05, 3, 1.3 * 20.0 / k3, 20.0, 100.0);
            CHECK(!ds.valid(), "driveline slip: the clutch down (where sent), no figure");
            in.clutchPct = 0.0;
            in.live = false; run(0.05, 3, 1.3 * 20.0 / k3, 20.0, 100.0); in.live = true;
            CHECK(!ds.valid() && ds.slip() == 0.0, "driveline slip: the stream gone, no figure (unknown, not 0 spin)");
            run(0.2, 3, 1.3 * 20.0 / k3, 20.0, 100.0);
            CHECK(!ds.valid(), "driveline slip: the stream back, none for 0.3 s");
            run(0.15, 3, 1.3 * 20.0 / k3, 20.0, 100.0);
            CHECK(ds.valid(), "driveline slip: ...then the figure again");
            // Learning only off the power: 5 s of fourth at full throttle,
            // its wheels 8 percent ahead (plain traction on gravel), teach
            // nothing; light throttle then teaches the rolling ratio.
            run(5.0, 4, 1.08 * 20.0 / k4, 20.0, 100.0);
            CHECK(!ds.ratioKnown(4), "driveline slip: full throttle teaches no ratio (its few percent of plain traction would read as rolling)");
            run(3.0, 4, 20.0 / k4, 20.0, 20.0);
            CHECK(ds.ratioKnown(4) && std::fabs(ds.ratio(4) / k4 - 1.0) < 1e-9, "driveline slip: ...light throttle does");
            // Sideways, coasting: no learning (a slide is no rolling).
            in.vyMs = 20.0 * std::tan(20.0 * 3.14159265358979 / 180.0);
            run(3.0, 5, 20.0 / 7.26e-3, 20.0, 0.0);
            CHECK(!ds.ratioKnown(5), "driveline slip: coasting 20 degrees sideways teaches no ratio");
            in.vyMs = 0.0;
            // A gear whose samples never agree (first gear, used only off the line).
            for (int i = 0; i < static_cast<int>(6.0 / dt); ++i)
            { in.gear = 1; in.vxMs = 8.0; in.rpm = 8.0 / 2.65e-3 * (1.0 + 0.12 * std::sin(kPi2 * 2.3 * i * dt)); in.throttlePct = 10.0; ds.step(dt, in); }
            CHECK(!ds.ratioKnown(1), "driveline slip: a gear whose samples never agree within 3 percent stays unknown");
            // What keeps a sample out of the learning: the brake, the clutch
            // down (where sent), a tyre in the air lately, crawling, the
            // engine idling (the clutch down where it is not sent).
            const double k6 = 8.5e-3;
            in.brakePct = 20.0; run(3.0, 6, 20.0 / k6, 20.0, 0.0); in.brakePct = 0.0;
            CHECK(!ds.ratioKnown(6), "driveline slip: coasting on the brake teaches no ratio");
            in.clutchSent = true; in.clutchPct = 60.0; run(3.0, 6, 20.0 / k6, 20.0, 0.0); in.clutchPct = 0.0; in.clutchSent = false;
            CHECK(!ds.ratioKnown(6), "driveline slip: ...nor with the clutch down");
            for (int i = 0; i < static_cast<int>(3.0 / dt); ++i)
            { in.anyAir = (i % 400) == 0; in.gear = 6; in.rpm = 20.0 / k6; in.vxMs = 20.0; in.throttlePct = 0.0; ds.step(dt, in); }
            in.anyAir = false;
            CHECK(!ds.ratioKnown(6), "driveline slip: ...nor with a tyre in the air every 0.2 s");
            run(3.0, 6, 2500.0, 3.0, 0.0);
            CHECK(!ds.ratioKnown(6), "driveline slip: ...nor crawling (3 m/s)");
            run(3.0, 6, 1000.0, 12.0, 0.0);
            CHECK(!ds.ratioKnown(6), "driveline slip: ...nor the engine idling while the car rolls on (the clutch down, not sent)");
            // The gear learner's own figure, where it has the gear: a first
            // value 30 percent off it is not taken, one 5 percent off is.
            in.refKnown = true; in.refK = 1.3 * k6;
            run(3.0, 6, 20.0 / k6, 20.0, 0.0);
            CHECK(!ds.ratioKnown(6), "driveline slip: a ratio 30 percent off the gear learner's is not taken");
            in.refK = 1.05 * k6;
            run(3.0, 6, 20.0 / k6, 20.0, 0.0);
            CHECK(ds.ratioKnown(6), "driveline slip: ...one 5 percent off it is");
            in.refKnown = false;
            // Neutral, reverse and a gear past eighth: no figure.
            bool none = true;
            for (int g : { 0, -1, 9 }) { run(0.5, g, 1.3 * 20.0 / k3, 20.0, 100.0); none = none && !ds.valid(); }
            CHECK(none, "driveline slip: neutral, reverse and a ninth gear give no figure");
            ds.reset();
            CHECK(!ds.ratioKnown(3) && !ds.valid(), "driveline slip: reset forgets the car");
        }
    }

    std::printf("\nTestHaptics: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
