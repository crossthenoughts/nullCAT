// SPDX-FileCopyrightText: 2026 Tim Palmgren (Ø Werks) <tim@zerowerks.co.nz>
// SPDX-License-Identifier: GPL-3.0-or-later
//
// TestSlideFromVelocity - the rear axle's sideways angle from the car's
// velocity and turn rate (SlideFromVelocity.h), no layer, no controller:
//   V-1 a car turning without sliding reads zero, whichever way the sender
//       counts its turn rate, known or not; counted the wrong way it would
//       read a slide that is not there (why the way is learned);
//   V-2 a rear slide of 10 deg reads 10 deg once the way is known, for a
//       sender counting to the left and one counting to the right; not
//       known yet, it reads short (never long);
//   V-3 the way is learned from the driving: a slide votes, a second of it
//       settles it, either way round, at any loop rate; a car on rails
//       never votes, nor one too slow, barely turning or barely sideways;
//   V-4 a flick (votes the wrong way for half a second) does not turn a
//       settled sense, nor does the catch of a first slide unsettle it;
//       five seconds against it does;
//   V-5 a paused game resending one frame adds no more than kFrozenSec;
//   V-6 rolling backwards: the angle against the size of the forward speed,
//       and no vote; near a standstill the speed under it has a floor;
//   V-7 the arm is half the wheelbase where one is sent, half of 2.7 m
//       where it is not (or is not one);
//   V-8 values that are not finite, or that no car can show, give zero and
//       change nothing.
#include "../src/SlideFromVelocity.h"
#include <cmath>
#include <cstdio>
#include <limits>

static int g_pass = 0, g_fail = 0;
static void check(bool ok, const char* what)
{
    std::printf("[%s] %s\n", ok ? "PASS" : "FAIL", what);
    (ok ? g_pass : g_fail)++;
}
static bool near(double got, double want, double tol) { return std::fabs(got - want) <= tol; }

int main()
{
    const double PI = 3.14159265358979323846, D = 180.0 / PI;
    const double arm = SlideFromVelocity::armM(0.0);
    const double dt = 0.002;
    // A left turn at 20 m/s and 0.5 rad/s. On rails the centre moves to the
    // left by turn rate x arm; with the rear sliding out by 10 deg the rear
    // axle moves to the right by 20 x tan(10 deg) on top.
    const double vx = 20.0, turnL = 0.5, yawL = turnL * D;
    const double railsVy = turnL * arm;
    const double slideVy = railsVy - vx * std::tan(10.0 / D);

    // ---- V-1 no slide reads zero ----
    {
        check(near(arm, 1.35, 1e-9), "V-1 the arm with no wheelbase sent is 1.35 m");
        check(SlideFromVelocity::rearAngleDeg(vx, railsVy, yawL, 0.0, +1) < 0.01,
              "V-1 on rails, the turn counted left and known so: 0 deg");
        check(SlideFromVelocity::rearAngleDeg(vx, railsVy, -yawL, 0.0, -1) < 0.01,
              "V-1 on rails, the turn counted right and known so: 0 deg");
        check(SlideFromVelocity::rearAngleDeg(vx, railsVy, yawL, 0.0, 0) < 0.01
              && SlideFromVelocity::rearAngleDeg(vx, railsVy, -yawL, 0.0, 0) < 0.01,
              "V-1 on rails, the way not known yet: 0 deg either way");
        // Counted the wrong way round, the turn's share is added where it
        // should come off: a slide that is not there.
        check(near(SlideFromVelocity::rearAngleDeg(vx, railsVy, yawL, 0.0, -1), std::atan2(2.0 * railsVy, vx) * D, 1e-9)
              && SlideFromVelocity::rearAngleDeg(vx, railsVy, yawL, 0.0, -1) > 3.5,
              "V-1 on rails with the turn counted the wrong way: 3.9 deg of slide that is not there");
        check(SlideFromVelocity::rearAngleDeg(vx, -railsVy, -yawL, 0.0, +1) < 0.01, "V-1 a right turn on rails: 0 deg");
    }

    // ---- V-2 a 10 deg rear slide ----
    {
        check(near(SlideFromVelocity::rearAngleDeg(vx, slideVy, yawL, 0.0, +1), 10.0, 0.01),
              "V-2 a 10 deg rear slide, the turn counted left: 10 deg");
        check(near(SlideFromVelocity::rearAngleDeg(vx, slideVy, -yawL, 0.0, -1), 10.0, 0.01),
              "V-2 ...the turn counted right: 10 deg");
        check(near(SlideFromVelocity::rearAngleDeg(vx, -slideVy, -yawL, 0.0, +1), 10.0, 0.01),
              "V-2 ...in a right turn: 10 deg");
        const double unknown = SlideFromVelocity::rearAngleDeg(vx, slideVy, yawL, 0.0, 0);
        check(unknown > 5.0 && unknown < 7.0, "V-2 the way not known yet: short (6.2 deg), never long");
        // Straight and sideways (no turn): the plain angle, any sense.
        check(near(SlideFromVelocity::rearAngleDeg(20.0, 2.0, 0.0, 0.0, 0), std::atan2(2.0, 20.0) * D, 1e-9)
              && near(SlideFromVelocity::rearAngleDeg(20.0, -2.0, 0.0, 0.0, +1), std::atan2(2.0, 20.0) * D, 1e-9),
              "V-2 no turn: the plain angle of the sideways speed");
    }

    // ---- V-3 the way is learned from the driving ----
    {
        SlideFromVelocity left, right, rails;
        double firstLeft = -1.0;
        for (int i = 0; i < 400; ++i)   // 0.8 s: not settled yet
        {
            const double a = left.update(vx, slideVy + 1e-6 * (i & 1), yawL, 0.0, dt);
            if (i == 0) firstLeft = a;
            right.update(vx, slideVy + 1e-6 * (i & 1), -yawL, 0.0, dt);
        }
        check(left.turnSense() == 0 && right.turnSense() == 0, "V-3 0.8 s of a slide: not settled yet");
        check(firstLeft > 5.0 && firstLeft < 7.0, "V-3 ...and until then the short reading");
        double lastLeft = 0.0, lastRight = 0.0;
        for (int i = 0; i < 200; ++i)   // 0.4 s more
        {
            lastLeft  = left.update(vx, slideVy + 1e-6 * (i & 1), yawL, 0.0, dt);
            lastRight = right.update(vx, slideVy + 1e-6 * (i & 1), -yawL, 0.0, dt);
        }
        check(left.turnSense() == +1, "V-3 1.2 s of a slide, the turn sent above zero to the left: known as left");
        check(right.turnSense() == -1, "V-3 ...sent above zero to the right: known as right");
        check(near(lastLeft, 10.0, 0.01) && near(lastRight, 10.0, 0.01), "V-3 ...and both then read the slide's 10 deg");
        for (int i = 0; i < 30000; ++i) rails.update(vx, railsVy + 1e-6 * (i & 1), yawL, 0.0, dt);   // a minute
        check(rails.turnSense() == 0 && rails.voteSec == 0.0, "V-3 a minute on rails: no vote (the sideways speed is the turn's own)");
        // Too slow, or barely turning: no vote either.
        SlideFromVelocity slow, gentle;
        for (int i = 0; i < 5000; ++i)
        {
            slow.update(6.0, -2.0 + 1e-6 * (i & 1), yawL, 0.0, dt);
            gentle.update(vx, -2.0 + 1e-6 * (i & 1), 2.0, 0.0, dt);
        }
        check(slow.voteSec == 0.0, "V-3 under 8 m/s: no vote");
        check(gentle.voteSec == 0.0, "V-3 turning under 3 deg/s: no vote");
        // Barely sideways (0.2 m/s, though three times the turn's share): no vote.
        SlideFromVelocity faint;
        for (int i = 0; i < 5000; ++i) faint.update(vx, -0.2 + 1e-6 * (i & 1), 3.5, 0.0, dt);
        check(faint.voteSec == 0.0, "V-3 a sideways speed under 0.3 m/s: no vote");
        // Seconds, not cycles: at a 2 kHz loop the same 0.8 s and 1.2 s.
        SlideFromVelocity fast;
        for (int i = 0; i < 1600; ++i) fast.update(vx, slideVy + 1e-6 * (i & 1), yawL, 0.0, 0.0005);
        const bool notYet = fast.turnSense() == 0;
        for (int i = 0; i < 800; ++i) fast.update(vx, slideVy + 1e-6 * (i & 1), yawL, 0.0, 0.0005);
        check(notYet && fast.turnSense() == +1 && near(fast.voteSec, 1.2, 0.01), "V-3 at a 2 kHz loop: not settled at 0.8 s, settled at 1.2 s");
    }

    // ---- V-4 a flick does not turn it; five seconds against it does ----
    {
        SlideFromVelocity s;
        for (int i = 0; i < 30000; ++i) s.update(vx, slideVy + 1e-6 * (i & 1), yawL, 0.0, dt);   // a minute of slides
        check(s.turnSense() == +1 && near(s.voteSec, SlideFromVelocity::kVoteCapSec, 1e-9), "V-4 a minute of slides: known, the count at its cap (4 s)");
        // The car turning right while still sliding as in the left turn.
        for (int i = 0; i < 250; ++i) s.update(vx, slideVy + 1e-6 * (i & 1), -yawL, 0.0, dt);    // 0.5 s
        check(s.turnSense() == +1, "V-4 a flick (0.5 s of votes the other way): still known as left");
        for (int i = 0; i < 2300; ++i) s.update(vx, slideVy + 1e-6 * (i & 1), -yawL, 0.0, dt);   // 4.6 s more: 5.1 s in all
        check(s.turnSense() == -1, "V-4 5.1 s the other way: turned (the cap keeps an old count from outvoting the driving)");
        // A first slide just long enough to settle it, then its catch votes
        // the other way for a moment: still settled. Well back: not any more.
        SlideFromVelocity first;
        for (int i = 0; i < 525; ++i) first.update(vx, slideVy + 1e-6 * (i & 1), yawL, 0.0, dt);    // 1.05 s
        const bool settled = first.turnSense() == +1;
        for (int i = 0; i < 100; ++i) first.update(vx, slideVy + 1e-6 * (i & 1), -yawL, 0.0, dt);   // 0.2 s against: 0.85 s net
        check(settled && first.turnSense() == +1, "V-4 settled at 1.05 s, 0.2 s against: still settled (0.85 s net)");
        for (int i = 0; i < 200; ++i) first.update(vx, slideVy + 1e-6 * (i & 1), -yawL, 0.0, dt);   // 0.4 s more: 0.45 s net
        check(first.turnSense() == 0, "V-4 ...back under half a second net: not known any more");
    }

    // ---- V-5 a paused game teaches nothing ----
    {
        SlideFromVelocity s;
        for (int i = 0; i < 30000; ++i) s.update(vx, slideVy, yawL, 0.0, dt);   // a minute of one frame
        check(s.turnSense() == 0 && s.voteSec < SlideFromVelocity::kFrozenSec + 2.0 * dt,
              "V-5 one frame resent for a minute: no more than 0.1 s of votes");
        // A sender at 20 lines a second (each value held 50 ms) still counts in full.
        SlideFromVelocity slowSender;
        for (int i = 0; i < 1000; ++i) slowSender.update(vx, slideVy + 1e-6 * ((i / 25) & 1), yawL, 0.0, dt);   // 2 s
        check(slowSender.turnSense() == +1 && slowSender.voteSec > 1.9, "V-5 a sender at 20 lines a second: every second counts");
    }

    // ---- V-6 backwards, and near a standstill ----
    {
        check(near(SlideFromVelocity::rearAngleDeg(-10.0, 0.5, 0.0, 0.0, 0), std::atan2(0.5, 10.0) * D, 1e-9),
              "V-6 rolling backwards at 10 m/s: 2.9 deg, not 177");
        SlideFromVelocity s;
        for (int i = 0; i < 5000; ++i) s.update(-vx, slideVy + 1e-6 * (i & 1), yawL, 0.0, dt);
        check(s.voteSec == 0.0, "V-6 ...and no vote going backwards");
        check(near(SlideFromVelocity::rearAngleDeg(0.5, 0.5, 0.0, 0.0, 0), std::atan2(0.5, 3.0) * D, 1e-9),
              "V-6 at 0.5 m/s: the speed under the angle is never below 3 m/s (9.5 deg, not 45)");
        check(SlideFromVelocity::rearAngleDeg(0.0, 0.0, 0.0, 0.0, +1) == 0.0, "V-6 standing: 0 deg");
    }

    // ---- V-7 the arm ----
    {
        check(near(SlideFromVelocity::armM(3.2), 1.6, 1e-9), "V-7 a wheelbase of 3.2 m: the arm is 1.6 m");
        check(near(SlideFromVelocity::armM(0.3), 1.35, 1e-9) && near(SlideFromVelocity::armM(9.0), 1.35, 1e-9)
              && near(SlideFromVelocity::armM(-2.0), 1.35, 1e-9)
              && near(SlideFromVelocity::armM(std::numeric_limits<double>::quiet_NaN()), 1.35, 1e-9),
              "V-7 a wheelbase that is not one (0.3, 9, -2, not a number): 1.35 m");
        check(SlideFromVelocity::rearAngleDeg(vx, turnL * 1.6, yawL, 3.2, +1) < 0.01, "V-7 on rails with the 3.2 m wheelbase sent: 0 deg");
        check(SlideFromVelocity::rearAngleDeg(vx, turnL * 1.6, yawL, 0.0, +1) > 0.3, "V-7 ...the same car with none sent reads the difference (0.36 deg)");
    }

    // ---- V-8 values that are not finite ----
    {
        const double nan = std::numeric_limits<double>::quiet_NaN(), inf = std::numeric_limits<double>::infinity();
        SlideFromVelocity s;
        for (int i = 0; i < 300; ++i) s.update(vx, slideVy + 1e-6 * (i & 1), yawL, 0.0, dt);
        const double before = s.voteSec;
        check(s.update(nan, slideVy, yawL, 0.0, dt) == 0.0 && s.update(vx, inf, yawL, 0.0, dt) == 0.0
              && s.update(vx, slideVy, nan, 0.0, dt) == 0.0 && s.voteSec == before,
              "V-8 a value that is not a number: 0 deg, and the votes as they were");
        // A turn rate or a speed no car can show (a sender's heading
        // wrapping round, a reset): no angle, no vote.
        check(s.update(vx, slideVy, 2000.0, 0.0, dt) == 0.0 && s.update(300.0, slideVy, yawL, 0.0, dt) == 0.0
              && s.update(vx, -200.0, yawL, 0.0, dt) == 0.0 && s.voteSec == before,
              "V-8 a turn rate of 2000 deg/s, or 300 m/s forward, or 200 m/s sideways: 0 deg, and the votes as they were");
        check(s.update(vx, -30.0, 700.0, 0.0, dt) > 0.0, "V-8 (700 deg/s and 30 m/s sideways, a spinning car, is still read)");
    }

    std::printf("TestSlideFromVelocity: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}
