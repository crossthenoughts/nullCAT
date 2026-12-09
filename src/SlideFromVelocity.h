// SPDX-FileCopyrightText: 2026 Tim Palmgren (Ø Werks) <tim@zerowerks.co.nz>
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
// ============================================================
// SlideFromVelocity - the car's own slide, for a game that sends no tyre
// slip at all (DiRT Rally, Richard Burns Rally, iRacing): the REAR axle's
// sideways angle to the road, in degrees, worked out from the car's
// velocity along and across itself (velSurge, velSway: m/s, forward and
// to the left above zero, fixed on the wire) and the rate it turns at
// (yawRate, deg/s). The Lateral slip tile's last source (HapticLaws.h).
//
// The velocity is the car's centre's. The rear axle sits behind it, so
// while the car turns the axle moves sideways against the centre by the
// turn rate x the distance back (the arm). The rear tyres' angle is then
//
//     atan( (velSway - turnLeft x arm) / |velSurge| )
//
// with turnLeft the turn rate counted to the left, rad/s. That is a tyre
// slip angle as a sim sends its own (both rears share it, bar their toe),
// so the tile plays it by the same peak deg, onset and learning. Against
// the game's own rear slip angle on four captures (Le Mans Ultimate and
// rFactor 2, 2026-12-09): r 0.97 to 0.99, slope 1.01 to 1.07, the mean
// error 0.1 to 0.8 deg, 0.1 to 1.0 deg in the slides. The car's angle at
// its centre alone read a clean lap at half (r 0.67): the turn's own share
// is as large as the tyres' until the car slides.
//
// The fronts' angle needs the steering angle too, which no sender gives:
// this law says nothing about the fronts.
//
// Which way a sender counts the turn rate is not fixed on the wire (the
// rates go out "as the sim gives them"), and counted the wrong way the
// turn's share is added where it should come off (r 0.33 on the clean
// lap). So it is learned from the driving. While the rear tyres hold the
// car into its turn the centre's sideways speed is at most turn rate x arm
// towards the inside; one larger than that can only point out of the
// turn, against the turn's own sign. Every such moment is a vote
// (kVoteX x the arm's share at least, above kVoteMinMs and
// kVoteMinTurnDegS), kept as seconds for less seconds against, within
// +-kVoteCapSec; the way is known from kVoteKnownSec, and stays known
// until the count has fallen back under kVoteLostSec (the catch of a
// first slide votes the other way for a moment: at the bare threshold
// the next slide would start on the short reading again). On the
// captures 84 to 100 % of the votes agreed (the rest are spins and
// flicks, where the car turns one way while still sliding the other). A
// paused game resending its last frame teaches nothing: no vote once the
// three values have stood still for kFrozenSec. A sample that cannot be
// true (a turn rate past kMaxYawDegS, a speed past kMaxSpeedMs: a
// sender's heading wrapping round, a reset) gives no angle and no vote.
//
// Until it is known the angle is only the part of the sideways speed the
// turning cannot explain either way (|velSway| less turn rate x arm,
// never below zero): it never reads a slide that is not there, and reads
// a real one short. A car in a tight turn at parking speed reads zero in
// both forms.
//
// The arm: half the wheelbase where the sender gives one (0.5 x it: the
// centre of mass is near the middle), else half of kDefaultWheelbaseM.
// A wrong arm is a small error: 0.2 m on a 20 m radius is 0.6 deg.
//
// Rolling backwards is no slide (the tyres roll): the angle is against
// the size of the forward speed, never below kMinSpeedMs.
//
// With the law itself run over the seven captures that have driving in
// them, the turn rate sent each way round (2026-12-09): the way was
// learned right every time and never turned back, within a second of
// the first slide; on a lap with no slide at all it took about 40 s of
// driving (only the fast corners vote). It is the sender's way of counting, not the car's, so the laws
// keep it over a car change and start it over with another game
// (HapticLaws.h).
//
// RT-safe: plain doubles, no allocation, no strings.
// ============================================================

#include <algorithm>
#include <cmath>

struct SlideFromVelocity
{
    static constexpr double kDefaultWheelbaseM = 2.7;
    static constexpr double kMinWheelbaseM     = 1.0, kMaxWheelbaseM = 5.0;   // a sent wheelbase outside these is not one
    static constexpr double kMinSpeedMs        = 3.0;    // the forward speed under the angle, never below this
    static constexpr double kVoteX             = 1.5;    // a vote: the sideways speed at this many times turn rate x arm
    static constexpr double kVoteMinMs         = 0.3;    // ...and at least this, m/s
    static constexpr double kVoteMinSpeedMs    = 8.0;    // ...the car moving forward at this or more
    static constexpr double kVoteMinTurnDegS   = 3.0;    // ...and turning at this or more
    static constexpr double kVoteKnownSec      = 1.0;    // the way is known from this many seconds, net
    static constexpr double kVoteLostSec       = 0.5;    // ...and not known any more under this many
    static constexpr double kVoteCapSec        = 4.0;    // ...and the count never passes this either way
    static constexpr double kFrozenSec         = 0.1;    // the same three values this long: a paused game, no vote
    static constexpr double kMaxYawDegS        = 720.0;  // no car turns faster: such a sample is not one
    static constexpr double kMaxSpeedMs        = 150.0;  // ...nor moves faster, along or across

    // Seconds of votes that the sender counts the turn rate to the LEFT,
    // less those that it counts it to the right.
    double voteSec = 0.0;
    // The way as settled (turnSense): +1, -1, or 0 not known.
    int    sense = 0;
    // The sample last seen and how long it has stood still.
    double lastSurge = 0.0, lastSway = 0.0, lastYaw = 0.0, sameSec = 0.0;

    // +1 the sender's turn rate is above zero turning left, -1 turning
    // right, 0 not known yet.
    int turnSense() const { return sense; }

    // The distance from the car's centre back to its rear axle, m.
    static double armM(double wheelbaseM)
    {
        const bool sent = wheelbaseM >= kMinWheelbaseM && wheelbaseM <= kMaxWheelbaseM;
        return 0.5 * (sent ? wheelbaseM : kDefaultWheelbaseM);
    }

    // The rear axle's sideways angle, deg (0 .. 90), from one sample: the
    // sense as turnSense() gives it. Pure: no state.
    static double rearAngleDeg(double velSurge, double velSway, double yawDegS, double wheelbaseM, int sense)
    {
        constexpr double kRadPerDeg = 3.14159265358979323846 / 180.0;
        const double turn = yawDegS * kRadPerDeg * armM(wheelbaseM);   // the arm's sideways speed, by the sender's count
        const double side = (sense != 0) ? std::fabs(velSway - sense * turn)
                                         : std::max(0.0, std::fabs(velSway) - std::fabs(turn));
        return std::atan2(side, std::max(kMinSpeedMs, std::fabs(velSurge))) / kRadPerDeg;
    }

    // One live sample held dtSec: takes its vote, then gives the angle.
    // Values that are not finite, or cannot be true, give 0 and no vote.
    double update(double velSurge, double velSway, double yawDegS, double wheelbaseM, double dtSec)
    {
        if (!std::isfinite(velSurge) || !std::isfinite(velSway) || !std::isfinite(yawDegS)) return 0.0;
        if (std::fabs(yawDegS) > kMaxYawDegS || std::fabs(velSurge) > kMaxSpeedMs || std::fabs(velSway) > kMaxSpeedMs) return 0.0;
        constexpr double kRadPerDeg = 3.14159265358979323846 / 180.0;
        const double turn = yawDegS * kRadPerDeg * armM(wheelbaseM);
        if (velSurge != lastSurge || velSway != lastSway || yawDegS != lastYaw)
        {
            lastSurge = velSurge; lastSway = velSway; lastYaw = yawDegS;
            sameSec = 0.0;
        }
        else sameSec += std::max(0.0, dtSec);
        if (dtSec > 0.0 && sameSec <= kFrozenSec && velSurge >= kVoteMinSpeedMs && std::fabs(yawDegS) >= kVoteMinTurnDegS
            && std::fabs(velSway) >= kVoteMinMs && std::fabs(velSway) > kVoteX * std::fabs(turn))
        {
            // Out of the turn: to the right in a left turn. Opposite signs
            // as sent = the sender counts the turn to the left.
            voteSec += (velSway * yawDegS < 0.0) ? dtSec : -dtSec;
            voteSec = std::max(-kVoteCapSec, std::min(kVoteCapSec, voteSec));
            if (voteSec >= kVoteKnownSec) sense = 1;
            else if (voteSec <= -kVoteKnownSec) sense = -1;
            else if ((sense == 1 && voteSec < kVoteLostSec) || (sense == -1 && voteSec > -kVoteLostSec)) sense = 0;
        }
        return rearAngleDeg(velSurge, velSway, yawDegS, wheelbaseM, sense);
    }
};
