// SPDX-FileCopyrightText: 2026 Tim Palmgren (Ø Werks) <tim@zerowerks.co.nz>
// SPDX-License-Identifier: GPL-3.0-or-later
// ============================================================
// TestMotionController.cpp  (Build 55 - P2-3)
//
// State machine tests for MotionController.
// Covers homing completion, FatalError handling, ESTOPPING,
// and PARKED behaviour. Uses MockA6Drive throughout.
//
// Cycle time: 10ms (100Hz). ESTOP_RAMP_SEC = 0.5s → 50 cycles.
// parkPos: parkMode="endstop" → ac.parkPos = homingBackoffMm = 1.5mm.
// ============================================================

#include <QtTest>
#include "../src/MotionController.h"
#include "../src/MockA6Drive.h"
#include "../src/Config.h"
#include "../src/Logging.h"

// ---- Helpers ----

// Build a minimal AppConfig for a single linear axis.
// parkMode="endstop" → parkPos = homingBackoffMm = 1.5mm.
static AppConfig makeSingleAxisConfig(double cycleHz   = 100.0,
                                      double strokeMm  = 100.0,
                                      double speedMmS  = 400.0,   // 0.2mm/cycle in-harness (see homingStepMm)
                                      double backoffMm = 1.5,
                                      int    torquePct = 25)
{
    DriveConfig dc;
    dc.slaveIndex           = 1;
    dc.axisType             = "linear_vertical";
    dc.strokeMm             = strokeMm;
    dc.homingSpeed       = speedMmS;
    dc.homingBackoffMm      = backoffMm;
    dc.homingTorquePct      = torquePct;
    dc.homeDirection        = "negative";
    dc.invertDir            = true;   // foldback fixture: retract = raw negative (see TestHomingSequence)
    dc.parkMode             = "endstop";    // parkPos = backoffMm = 1.5mm
    dc.maxVelocityMmS       = 200.0;
    dc.maxAccelerationMmS2  = 2000.0;
    dc.maxJerkMmS3          = 20000.0;
    dc.unparkTimeSec        = 0.1;
    dc.parkTimeSec          = 0.1;
    dc.countsPerMm          = 100.0;
    dc.ballscrewPitch       = 5.0;

    AppConfig cfg;
    cfg.controlLoopHz = static_cast<int>(cycleHz);
    cfg.numDrives     = 1;
    cfg.drives.push_back(dc);
    return cfg;
}

// Run process() N cycles with a single drive.
static MotionOutput runCycles(MotionController& mc, A6Drive* drive, int n)
{
    TelemetryData empty{};
    MotionOutput out{};
    A6Drive* drives[1] = { drive };
    for (int i = 0; i < n; ++i)
        mc.process(empty, out, drives, 1);
    return out;
}

// Run until axis reaches targetState or maxCycles expires.
// Returns true if targetState reached within maxCycles.
static bool runUntilState(MotionController& mc, A6Drive* drive,
                           AxisMotionState targetState, int maxCycles)
{
    TelemetryData empty{};
    A6Drive* drives[1] = { drive };
    for (int i = 0; i < maxCycles; ++i)
    {
        MotionOutput out{};
        mc.process(empty, out, drives, 1);
        if (mc.getAxisState(0) == targetState) return true;
    }
    return false;
}

// ---- Config re-apply helpers ------------------------------------------------
// configure() branches on BOTH axisType ("belt" vs everything else) and mode
// ("torque" / "pp" / csp), and the parkPos it derives additionally depends on
// parkMode. The re-apply tests below sweep that whole matrix rather than belts
// alone, because a regression in any one branch looks identical from the UI:
// "I changed a setting and it did nothing until I restarted the app."
static AppConfig makeAxisConfig(const char* axisType, const char* mode,
                                const char* parkMode, double strokeMm,
                                double backoffMm, double torqueMinPct = 5.0,
                                double torqueMaxPct = 50.0)
{
    DriveConfig dc;
    dc.slaveIndex           = 1;
    dc.invertDir            = true;   // foldback fixture: retract = raw negative (see TestHomingSequence)
    dc.axisType             = axisType;
    dc.mode                 = mode;
    dc.parkMode             = parkMode;
    dc.strokeMm             = strokeMm;
    dc.homingBackoffMm      = backoffMm;
    dc.homeDirection        = "negative";
    dc.homingSpeed       = 400.0;
    dc.homingTorquePct      = 25;
    dc.maxVelocityMmS       = 200.0;
    dc.maxAccelerationMmS2  = 2000.0;
    dc.maxJerkMmS3          = 20000.0;
    dc.unparkTimeSec        = 0.1;
    dc.parkTimeSec          = 0.1;
    dc.onlineHoldTimeoutSec = 5.0;
    dc.countsPerMm          = 100.0;
    dc.torqueMinPct         = torqueMinPct;
    dc.torqueMaxPct         = torqueMaxPct;

    AppConfig cfg;
    cfg.controlLoopHz       = 100;
    cfg.numDrives           = 1;
    cfg.blendTimeSec        = 0.1;
    cfg.blendMaxVelocityMmS = 20.0;
    cfg.drives.push_back(dc);
    return cfg;
}

// Cycles spent searching before the axis reaches ONLINE, under whichever config
// is currently in force. parkPos is NOT usable as the probe here: a PARKED axis
// holds its ACTUAL position while un-homed, and holds the home position (not
// parkPos) once homed (B222P). Homing speed, by contrast, flows straight through
// configure() -> HomingSequence::configure(), so a MotionController still holding
// a stale AxisConfig searches at the old speed and the cycle count does not move.
// Returns -1 if ONLINE is never reached.
static int cyclesToOnline(MotionController& mc, MockA6Drive& mock, int maxCycles = 20000)
{
    mc.startHoming();
    TelemetryData empty{};
    A6Drive* drives[1] = { &mock };
    for (int i = 0; i < maxCycles; ++i)
    {
        MotionOutput out{};
        mc.process(empty, out, drives, 1);
        if (mc.getAxisState(0) == AxisMotionState::ONLINE) return i;
    }
    return -1;
}

// Settled belt tension under the config in force. Belts tension ONLY via the
// command queue (the path every real surface uses), never via unpark.
static double settledBeltTorque(MotionController& mc)
{
    MotionCommand c;
    c.type = MotionCommand::Type::TensionBelts;
    mc.enqueueCommand(c);

    TelemetryData sd{};
    sd.valid        = true;
    // Belt demand zero, plus a 16-bit centre on a second channel so the frame
    // is not ALL-zero (the engine treats an all-zero frame as no-data).
    sd.numPositions = 2;
    sd.positions[0] = 0.0;
    sd.positions[1] = 32767.0;
    sd.packetType   = TelemetryPacketType::Motion;

    MotionOutput out{};
    for (int i = 0; i < 200; ++i) { out = MotionOutput{}; mc.process(sd, out, nullptr, 0); }
    return out.torques[0];
}

// ============================================================

class TestMotionController : public QObject
{
    Q_OBJECT

private slots:

    void initTestCase()
    {
        // TF-6: suppress log output during tests
        Logger::instance().setMinLevel(LogLevel::LVL_CRITICAL);
    }

    // ============================================================
    // Config re-apply: a second configure() fully replaces the first.
    //
    // Both EtherCAT init paths -- the Qt Initialize button (MainWindow) and
    // /api/init (WebServer) -- call configure() with the reloaded AppConfig, so
    // that a rig.json edit saved while EtherCAT was up reaches the engine on
    // Stop -> Initialize rather than needing an application restart. That is the
    // contract the config page now states; these tests pin the engine behaviour
    // it rests on, across every axis type and drive mode.
    // ============================================================

    // Position axes, per (axisType, mode, parkMode). Halving the search speed
    // must lengthen the search: if the re-apply is lost, the controller keeps
    // homing at the original speed and the count is unchanged.
    void reapply_positionAxis_takesNewHomingSpeed_data()
    {
        QTest::addColumn<QString>("axisType");
        QTest::addColumn<QString>("mode");
        QTest::addColumn<QString>("parkMode");

        QTest::newRow("linear_vertical/csp/endstop")   << "linear_vertical"   << "csp" << "endstop";
        QTest::newRow("linear_horizontal/csp/center")  << "linear_horizontal" << "csp" << "center";
        QTest::newRow("linear_vertical/pp/endstop")    << "linear_vertical"   << "pp"  << "endstop";
        QTest::newRow("linear_horizontal/pp/center")   << "linear_horizontal" << "pp"  << "center";
    }

    void reapply_positionAxis_takesNewHomingSpeed()
    {
        QFETCH(QString, axisType);
        QFETCH(QString, mode);
        QFETCH(QString, parkMode);

        const QByteArray at = axisType.toUtf8(), md = mode.toUtf8(), hm = parkMode.toUtf8();

        AppConfig fastCfg = makeAxisConfig(at.constData(), md.constData(), hm.constData(), 100.0, 1.5);
        fastCfg.drives[0].homingSpeed = 400.0;

        MotionController mc;
        mc.configure(fastCfg);

        MockA6Drive fastMock;
        fastMock.configure(1, 0.0, 0.05);
        fastMock.setHardstop(-2.0, true, 50.0);
        const int fastCycles = cyclesToOnline(mc, fastMock);
        QVERIFY2(fastCycles > 0, "axis never reached ONLINE under the first config");

        AppConfig slowCfg = fastCfg;
        slowCfg.drives[0].homingSpeed = 100.0;        // 4x slower search
        mc.configure(slowCfg);

        MockA6Drive slowMock;
        slowMock.configure(1, 0.0, 0.05);
        slowMock.setHardstop(-2.0, true, 50.0);
        const int slowCycles = cyclesToOnline(mc, slowMock);
        QVERIFY2(slowCycles > 0, "axis never reached ONLINE after re-apply");

        QVERIFY2(slowCycles > fastCycles,
                 qPrintable(QString("re-applied homing speed had no effect: %1 cycles then %2")
                            .arg(fastCycles).arg(slowCycles)));
    }

    // The reported symptom was belt settings specifically: tension limits are
    // consumed only through configure(), so a stale AxisConfig silently keeps
    // commanding the old tension.
    void reapply_beltTorque_takesNewTensionLimits()
    {
        MotionController mc;
        mc.setEmergencyStop(false);

        mc.configure(makeAxisConfig("belt", "torque", "endstop", 100.0, 1.5, 5.0, 50.0));
        const double lowFloor = settledBeltTorque(mc);

        mc.configure(makeAxisConfig("belt", "torque", "endstop", 100.0, 1.5, 20.0, 50.0));
        const double highFloor = settledBeltTorque(mc);

        QVERIFY2(highFloor > lowFloor,
                 qPrintable(QString("belt tension floor did not re-apply: %1 then %2")
                            .arg(lowFloor).arg(highFloor)));
    }

    // Belts are marked homed without a search; position axes must run the real
    // one. Switching axisType therefore has to rebind that branch too -- a stale
    // AxisConfig would leave a re-typed axis claiming a home reference it has
    // never established.
    void reapply_switchingAxisTypeRebindsHomingBranch()
    {
        MockA6Drive mock;
        mock.configure(1, 0.0, 0.05);
        mock.setHardstop(-2.0, true, 50.0);

        MotionController mc;
        mc.configure(makeAxisConfig("belt", "torque", "endstop", 100.0, 3.0));
        mc.startHoming();
        runCycles(mc, &mock, 5);
        QVERIFY2(mc.isAxisHomed(0), "belt should be marked homed without a search");

        mc.configure(makeAxisConfig("linear_vertical", "csp", "endstop", 100.0, 3.0));
        QVERIFY2(!mc.isAxisHomed(0), "configure() must clear the home reference");

        mc.startHoming();
        QCOMPARE((int)mc.getAxisState(0), (int)AxisMotionState::HOMING);
    }

    // Why both init paths guard the call on the loop being stopped: configure()
    // reseats every axis and drops the home reference. Pin it so the guard's
    // rationale cannot quietly stop being true.
    void reapply_resetsEveryAxisToParkedAndUnhomed()
    {
        MockA6Drive mock;
        mock.configure(1, 0.0, 0.05);
        mock.setHardstop(-2.0, true, 50.0);

        MotionController mc;
        mc.configure(makeSingleAxisConfig(100.0));
        mc.startHoming();
        QVERIFY(runUntilState(mc, &mock, AxisMotionState::ONLINE, 5000));
        QVERIFY(mc.isAxisHomed(0));

        mc.configure(makeSingleAxisConfig(100.0));
        QCOMPARE((int)mc.getAxisState(0), (int)AxisMotionState::PARKED);
        QVERIFY(!mc.isAxisHomed(0));
        QVERIFY(mc.needsRehome());
    }

    // ============================================================
    // Home frame direction: an inline axis (invertDir=false, retract = raw
    // positive) homes against a high-raw stop, and everything afterwards must
    // move AWAY from that stop. On pre-0.9.2 code the engineering frame had no
    // sign, so this exact sequence homed correctly and then commanded the
    // unpark HALF A STROKE THROUGH the hardstop -- the field failure that
    // motivated the frame fix. These two tests fail on that code.
    // ============================================================

    void inlineAxis_unparkMovesAwayFromStop_neverThroughIt()
    {
        AppConfig cfg = makeAxisConfig("linear_vertical", "csp", "endstop", 100.0, 1.5);
        cfg.drives[0].invertDir = false;            // inline: retract = raw positive

        MockA6Drive mock;
        mock.configure(1, 0.0, 0.05);
        mock.setHardstop(2.0, /*isMinLimit=*/false, 50.0);   // retracted stop at +2mm raw

        MotionController mc;
        mc.configure(cfg);
        mc.startHoming();

        // Home -> auto-unpark -> ONLINE, tracking the peak raw excursion.
        // Unlike the state-only tests, this one closes the loop the way
        // ControlLoop does: motion output is applied to the drive via the
        // frame-aware setTargetPosition() (homing writes its own raw targets,
        // so output is applied only once the axis is homed), and updateStatus()
        // lets the mock chase, so the mock's RAW position is the machine truth.
        TelemetryData empty{};
        A6Drive* drives[1] = { &mock };
        double maxRaw = -1e9;
        bool online = false;
        for (int i = 0; i < 8000 && !online; ++i)
        {
            mock.updateStatus();
            MotionOutput out{};
            mc.process(empty, out, drives, 1);
            if (mc.isAxisHomed(0)) mock.setTargetPosition(out.positions[0]);
            maxRaw = std::max(maxRaw, mock.getActualPositionRaw());
            online = (mc.getAxisState(0) == AxisMotionState::ONLINE);
        }
        QVERIFY2(online, "inline axis never reached ONLINE");

        // Let the unpark/blend settle, still tracking the excursion. The mock
        // chases at 0.05mm/cycle, so the ~50mm move to centre needs ~1000
        // cycles; 1500 gives margin.
        for (int i = 0; i < 1500; ++i)
        {
            mock.updateStatus();
            MotionOutput out{};
            mc.process(empty, out, drives, 1);
            mock.setTargetPosition(out.positions[0]);
            maxRaw = std::max(maxRaw, mock.getActualPositionRaw());
        }

        // Never through the stop (homing presses it by design; nothing after may).
        QVERIFY2(maxRaw < 2.0 + 0.6,
                 qPrintable(QString("axis passed the hardstop: peak raw %1 vs stop 2.0").arg(maxRaw)));

        // And genuinely AWAY from it: centre = eng 50 = raw homeOffset - 50 = -49.5.
        const double raw = mock.getActualPositionRaw();
        QVERIFY2(raw < -40.0,
                 qPrintable(QString("axis did not move away from the stop: raw %1, want ~-49.5").arg(raw)));
        QVERIFY2(std::abs(mock.getActualPosition() - 50.0) < 2.0,
                 qPrintable(QString("eng position %1, want ~50 (centre)").arg(mock.getActualPosition())));
    }

    void inlineAxis_driveLimits_onCorrectSideOfStop()
    {
        AppConfig cfg = makeAxisConfig("linear_vertical", "csp", "endstop", 100.0, 1.5);
        cfg.drives[0].invertDir = false;

        MockA6Drive mock;
        mock.configure(1, 0.0, 0.05);
        mock.setHardstop(2.0, /*isMinLimit=*/false, 50.0);
        mock.resetLimitsTracker();

        MotionController mc;
        mc.configure(cfg);
        mc.startHoming();
        QVERIFY(runUntilState(mc, &mock, AxisMotionState::ONLINE, 8000));

        // Post-homing raw clamp window must sit AWAY from the stop:
        // [homeOffset - stroke, homeOffset] = ~[-99.5, 0.5]. Pre-0.9.2 this was
        // [homeOffset, homeOffset + stroke] -- entirely on the far side of the
        // stop, disarming the drive-level overtravel clamp exactly where it
        // was needed.
        QVERIFY(mock.getSetLimitsCallCount() >= 1);
        QVERIFY2(std::abs(mock.getLastSetLimitsMax() - 0.5) < 0.3,
                 qPrintable(QString("limits max %1, want ~0.5").arg(mock.getLastSetLimitsMax())));
        QVERIFY2(std::abs(mock.getLastSetLimitsMin() - (-99.5)) < 0.3,
                 qPrintable(QString("limits min %1, want ~-99.5").arg(mock.getLastSetLimitsMin())));
    }

    // ---- P2-3-1: configure() starts PARKED, startHoming() → HOMING ----
    void initialStateIsParked_startHomingTransitionsToHoming()
    {
        MockA6Drive mock;
        mock.configure(1, 0.0, 0.05);

        MotionController mc;
        mc.configure(makeSingleAxisConfig());

        // After configure(), axis is always PARKED (not auto-homed)
        QCOMPARE((int)mc.getAxisState(0), (int)AxisMotionState::PARKED);

        mc.startHoming();
        QCOMPARE((int)mc.getAxisState(0), (int)AxisMotionState::HOMING);
    }

    // ---- P2-3-2: Homing completes → home offset applied → auto-unparks to ONLINE ----
    // After homing, MotionController auto-unparks so PARKED is transient.
    // Verify home offset was applied and axis reaches ONLINE.
    void homingCompletes_offsetApplied_reachesOnline()
    {
        MockA6Drive mock;
        // 100Hz, 0.01s cycle, 0.05mm/cycle. Hardstop at -2mm: reached in ~88c + backoff.
        mock.configure(1, 0.0, 0.05);
        mock.setHardstop(-2.0, true, 50.0);

        MotionController mc;
        mc.configure(makeSingleAxisConfig(100.0));
        mc.startHoming();

        QCOMPARE((int)mc.getAxisState(0), (int)AxisMotionState::HOMING);

        // After homing: PARKED → auto-unpark → UNPARKING → BLENDING → ONLINE
        bool reached = runUntilState(mc, &mock, AxisMotionState::ONLINE, 5000);

        QVERIFY2(reached, "Axis did not reach ONLINE after homing within cycle limit");

        // Home offset must have been applied to the drive
        QVERIFY(mock.isHomeOffsetSet());

        // Axis must be marked homed
        QVERIFY(mc.isAxisHomed(0));
    }

    // ---- P2-3-3: FatalError → PARKED, no auto-restart (P1-1 validation) ----
    void fatalError_doesNotRestart()
    {
        MockA6Drive mock;
        mock.configure(1, 0.0, 0.05);
        mock.setEnableCycles(999999);  // never enables → HomingSequence FatalError at 10s

        MotionController mc;
        mc.configure(makeSingleAxisConfig(100.0));
        mc.startHoming();

        // Enable timeout = 10s / 0.01s = 1000 cycles. Run to 2000 to be safe.
        bool parked = runUntilState(mc, &mock, AxisMotionState::PARKED, 2000);
        QVERIFY2(parked, "Axis did not reach PARKED after FatalError within cycle limit");

        // Must NOT auto-restart homing after FatalError. Run 200 more cycles.
        runCycles(mc, &mock, 200);
        QCOMPARE((int)mc.getAxisState(0), (int)AxisMotionState::PARKED);
    }

    // ---- P2-3-4: PARKED + un-homed holds actual raw position (B75 safety) ----
    // B75: before homing, homeOffset is unknown. Commanding parkPos (1.5mm)
    // against a raw-position drive would cause a sudden jump → ER871/87.
    // Un-homed PARKED must hold the drive's actual raw position instead.
    void parked_unhomedHoldsActualPosition()
    {
        MockA6Drive mock;
        mock.configure(1, 0.0, 0.05);  // drive starts at raw pos 0.0

        MotionController mc;
        mc.configure(makeSingleAxisConfig(100.0));
        // Axis is PARKED + un-homed after configure (no homing triggered)

        MotionOutput out = runCycles(mc, &mock, 5);

        // Must hold actual raw position (0.0), NOT parkPos (1.5mm)
        QVERIFY2(std::abs(out.positions[0]) < 0.01,
                 qPrintable(QString("un-homed PARKED should hold actual pos 0.0, got %1")
                     .arg(out.positions[0])));
    }

    // ---- P2-3-5: ESTOPPING holds position in place (P1-2 validation) ----
    // Axis must NOT move toward parkPos during ESTOPPING.
    // This was the bug: delta = parkPos - currentPos caused a motion command.
    void estopping_holdsPosition()
    {
        MockA6Drive mock;
        // Mock position = 30mm (well away from parkPos=1.5mm)
        mock.configure(1, 30.0, 0.05);

        MotionController mc;
        mc.configure(makeSingleAxisConfig(100.0));
        mc.startHoming();  // axis now HOMING (not PARKED) so estop will fire

        // Run 1 cycle so rt.currentPos is seeded from mock's actual position (30mm)
        runCycles(mc, &mock, 1);

        // P3-4: setEmergencyStop() only writes the atomic; state transition happens
        // inside process() on the next cycle via estop edge detection.
        mc.setEmergencyStop(true);

        // Capture initial position from the first ESTOPPING cycle (edge fires here)
        TelemetryData empty{};
        MotionOutput firstOut{};
        A6Drive* drives[1] = { &mock };
        mc.process(empty, firstOut, drives, 1);
        QCOMPARE((int)mc.getAxisState(0), (int)AxisMotionState::ESTOPPING);
        double heldPos = firstOut.positions[0];

        // Run up to 40 more cycles (within 50c ESTOP_RAMP_SEC window)
        // and verify position does NOT drift toward parkPos (1.5mm)
        for (int i = 0; i < 40; ++i)
        {
            MotionOutput out{};
            mc.process(empty, out, drives, 1);
            if (mc.getAxisState(0) != AxisMotionState::ESTOPPING) break;

            QVERIFY2(std::abs(out.positions[0] - heldPos) < 0.01,
                     qPrintable(QString("Position drifted during ESTOPPING: "
                         "cycle %1, pos=%2mm, expected=%3mm")
                         .arg(i + 1).arg(out.positions[0]).arg(heldPos)));
        }

        // After ESTOP_RAMP_SEC (50 total cycles) → PARKED
        bool parked = runUntilState(mc, &mock, AxisMotionState::PARKED, 60);
        QVERIFY2(parked, "Axis did not reach PARKED after ESTOPPING ramp");
    }

    // ---- P2-3-6: ESTOPPING explicitly does NOT move toward parkPos ----
    // Complementary to test 5: directly check position is not near parkPos.
    void estopping_doesNotMoveTowardPark()
    {
        MockA6Drive mock;
        mock.configure(1, 30.0, 0.0);  // frozen at 30mm

        MotionController mc;
        mc.configure(makeSingleAxisConfig(100.0));
        mc.startHoming();

        // Seed rt.currentPos from mock
        runCycles(mc, &mock, 1);

        // P3-4: state transition happens in process() on the rising edge
        mc.setEmergencyStop(true);
        TelemetryData empty{};
        A6Drive* drives[1] = { &mock };
        MotionOutput edgeOut{};
        mc.process(empty, edgeOut, drives, 1);  // edge detected → ESTOPPING
        QCOMPARE((int)mc.getAxisState(0), (int)AxisMotionState::ESTOPPING);

        // Run 10 cycles within ESTOP window
        for (int i = 0; i < 10; ++i)
        {
            MotionOutput out{};
            mc.process(empty, out, drives, 1);
            if (mc.getAxisState(0) != AxisMotionState::ESTOPPING) break;

            // Must stay near 30mm, must NOT approach parkPos (1.5mm)
            double distFromStart = std::abs(out.positions[0] - 30.0);
            QVERIFY2(distFromStart < 0.01,
                     qPrintable(QString("Position moved during ESTOPPING: "
                         "pos=%1mm (moved %2mm from start)")
                         .arg(out.positions[0]).arg(distFromStart)));

            double distFromPark = std::abs(out.positions[0] - 1.5);
            QVERIFY2(distFromPark > 10.0,
                     qPrintable(QString("Position moved toward parkPos during ESTOPPING: "
                         "pos=%1mm (parkPos=1.5mm)")
                         .arg(out.positions[0])));
        }
    }

    // ---- An unrecognised parkMode must NOT instant-home ----
    // The retired "gravity" mode declared an axis homed at wherever it was
    // resting, with no search. It is gone; a leftover config carrying it (or any
    // other unknown value) must fall through to the REAL torque endstop search,
    // so the axis earns a reference instead of inventing one. Pinning the safe
    // direction: after a cycle the axis is still searching, not homed.
    void unknownHomeMode_doesNotInstantHome_runsRealSearch()
    {
        MockA6Drive mock;
        mock.configure(1, -5.0, 0.0);   // frozen at a raw position, as before

        DriveConfig dc;
        dc.slaveIndex          = 1;
        dc.axisType            = "linear_vertical";
        dc.strokeMm            = 100.0;
        dc.parkMode            = "gravity";   // retired mode = now just "unknown"
        dc.homeDirection       = "negative";
        dc.invertDir           = true;   // foldback fixture: retract = raw negative (see TestHomingSequence)
        dc.homingSpeed      = 400.0;
        dc.homingBackoffMm     = 1.5;
        dc.homingTorquePct     = 25;
        dc.maxVelocityMmS      = 200.0;
        dc.maxAccelerationMmS2 = 2000.0;
        dc.maxJerkMmS3         = 20000.0;
        dc.unparkTimeSec       = 0.1;
        dc.parkTimeSec         = 0.1;
        dc.countsPerMm         = 100.0;
        dc.ballscrewPitch      = 5.0;
        AppConfig cfg;
        cfg.controlLoopHz = 100;
        cfg.numDrives = 1;
        cfg.drives.push_back(dc);

        MotionController mc;
        mc.configure(cfg);
        mc.startHoming();

        TelemetryData empty{};
        MotionOutput out{};
        A6Drive* drives[1] = { &mock };
        mc.process(empty, out, drives, 1);

        // The old behaviour was homed==true after exactly this one cycle.
        QVERIFY2(!mc.isAxisHomed(0),
                 "Unknown parkMode instant-homed -- the retired gravity "
                 "short-circuit is still present");
        QCOMPARE(mc.getAxisState(0), AxisMotionState::HOMING);
    }

    // ---- Unpark must refuse an axis that was never homed ----
    // Normal flow cannot reach this (loop stop re-arms needsRehome, loop start
    // homes, park/unpark need a running loop). A homing FatalError can: that axis
    // stays PARKED+unhomed while its peers finish and also sit PARKED, so the
    // rig reads "all parked" and the toggle offers Unpark. Unpark ramps to
    // centerPos, which for an unhomed axis is a target in a frame with no
    // relation to the machine -- i.e. straight at an endstop. It must hold.
    void unpark_refusesUnhomedAxis()
    {
        MockA6Drive mock;
        mock.configure(1, 0.0, 0.0);

        DriveConfig dc;
        dc.slaveIndex          = 1;
        dc.axisType            = "linear_horizontal";
        dc.strokeMm            = 100.0;
        dc.parkMode            = "center";
        dc.homeDirection       = "negative";
        dc.invertDir           = true;   // foldback fixture: retract = raw negative (see TestHomingSequence)
        dc.homingSpeed      = 400.0;
        dc.homingBackoffMm     = 1.5;
        dc.homingTorquePct     = 25;
        dc.maxVelocityMmS      = 200.0;
        dc.maxAccelerationMmS2 = 2000.0;
        dc.maxJerkMmS3         = 20000.0;
        dc.unparkTimeSec       = 0.1;
        dc.parkTimeSec         = 0.1;
        dc.countsPerMm         = 100.0;
        dc.ballscrewPitch      = 5.0;
        AppConfig cfg;
        cfg.controlLoopHz = 100;
        cfg.numDrives = 1;
        cfg.drives.push_back(dc);

        MotionController mc;
        mc.configure(cfg);
        // configure() leaves the axis PARKED and homed==false -- exactly the
        // state a FatalError axis is left in. No homing is run here.
        QVERIFY(!mc.isAxisHomed(0));
        QCOMPARE(mc.getAxisState(0), AxisMotionState::PARKED);

        mc.enqueueCommand({ MotionCommand::Type::StartUnpark, -1 });
        TelemetryData empty{};
        MotionOutput out{};
        A6Drive* drives[1] = { &mock };
        for (int c = 0; c < 20; ++c) mc.process(empty, out, drives, 1);

        QVERIFY2(mc.getAxisState(0) == AxisMotionState::PARKED,
                 "Unhomed axis left PARKED -- unpark must refuse it");
    }

    // ---- TF-5-2: Belt axis skipped by startHoming(), marked homed immediately ----
    // Belt axes have axisType="belt" -- startHoming() skips them and marks homed=true.
    // They should proceed directly to ONLINE without an unpark interpolation.
    void beltAxis_skippedByHoming_markedHomed()
    {
        MockA6Drive mock;
        mock.configure(1, 0.0, 0.0);

        DriveConfig dc;
        dc.slaveIndex          = 1;
        dc.axisType            = "belt";
        dc.strokeMm            = 360.0;
        dc.parkMode            = "center";
        dc.homeDirection       = "negative";
        dc.invertDir           = true;   // foldback fixture: retract = raw negative (see TestHomingSequence)
        dc.homingSpeed      = 400.0;  // harness speed: step = speed*REF_DT(0.0005); pre-redesign tests assumed speed*0.01
        dc.homingBackoffMm     = 0.0;
        dc.homingTorquePct     = 25;
        dc.maxVelocityMmS      = 200.0;
        dc.maxAccelerationMmS2 = 2000.0;
        dc.maxJerkMmS3         = 20000.0;
        dc.unparkTimeSec       = 0.1;
        dc.parkTimeSec         = 0.1;
        dc.countsPerMm         = 27.78;
        dc.ballscrewPitch      = 5.0;
        AppConfig cfg;
        cfg.controlLoopHz = 100;
        cfg.numDrives = 1;
        cfg.drives.push_back(dc);

        MotionController mc;
        mc.configure(cfg);

        // startHoming() skips belt axes and marks homed=true immediately.
        mc.startHoming();

        // Belt axis is not put into HOMING state -- it's marked homed=true directly.
        QVERIFY(mc.isAxisHomed(0));

        // After homing, all axes are considered homed → auto-unpark fires.
        // Belt unpark transitions straight to PARKED (no UNPARKING interpolation).
        // Eventually, allAxesReady() should return true.
        // Run up to 300 cycles (30s at 100Hz) for any state transitions to complete.
        bool ready = false;
        TelemetryData empty{};
        A6Drive* drives[1] = { &mock };
        for (int i = 0; i < 300; ++i)
        {
            MotionOutput out{};
            mc.process(empty, out, drives, 1);
            if (mc.allAxesReady()) { ready = true; break; }
        }
        QVERIFY2(ready, "Belt axis did not reach allAxesReady() within cycle limit");
    }

    // ---- TF-3-1: 3-drive allAxesHomed() and allAxesReady() ----
    // All three axes must individually home before allAxesHomed() returns true.
    // allAxesReady() must also wait until all three complete unpark.
    void threeAxis_allAxesHomedAndReady()
    {
        // Build a 3-axis config (all linear_vertical, endstop homing)
        AppConfig cfg;
        cfg.controlLoopHz = 100;
        cfg.numDrives     = 3;
        for (int ax = 0; ax < 3; ++ax)
        {
            DriveConfig dc;
            dc.slaveIndex           = ax + 1;
            dc.axisType             = "linear_vertical";
            dc.strokeMm             = 100.0;
            dc.homingSpeed       = 1000.0; // fast: 0.5mm/cycle (1000*REF_DT) → reaches stop quickly
            dc.homingBackoffMm      = 1.5;
            dc.homingTorquePct      = 25;
            dc.homeDirection        = "negative";
            dc.invertDir           = true;   // foldback fixture: retract = raw negative (see TestHomingSequence)
            dc.parkMode             = "endstop";
            dc.maxVelocityMmS       = 200.0;
            dc.maxAccelerationMmS2  = 2000.0;
            dc.maxJerkMmS3          = 20000.0;
            dc.unparkTimeSec        = 0.1;
            dc.parkTimeSec          = 0.1;
            dc.countsPerMm          = 100.0;
            dc.ballscrewPitch       = 5.0;
            cfg.drives.push_back(dc);
        }

        MotionController mc;
        mc.configure(cfg);

        // Three mocks with hardstops at -50mm
        MockA6Drive m0, m1, m2;
        m0.configure(1, 0.0, 0.5);  m0.setHardstop(-50.0, true, 50.0);
        m1.configure(2, 0.0, 0.5);  m1.setHardstop(-50.0, true, 50.0);
        m2.configure(3, 0.0, 0.5);  m2.setHardstop(-50.0, true, 50.0);

        mc.startHoming();

        A6Drive* drives[3] = { &m0, &m1, &m2 };
        TelemetryData empty{};
        MotionOutput out{};

        bool homedAll = false;
        bool readyAll = false;
        for (int cycle = 0; cycle < 5000; ++cycle)
        {
            m0.updateStatus(); m1.updateStatus(); m2.updateStatus();
            mc.process(empty, out, drives, 3);

            if (!homedAll && mc.allAxesHomed())
                homedAll = true;

            if (homedAll && mc.allAxesReady())
            {
                readyAll = true;
                break;
            }
        }

        QVERIFY2(homedAll, "allAxesHomed() never returned true for 3-axis config");
        QVERIFY2(readyAll, "allAxesReady() never returned true after all axes homed");

        for (int ax = 0; ax < 3; ++ax)
            QVERIFY2(mc.isAxisHomed(ax),
                qPrintable(QString("Axis %1 not individually homed").arg(ax)));
    }

    // ---- Per-axis homing: startHoming(i) touches only that axis ----
    // The hexapod flow homes coupled legs one at a time (six simultaneous
    // torque searches can trip on each other); /api/home {"axis":N} rides
    // this path, so pin that a single-axis home never disturbs its peers.
    void singleAxisHoming_touchesOnlyThatAxis()
    {
        AppConfig cfg;
        cfg.controlLoopHz = 100;
        cfg.numDrives     = 3;
        for (int ax = 0; ax < 3; ++ax)
        {
            DriveConfig dc;
            dc.slaveIndex           = ax + 1;
            dc.axisType             = "linear_vertical";
            dc.strokeMm             = 100.0;
            dc.homingSpeed          = 1000.0;
            dc.homingBackoffMm      = 1.5;
            dc.homingTorquePct      = 25;
            dc.homeDirection        = "negative";
            dc.invertDir            = true;
            dc.parkMode             = "endstop";
            dc.maxVelocityMmS       = 200.0;
            dc.maxAccelerationMmS2  = 2000.0;
            dc.unparkTimeSec        = 0.1;
            dc.parkTimeSec          = 0.1;
            dc.countsPerMm          = 100.0;
            dc.ballscrewPitch       = 5.0;
            cfg.drives.push_back(dc);
        }
        MotionController mc;
        mc.configure(cfg);

        MockA6Drive m0, m1, m2;
        m0.configure(1, 0.0, 0.5);  m0.setHardstop(-50.0, true, 50.0);
        m1.configure(2, 0.0, 0.5);  m1.setHardstop(-50.0, true, 50.0);
        m2.configure(3, 0.0, 0.5);  m2.setHardstop(-50.0, true, 50.0);
        A6Drive* drives[3] = { &m0, &m1, &m2 };
        TelemetryData empty{};
        MotionOutput out{};

        mc.startHoming(1);
        mc.process(empty, out, drives, 3);
        // State names read "HOMING[SubState]" -- match on the prefix.
        const auto homing = [&mc](int ax)
        { return mc.getAxisStateName(ax).rfind("HOMING", 0) == 0; };
        QVERIFY2(homing(1), "axis 1 must enter HOMING");
        QVERIFY2(!homing(0), "axis 0 must not home when axis 1 was requested");
        QVERIFY2(!homing(2), "axis 2 must not home when axis 1 was requested");

        bool homed1 = false;
        for (int cycle = 0; cycle < 5000 && !homed1; ++cycle)
        {
            m0.updateStatus(); m1.updateStatus(); m2.updateStatus();
            mc.process(empty, out, drives, 3);
            homed1 = mc.isAxisHomed(1);
        }
        QVERIFY2(homed1, "axis 1 never completed its solo homing");
        QVERIFY(!mc.isAxisHomed(0));
        QVERIFY(!mc.isAxisHomed(2));
        QVERIFY2(!mc.allAxesHomed(),
                 "allAxesHomed() must stay false with two axes unhomed");
    }

    // ---- Stage C golden pin: belt command path, byte-identical ----
    // Captured on the pre-re-key code (torqueMode gating), this drives the
    // full belt lifecycle deterministically (no mocks, no clocks) and pins
    // exact doubles. The belt-is-a-belt re-key (caps.beltType && torqueMode)
    // must leave every one of these bits unchanged.
    void beltPath_goldenSequence_stageC()
    {
        AppConfig cfg = makeAxisConfig("belt", "torque", "endstop", 100.0, 1.5,
                                       5.0, 50.0);
        // The golden was captured with the slew cap at 3000 %/s. The pin guards
        // the code path, not the shipped default: hold the cap at its capture
        // value so a retuned default cannot read as drift.
        cfg.drives[0].beltSlewPctPerSec = 3000.0;
        MotionController mc;
        mc.configure(cfg);
        mc.startHoming();                       // belt: skip-homing, marks homed

        MotionOutput out{};
        TelemetryData empty{};
        double sum = 0.0;
        double sample[6] = {};
        int cycle = 0;
        auto run = [&](int n, const TelemetryData& td)
        {
            for (int c = 0; c < n; ++c, ++cycle)
            {
                mc.process(td, out, nullptr, 0);
                sum += out.torques[0];
                if (cycle == 60)  sample[0] = out.torques[0];   // blend-in
                if (cycle == 140) sample[1] = out.torques[0];   // online ramp
                if (cycle == 249) sample[2] = out.torques[0];   // online peak
                if (cycle == 350) sample[3] = out.torques[0];   // stale hold/ease
                if (cycle == 560) sample[4] = out.torques[0];   // slacking
                if (cycle == 610) sample[5] = out.torques[0];   // e-stop
            }
        };

        run(50, empty);                          // settle PARKED (slack)
        mc.tensionBelts();
        TelemetryData td{};
        td.valid = true; td.numPositions = 1;
        td.packetType = TelemetryPacketType::Motion;
        for (int c = 0; c < 200; ++c, ++cycle)   // ramping telemetry, 5000..54750
        {
            td.positions[0] = 5000.0 + 250.0 * c;
            mc.process(td, out, nullptr, 0);
            sum += out.torques[0];
            if (cycle == 60)  sample[0] = out.torques[0];
            if (cycle == 140) sample[1] = out.torques[0];
            if (cycle == 249) sample[2] = out.torques[0];
        }
        run(300, empty);                         // telemetry loss ladder
        mc.slackBelts();
        run(50, empty);
        mc.setEmergencyStop(true);
        run(20, empty);

        // Golden string captured pre-change: sum then samples 0..5, each at
        // 17 significant digits (round-trips IEEE doubles exactly, so string
        // equality IS bit equality).
        QStringList got;
        got << QString::number(sum, 'g', 17);
        for (int k = 0; k < 6; ++k) got << QString::number(sample[k], 'g', 17);
        const QString actual = got.join(" ");
        const QString expected =
            "14074.14282444492 10.149919890135042 23.883039597161822 "
            "42.594415197985811 42.594415197985811 0 0";
        QVERIFY2(actual == expected, qPrintable("golden drift, actual: " + actual));
    }

    // ---- A post whose motion stops while the channel feed runs ----
    // The motion stream stops while the channel feed (NULLCATY / NULLCATX)
    // is live and changing: the post waits at standby, ONLINE, for as long
    // as the feed runs; the feed stopping parks it after the 2 s ride-out;
    // a frozen feed (a paused game resending one frame) is no feed; the
    // motion coming back resumes tracking; with no feed it parks at the
    // hold as before. Breaks with the park on the motion alone (it parked
    // at the 5 s hold with the feed live).
    void positionStale_channelFeedLive_waitsAtStandby()
    {
        const AppConfig cfg = makeAxisConfig("linear_vertical", "csp", "endstop", 100.0, 1.5);   // hold 5 s, 100 Hz
        auto run = [](MotionController& mc, const TelemetryData& td, int n)
        { MotionOutput out{}; for (int c = 0; c < n; ++c) { out = MotionOutput{}; mc.process(td, out, nullptr, 0); } return out; };
        TelemetryData motion{};
        motion.valid = true; motion.numPositions = 1; motion.packetType = TelemetryPacketType::Motion;
        motion.positions[0] = 40000.0; motion.ncxFresh = true;
        TelemetryData feedOnly{}; feedOnly.ncxFresh = true;
        TelemetryData none{};
        TelemetryData frozen{}; frozen.ncxFrozen = true;   // arriving, unchanged: not fresh
        auto parking = [](MotionController& mc)
        { return mc.getAxisState(0) == AxisMotionState::PARKING || mc.getAxisState(0) == AxisMotionState::PARKED; };
        auto start = [&](MotionController& mc)
        { mc.configure(cfg); mc.startHoming(); run(mc, none, 50); run(mc, motion, 100); };
        {
            MotionController mc; start(mc);
            QCOMPARE((int)mc.getAxisState(0), (int)AxisMotionState::ONLINE);
            const double p1 = run(mc, feedOnly, 3000).positions[0];   // 30 s: the motion gone, the feed live
            QCOMPARE((int)mc.getAxisState(0), (int)AxisMotionState::ONLINE);
            const double p2 = run(mc, feedOnly, 200).positions[0];
            QVERIFY2(std::fabs(p2 - p1) < 1e-6, "the motion gone, the feed live: the post stands at standby");
            run(mc, none, 150);   // the feed gone 1.5 s: the ride-out
            QCOMPARE((int)mc.getAxisState(0), (int)AxisMotionState::ONLINE);
            run(mc, none, 60);    // ...past 2 s
            QVERIFY2(parking(mc), "the feed gone 2 s as well: the post parks");
        }
        {
            MotionController mc; start(mc);
            run(mc, frozen, 490);
            QCOMPARE((int)mc.getAxisState(0), (int)AxisMotionState::ONLINE);
            run(mc, frozen, 20);
            QVERIFY2(parking(mc), "a frozen feed (a paused game) is no feed: parked at the 5 s hold");
        }
        {
            MotionController mc; start(mc);
            const double standby = run(mc, feedOnly, 1000).positions[0];
            const double back = run(mc, motion, 50).positions[0];
            QVERIFY2(std::fabs(back - standby) > 1.0, "the motion back while it waited: the post leaves standby for the cue");
            run(mc, none, 490);
            QCOMPARE((int)mc.getAxisState(0), (int)AxisMotionState::ONLINE);
            run(mc, none, 20);
            QVERIFY2(parking(mc), "the motion back while it waited: tracking again, and then parked at the hold with nothing at all");
        }
        {
            // A hold shorter than the 2 s ride-out (1 s): the feed's own
            // ride-out is the hold's, as for the motion.
            AppConfig shortCfg = cfg; shortCfg.drives[0].onlineHoldTimeoutSec = 1.0;
            MotionController mc; mc.configure(shortCfg); mc.startHoming(); run(mc, none, 50); run(mc, motion, 100);
            run(mc, feedOnly, 500);
            QCOMPARE((int)mc.getAxisState(0), (int)AxisMotionState::ONLINE);
            run(mc, none, 90);
            QCOMPARE((int)mc.getAxisState(0), (int)AxisMotionState::ONLINE);
            run(mc, none, 20);
            QVERIFY2(parking(mc), "a 1 s hold: parked 1 s after the feed stops too");
        }
    }

    // ---- Stage D golden pin: position-axis lifecycle, byte-identical ----
    // Same technique as the Stage C belt pin: deterministic full lifecycle
    // (no mocks, no clocks), composite string at 17 significant digits =
    // bit equality. Captured before the process() decomposition; the
    // per-family extraction must leave every bit unchanged. Re-pinned when
    // the e-stop release stopped re-homing (the trip holds until a
    // re-initialize): only the sum over the last 60 cycles moved.
    void positionPath_goldenSequence_stageD()
    {
        AppConfig cfg = makeAxisConfig("linear_vertical", "csp", "endstop",
                                       100.0, 1.5);
        cfg.drives[0].spikeFilterEnabled  = true;
        cfg.drives[0].spikeMaxMm          = 5.0;
        cfg.drives[0].onlineHoldTimeoutSec = 3.0;
        MotionController mc;
        mc.configure(cfg);
        mc.startHoming();                       // null drives: instant home

        MotionOutput out{};
        TelemetryData empty{};
        double sum = 0.0;
        double sample[8] = {};
        int cycle = 0;
        auto tick = [&](const TelemetryData& td)
        {
            mc.process(td, out, nullptr, 0);
            sum += out.positions[0];
            switch (cycle)
            {
            case 30:  sample[0] = out.positions[0]; break;   // blend-in
            case 120: sample[1] = out.positions[0]; break;   // tracking
            case 250: sample[2] = out.positions[0]; break;   // spike aftermath
            case 340: sample[3] = out.positions[0]; break;   // late tracking
            case 500: sample[4] = out.positions[0]; break;   // stale hold
            case 620: sample[5] = out.positions[0]; break;   // ease to centre
            case 760: sample[6] = out.positions[0]; break;   // parked
            case 800: sample[7] = out.positions[0]; break;   // e-stop hold
            }
            ++cycle;
        };

        for (int c = 0; c < 50; ++c) tick(empty);      // home + unpark + blend
        TelemetryData td{};
        td.valid = true; td.numPositions = 1;
        td.packetType = TelemetryPacketType::Motion;
        for (int c = 0; c < 200; ++c)                  // ramp 20000 -> 49850
        { td.positions[0] = 20000.0 + 150.0 * c; tick(td); }
        td.positions[0] = 64000.0; tick(td);           // single-frame spike
        for (int c = 0; c < 100; ++c)                  // ramp resumes
        { td.positions[0] = 50000.0 + 100.0 * c; tick(td); }
        for (int c = 0; c < 430; ++c) tick(empty);     // stale: hold, ease, park
        mc.setEmergencyStop(true);
        for (int c = 0; c < 30; ++c) tick(empty);
        mc.setEmergencyStop(false);                    // released: the trip holds
        double postLo = 1e9, postHi = -1e9;
        for (int c = 0; c < 60; ++c)
        {
            tick(empty);
            postLo = std::min(postLo, out.positions[0]);
            postHi = std::max(postHi, out.positions[0]);
        }
        // The release alone moves nothing (it used to re-home and unpark).
        QVERIFY2(postLo == 1.5 && postHi == 1.5, "e-stop release: held at park until a re-initialize");

        QStringList got;
        got << QString::number(sum, 'g', 17);
        for (int k = 0; k < 8; ++k) got << QString::number(sample[k], 'g', 17);
        const QString expected =
            "19182.981531084239 50 53.815843524383901 23.903726310007027 "
            "10.122989593188265 8.5970641193884063 50 1.5 1.5";
        QVERIFY2(got.join(" ") == expected,
                 qPrintable("golden drift, actual: " + got.join(" ")));
    }

    // ---- Wild motion target: no command step past maxVelocity ----
    // A target that spikes and snaps back every frame (a glitching stream, a
    // crash spike past the sender's filter) gave the braking clamp a wild
    // target-velocity estimate, and it could swing the command far past
    // maxVelocity the other way in one cycle. Every cycle's command step
    // must stay inside maxVelocity, and a reversal must pass through a stop.
    void positionPath_wildTarget_neverStepsPastVmax()
    {
        AppConfig cfg = makeAxisConfig("linear_vertical", "csp", "endstop", 100.0, 1.5);
        cfg.drives[0].spikeFilterEnabled = false;   // let the wildness reach the conditioner
        MotionController mc;
        mc.configure(cfg);
        mc.startHoming();                           // null drives: instant home

        const double dt = 1.0 / std::max(1, cfg.controlLoopHz);
        const DriveConfig& d = cfg.drives[0];
        const double kCount = 0.001;   // generously more than one encoder count
        const double maxStep = d.maxVelocityMmS * dt * 1.05 + kCount;
        const double revStep = d.maxAccelerationMmS2 * dt * dt * 1.001 + kCount;

        MotionOutput out{};
        TelemetryData empty{};
        for (int c = 0; c < 50; ++c) mc.process(empty, out, nullptr, 0);   // home + unpark + blend
        TelemetryData td{};
        td.valid = true; td.numPositions = 1;
        td.packetType = TelemetryPacketType::Motion;
        td.nominalFrameSec = 3.0 * dt;   // a new frame every 3 cycles: the target-velocity estimate is live
        uint32_t rng = 12345u;
        double prev = out.positions[0], prevStep = 0.0, worst = 0.0, worstRev = 0.0;
        bool haveStep = false, online = false;
        for (int c = 0; c < 4000; ++c)
        {
            rng = rng * 1664525u + 1013904223u;
            // Around mid-stroke, a jump of up to +-12000 counts every few cycles.
            if (c % 3 == 0) td.positions[0] = 32768.0 + ((rng >> 8) / 16777216.0 - 0.5) * 24000.0;
            mc.process(td, out, nullptr, 0);
            online = online || mc.getAxisState(0) == AxisMotionState::ONLINE;
            const double s = out.positions[0] - prev;
            worst = std::max(worst, std::fabs(s));
            if (haveStep && s * prevStep < 0.0) worstRev = std::max(worstRev, std::fabs(s));
            prev = out.positions[0]; prevStep = s; haveStep = true;
        }
        QVERIFY2(online, "the axis reached ONLINE");
        QVERIFY2(worst <= maxStep, qPrintable(QString("a command step of %1 mm, past maxVelocity's %2 mm").arg(worst).arg(maxStep)));
        QVERIFY2(worstRev <= revStep, qPrintable(QString("a %1 mm step straight out of a reversal (Amax allows %2)").arg(worstRev).arg(revStep)));
    }

    // ---- Stage D golden pin: mixed rig (CSP + PP + belt), byte-identical ----
    void mixedRig_goldenSequence_stageD()
    {
        AppConfig cfg;
        cfg.controlLoopHz       = 100;
        cfg.numDrives           = 3;
        cfg.blendTimeSec        = 0.1;
        cfg.blendMaxVelocityMmS = 20.0;
        const char* modes[3] = { "csp", "pp", "torque" };
        const char* types[3] = { "linear_vertical", "linear_vertical", "belt" };
        for (int ax = 0; ax < 3; ++ax)
        {
            DriveConfig dc;
            dc.slaveIndex           = ax + 1;
            dc.axisType             = types[ax];
            dc.mode                 = modes[ax];
            dc.invertDir            = true;
            dc.parkMode             = "endstop";
            dc.strokeMm             = 100.0;
            dc.homingSpeed          = 400.0;
            dc.homingBackoffMm      = 1.5;
            dc.homingTorquePct      = 25;
            dc.homeDirection        = "negative";
            dc.maxVelocityMmS       = 200.0;
            dc.maxAccelerationMmS2  = 2000.0;
            dc.unparkTimeSec        = 0.1;
            dc.parkTimeSec          = 0.1;
            dc.countsPerMm          = 100.0;
            dc.torqueMinPct         = 5.0;
            dc.torqueMaxPct         = 50.0;
            cfg.drives.push_back(dc);
        }
        MotionController mc;
        mc.configure(cfg);
        mc.startHoming();

        MotionOutput out{};
        TelemetryData empty{};
        double sum = 0.0;
        int cycle = 0;
        auto tick = [&](const TelemetryData& td)
        {
            mc.process(td, out, nullptr, 0);
            sum += out.positions[0] + out.positions[1] + out.torques[2];
            ++cycle;
        };

        for (int c = 0; c < 60; ++c) tick(empty);      // home + unpark + blend
        mc.tensionBelts();
        TelemetryData td{};
        td.valid = true; td.numPositions = 3;
        td.packetType = TelemetryPacketType::Motion;
        for (int c = 0; c < 250; ++c)
        {
            td.positions[0] = 25000.0 + 120.0 * c;     // CSP tracks
            td.positions[1] = 45000.0 - 90.0 * c;      // PP rate-capped path
            td.positions[2] = 10000.0 + 200.0 * c;     // belt tension ramp
            tick(td);
        }
        mc.startPark();                                 // whole-rig park
        for (int c = 0; c < 60; ++c) tick(empty);

        const QString actual = QString::number(sum, 'g', 17);
        const QString expected = "35270.691128116028";
        QVERIFY2(actual == expected,
                 qPrintable("golden drift, actual: " + actual));
    }

    // ---- Rotary lever end to end: homes, parks at centre, arc-scaled 16-bit ----
    // First test anywhere to run the full motion path on a rotary_lever axis.
    // The engine is unit-blind (everything is "units"), so what this pins is
    // that a degree-native config flows through unchanged: centre = arc/2 and
    // full-scale telemetry spans the ARC, not a millimetre assumption.
    void rotaryLever_homesAndTracksInDegrees()
    {
        AppConfig cfg = makeAxisConfig("rotary_lever", "csp", "center", 40.0, 2.0);
        cfg.drives[0].maxVelocityMmS = 60.0;        // deg/s
        cfg.drives[0].countsPerMm    = 18204.4;     // 131072 x 50:1 / 360 deg

        MockA6Drive mock;
        mock.configure(1, 0.0, 0.5);
        mock.setHardstop(-20.0, /*isMinLimit=*/true, 50.0);
        MotionController mc; mc.configure(cfg);
        mc.startHoming();

        A6Drive* drives[1] = { &mock };
        TelemetryData empty{};
        MotionOutput out{};
        bool online = false;
        for (int i = 0; i < 8000 && !online; ++i)
        {
            mock.updateStatus();
            mc.process(empty, out, drives, 1);
            if (mc.isAxisHomed(0)) mock.setTargetPosition(out.positions[0]);
            online = (mc.getAxisState(0) == AxisMotionState::ONLINE);
        }
        QVERIFY2(online, "rotary axis never reached ONLINE");
        for (int i = 0; i < 1500; ++i)
        {
            mock.updateStatus(); mc.process(empty, out, drives, 1);
            mock.setTargetPosition(out.positions[0]);
        }
        QVERIFY2(std::abs(out.positions[0] - 20.0) < 0.5,
                 qPrintable(QString("centre must be arc/2 = 20 deg, got %1")
                            .arg(out.positions[0])));

        // Full-scale 16-bit spans the arc. The foldback fixture's
        // telemetryInvert mirrors the response, so 65535 commands the
        // RETRACTED end (0 deg) -- the frame composition, also pinned.
        TelemetryData td{};
        td.valid = true; td.numPositions = 1;
        td.positions[0] = 65535.0;
        td.packetType = TelemetryPacketType::Motion;
        for (int i = 0; i < 3000; ++i)
        {
            mock.updateStatus(); mc.process(td, out, drives, 1);
            mock.setTargetPosition(out.positions[0]);
        }
        QVERIFY2(std::abs(out.positions[0] - 0.0) < 1.0,
                 qPrintable(QString("full-scale on the inverted axis must reach "
                                    "0 deg (arc end), got %1").arg(out.positions[0])));
    }

    // ---- TF-3-2: Fault on one axis while others ONLINE ----
    // One drive faults mid-ONLINE. MotionController must set needsRehome=true
    // and park all axes. The faulted drive recovering alone is not enough --
    // all axes are PARKED waiting for explicit startHoming().
    void threeAxis_faultOnOneAxis_allPark()
    {
        AppConfig cfg;
        cfg.controlLoopHz = 100;
        cfg.numDrives     = 3;
        for (int ax = 0; ax < 3; ++ax)
        {
            DriveConfig dc;
            dc.slaveIndex           = ax + 1;
            dc.axisType             = "linear_vertical";
            dc.strokeMm             = 100.0;
            dc.homingSpeed       = 1000.0;  // harness speed: step = speed*REF_DT(0.0005); pre-redesign tests assumed speed*0.01
            dc.homingBackoffMm      = 1.5;
            dc.homingTorquePct      = 25;
            dc.homeDirection        = "negative";
            dc.invertDir           = true;   // foldback fixture: retract = raw negative (see TestHomingSequence)
            dc.parkMode             = "endstop";
            dc.maxVelocityMmS       = 200.0;
            dc.maxAccelerationMmS2  = 2000.0;
            dc.maxJerkMmS3          = 20000.0;
            dc.unparkTimeSec        = 0.1;
            dc.parkTimeSec          = 0.1;
            dc.countsPerMm          = 100.0;
            dc.ballscrewPitch       = 5.0;
            cfg.drives.push_back(dc);
        }

        MotionController mc;
        mc.configure(cfg);

        MockA6Drive m0, m1, m2;
        m0.configure(1, 0.0, 0.5);  m0.setHardstop(-50.0, true, 50.0);
        m1.configure(2, 0.0, 0.5);  m1.setHardstop(-50.0, true, 50.0);
        m2.configure(3, 0.0, 0.5);  m2.setHardstop(-50.0, true, 50.0);

        A6Drive* drives[3] = { &m0, &m1, &m2 };

        // Get all axes to ONLINE
        mc.startHoming();
        TelemetryData empty{};
        MotionOutput out{};
        bool allOnline = false;
        for (int cycle = 0; cycle < 5000 && !allOnline; ++cycle)
        {
            m0.updateStatus(); m1.updateStatus(); m2.updateStatus();
            mc.process(empty, out, drives, 3);
            allOnline = (mc.getAxisState(0) == AxisMotionState::ONLINE &&
                         mc.getAxisState(1) == AxisMotionState::ONLINE &&
                         mc.getAxisState(2) == AxisMotionState::ONLINE);
        }
        QVERIFY2(allOnline, "Did not reach all-ONLINE within 5000 cycles");

        // Fault axis 1 mid-ONLINE
        mc.setNeedsRehome(true);
        mc.startPark();

        // Run park cycle
        for (int cycle = 0; cycle < 200; ++cycle)
        {
            m0.updateStatus(); m1.updateStatus(); m2.updateStatus();
            mc.process(empty, out, drives, 3);
        }

        // All axes must be PARKED (not homed) -- needsRehome=true
        QVERIFY(mc.needsRehome());
        for (int ax = 0; ax < 3; ++ax)
        {
            AxisMotionState st = mc.getAxisState(ax);
            QVERIFY2(st == AxisMotionState::PARKED,
                qPrintable(QString("Axis %1 state after park = %2, expected PARKED")
                    .arg(ax).arg((int)st)));
        }
    }

    // ---- B222P regression: post-homing PARKED holds at home position, not parkPos ----
    //
    // For parkMode="center", parkPos = strokeMm/2 (e.g. 40mm for an 80mm
    // stroke). Prior to B222P, the PARKED state output unconditionally
    // commanded ac.parkPos every cycle once rt.homed was true. The cycle
    // right after homing-complete saw the target jump from ~0mm (the
    // backoff position) to 40mm in 2ms -- a 40mm-in-one-cycle step that
    // tripped the drive's velocity loop and produced Er87.1 on every cold
    // homing of a center-mode axis.
    //
    // Reproducible only in multi-axis configs: with one axis the
    // auto-unpark fires immediately and PARKED is a one-cycle transient.
    // With multiple axes, the first-to-home sits in PARKED for hundreds
    // of cycles while the others search -- and that's where the bug bit.
    void postHoming_centerMode_doesNotJumpToParkPos()
    {
        // Two-axis config, parkMode="center", strokeMm=80 -> parkPos=40.
        AppConfig cfg;
        cfg.controlLoopHz = 100;
        cfg.numDrives     = 2;
        for (int ax = 0; ax < 2; ++ax)
        {
            DriveConfig dc;
            dc.slaveIndex           = ax + 1;
            dc.axisType             = "linear_vertical";
            dc.strokeMm             = 80.0;
            dc.homingSpeed       = 400.0;  // harness speed: step = speed*REF_DT(0.0005); pre-redesign tests assumed speed*0.01
            dc.homingBackoffMm      = 1.5;
            dc.homingTorquePct      = 25;
            dc.homeDirection        = "negative";
            dc.invertDir           = true;   // foldback fixture: retract = raw negative (see TestHomingSequence)
            dc.parkMode             = "center";    // parkPos = 40.0
            dc.maxVelocityMmS       = 200.0;
            dc.maxAccelerationMmS2  = 2000.0;
            dc.maxJerkMmS3          = 20000.0;
            dc.unparkTimeSec        = 3.0;
            dc.parkTimeSec          = 3.0;
            dc.countsPerMm          = 100.0;
            dc.ballscrewPitch       = 5.0;
            cfg.drives.push_back(dc);
        }

        MotionController mc;
        mc.configure(cfg);

        // Axis 0: hardstop at -1mm (homes fast, ~20 cycles to stop).
        // Axis 1: hardstop at -30mm (homes slow, ~600 cycles to stop).
        // Window between the two completions is where the bug manifests.
        MockA6Drive m0, m1;
        m0.configure(1, 0.0, 0.05);  m0.setHardstop(-1.0,  true, 50.0);
        m1.configure(2, 0.0, 0.05);  m1.setHardstop(-30.0, true, 50.0);

        mc.startHoming();

        A6Drive* drives[2] = { &m0, &m1 };
        TelemetryData empty{};
        MotionOutput out{};

        // Run until axis 0 enters PARKED (homing complete on axis 0).
        bool axis0Parked = false;
        int  cyclesToPark0 = 0;
        for (int cycle = 0; cycle < 5000 && !axis0Parked; ++cycle)
        {
            m0.updateStatus(); m1.updateStatus();
            mc.process(empty, out, drives, 2);
            if (mc.getAxisState(0) == AxisMotionState::PARKED && mc.isAxisHomed(0))
            {
                axis0Parked = true;
                cyclesToPark0 = cycle;
            }
        }
        QVERIFY2(axis0Parked, "Axis 0 never reached PARKED post-homing");

        // Axis 1 must still be HOMING (otherwise the test isn't exercising
        // the PARKED-while-other-axis-searching window).
        QCOMPARE((int)mc.getAxisState(1), (int)AxisMotionState::HOMING);

        // Capture axis 0's commanded position over the next 30 cycles. Each
        // cycle motion-out.positions[0] should stay close to the homing
        // completion position (=0 in engineering, the backoff point). It must
        // NOT jump to 40 (parkPos = strokeMm/2 for parkMode=center).
        double maxCommandedAbs = 0.0;
        for (int k = 0; k < 30; ++k)
        {
            m0.updateStatus(); m1.updateStatus();
            mc.process(empty, out, drives, 2);
            // Once auto-unpark fires the trajectory starts ramping from 0 to
            // centerPos, so once axis 0 leaves PARKED we stop measuring.
            if (mc.getAxisState(0) != AxisMotionState::PARKED) break;
            double v = std::abs(out.positions[0]);
            if (v > maxCommandedAbs) maxCommandedAbs = v;
        }

        // Hard threshold: motion-out.positions[0] must be < 5mm during the
        // PARKED-after-homing window. The old bug had it at parkPos=40
        // immediately. Anything significantly > 0 in this window means we've
        // regressed.
        QVERIFY2(maxCommandedAbs < 5.0,
            qPrintable(QString("Post-homing PARKED axis commanded %1mm "
                "(should be near 0, parkPos=40 indicates B222P regression). "
                "axis0 reached PARKED at cycle %2.")
                .arg(maxCommandedAbs, 0, 'f', 3).arg(cyclesToPark0)));
    }

    // ---- B64-1: enqueueCommand StartHoming is drained and executed by process() ----
    // Enqueue StartHoming from the "UI thread" before calling process().
    // After one process() cycle the axis must be in HOMING state.
    void cmdQueue_startHoming_executedByProcess()
    {
        MockA6Drive mock;
        mock.configure(1, 0.0, 0.05);

        MotionController mc;
        mc.configure(makeSingleAxisConfig());

        // Enqueue before process() - simulates UI button press
        bool ok = mc.enqueueCommand({MotionCommand::Type::StartHoming, -1});
        QVERIFY(ok);

        // One process() call drains the queue and calls startHoming()
        TelemetryData empty{};
        MotionOutput out{};
        A6Drive* drives[1] = { &mock };
        mc.process(empty, out, drives, 1);

        QCOMPARE((int)mc.getAxisState(0), (int)AxisMotionState::HOMING);
    }

    // ---- B64-2: enqueueCommand StartPark is drained correctly ----
    void cmdQueue_startPark_executedByProcess()
    {
        MockA6Drive mock;
        mock.configure(1, 0.0, 0.5);
        mock.setHardstop(-50.0, true, 50.0);

        MotionController mc;
        mc.configure(makeSingleAxisConfig());

        // Get to ONLINE first
        mc.startHoming();
        bool reached = runUntilState(mc, &mock, AxisMotionState::ONLINE, 5000);
        QVERIFY2(reached, "Did not reach ONLINE");
        QCOMPARE((int)mc.getAxisState(0), (int)AxisMotionState::ONLINE);

        // Enqueue park
        bool ok = mc.enqueueCommand({MotionCommand::Type::StartPark, 0});
        QVERIFY(ok);

        // One process() drains and calls startPark()
        TelemetryData empty{};
        MotionOutput out{};
        A6Drive* drives[1] = { &mock };
        mock.updateStatus();
        mc.process(empty, out, drives, 1);

        // Axis should have transitioned to PARKING
        AxisMotionState st = mc.getAxisState(0);
        QVERIFY2(st == AxisMotionState::PARKING || st == AxisMotionState::PARKED,
            qPrintable(QString("Expected PARKING or PARKED, got %1").arg((int)st)));
    }

    // ---- B64-3: Full queue returns false without crashing ----
    // SpscQueue<T,32> holds N-1=31 items (one slot reserved as full sentinel).
    // Verify the 32nd push returns false.
    void cmdQueue_full_returnsFalse()
    {
        MotionController mc;
        mc.configure(makeSingleAxisConfig());

        // Push 31 commands (max capacity for a 32-slot SPSC ring)
        int pushed = 0;
        for (int i = 0; i < 31; ++i)
        {
            if (mc.enqueueCommand({MotionCommand::Type::StartHoming, -1}))
                ++pushed;
        }
        QCOMPARE(pushed, 31);

        // 32nd must fail (queue full)
        bool overflow = mc.enqueueCommand({MotionCommand::Type::StartHoming, -1});
        QVERIFY(!overflow);
    }

    // ---- B64-4: getMotionStatus() snapshot reflects current state ----
    // After startHoming via queue and one process() cycle, the snapshot
    // must report HOMING and needsRehome=false (homing just started).
    void motionStatus_snapshot_reflectsState()
    {
        MockA6Drive mock;
        mock.configure(1, 0.0, 0.05);

        MotionController mc;
        mc.configure(makeSingleAxisConfig());

        // Before any process() the snapshot has numDrives=0 (never published)
        // After one idle process() it should reflect PARKED.
        TelemetryData empty{};
        MotionOutput out{};
        A6Drive* drives[1] = { &mock };
        mc.process(empty, out, drives, 1);

        MotionStatus ms = mc.getMotionStatus();
        QCOMPARE(ms.numDrives, 1);
        QCOMPARE((int)ms.axisState[0], (int)AxisMotionState::PARKED);
        QVERIFY(ms.needsRehome);

        // Enqueue homing, run one cycle, check snapshot updated
        mc.enqueueCommand({MotionCommand::Type::StartHoming, -1});
        mock.updateStatus();
        mc.process(empty, out, drives, 1);

        ms = mc.getMotionStatus();
        QCOMPARE((int)ms.axisState[0], (int)AxisMotionState::HOMING);
        QVERIFY(!ms.homed[0]);
    }

    // ---- B64-5: axisStateName includes BLENDING (regression for missing case) ----
    // Verify getAxisStateName() returns "BLENDING" and not "UNKNOWN" when in that state.
    void axisStateName_blending_notUnknown()
    {
        MockA6Drive mock;
        mock.configure(1, 0.0, 0.5);
        mock.setHardstop(-50.0, true, 50.0);

        MotionController mc;
        mc.configure(makeSingleAxisConfig());

        mc.startHoming();
        TelemetryData empty{};
        MotionOutput out{};
        A6Drive* drives[1] = { &mock };

        bool sawBlending = false;
        for (int i = 0; i < 3000 && !sawBlending; ++i)
        {
            mock.updateStatus();
            mc.process(empty, out, drives, 1);
            if (mc.getAxisState(0) == AxisMotionState::BLENDING)
            {
                MotionStatus ms = mc.getMotionStatus();
                QVERIFY2(ms.axisStateName[0] == "BLENDING",
                    qPrintable(QString("Expected 'BLENDING', got '%1'").arg(QString::fromStdString(ms.axisStateName[0]))));
                sawBlending = true;
            }
        }
        QVERIFY2(sawBlending, "BLENDING state was never observed");
    }

    // ---- 0.9.5 device family: full lifecycle on a shifter axis ----
    // Torque homing (stall search) -> PARKED limp (auto-unpark must NOT
    // grab it, belt commands must NOT grab it) -> engage blends the force
    // field in -> ONLINE holds the field -> release ramps to 0 -> PARKED.
    // Mock torque response 0 = a hand holding the lever at the stop, so
    // the steady ONLINE force is deterministic: the spring demand at the
    // stop, clamped to maxForcePct.
    void deviceAxis_fullLifecycle()
    {
        AppConfig cfg;
        cfg.controlLoopHz = 100;
        cfg.blendTimeSec  = 0.1;
        cfg.numDrives     = 1;
        DriveConfig dc;
        dc.slaveIndex          = 1;
        dc.axisType            = "shifter";
        dc.mode                = "torque";
        dc.parkTimeSec         = 0.1;
        dc.unparkTimeSec       = 0.1;
        dc.countsPerMm         = 131072.0;   // unitsPerRev = 1: mock raw IS revs
        dc.encoderCountsPerRev = 131072.0;
        dc.device.springCurve  = { {0.0, 0.0}, {0.07, 175.0} };
        dc.device.velLpfHz     = 0.0;
        dc.device.dampPctPerRevS = 0.0;
        cfg.drives.push_back(dc);

        MockA6Drive mock;
        mock.configure(1, 0.0);
        mock.setTorqueResponse(0.0001);      // homing physics: moves under torque
        mock.setHardstop(-0.05, /*isMinLimit=*/true);

        MotionController mc;
        mc.configure(cfg);

        // Home-ALL never grabs a device (a homing push must not surprise a
        // hand on the lever at rig start / e-stop release).
        mc.startHoming();
        TelemetryData empty{};
        A6Drive* drives[1] = { &mock };
        MotionOutput out{};
        for (int n = 0; n < 100; ++n)
        { out = MotionOutput{}; mc.process(empty, out, drives, 1); }
        QVERIFY2(!mc.isAxisHomed(0), "home-all skips device axes");
        QCOMPARE((int)mc.getAxisState(0), (int)AxisMotionState::PARKED);

        // The deliberate engage press on an unhomed device IS the homing
        // authorization: it stall-searches and ends LIMP (three-state button).
        mc.engageDevices(-1);
        bool sawTorqueHomingName = false;
        int n = 0;
        for (; n < 3000; ++n)
        {
            out = MotionOutput{};
            mc.process(empty, out, drives, 1);
            mock.setSimCommandedTorque(out.torques[0]);   // homing ticks the mock itself
            if (mc.getAxisState(0) == AxisMotionState::HOMING)
            {
                MotionStatus ms = mc.getMotionStatus();
                if (ms.axisStateName[0].rfind("HOMING[", 0) == 0)
                    sawTorqueHomingName = true;
            }
            else if (mc.isAxisHomed(0)) break;
        }
        QVERIFY2(mc.isAxisHomed(0), "device axis homed by stall search on engage request");
        QVERIFY(sawTorqueHomingName);
        // Live lever position published for the web teach capture: the
        // lever sits at the homed stop, which maps to stopMinRev.
        QVERIFY(qAbs(mc.getMotionStatus().devPosRev[0] - (-0.07)) < 1e-9);

        // Auto-unpark fires for the rig, but a device NEVER engages through
        // it -- and the belt tension command must not grab it either.
        mc.tensionBelts();
        for (int i = 0; i < 50; ++i)
        { out = MotionOutput{}; mc.process(empty, out, drives, 1); }
        QCOMPARE((int)mc.getAxisState(0), (int)AxisMotionState::PARKED);
        QCOMPARE(out.torques[0], 0.0);   // PARKED = limp

        // Engage: force field blends in. The harness stops feeding the
        // commanded torque into the mock physics from here on -- a hand
        // holding the lever at the stop -- so the field demand is the
        // spring at -0.07rev = 175%, clamped to maxForcePct = 100%.
        // (Torque-response mode stays ON: it also disables the mock's
        // position-target chase, which would otherwise drag the lever
        // back to the pre-homing target.)
        mc.engageDevices(-1);
        out = MotionOutput{};
        mock.updateStatus();
        mc.process(empty, out, drives, 1);
        QCOMPARE((int)mc.getAxisState(0), (int)AxisMotionState::BLENDING);
        QVERIFY2(out.torques[0] > 0.0 && out.torques[0] < 100.0,
                 "engage ramps the force in, no snap");
        for (int i = 0; i < 100; ++i)
        { out = MotionOutput{}; mock.updateStatus(); mc.process(empty, out, drives, 1); }
        QCOMPARE((int)mc.getAxisState(0), (int)AxisMotionState::ONLINE);
        QCOMPARE(out.torques[0], 100.0);   // spring demand, model-clamped

        // Release: force ramps back to 0, then PARKED (limp).
        mc.releaseDevices(-1);
        out = MotionOutput{};
        mock.updateStatus();
        mc.process(empty, out, drives, 1);
        QCOMPARE((int)mc.getAxisState(0), (int)AxisMotionState::PARKING);
        QVERIFY2(out.torques[0] > 0.0 && out.torques[0] < 100.0,
                 "release ramps the force out, no snap");
        for (int i = 0; i < 50; ++i)
        { out = MotionOutput{}; mock.updateStatus(); mc.process(empty, out, drives, 1); }
        QCOMPARE((int)mc.getAxisState(0), (int)AxisMotionState::PARKED);
        QCOMPARE(out.torques[0], 0.0);

        // Engage on an UNHOMED device starts a fresh home (the deliberate
        // press is the authorization), it does NOT jump straight to force.
        mc.forceAxisParked(0);               // drops homed
        mc.engageDevices(-1);
        out = MotionOutput{};
        mc.process(empty, out, drives, 1);
        QCOMPARE((int)mc.getAxisState(0), (int)AxisMotionState::HOMING);
    }

    // ---- 0.9.5 NULLCATX state layer through the full motion path ----
    // Clutch-up blocking: with the lever held mid-shift (hand at the stop,
    // 0.07 rev from the only detent), the same cycle commands (1+blockGain)x
    // the plain force when the bound clutch channel reads "driving", and
    // exactly the plain force when the channel is stale or pressed.
    void deviceAxis_ncxBlocking()
    {
        AppConfig cfg;
        cfg.controlLoopHz = 100;
        cfg.blendTimeSec  = 0.1;
        cfg.numDrives     = 1;
        cfg.ncxBindings   = { { "clutchPct", 0, 1.0, 0.0 } };
        DriveConfig dc;
        dc.slaveIndex          = 1;
        dc.axisType            = "shifter";
        dc.mode                = "torque";
        dc.parkTimeSec         = 0.1;
        dc.unparkTimeSec       = 0.1;
        dc.countsPerMm         = 131072.0;   // unitsPerRev = 1: mock raw IS revs
        dc.encoderCountsPerRev = 131072.0;
        dc.device.springCurve  = { {0.0, 0.0}, {0.07, 50.0} };
        dc.device.detents      = { 0.0 };
        dc.device.detentCurve  = {};         // no detent force: block scale is exact
        dc.device.velLpfHz     = 0.0;
        dc.device.dampPctPerRevS = 0.0;
        dc.device.maxForcePct  = 300.0;      // keep the doubled force unclamped
        dc.device.clutchBitePct = 25.0;
        dc.device.blockGain     = 1.0;
        dc.device.grindAmpPct   = 0.0;       // texture off: deterministic magnitude
        dc.device.blockStartRev = 0.01;
        cfg.drives.push_back(dc);

        MockA6Drive mock;
        mock.configure(1, 0.0);
        mock.setTorqueResponse(0.0001);
        mock.setHardstop(-0.05, /*isMinLimit=*/true);

        MotionController mc;
        mc.configure(cfg);
        mc.engageDevices(-1);   // unhomed: the press starts the stall search
        TelemetryData empty{};
        A6Drive* drives[1] = { &mock };
        MotionOutput out{};
        for (int n = 0; n < 3000 && !mc.isAxisHomed(0); ++n)
        {
            out = MotionOutput{};
            mc.process(empty, out, drives, 1);
            mock.setSimCommandedTorque(out.torques[0]);
        }
        QVERIFY(mc.isAxisHomed(0));
        mc.engageDevices(-1);   // second press: engage
        // Hand holds the lever at the stop from here (no torque fed back).
        for (int n = 0; n < 100; ++n)
        { out = MotionOutput{}; mock.updateStatus(); mc.process(empty, out, drives, 1); }
        QCOMPARE((int)mc.getAxisState(0), (int)AxisMotionState::ONLINE);
        const double plain = out.torques[0];
        QCOMPARE(plain, 50.0);   // spring at -0.07 rev, no effects

        TelemetryData ncx{};
        ncx.numNcx   = 1;
        ncx.ncxHave[0] = true;
        ncx.ncxFresh = true;
        ncx.ncx[0]   = 5.0;      // clutch up (5% < bite 25%): blocking active
        out = MotionOutput{};
        mock.updateStatus();
        mc.process(ncx, out, drives, 1);
        QCOMPARE(out.torques[0], 100.0);   // (1 + blockGain) x plain

        ncx.ncx[0] = 80.0;       // clutch pressed: no block
        out = MotionOutput{};
        mock.updateStatus();
        mc.process(ncx, out, drives, 1);
        QCOMPARE(out.torques[0], 50.0);

        ncx.ncx[0]   = 5.0;      // clutch up again, but the stream is STALE
        ncx.ncxFresh = false;
        out = MotionOutput{};
        mock.updateStatus();
        mc.process(ncx, out, drives, 1);
        QCOMPARE(out.torques[0], 50.0);    // fail-safe: plain feel
    }
};

QTEST_MAIN(TestMotionController)
#include "TestMotionController.moc"
