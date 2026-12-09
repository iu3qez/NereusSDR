// no-port-check: test-only. Thetis file names appear only in source-cite
// comments that document which upstream line each assertion verifies.
// No Thetis logic is ported here; this file is NereusSDR-original.
//
// =================================================================
// PaGainCalibrationRun against a fake PA (FakePaGainCalibrationHost.h).
// The procedure follows Thetis CalibratePAGain (console.cs:10241-10400
// [v2.10.3.15]) with operator prompts, a drive-step pass and its own
// safety stops. Timings are a few milliseconds, so a run finishes in a few
// event loop turns. The fake checks the run's decisions; real telemetry
// timing is checked on the bench.
// =================================================================

#include <QtTest/QtTest>

#include <cmath>

#include "FakePaGainCalibrationHost.h"
#include "core/PaGainCalibrationRun.h"
#include "models/Band.h"

using namespace NereusSDR;
using namespace NereusSDR::PaGainCalTest;

using State = PaGainCalibrationRun::State;
using Status = PaGainCalibrationRun::BandStatus;
using Outcome = PaGainCalibrationHost::CopyOutcome;

namespace {

constexpr int kWait = 5000;

PaGainCalibrationRun::Timings fastTimings()
{
    PaGainCalibrationRun::Timings t;
    t.pollMs = 1;
    t.capMs = 40;
    t.pauseMs = 0;
    t.agreement = 0.02;
    return t;
}

int bi(Band b)
{
    return int(b);
}

bool waitState(PaGainCalibrationRun& run, State s)
{
    QElapsedTimer timer;
    timer.start();
    while (run.state() != s && timer.elapsed() < kWait) {
        QCoreApplication::processEvents(QEventLoop::AllEvents, 5);
    }
    return run.state() == s;
}

bool waitPrompt(PaGainCalibrationRun& run, State s, Band band)
{
    QElapsedTimer timer;
    timer.start();
    while (!(run.state() == s && run.currentBand() == band) && timer.elapsed() < kWait) {
        QCoreApplication::processEvents(QEventLoop::AllEvents, 5);
    }
    return run.state() == s && run.currentBand() == band;
}

} // namespace

class TestPaGainCalibrationRun : public QObject {
    Q_OBJECT

private slots:
    void bandFrequencies()
    {
        // Thetis band_freqs (console.cs:10281 [v2.10.3.15]).
        QCOMPARE(PaGainCalibrationRun::bandFrequencyHz(Band::Band160m), 1850000.0);
        QCOMPARE(PaGainCalibrationRun::bandFrequencyHz(Band::Band60m), 5371500.0);
        QCOMPARE(PaGainCalibrationRun::bandFrequencyHz(Band::Band40m), 7150000.0);
        QCOMPARE(PaGainCalibrationRun::bandFrequencyHz(Band::Band6m), 50400000.0);
        QCOMPARE(PaGainCalibrationRun::bandFrequencyHz(Band::GEN), 0.0);
    }

    void toleranceIsMinOfTwoWattsAndFivePercent()
    {
        QCOMPARE(PaGainCalibrationRun::tolerance(100.0), 2.0);
        QCOMPARE(PaGainCalibrationRun::tolerance(75.0), 2.0);
        QCOMPARE(PaGainCalibrationRun::tolerance(20.0), 1.0);
    }

    void startWaitsAtFirstPromptAndKeysNothing()
    {
        FakePaHost h;
        PaGainCalibrationRun run(&h);
        run.setTimings(fastTimings());
        QCOMPARE(run.start({Band::Band160m, Band::Band20m}), QString());
        QCoreApplication::processEvents();
        QCOMPARE(run.state(), State::AwaitBase);
        QCOMPARE(run.currentBand(), Band::Band160m);
        QCOMPARE(h.keyCount, 0);
        QCOMPARE(h.calls, QStringList{QStringLiteral("prepare")});
    }

    void startRefusals()
    {
        FakePaHost h;
        PaGainCalibrationRun run(&h);
        QVERIFY(!run.start({}).isEmpty());
        QVERIFY(!run.start({Band::GEN}).isEmpty());
        h.live = false;
        QVERIFY(!run.start({Band::Band20m}).isEmpty());
        h.live = true;
        h.prepareRefusal = QStringLiteral("Transmit is not allowed.");
        QCOMPARE(run.start({Band::Band20m}), QStringLiteral("Transmit is not allowed."));
        QCOMPARE(run.state(), State::Idle);
    }

    void baseGainCorrectsTowardTarget()
    {
        // 49.0 dB in the copy where the PA needs 48.0 dB: 79.4 W for a
        // 100 W target, D = -1.0 dB. The first upward step is D / 2.5, to
        // 48.6 dB (87.1 W); the measured slope is then 1.0, so the second
        // step reaches 48.0 dB and 100 W.
        FakePaHost h;
        h.trueGain[bi(Band::Band20m)] = 48.0;
        PaGainCalibrationRun run(&h);
        run.setTimings(fastTimings());
        QCOMPARE(run.start({Band::Band20m}), QString());
        run.go();
        QVERIFY(waitState(run, State::AwaitMatrix));
        QCOMPARE(h.keyCount, 3);
        QVERIFY(std::abs(h.gain[bi(Band::Band20m)] - 48.0f) < 0.01f);
        QCOMPARE(run.correctionCount(), 2);
        const auto& r = run.results().at(0);
        QVERIFY(r.baseWithinTolerance);
        QVERIFY(std::abs(r.fullDriveWatts - 100.0) <= 2.0);
        QCOMPARE(r.gainBefore, 49.0f);
        QVERIFY(std::abs(r.gainAfter - 48.0f) < 0.01f);
        QVERIFY(!h.keyed);
        QCOMPARE(h.selected, Band::Band20m);
        QVERIFY(h.calls.contains(QStringLiteral("tune 5 100")));
    }

    void correctionSign()
    {
        // A reading above target raises base gain; below lowers it.
        {
            FakePaHost h;
            h.trueGain[bi(Band::Band20m)] = 49.3;  // 107 W at 49.0 dB
            PaGainCalibrationRun run(&h);
            run.setTimings(fastTimings());
            run.start({Band::Band20m});
            run.go();
            QVERIFY(waitState(run, State::AwaitMatrix));
            QVERIFY(h.gain[bi(Band::Band20m)] > 49.0f);
        }
        {
            FakePaHost h;
            h.trueGain[bi(Band::Band20m)] = 48.7;  // 85 W at 49.0 dB
            PaGainCalibrationRun run(&h);
            run.setTimings(fastTimings());
            run.start({Band::Band20m});
            run.go();
            QVERIFY(waitState(run, State::AwaitMatrix));
            QVERIFY(h.gain[bi(Band::Band20m)] < 49.0f);
        }
    }

    void correctionBelowFloorWritesFloor()
    {
        // Thetis console.cs:10339-10346 [v2.10.3.15] computes the clamped
        // gain and writes the old one; the run writes 38.8 dB.
        FakePaHost h;
        h.gain[bi(Band::Band20m)] = 39.0f;
        h.trueGain[bi(Band::Band20m)] = 37.0;  // 63 W at 39.0 dB, D = -2 dB
        PaGainCalibrationRun run(&h);
        run.setTimings(fastTimings());
        run.start({Band::Band20m});
        run.go();
        QVERIFY(waitState(run, State::AwaitMatrix));
        QCOMPARE(h.gain[bi(Band::Band20m)], 38.8f);
        // At the floor and still low: no further correction can help.
        run.skip();
        QVERIFY(waitState(run, State::Done));
        QCOMPARE(run.results().at(0).status, Status::HeadroomReached);
    }

    void correctionLimitEndsTheBaseStep()
    {
        // The PA keeps reading 80 W whatever the gain.
        FakePaHost h;
        for (int i = 0; i < 40; ++i) {
            h.script.push_back(80.0);
        }
        PaGainCalibrationRun run(&h);
        run.setTimings(fastTimings());
        run.start({Band::Band20m});
        run.go();
        QVERIFY(waitState(run, State::AwaitMatrix));
        QCOMPARE(run.correctionCount(), PaGainCalibrationRun::kMaxBaseCorrections);
        QCOMPARE(h.keyCount, PaGainCalibrationRun::kMaxBaseCorrections + 1);
        const auto& r = run.results().at(0);
        QVERIFY(!r.baseWithinTolerance);
        QCOMPARE(r.fullDriveWatts, 80.0);
    }

    void steepPaIsNotOvershot()
    {
        // Bench case, Anvelina on 10 m: 20 W at 49.0 dB and 1.33 dB of
        // output per dB of drive. Thetis's full -6.99 dB step reads 170 W,
        // over 1.1 x Max Power. The damped step reads about 47 W, and the
        // measured slope then reaches 100 W.
        FakePaHost h;
        h.trueGain[bi(Band::Band10m)] = 43.74;
        h.slope[bi(Band::Band10m)] = 1.33;
        PaGainCalibrationRun run(&h);
        run.setTimings(fastTimings());
        run.start({Band::Band10m});
        run.go();
        QVERIFY(waitPrompt(run, State::AwaitMatrix, Band::Band10m));
        QVERIFY(run.message().isEmpty());
        QVERIFY2(h.maxForward <= 101.0, qPrintable(QString::number(h.maxForward)));
        const auto& r = run.results().at(0);
        QVERIFY(r.baseWithinTolerance);
        QVERIFY(std::abs(r.fullDriveWatts - 100.0) <= 2.0);
        QCOMPARE(h.keyCount, 3);
    }

    void steeperPaIsNotOvershot()
    {
        // Bench case, Anvelina on 12 m: 27.1 W at 49.0 dB and 1.74 dB of
        // output per dB of drive. A first step divided by 1.5 read 123.2 W.
        FakePaHost h;
        h.trueGain[bi(Band::Band12m)] = 45.74;
        h.slope[bi(Band::Band12m)] = 1.74;
        PaGainCalibrationRun run(&h);
        run.setTimings(fastTimings());
        run.start({Band::Band12m});
        run.go();
        QVERIFY(waitPrompt(run, State::AwaitMatrix, Band::Band12m));
        QVERIFY(run.message().isEmpty());
        QVERIFY2(h.maxForward <= 101.0, qPrintable(QString::number(h.maxForward)));
        QVERIFY(run.results().at(0).baseWithinTolerance);
        QCOMPARE(h.keyCount, 3);
    }

    void headroomExhaustedRecordsWattsReached()
    {
        // Full drive gives 88 W on 10 m.
        FakePaHost h;
        h.trueGain[bi(Band::Band10m)] = 48.0;
        h.ceiling[bi(Band::Band10m)] = 88.0;
        PaGainCalibrationRun run(&h);
        run.setTimings(fastTimings());
        run.start({Band::Band10m});
        run.go();
        QVERIFY(waitPrompt(run, State::AwaitMatrix, Band::Band10m));
        const auto& r = run.results().at(0);
        QVERIFY(std::abs(r.fullDriveWatts - 88.0) < 0.01);
        QVERIFY(!r.baseWithinTolerance);
        // The gain that gave 88 W stays: 48.6 dB (87.1 W) after the damped
        // first step, then 48.0 dB by the measured slope, capped at 88 W.
        QVERIFY(std::abs(h.gain[bi(Band::Band10m)] - 48.0f) < 0.01f);
        run.skip();
        QVERIFY(waitState(run, State::Done));
        QCOMPARE(run.results().at(0).status, Status::HeadroomReached);
    }

    void matrixPassCorrectsEachCell()
    {
        // 60 W step reads 63 W: D > 0, the cell goes negative, so the
        // effective gain (base minus adjust) rises and output falls to 60 W.
        FakePaHost h;
        h.stepError[bi(Band::Band20m)][5] = 10.0 * std::log10(63.0 / 60.0);
        PaGainCalibrationRun run(&h);
        run.setTimings(fastTimings());
        run.start({Band::Band20m});
        run.go();
        QVERIFY(waitState(run, State::AwaitMatrix));
        run.go();
        QVERIFY(waitState(run, State::Done));
        // The 60 W step is keyed again after its correction and reads 60 W.
        QCOMPARE(h.keyCount, 1 + PaGainCalibrationRun::kDriveSteps + 1);
        QCOMPARE(h.calls.count(QStringLiteral("tune 5 60")), 2);
        const float cell = h.adjustCells[bi(Band::Band20m)][5];
        QVERIFY(std::abs(cell - float(-10.0 * std::log10(63.0 / 60.0))) < 0.01f);
        QVERIFY(h.gain[bi(Band::Band20m)] - cell > h.gain[bi(Band::Band20m)]);
        for (int k = 0; k < PaGainCalibrationRun::kDriveSteps; ++k) {
            if (k != 5) {
                QVERIFY(std::abs(h.adjustCells[bi(Band::Band20m)][k]) < 0.01f);
            }
            QVERIFY(h.calls.contains(QStringLiteral("tune 5 %1").arg((k + 1) * 10)));
        }
        QCOMPARE(run.results().at(0).status, Status::Complete);
        QVERIFY(h.restored);
        QCOMPARE(h.outcome, std::optional<Outcome>(Outcome::Keep));
        QVERIFY(!h.keyed);
    }

    void staleCellIsZeroedBeforeItsKeyDown()
    {
        // Bench case: a +11.5 dB cell left at the 10 W step would key
        // 141 W, above 1.1 x Max Power. The step keys on the base gain alone.
        FakePaHost h;
        h.adjustCells[bi(Band::Band20m)][0] = 11.5f;
        h.adjustCells[bi(Band::Band20m)][3] = -4.0f;
        PaGainCalibrationRun run(&h);
        run.setTimings(fastTimings());
        run.start({Band::Band20m});
        run.go();
        QVERIFY(waitState(run, State::AwaitMatrix));
        run.go();
        QVERIFY(waitState(run, State::Done));
        QCOMPARE(run.results().at(0).status, Status::Complete);
        QVERIFY(run.message().isEmpty());
        QVERIFY(std::abs(h.adjustCells[bi(Band::Band20m)][0]) < 0.01f);
        QVERIFY(std::abs(h.adjustCells[bi(Band::Band20m)][3]) < 0.01f);
    }

    void steepPaDriveStepsAreKeyedUntilRight()
    {
        // 12 m at 1.74 dB of output per dB of drive. With the cell at 0 the
        // 10 W step reads 5 W and the 30 W step 41.4 W. A correction from
        // one reading would assume 1 dB per dB and miss; each step is keyed
        // again until it is within tolerance, at most 3 readings.
        FakePaHost h;
        const int b = bi(Band::Band12m);
        h.trueGain[b] = 45.74;
        h.slope[b] = 1.74;
        h.stepError[b][0] = -1.73;
        h.stepError[b][2] = 0.8;
        PaGainCalibrationRun run(&h);
        run.setTimings(fastTimings());
        run.start({Band::Band12m});
        run.go();
        QVERIFY(waitState(run, State::AwaitMatrix));
        run.go();
        QVERIFY(waitState(run, State::Done));
        QCOMPARE(run.results().at(0).status, Status::Complete);
        for (int k = 0; k < PaGainCalibrationRun::kDriveSteps; ++k) {
            const int watts = (k + 1) * 10;
            const QString tune = QStringLiteral("tune %1 %2").arg(b).arg(watts);
            QVERIFY(h.calls.count(tune) >= 1);
            QVERIFY(h.calls.count(tune) <= PaGainCalibrationRun::kMaxStepReadings);
            const double out = h.uncapped(Band::Band12m, watts);
            QVERIFY2(std::abs(out - watts) <= PaGainCalibrationRun::tolerance(watts),
                     qPrintable(QStringLiteral("%1 W step reads %2 W").arg(watts).arg(out)));
        }
        QCOMPARE(h.calls.count(QStringLiteral("tune %1 10").arg(b)), 3);
        QCOMPARE(h.calls.count(QStringLiteral("tune %1 30").arg(b)), 3);
        QCOMPARE(h.calls.count(QStringLiteral("tune %1 20").arg(b)), 1);
        QVERIFY(h.maxForward <= 101.0);
    }

    void stepsAboveMaxPowerAreNotKeyed()
    {
        FakePaHost h;  // 6 m Max Power is 75 W
        h.adjustCells[bi(Band::Band6m)][7] = 0.5f;
        h.adjustCells[bi(Band::Band6m)][8] = 0.7f;
        h.stepError[bi(Band::Band6m)][7] = 1.0;
        h.stepError[bi(Band::Band6m)][8] = 1.0;
        PaGainCalibrationRun run(&h);
        run.setTimings(fastTimings());
        run.start({Band::Band6m});
        run.go();
        QVERIFY(waitState(run, State::AwaitMatrix));
        QVERIFY(h.calls.contains(QStringLiteral("tune 10 75")));
        run.go();
        QVERIFY(waitState(run, State::Done));
        QVERIFY(h.calls.contains(QStringLiteral("tune 10 70")));
        QVERIFY(!h.calls.contains(QStringLiteral("tune 10 80")));
        QVERIFY(!h.calls.contains(QStringLiteral("tune 10 90")));
        QCOMPARE(h.adjustCells[bi(Band::Band6m)][7], 0.5f);
        QCOMPARE(h.adjustCells[bi(Band::Band6m)][8], 0.7f);
    }

    void stableReadingNeedsTwoAgreeingSamples()
    {
        {
            FakePaHost h;
            h.maxPower[bi(Band::Band20m)] = 50.0;
            h.script = {0.0, 0.0, 50.0, 50.4};
            PaGainCalibrationRun run(&h);
            run.setTimings(fastTimings());
            run.start({Band::Band20m});
            run.go();
            QVERIFY(waitState(run, State::AwaitMatrix));
            QCOMPARE(run.results().at(0).fullDriveWatts, 50.4);
        }
        {
            // 50.0 then 52.0 disagree; the model's 50 W samples then agree.
            FakePaHost h;
            h.maxPower[bi(Band::Band20m)] = 50.0;
            h.script = {50.0, 52.0};
            PaGainCalibrationRun run(&h);
            run.setTimings(fastTimings());
            run.start({Band::Band20m});
            run.go();
            QVERIFY(waitState(run, State::AwaitMatrix));
            QCOMPARE(run.results().at(0).fullDriveWatts, 50.0);
        }
    }

    void unsettledReadingStopsTheRun()
    {
        FakePaHost h;
        for (int i = 0; i < 200; ++i) {
            h.script.push_back((i % 2) ? 60.0 : 50.0);
        }
        PaGainCalibrationRun run(&h);
        run.setTimings(fastTimings());
        run.start({Band::Band20m});
        run.go();
        QVERIFY(waitState(run, State::Done));
        QVERIFY(run.message().contains(QStringLiteral("did not settle")));
        QCOMPARE(run.results().at(0).status, Status::Stopped);
        QCOMPARE(run.results().at(0).stopReason, run.message());
        QVERIFY(!h.keyed);
    }

    void repeatedSampleIsNotAgreement()
    {
        // One telemetry sample read on every poll: without new samples the
        // run must not accept, however steady the value looks.
        FakePaHost h;
        h.maxPower[bi(Band::Band20m)] = 50.0;
        h.frozenSample = true;
        h.lastForward = 50.0;
        PaGainCalibrationRun run(&h);
        run.setTimings(fastTimings());
        run.start({Band::Band20m});
        run.go();
        QVERIFY(waitState(run, State::Done));
        QVERIFY(run.message().contains(QStringLiteral("did not settle")));
    }

    void noForwardPowerStopsTheRun()
    {
        FakePaHost h;
        h.ceiling[bi(Band::Band20m)] = 0.0;
        PaGainCalibrationRun run(&h);
        run.setTimings(fastTimings());
        run.start({Band::Band20m});
        run.go();
        QVERIFY(waitState(run, State::Done));
        QVERIFY(run.message().contains(QStringLiteral("no forward power")));
        QVERIFY(!h.keyed);
    }

    void highSwrDuringMatrixStopsAndKeepsWrittenCells()
    {
        const QVector<Band> bands{Band::Band160m, Band::Band80m, Band::Band60m,
                                  Band::Band40m, Band::Band30m, Band::Band20m};
        FakePaHost h;
        for (int k = 0; k < PaGainCalibrationRun::kDriveSteps; ++k) {
            h.stepError[bi(Band::Band20m)][k] = 0.3;
        }
        h.tripBand = bi(Band::Band20m);
        h.tripAtWatts = 60;
        PaGainCalibrationRun run(&h);
        run.setTimings(fastTimings());
        run.start(bands);
        for (Band b : bands) {
            QVERIFY(waitPrompt(run, State::AwaitBase, b));
            run.go();
            QVERIFY(waitPrompt(run, State::AwaitMatrix, b));
            run.go();
        }
        QVERIFY(waitState(run, State::AskKeep));
        QVERIFY(!h.keyed);
        QVERIFY(h.restored);
        QVERIFY(run.message().contains(QStringLiteral("SWR protection")));
        for (int i = 0; i < 5; ++i) {
            QCOMPARE(run.results().at(i).status, Status::Complete);
        }
        QCOMPARE(run.results().at(5).status, Status::Stopped);
        const auto& cells = h.adjustCells[bi(Band::Band20m)];
        for (int k = 0; k < 5; ++k) {
            QVERIFY(std::abs(cells[k] - (-0.3f)) < 0.01f);
        }
        for (int k = 5; k < PaGainCalibrationRun::kDriveSteps; ++k) {
            QCOMPARE(cells[k], 0.0f);
        }
        QVERIFY(!h.outcome.has_value());
        run.answerKeep(false);
        QCOMPARE(run.state(), State::Done);
        QCOMPARE(h.outcome, std::optional<Outcome>(Outcome::Revert));
    }

    void swrAboveLimitStopsEvenWithProtectionBypassed()
    {
        FakePaHost h;
        h.reflectedRatio = 0.25;  // SWR 3.0
        h.limit = 2.0;
        h.protect = 1.0;
        PaGainCalibrationRun run(&h);
        run.setTimings(fastTimings());
        run.start({Band::Band20m});
        run.go();
        QVERIFY(waitState(run, State::Done));
        QVERIFY(run.message().contains(QStringLiteral("SWR limit")));
        QVERIFY(!h.keyed);
    }

    void protectFactorBelowOneStops()
    {
        FakePaHost h;
        h.protect = 0.5;
        PaGainCalibrationRun run(&h);
        run.setTimings(fastTimings());
        run.start({Band::Band20m});
        run.go();
        QVERIFY(waitState(run, State::Done));
        QVERIFY(run.message().contains(QStringLiteral("SWR protection")));
    }

    void overPowerStops()
    {
        FakePaHost h;  // 6 m at 75 W; 83 W is above 82.5 W
        h.script = {83.0, 83.0};
        PaGainCalibrationRun run(&h);
        run.setTimings(fastTimings());
        run.start({Band::Band6m});
        run.go();
        QVERIFY(waitState(run, State::Done));
        QVERIFY(run.message().contains(QStringLiteral("1.1 x Max Power")));
    }

    void openAntennaStops()
    {
        FakePaHost h;
        h.script = {12.0, 12.0};
        h.reflectedRatio = 11.5 / 12.0;
        PaGainCalibrationRun run(&h);
        run.setTimings(fastTimings());
        run.start({Band::Band20m});
        run.go();
        QVERIFY(waitState(run, State::Done));
        QVERIFY(run.message().contains(QStringLiteral("open antenna")));
    }

    void activeProfileChangedStopsBeforeKeying()
    {
        FakePaHost h;
        h.trueGain[bi(Band::Band20m)] = 48.0;
        PaGainCalibrationRun run(&h);
        run.setTimings(fastTimings());
        run.start({Band::Band20m});
        run.go();
        QVERIFY(waitState(run, State::AwaitMatrix));
        const int keys = h.keyCount;
        h.active = false;
        run.go();
        QCOMPARE(h.keyCount, keys);
        QCOMPARE(run.state(), State::AskKeep);
        QVERIFY(run.message().contains(QStringLiteral("no longer the active")));
    }

    void skipAtMatrixPromptKeepsBaseGain()
    {
        FakePaHost h;
        h.trueGain[bi(Band::Band40m)] = 48.0;
        h.adjustCells[bi(Band::Band40m)][2] = 0.4f;
        PaGainCalibrationRun run(&h);
        run.setTimings(fastTimings());
        run.start({Band::Band40m, Band::Band30m});
        run.go();
        QVERIFY(waitPrompt(run, State::AwaitMatrix, Band::Band40m));
        run.skip();
        QCOMPARE(run.state(), State::AwaitBase);
        QCOMPARE(run.currentBand(), Band::Band30m);
        QCOMPARE(run.results().at(0).status, Status::BaseOnly);
        QVERIFY(std::abs(h.gain[bi(Band::Band40m)] - 48.0f) < 0.01f);
        QCOMPARE(h.adjustCells[bi(Band::Band40m)][2], 0.4f);
    }

    void skipAtBasePromptSkipsTheBand()
    {
        FakePaHost h;
        PaGainCalibrationRun run(&h);
        run.setTimings(fastTimings());
        run.start({Band::Band160m, Band::Band80m});
        run.skip();
        QCOMPARE(run.state(), State::AwaitBase);
        QCOMPARE(run.currentBand(), Band::Band80m);
        QCOMPARE(run.results().at(0).status, Status::Skipped);
        QCOMPARE(h.keyCount, 0);
    }

    void refusedKeyReturnsToThePrompt()
    {
        FakePaHost h;
        h.keyRefusal = QStringLiteral("Transmit is inhibited.");
        PaGainCalibrationRun run(&h);
        run.setTimings(fastTimings());
        run.start({Band::Band20m});
        run.go();
        QCOMPARE(run.state(), State::AwaitBase);
        QCOMPARE(run.message(), QStringLiteral("Transmit is inhibited."));
        QCOMPARE(h.gain[bi(Band::Band20m)], 49.0f);
        QVERIFY(!h.keyed);
        h.keyRefusal.clear();
        run.go();
        QVERIFY(waitState(run, State::AwaitMatrix));
    }

    void stopAtPromptAfterCorrectionAsksToKeep()
    {
        FakePaHost h;
        h.trueGain[bi(Band::Band20m)] = 48.0;
        PaGainCalibrationRun run(&h);
        run.setTimings(fastTimings());
        run.start({Band::Band20m, Band::Band17m});
        run.go();
        QVERIFY(waitState(run, State::AwaitMatrix));
        run.stop();
        QCOMPARE(run.state(), State::AskKeep);
        QCOMPARE(h.restoreCount, 1);
        QCOMPARE(run.results().at(0).status, Status::Stopped);
        QCOMPARE(run.results().at(1).status, Status::NotReached);
        run.answerKeep(true);
        QCOMPARE(h.outcome, std::optional<Outcome>(Outcome::Keep));
    }

    void stopWhileKeyedUnkeysFirst()
    {
        FakePaHost h;
        h.frozenSample = true;
        h.lastForward = 50.0;
        PaGainCalibrationRun::Timings t = fastTimings();
        t.capMs = 100000;
        PaGainCalibrationRun run(&h);
        run.setTimings(t);
        run.start({Band::Band20m});
        run.go();
        QCOMPARE(run.state(), State::BaseKeying);
        QVERIFY(h.keyed);
        run.stop();
        QVERIFY(!h.keyed);
        const int unkey = int(h.calls.indexOf(QStringLiteral("unkey")));
        const int restore = int(h.calls.indexOf(QStringLiteral("restore")));
        QVERIFY(unkey >= 0 && restore > unkey);
    }

    void stopBeforeAnyCorrectionDeletesTheCopy()
    {
        FakePaHost h;
        PaGainCalibrationRun run(&h);
        run.setTimings(fastTimings());
        QSignalSpy done(&run, &PaGainCalibrationRun::finished);
        run.start({Band::Band160m});
        run.stop();
        QCOMPARE(run.state(), State::Done);
        QCOMPARE(h.outcome, std::optional<Outcome>(Outcome::Delete));
        QCOMPARE(done.count(), 1);
    }

    void destroyingAnActiveRunRestores()
    {
        FakePaHost h;
        h.trueGain[bi(Band::Band20m)] = 48.0;
        {
            PaGainCalibrationRun run(&h);
            run.setTimings(fastTimings());
            run.start({Band::Band20m});
            run.go();
            QVERIFY(waitState(run, State::AwaitMatrix));
        }
        QVERIFY(h.restored);
        QCOMPARE(h.outcome, std::optional<Outcome>(Outcome::Revert));
    }

    // R10: a key-down lasts at most about 1.5 s.
    void defaultKeyDownCapIsOnePointFiveSeconds()
    {
        QCOMPARE(PaGainCalibrationRun::Timings{}.capMs, 1500);
    }

    // R14: each band's base step keys first at 49.0 dB (Thetis
    // SetBypassGain(b, 49.0f), console.cs:10291 [v2.10.3.15]).
    void baseStepStartsFromFortyNineDb()
    {
        FakePaHost h;
        h.gain[bi(Band::Band20m)] = 45.0f;
        h.trueGain[bi(Band::Band20m)] = 45.0;
        h.frozenSample = true;
        PaGainCalibrationRun::Timings t = fastTimings();
        t.capMs = 100000;
        PaGainCalibrationRun run(&h);
        run.setTimings(t);
        run.start({Band::Band20m});
        QCOMPARE(run.results().at(0).gainBefore, 45.0f);
        run.go();
        QCOMPARE(run.state(), State::BaseKeying);
        QCOMPARE(h.gain[bi(Band::Band20m)], 49.0f);
    }

    // R21: a band left before its first correction keeps its source gain,
    // whether by Stop, a stop on a later band, or Skip after a refusal.
    void bandLeftBeforeACorrectionGetsItsSourceGainBack()
    {
        {
            FakePaHost h;
            h.gain[bi(Band::Band20m)] = 45.0f;
            h.frozenSample = true;
            PaGainCalibrationRun::Timings t = fastTimings();
            t.capMs = 100000;
            PaGainCalibrationRun run(&h);
            run.setTimings(t);
            run.start({Band::Band20m});
            run.go();
            run.stop();
            QCOMPARE(h.gain[bi(Band::Band20m)], 45.0f);
        }
        {
            FakePaHost h;
            h.gain[bi(Band::Band20m)] = 45.0f;
            h.keyRefusal = QStringLiteral("Out of band.");
            PaGainCalibrationRun run(&h);
            run.setTimings(fastTimings());
            run.start({Band::Band20m, Band::Band17m});
            run.go();
            QCOMPARE(run.state(), State::AwaitBase);
            run.skip();
            QCOMPARE(h.gain[bi(Band::Band20m)], 45.0f);
        }
    }

    // A band with a written correction keeps it when the run stops later.
    void correctedBandKeepsItsGainOnStop()
    {
        FakePaHost h;
        h.trueGain[bi(Band::Band20m)] = 48.0;
        PaGainCalibrationRun run(&h);
        run.setTimings(fastTimings());
        run.start({Band::Band20m});
        run.go();
        QVERIFY(waitState(run, State::AwaitMatrix));
        const float corrected = h.gain[bi(Band::Band20m)];
        QVERIFY(corrected != 49.0f);
        run.stop();
        QCOMPARE(run.state(), State::AskKeep);
        QCOMPARE(h.gain[bi(Band::Band20m)], corrected);
    }

    void destroyingAKeyedRunUnkeysRestoresAndDeletes()
    {
        FakePaHost h;
        h.frozenSample = true;
        {
            PaGainCalibrationRun::Timings t = fastTimings();
            t.capMs = 100000;
            PaGainCalibrationRun run(&h);
            run.setTimings(t);
            run.start({Band::Band20m});
            run.go();
            QVERIFY(h.keyed);
        }
        QVERIFY(!h.keyed);
        QVERIFY(h.restored);
        QCOMPARE(h.outcome, std::optional<Outcome>(Outcome::Delete));
    }

    void radioLostWhileKeyedStops()
    {
        FakePaHost h;
        h.frozenSample = true;
        PaGainCalibrationRun::Timings t = fastTimings();
        t.capMs = 100000;
        PaGainCalibrationRun run(&h);
        run.setTimings(t);
        run.start({Band::Band20m});
        run.go();
        QVERIFY(h.keyed);
        h.live = false;
        QVERIFY(waitState(run, State::Done));
        QVERIFY(!h.keyed);
        QVERIFY(h.restored);
        QVERIFY(run.message().contains(QStringLiteral("disconnected")));
    }

    void stopDuringThePauseKeysNothingMore()
    {
        FakePaHost h;
        h.trueGain[bi(Band::Band20m)] = 48.0;
        PaGainCalibrationRun::Timings t = fastTimings();
        t.pauseMs = 200;
        PaGainCalibrationRun run(&h);
        run.setTimings(t);
        run.start({Band::Band20m});
        run.go();
        QElapsedTimer timer;
        timer.start();
        while (run.correctionCount() == 0 && timer.elapsed() < kWait) {
            QCoreApplication::processEvents(QEventLoop::AllEvents, 5);
        }
        QCOMPARE(run.correctionCount(), 1);
        QVERIFY(!h.keyed);
        const int keys = h.keyCount;
        run.stop();
        QTest::qWait(400);
        QCOMPARE(h.keyCount, keys);
        QCOMPARE(run.state(), State::AskKeep);
    }

    void sliceThatCannotMoveStopsBeforeKeying()
    {
        FakePaHost h;
        h.selectOk = false;
        PaGainCalibrationRun run(&h);
        run.setTimings(fastTimings());
        run.start({Band::Band20m});
        run.go();
        QCOMPARE(h.keyCount, 0);
        QCOMPARE(run.state(), State::Done);
        QVERIFY(run.message().contains(QStringLiteral("calibration frequency")));
    }
};

QTEST_MAIN(TestPaGainCalibrationRun)
#include "tst_pa_gain_calibration_run.moc"
