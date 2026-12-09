// =================================================================
// src/core/PaGainCalibrationRun.cpp  (NereusSDR)
// =================================================================
//
// Ported from Thetis [v2.10.3.15]:
//   Project Files/Source/Console/console.cs
//     CalibratePAGain (10241-10400)
//
// Original licence from the Thetis source file is included below,
// verbatim, with // --- From [filename] --- marker per
// CLAUDE.md "Byte-for-byte headers and multi-file attribution".
//
// =================================================================
// Modification history (NereusSDR):
//   2026-12-08 - Reimplemented in C++20/Qt6 for NereusSDR by Simo
//                (IU3QEZ), with AI-assisted transformation via Anthropic
//                Claude Code. PA gain calibration as a Core procedure.
//                Differences from Thetis:
//                - Each reading is a TUNE key-down, not MOX with a sine,
//                  and it ends when two telemetry samples agree, not after
//                  a fixed 2.5 s.
//                - The operator answers Go, Skip or Stop before the base
//                  gain and before the drive steps of every band.
//                - After base gain the run reads each 10 W to 90 W drive
//                  step once and corrects its adjust cell.
//                - Base gain is set to 49.0 dB when a band's base step
//                  first keys, not for every ticked band before the run; a
//                  band left before its first correction gets its source
//                  gain back.
//                - The 38.8 dB floor is written (Thetis writes the old
//                  gain), and the run checks SWR, over-power, open antenna
//                  and the protection state itself.
//                - Results go into a profile copy, never the source.
//   2026-12-09 - Each drive step's adjust cell is zeroed before its
//                key-down. Each base-gain step is divided by the PA's
//                slope (dB out per dB of drive): a damped first upward
//                step, then the slope measured between the last two
//                readings; Thetis applies the full difference, which
//                overshot an Anvelina on 12 m and 10 m. At most 6
//                corrections per band. The first upward step assumes
//                2.5 dB per dB (12 m measured 1.74). Each drive step is
//                keyed again after its correction, with the same slope
//                rule, until it is within tolerance or after 3 readings.
//                Simo (IU3QEZ), AI-assisted via Anthropic Claude Code.
// =================================================================

// --- From console.cs ---
// Thetis is a C# implementation of a Software Defined Radio.
// Copyright (C) 2004-2009  FlexRadio Systems
// Copyright (C) 2010-2020  Doug Wigley
// Credit is given to Sizenko Alexander of Style-7 (http://www.styleseven.com/) for the Digital-7 font.
//
// This program is free software; you can redistribute it and/or
// modify it under the terms of the GNU General Public License
// as published by the Free Software Foundation; either version 2
// of the License, or (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program; if not, write to the Free Software
// Foundation, Inc., 59 Temple Place - Suite 330, Boston, MA  02111-1307, USA.
//
// You may contact us via email at: sales@flex-radio.com.
// Paper mail may be sent to:
//    FlexRadio Systems
//    8900 Marybank Dr.
//    Austin, TX 78750
//    USA
//
//=================================================================
// Modifications to support the Behringer Midi controllers
// by Chris Codella, W2PA, May 2017.  Indicated by //-W2PA comment lines.
// Modifications for using the new database import function.  W2PA, 29 May 2017
// Support QSK, possible with Protocol-2 firmware v1.7 (Orion-MkI and Orion-MkII), and later.  W2PA, 5 April 2019
// Modfied heavily - Copyright (C) 2019-2026 Richard Samphire (MW0LGE)
// ApacheLabs G2E support added throughout Thetis in various files, all changes marked  //N1GP G2E added
//
//============================================================================================//
// Dual-Licensing Statement (Applies Only to Author's Contributions, Richard Samphire MW0LGE) //
// ------------------------------------------------------------------------------------------ //
// For any code originally written by Richard Samphire MW0LGE, or for any modifications       //
// made by him, the copyright holder for those portions (Richard Samphire) reserves the       //
// right to use, license, and distribute such code under different terms, including           //
// closed-source and proprietary licences, in addition to the GNU General Public License      //
// granted above. Nothing in this statement restricts any rights granted to recipients under  //
// the GNU GPL. Code contributed by others (not Richard Samphire) remains licensed under      //
// its original terms and is not affected by this dual-licensing statement in any way.        //
// Richard Samphire can be reached by email at :  mw0lge@grange-lane.co.uk                    //
//============================================================================================//
//
//////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// Final modifictions by MW0LGE Richard Samphire - 19th April 2026
// Nothing further added by him after this date, and his repo is now in archive https://github.com/ramdor/Thetis
//////////////////////////////////////////////////////////////////////////////////////////////////////////////////

// Migrated to VS2026 - 18/12/25 MW0LGE v2.10.3.12

#include "core/PaGainCalibrationRun.h"

#include <QTimer>

#include <algorithm>
#include <cmath>

namespace NereusSDR {

namespace {

// From Thetis console.cs:10281-10282 [v2.10.3.15]
//   float[] band_freqs = { 1.85f, 3.75f, 5.3715f, 7.15f, 10.125f, 14.175f, 18.1f, 21.300f, 24.9f, 28.4f, 50.4f };
//   Band[] bands = { Band.B160M, Band.B80M, ... Band.B6M }; //MW0LGE_22b
// The bands are Band160m..Band6m in this order, so the index is the Band.
constexpr double kBandFreqsMhz[] = {1.85, 3.75, 5.3715, 7.15, 10.125, 14.175,
                                    18.1, 21.300, 24.9, 28.4, 50.4};

// From Thetis console.cs:10332 [v2.10.3.15]
//   if (Math.Abs(watts - target) > 2)
// The 2 W tolerance; below 40 W Max Power the run uses 5 % instead.
// //MW0LGE_22b  [original inline comment from console.cs:10336, on the
// gain read that follows the tolerance test]
constexpr double kToleranceWatts = 2.0;
constexpr double kToleranceFraction = 0.05;

// From Thetis console.cs:10339-10346 [v2.10.3.15]
//   if (g + diff_dBm < 38.8)
//   {
//       if (++error_count > 6)
//           goto error;
//       float newG = (float)Math.Max(38.8, g - 2.0);
//       SetupForm.SetBypassGain(bands[i], g);
//   }
// Thetis computes the clamped newG and then writes g, so the gain never
// reaches the floor. This run writes the clamped value.
constexpr float kMinBaseGainDb = 38.8f;

// From Thetis console.cs:10285-10292 [v2.10.3.15]
//   //MW0LGE_22b
//   for (int n = (int)Band.B160M; n <= (int)Band.B6M; n++)
//   {
//       Band b = (Band)n;
//       int ndx = n - (int)Band.B160M;
//
//       if (run[ndx]) SetupForm.SetBypassGain(b, 49.0f);
//   }
constexpr float kStartBaseGainDb = 49.0f;

// From Thetis console.cs:10334-10335 [v2.10.3.15]: diff_dBm is rounded to
// 3 decimals.
constexpr double kDiffDbmScale = 1000.0;

// The run's own over-power stop: forward power above Max Power by 10 %.
constexpr double kOverPowerFactor = 1.1;

// Thetis writes g + diff_dBm (console.cs:10348 [v2.10.3.15]): the full
// difference, as if the output moved 1 dB per dB of drive. A PA that moves
// more overshoots: an Anvelina on 10 m read 20 W at 49.0 dB, then 170 W
// after the full -6.99 dB step (1.33 dB per dB); on 12 m it moved 1.74 dB
// per dB (27.1 W, then 123.2 W after a step divided by 1.5). This run divides each
// step by the output's slope in dB per dB of drive: before two readings
// exist an upward step assumes kFirstUpSlope and a downward step 1.0 (as
// Thetis; less drive cannot over-power); after that the slope measured
// between the last two readings, held to kMinSlope .. kMaxSlope.
constexpr double kFirstUpSlope = 2.5;
constexpr double kMinSlope = 0.5;
constexpr double kMaxSlope = 3.0;
// A gain change below this is too small to measure a slope across.
constexpr double kMinSlopeSpanDb = 0.05;

// The drive-step adjust range: PaGainByBandPage's spin boxes, which
// RadioModel's paValueRangeRefusal also applies (-10 .. 10 dB).
constexpr double kMinAdjustDb = -10.0;
constexpr double kMaxAdjustDb = 10.0;

// The slope, in dB of output per dB of drive, a correction is divided by:
// measured between the previous reading and this one when both exist and
// the drive moved, else kFirstUpSlope upward and 1.0 downward.
double correctionSlope(bool upward, double prevWatts, double prevDriveDb, double watts,
                       double driveDb)
{
    const double spanDb = driveDb - prevDriveDb;
    if (prevWatts > 0.0 && std::abs(spanDb) >= kMinSlopeSpanDb) {
        const double measured = (PaGainCalibrationRun::wattsToDbm(watts)
                                 - PaGainCalibrationRun::wattsToDbm(prevWatts))
            / spanDb;
        return std::clamp(measured, kMinSlope, kMaxSlope);
    }
    return upward ? kFirstUpSlope : 1.0;
}

// The open-antenna and low-power values of SwrProtectionController's
// PollPAPWR port: forward above 10 W with forward minus reflected below
// 1 W is an open antenna; forward and reflected both at or below 2 W
// read as SWR 1.
constexpr double kOpenAntennaFwdMin = 10.0;
constexpr double kOpenAntennaDeltaMax = 1.0;
constexpr double kLowPowerFloor = 2.0;

constexpr int kStepWattsStride = 10;  // drive steps 10, 20, ... 90 W

int stepWatts(int step)
{
    return (step + 1) * kStepWattsStride;
}

QString wattsText(double w)
{
    return QString::number(w, 'f', 1) + QStringLiteral(" W");
}

} // namespace

PaGainCalibrationRun::PaGainCalibrationRun(PaGainCalibrationHost* host, QObject* parent)
    : QObject(parent)
    , m_host(host)
{
}

PaGainCalibrationRun::~PaGainCalibrationRun()
{
    // A run torn down mid-way unkeys and puts the radio back. Nobody is left
    // to answer the keep question, so the source profile becomes active.
    if (!isActive() || m_host == nullptr) {
        return;
    }
    ++m_generation;
    if (m_keyed) {
        m_host->unkeyTune();
        m_keyed = false;
    }
    if (m_state != State::AskKeep) {
        m_host->restoreRadioState();
    }
    m_host->endCopy(m_anyWritten ? PaGainCalibrationHost::CopyOutcome::Revert
                                 : PaGainCalibrationHost::CopyOutcome::Delete);
}

double PaGainCalibrationRun::bandFrequencyHz(Band band)
{
    const int idx = static_cast<int>(band);
    constexpr int count = int(sizeof(kBandFreqsMhz) / sizeof(kBandFreqsMhz[0]));
    if (idx < 0 || idx >= count) {
        return 0.0;
    }
    return kBandFreqsMhz[idx] * 1.0e6;
}

double PaGainCalibrationRun::wattsToDbm(double watts)
{
    return 10.0 * std::log10(watts * 1000.0);
}

double PaGainCalibrationRun::swrFrom(double forwardWatts, double reflectedWatts)
{
    if (forwardWatts <= kLowPowerFloor && reflectedWatts <= kLowPowerFloor) {
        return 1.0;
    }
    if (forwardWatts <= 0.0) {
        return 1.0;
    }
    const double rho = std::sqrt(std::max(0.0, reflectedWatts) / forwardWatts);
    if (rho >= 1.0) {
        return 99.0;
    }
    return (1.0 + rho) / (1.0 - rho);
}

double PaGainCalibrationRun::tolerance(double targetWatts)
{
    return std::min(kToleranceWatts, kToleranceFraction * targetWatts);
}

bool PaGainCalibrationRun::isActive() const
{
    return m_state != State::Idle && m_state != State::Done;
}

Band PaGainCalibrationRun::currentBand() const
{
    if (m_index < 0 || m_index >= m_results.size()) {
        return Band::Band20m;
    }
    return m_results[m_index].band;
}

PaGainCalibrationRun::BandResult& PaGainCalibrationRun::current()
{
    return m_results[m_index];
}

void PaGainCalibrationRun::setState(State s)
{
    m_state = s;
    emit changed();
}

QString PaGainCalibrationRun::start(const QVector<Band>& bands)
{
    if (m_host == nullptr) {
        return QStringLiteral("No radio is connected.");
    }
    if (isActive()) {
        return QStringLiteral("PA gain calibration is already running.");
    }
    if (bands.isEmpty()) {
        return QStringLiteral("Tick at least one band to calibrate.");
    }
    for (Band b : bands) {
        if (bandFrequencyHz(b) <= 0.0) {
            return QStringLiteral("Only the 160 m to 6 m bands can be calibrated.");
        }
    }
    if (!m_host->radioLive()) {
        return QStringLiteral("Connect to the radio before calibrating PA gain.");
    }
    const QString refusal = m_host->prepare();
    if (!refusal.isEmpty()) {
        return refusal;
    }

    m_results.clear();
    for (Band b : bands) {
        BandResult r;
        r.band = b;
        r.gainBefore = m_host->baseGain(b);
        r.gainAfter = r.gainBefore;
        m_results.append(r);
    }
    ++m_generation;
    m_index = 0;
    m_startGainSet = false;
    m_bandWritten = false;
    m_headroom = false;
    m_anyWritten = false;
    m_keyed = false;
    m_corrections = 0;
    m_prevBaseWatts = 0.0;
    m_step = 0;
    m_commandedWatts = 0;
    m_liveForward = 0.0;
    m_liveSwr = 1.0;
    m_message.clear();
    setState(State::AwaitBase);
    return {};
}

void PaGainCalibrationRun::go()
{
    if (m_state == State::AwaitBase) {
        m_corrections = 0;
        m_prevBaseWatts = 0.0;
        m_headroom = false;
        if (!m_startGainSet) {
            m_host->setBaseGain(currentBand(), kStartBaseGainDb);
            m_host->saveCopy();
            m_startGainSet = true;
        }
        const int target = int(std::lround(m_host->maxPowerWatts(currentBand())));
        keyReading(Phase::Base, target);
    } else if (m_state == State::AwaitMatrix) {
        nextMatrixStep();
    }
}

void PaGainCalibrationRun::skip()
{
    if (m_state == State::AwaitBase) {
        undoStartGain();
        current().status = BandStatus::Skipped;
        advanceBand();
    } else if (m_state == State::AwaitMatrix) {
        bandDone(m_headroom ? BandStatus::HeadroomReached : BandStatus::BaseOnly);
    }
}

void PaGainCalibrationRun::stop()
{
    stopFor(QStringLiteral("Stopped by the operator."));
}

void PaGainCalibrationRun::stopFor(const QString& reason)
{
    switch (m_state) {
        case State::AwaitBase:
        case State::BaseKeying:
        case State::AwaitMatrix:
        case State::MatrixKeying:
            stopWith(reason);
            break;
        default:
            break;
    }
}

void PaGainCalibrationRun::answerKeep(bool keep)
{
    if (m_state != State::AskKeep) {
        return;
    }
    m_host->endCopy(keep ? PaGainCalibrationHost::CopyOutcome::Keep
                         : PaGainCalibrationHost::CopyOutcome::Revert);
    setState(State::Done);
    emit finished();
}

void PaGainCalibrationRun::keyReading(Phase phase, int watts)
{
    m_message.clear();
    if (!m_host->radioLive()) {
        stopWith(QStringLiteral("Stopped: radio disconnected."));
        return;
    }
    if (!m_host->copyIsActive()) {
        stopWith(QStringLiteral(
            "Stopped: the calibration profile is no longer the active PA profile."));
        return;
    }
    const Band band = currentBand();
    // Before every key-down: the operator or a remote window may have moved
    // the transmit slice since the last one.
    if (!m_host->selectBand(band)) {
        stopWith(QStringLiteral(
            "Stopped: the transmit slice could not be set to USB on the calibration frequency."));
        return;
    }
    m_phase = phase;
    m_commandedWatts = watts;
    m_host->setTunePower(band, watts);
    const QString refusal = m_host->keyTune();
    if (!refusal.isEmpty()) {
        m_message = refusal;
        setState(phase == Phase::Base ? State::AwaitBase : State::AwaitMatrix);
        return;
    }
    m_keyed = true;
    m_polls = 0;
    m_sawSample = false;
    m_sawPower = false;
    m_everPower = false;
    m_prevWatts = 0.0;
    m_liveForward = 0.0;
    m_liveSwr = 1.0;
    const quint64 generation = ++m_generation;
    setState(phase == Phase::Base ? State::BaseKeying : State::MatrixKeying);
    QTimer::singleShot(m_timings.pollMs, this, [this, generation]() { poll(generation); });
}

void PaGainCalibrationRun::poll(quint64 generation)
{
    if (generation != m_generation || !m_keyed) {
        return;
    }
    if (!m_host->radioLive()) {
        stopWith(QStringLiteral("Stopped: radio disconnected."));
        return;
    }
    ++m_polls;

    if (m_host->highSwr() || m_host->protectFactor() < 1.0) {
        stopWith(QStringLiteral("Stopped: SWR protection tripped."));
        return;
    }

    const quint64 sample = m_host->telemetrySample();
    if (!m_sawSample || sample != m_lastSample) {
        m_sawSample = true;
        m_lastSample = sample;
        const double fwd = m_host->forwardWatts();
        const double rev = m_host->reflectedWatts();
        m_liveForward = fwd;
        m_liveSwr = swrFrom(fwd, rev);

        const double maxPower = m_host->maxPowerWatts(currentBand());
        if (fwd > kOverPowerFactor * maxPower) {
            stopWith(QStringLiteral("Stopped: forward power %1 is above 1.1 x Max Power (%2).")
                         .arg(wattsText(fwd), wattsText(maxPower)));
            return;
        }
        if (fwd > kOpenAntennaFwdMin && (fwd - rev) < kOpenAntennaDeltaMax) {
            stopWith(QStringLiteral("Stopped: open antenna (forward %1, reflected %2).")
                         .arg(wattsText(fwd), wattsText(rev)));
            return;
        }
        const double limit = m_host->swrLimit();
        if (fwd > 0.0 && m_liveSwr > limit) {
            stopWith(QStringLiteral("Stopped: SWR %1 is above the SWR limit %2.")
                         .arg(QString::number(m_liveSwr, 'f', 2),
                              QString::number(limit, 'f', 2)));
            return;
        }

        if (fwd <= 0.0) {
            m_sawPower = false;
        } else {
            m_everPower = true;
            if (m_sawPower
                && std::abs(fwd - m_prevWatts) <= m_timings.agreement * std::max(fwd, m_prevWatts)) {
                accept(fwd);
                return;
            }
            m_sawPower = true;
            m_prevWatts = fwd;
        }
        emit changed();
    }

    const int maxPolls = std::max(1, m_timings.capMs / std::max(1, m_timings.pollMs));
    if (m_polls >= maxPolls) {
        stopWith(m_everPower ? QStringLiteral("Stopped: the reading did not settle.")
                             : QStringLiteral("Stopped: no forward power after keying."));
        return;
    }
    QTimer::singleShot(m_timings.pollMs, this, [this, generation]() { poll(generation); });
}

void PaGainCalibrationRun::endKeying()
{
    ++m_generation;
    if (m_keyed) {
        m_host->unkeyTune();
        m_keyed = false;
    }
}

void PaGainCalibrationRun::accept(double watts)
{
    endKeying();
    m_liveForward = watts;
    if (m_phase == Phase::Base) {
        afterBaseReading(watts);
    } else {
        afterMatrixReading(watts);
    }
}

void PaGainCalibrationRun::scheduleAfterPause(void (PaGainCalibrationRun::*next)())
{
    const quint64 generation = m_generation;
    QTimer::singleShot(m_timings.pauseMs, this, [this, generation, next]() {
        if (generation == m_generation && isActive()) {
            (this->*next)();
        }
    });
}

void PaGainCalibrationRun::resumeBase()
{
    keyReading(Phase::Base, m_commandedWatts);
}

void PaGainCalibrationRun::afterBaseReading(double watts)
{
    const Band band = currentBand();
    const double target = m_host->maxPowerWatts(band);
    BandResult& r = current();
    r.fullDriveWatts = watts;

    auto toMatrixPrompt = [this]() {
        current().gainAfter = m_host->baseGain(currentBand());
        m_step = 0;
        setState(State::AwaitMatrix);
    };

    if (std::abs(watts - target) <= tolerance(target)) {
        r.baseWithinTolerance = true;
        toMatrixPrompt();
        return;
    }

    // From Thetis console.cs:10334-10335 [v2.10.3.15]
    //   // convert to dBm
    //   float diff_dBm = (float)Math.Round((WattsTodBm(watts) - WattsTodBm((double)target)), 3);
    const double diffDbm =
        std::round((wattsToDbm(watts) - wattsToDbm(target)) * kDiffDbmScale) / kDiffDbmScale;
    const float g = m_host->baseGain(band);
    // A lower base gain is more drive: the drive coordinate is -gain.
    const double slope = correctionSlope(watts < target, m_prevBaseWatts,
                                         -double(m_prevBaseGain), watts, -double(g));
    m_prevBaseWatts = watts;
    m_prevBaseGain = g;
    const float newG = std::max(float(g + diffDbm / slope), kMinBaseGainDb);

    // Output below target with the drive already at full scale, or the gain
    // already at its floor: a lower gain cannot raise the output.
    if (watts < target
        && (m_host->driveAtFullScale(band, m_commandedWatts) || newG >= g)) {
        m_headroom = true;
        toMatrixPrompt();
        return;
    }
    if (m_corrections >= kMaxBaseCorrections) {
        toMatrixPrompt();
        return;
    }
    m_host->setBaseGain(band, newG);
    m_host->saveCopy();
    m_anyWritten = true;
    m_bandWritten = true;
    ++m_corrections;
    r.gainAfter = newG;
    emit changed();
    scheduleAfterPause(&PaGainCalibrationRun::resumeBase);
}

void PaGainCalibrationRun::afterMatrixReading(double watts)
{
    const Band band = currentBand();
    const double target = stepWatts(m_step);
    ++m_stepReadings;
    auto toNextStep = [this]() {
        ++m_step;
        emit changed();
        scheduleAfterPause(&PaGainCalibrationRun::nextMatrixStep);
    };
    if (std::abs(watts - target) <= tolerance(target)) {
        toNextStep();
        return;
    }

    // Effective gain is base gain minus the step's adjust, so a larger
    // adjust is more drive, and a reading above target needs a smaller one.
    const double adjust = m_host->adjust(band, m_step);
    const double diffDbm = wattsToDbm(watts) - wattsToDbm(target);
    const double slope = correctionSlope(watts < target, m_prevStepWatts, m_prevStepAdjust,
                                         watts, adjust);
    const double newAdjust = std::clamp(adjust - diffDbm / slope, kMinAdjustDb, kMaxAdjustDb);
    m_prevStepWatts = watts;
    m_prevStepAdjust = adjust;
    if (std::abs(newAdjust - adjust) < 0.001) {
        // At the end of the adjust range: another key-down cannot help.
        toNextStep();
        return;
    }
    m_host->setAdjust(band, m_step, float(newAdjust));
    m_host->saveCopy();
    m_anyWritten = true;
    // The last reading's correction is written but not keyed again.
    if (m_stepReadings >= kMaxStepReadings) {
        toNextStep();
        return;
    }
    emit changed();
    scheduleAfterPause(&PaGainCalibrationRun::keyStep);
}

void PaGainCalibrationRun::keyStep()
{
    keyReading(Phase::Matrix, stepWatts(m_step));
}

void PaGainCalibrationRun::nextMatrixStep()
{
    const double maxPower = m_host->maxPowerWatts(currentBand());
    while (m_step < kDriveSteps && stepWatts(m_step) > maxPower) {
        ++m_step;
    }
    if (m_step >= kDriveSteps) {
        bandDone(m_headroom ? BandStatus::HeadroomReached : BandStatus::Complete);
        return;
    }
    // The step's cell starts at 0, so its key-down runs on the base gain
    // alone. A cell left from an earlier table could drive the PA far above
    // the step: +11.5 dB at the 10 W step gives 141 W.
    const Band band = currentBand();
    if (m_host->adjust(band, m_step) != 0.0f) {
        m_host->setAdjust(band, m_step, 0.0f);
        m_host->saveCopy();
        m_anyWritten = true;
    }
    m_stepReadings = 0;
    m_prevStepWatts = 0.0;
    m_prevStepAdjust = 0.0;
    keyStep();
}

void PaGainCalibrationRun::bandDone(BandStatus status)
{
    current().status = status;
    current().gainAfter = m_host->baseGain(currentBand());
    advanceBand();
}

void PaGainCalibrationRun::advanceBand()
{
    ++m_index;
    m_startGainSet = false;
    m_bandWritten = false;
    m_headroom = false;
    m_corrections = 0;
    m_prevBaseWatts = 0.0;
    m_step = 0;
    if (m_index >= m_results.size()) {
        finishRun();
        return;
    }
    setState(State::AwaitBase);
}

void PaGainCalibrationRun::finishRun()
{
    ++m_generation;
    m_host->restoreRadioState();
    m_host->endCopy(m_anyWritten ? PaGainCalibrationHost::CopyOutcome::Keep
                                 : PaGainCalibrationHost::CopyOutcome::Delete);
    m_index = m_results.size() - 1;
    setState(State::Done);
    emit finished();
}

void PaGainCalibrationRun::undoStartGain()
{
    if (m_startGainSet && !m_bandWritten && m_index >= 0 && m_index < m_results.size()) {
        m_host->setBaseGain(currentBand(), current().gainBefore);
        m_host->saveCopy();
    }
    m_startGainSet = false;
}

void PaGainCalibrationRun::stopWith(const QString& reason)
{
    endKeying();
    undoStartGain();
    m_message = reason;
    if (m_index >= 0 && m_index < m_results.size()) {
        BandResult& r = current();
        r.status = BandStatus::Stopped;
        r.stopReason = reason;
        r.gainAfter = m_host->baseGain(r.band);
        for (int i = m_index + 1; i < m_results.size(); ++i) {
            m_results[i].status = BandStatus::NotReached;
        }
    }
    m_host->restoreRadioState();
    if (!m_anyWritten) {
        m_host->endCopy(PaGainCalibrationHost::CopyOutcome::Delete);
        setState(State::Done);
        emit finished();
        return;
    }
    setState(State::AskKeep);
}

} // namespace NereusSDR
