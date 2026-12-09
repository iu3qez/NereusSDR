// =================================================================
// src/core/PaGainCalibrationRun.h  (NereusSDR)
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

#pragma once

#include <QObject>
#include <QString>
#include <QVector>

#include "core/NereusCoreExport.h"
#include "core/PaProfile.h"
#include "models/Band.h"

namespace NereusSDR {

// The radio a PA gain calibration runs on. The Core's service implements it
// on RadioModel; tests implement it with a fake PA. Every method is called
// on the main thread.
class PaGainCalibrationHost {
public:
    virtual ~PaGainCalibrationHost() = default;

    virtual bool radioLive() const = 0;

    // Saves the radio state, creates the profile copy and makes it active,
    // and sets the drive source, XIT and PureSignal for the run. Returns an
    // empty string when ready, or the reason it is not.
    virtual QString prepare() = 0;
    // Puts back what prepare() and the band moves changed, except the
    // active profile.
    virtual void restoreRadioState() = 0;
    // How the profile copy ends.
    enum class CopyOutcome { Keep, Revert, Delete };
    virtual void endCopy(CopyOutcome outcome) = 0;

    // Moves the TX slice to `band`'s calibration frequency in USB while
    // unkeyed. False when the slice is not there afterwards (gone, locked,
    // or no longer the transmit slice).
    virtual bool selectBand(Band band) = 0;
    // Sets the band's tune power to `watts`, raising its limit if needed.
    virtual void setTunePower(Band band, int watts) = 0;
    // Keys TUNE. Returns an empty string when keyed, or the refusal reason.
    virtual QString keyTune() = 0;
    virtual void unkeyTune() = 0;

    // Meter: forward and reflected watts of the latest PA telemetry, and a
    // counter that changes on every telemetry update.
    virtual double forwardWatts() const = 0;
    virtual double reflectedWatts() const = 0;
    virtual quint64 telemetrySample() const = 0;
    // SWR protection state and the configured SWR limit.
    virtual double protectFactor() const = 0;
    virtual bool highSwr() const = 0;
    virtual double swrLimit() const = 0;

    // The profile copy.
    virtual bool copyIsActive() const = 0;
    virtual float baseGain(Band band) const = 0;
    virtual void setBaseGain(Band band, float gainDb) = 0;
    virtual float adjust(Band band, int step) const = 0;
    virtual void setAdjust(Band band, int step, float gainDb) = 0;
    virtual void saveCopy() = 0;
    virtual double maxPowerWatts(Band band) const = 0;
    // True when the drive for `watts` on `band` is already at full scale,
    // so a lower gain cannot raise the output.
    virtual bool driveAtFullScale(Band band, int watts) const = 0;
};

// Calibrates PA gain band by band: base gain at the band's Max Power,
// corrected until within tolerance, then each drive step, corrected and
// keyed again until within tolerance (kMaxStepReadings). Every reading is
// one TUNE key-down. The operator answers Go, Skip or Stop at
// each prompt.
class NEREUS_CORE_EXPORT PaGainCalibrationRun : public QObject {
    Q_OBJECT
public:
    enum class State {
        Idle,          // never started
        AwaitBase,     // waiting for Go at a band's base-gain prompt
        BaseKeying,    // base-gain readings in progress
        AwaitMatrix,   // waiting for Go at a band's drive-step prompt
        MatrixKeying,  // drive-step readings in progress
        AskKeep,       // stopped; waiting for the keep-or-revert answer
        Done,          // finished; results are final
    };

    enum class BandStatus {
        Pending,
        Complete,
        BaseOnly,         // base gain done, drive steps skipped
        HeadroomReached,  // full drive could not reach Max Power
        Skipped,
        Stopped,
        NotReached,
    };

    struct BandResult {
        Band band = Band::Band20m;
        BandStatus status = BandStatus::Pending;
        float gainBefore = 0.0f;
        float gainAfter = 0.0f;
        double fullDriveWatts = 0.0;  // 0 when not measured
        bool baseWithinTolerance = false;
        QString stopReason;
    };

    struct Timings {
        int pollMs = 100;      // meter poll while keyed
        int capMs = 1500;      // longest key-down for one reading
        int pauseMs = 1500;    // unkeyed pause between readings
        double agreement = 0.02;  // two distinct samples within 2 %
    };

    // At most this many base-gain corrections per band. The first upward
    // step is damped (kFirstUpSlope in the .cpp), so a band can take one
    // more than an undamped step would. Thetis has no limit (it stops only
    // after 6 tries at the gain floor, console.cs:10341 [v2.10.3.15]).
    static constexpr int kMaxBaseCorrections = 6;
    // Drive-step watts, one per adjust cell.
    static constexpr int kDriveSteps = PaProfile::kDriveSteps;
    // At most this many readings per drive step: the step is keyed again
    // after each correction until it is within tolerance.
    static constexpr int kMaxStepReadings = 3;

    explicit PaGainCalibrationRun(PaGainCalibrationHost* host, QObject* parent = nullptr);
    ~PaGainCalibrationRun() override;

    void setTimings(const Timings& timings) { m_timings = timings; }

    // Starts a run over `bands` (in order). Keys nothing: the run waits at
    // the first band's base-gain prompt. Returns an empty string when it
    // started, or the reason it did not.
    QString start(const QVector<Band>& bands);
    // Answers to the prompts. Each does nothing in a state it does not fit.
    void go();
    void skip();
    void stop();
    // Stops as stop() does, with `reason` as the stop reason.
    void stopFor(const QString& reason);
    void answerKeep(bool keep);

    State state() const { return m_state; }
    bool isActive() const;
    Band currentBand() const;
    int commandedWatts() const { return m_commandedWatts; }
    double liveForwardWatts() const { return m_liveForward; }
    double liveSwr() const { return m_liveSwr; }
    int correctionCount() const { return m_corrections; }
    int driveStep() const { return m_step; }
    // The latest refusal or stop reason, empty when none.
    QString message() const { return m_message; }
    const QVector<BandResult>& results() const { return m_results; }

    // Thetis's calibration frequency for `band`, in Hz; 0 for a band it
    // does not calibrate.
    static double bandFrequencyHz(Band band);
    static double wattsToDbm(double watts);
    static double swrFrom(double forwardWatts, double reflectedWatts);
    static double tolerance(double targetWatts);

signals:
    // Any change of state, prompt, live reading or result.
    void changed();
    void finished();

private:
    enum class Phase { Base, Matrix };

    void keyReading(Phase phase, int watts);
    void poll(quint64 generation);
    void accept(double watts);
    void afterBaseReading(double watts);
    void afterMatrixReading(double watts);
    void nextMatrixStep();
    void keyStep();  // keys the current drive step again
    void bandDone(BandStatus status);
    void advanceBand();
    void stopWith(const QString& reason);
    // A band left before its first correction gets its source base gain
    // back (R21: bands not reached keep the source values).
    void undoStartGain();
    void finishRun();
    void endKeying();
    void scheduleAfterPause(void (PaGainCalibrationRun::*next)());
    void resumeBase();
    void setState(State s);
    BandResult& current();

    PaGainCalibrationHost* m_host = nullptr;
    Timings m_timings;
    State m_state = State::Idle;
    quint64 m_generation = 0;

    QVector<BandResult> m_results;
    int m_index = -1;
    bool m_startGainSet = false;  // the band's base gain is at the 49.0 dB start
    bool m_bandWritten = false;   // a correction was written for this band
    bool m_headroom = false;
    bool m_anyWritten = false;

    Phase m_phase = Phase::Base;
    bool m_keyed = false;
    int m_commandedWatts = 0;
    int m_corrections = 0;
    // The band's previous base reading and the gain it was taken at, for
    // the measured slope; 0 W when there is none yet.
    double m_prevBaseWatts = 0.0;
    float m_prevBaseGain = 0.0f;
    int m_step = 0;
    // Readings of the current drive step, and the previous one with the
    // adjust it was taken at, for the measured slope (0 W: none yet).
    int m_stepReadings = 0;
    double m_prevStepWatts = 0.0;
    double m_prevStepAdjust = 0.0;
    int m_polls = 0;
    bool m_sawSample = false;
    quint64 m_lastSample = 0;
    bool m_sawPower = false;
    bool m_everPower = false;
    double m_prevWatts = 0.0;
    double m_liveForward = 0.0;
    double m_liveSwr = 1.0;
    QString m_message;
};

} // namespace NereusSDR
