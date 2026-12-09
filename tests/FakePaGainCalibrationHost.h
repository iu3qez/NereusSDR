// no-port-check: test-only. Thetis file names appear only in source-cite
// comments. No Thetis logic is ported here; this file is NereusSDR-original.
//
// =================================================================
// A fake PA for PaGainCalibrationRun. Output power follows the dB law of
// the real drive path: out = commanded W x 10^((trueGain - effectiveGain)
// / 10), where effectiveGain is the copy's base gain minus the drive step's
// adjust. Output is capped at a per-band ceiling to model drive headroom.
// Each meter read is a new telemetry sample unless frozen. Nothing here
// touches a radio.
// =================================================================

#pragma once

#include <QString>
#include <QStringList>

#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <map>
#include <optional>

#include "core/PaGainCalibrationRun.h"

namespace NereusSDR::PaGainCalTest {

class FakePaHost : public PaGainCalibrationHost {
public:
    FakePaHost()
    {
        for (int b = 0; b <= int(Band::Band6m); ++b) {
            gain[b] = 49.0f;
            trueGain[b] = 49.0;
            maxPower[b] = (b == int(Band::Band6m)) ? 75.0 : 100.0;
            ceiling[b] = 1000.0;
            adjustCells[b].fill(0.0f);
            stepError[b].fill(0.0);
            slope[b] = 1.0;
        }
    }

    // Radio.
    bool live = true;
    QString prepareRefusal;
    QString keyRefusal;
    bool keyed = false;
    bool selectOk = true;  // selectBand() can move the slice
    Band selected = Band::GEN;
    int tuneWatts = 0;
    int keyCount = 0;
    bool restored = false;
    int restoreCount = 0;
    std::optional<CopyOutcome> outcome;
    bool active = true;
    QStringList calls;

    // Meter and protection.
    double reflectedRatio = 0.0;  // reflected / forward
    double protect = 1.0;
    bool highSwrFlag = false;
    int tripBand = -1;     // highSwr() goes true while keyed on this band
    int tripAtWatts = -1;  // ... at this tune power
    double limit = 3.0;
    bool frozenSample = false;
    std::deque<double> script;  // forward readings, one per sample, if set
    mutable quint64 sample = 0;
    mutable double lastForward = 0.0;

    // PA model, per band index.
    std::array<float, 11> gain{};
    std::array<double, 11> trueGain{};
    std::array<double, 11> maxPower{};
    std::array<double, 11> ceiling{};
    std::array<std::array<float, 9>, 11> adjustCells{};
    std::array<std::array<double, 9>, 11> stepError{};  // dB, true gain offset per step
    // dB of output per dB of drive (1.0 is a linear PA).
    std::array<double, 11> slope{};
    mutable double maxForward = 0.0;  // highest forward reading taken
    int saves = 0;

    static int idx(Band b) { return int(b); }

    double effectiveGain(Band b, int watts) const
    {
        const int i = idx(b);
        if (watts % 10 == 0 && watts >= 10 && watts <= 90) {
            return gain[i] - adjustCells[i][watts / 10 - 1];
        }
        return gain[i];
    }
    double trueGainAt(Band b, int watts) const
    {
        const int i = idx(b);
        if (watts % 10 == 0 && watts >= 10 && watts <= 90) {
            return trueGain[i] + stepError[i][watts / 10 - 1];
        }
        return trueGain[i];
    }
    double uncapped(Band b, int watts) const
    {
        return watts
            * std::pow(10.0, slope[idx(b)] * (trueGainAt(b, watts) - effectiveGain(b, watts)) / 10.0);
    }
    double output() const
    {
        if (!keyed) {
            return 0.0;
        }
        return std::min(uncapped(selected, tuneWatts), ceiling[idx(selected)]);
    }

    // PaGainCalibrationHost.
    bool radioLive() const override { return live; }
    QString prepare() override
    {
        calls << QStringLiteral("prepare");
        return prepareRefusal;
    }
    void restoreRadioState() override
    {
        calls << QStringLiteral("restore");
        restored = true;
        ++restoreCount;
    }
    void endCopy(CopyOutcome o) override
    {
        calls << QStringLiteral("endCopy");
        outcome = o;
    }
    bool selectBand(Band b) override
    {
        calls << QStringLiteral("select %1").arg(int(b));
        selected = b;
        return selectOk;
    }
    void setTunePower(Band b, int watts) override
    {
        calls << QStringLiteral("tune %1 %2").arg(int(b)).arg(watts);
        tuneWatts = watts;
    }
    QString keyTune() override
    {
        calls << QStringLiteral("key");
        if (!keyRefusal.isEmpty()) {
            return keyRefusal;
        }
        keyed = true;
        ++keyCount;
        return {};
    }
    void unkeyTune() override
    {
        calls << QStringLiteral("unkey");
        keyed = false;
    }
    quint64 telemetrySample() const override
    {
        if (!frozenSample) {
            ++sample;
            if (!script.empty() && keyed) {
                auto* self = const_cast<FakePaHost*>(this);
                lastForward = self->script.front();
                self->script.pop_front();
            } else {
                lastForward = output();
            }
            maxForward = std::max(maxForward, lastForward);
        }
        return sample;
    }
    double forwardWatts() const override { return keyed ? lastForward : 0.0; }
    double reflectedWatts() const override { return forwardWatts() * reflectedRatio; }
    double protectFactor() const override { return protect; }
    bool highSwr() const override
    {
        return highSwrFlag
            || (keyed && idx(selected) == tripBand && tuneWatts == tripAtWatts);
    }
    double swrLimit() const override { return limit; }
    bool copyIsActive() const override { return active; }
    float baseGain(Band b) const override { return gain[idx(b)]; }
    void setBaseGain(Band b, float g) override { gain[idx(b)] = g; }
    float adjust(Band b, int step) const override { return adjustCells[idx(b)][step]; }
    void setAdjust(Band b, int step, float v) override { adjustCells[idx(b)][step] = v; }
    void saveCopy() override { ++saves; }
    double maxPowerWatts(Band b) const override { return maxPower[idx(b)]; }
    bool driveAtFullScale(Band b, int watts) const override
    {
        return uncapped(b, watts) >= ceiling[idx(b)];
    }
};

} // namespace NereusSDR::PaGainCalTest
