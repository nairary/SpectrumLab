#pragma once

#include "SweepPlanner.h"

#include <limits>

struct SweepPoint
{
    double frequencyHz;
    double levelDbfs = std::numeric_limits<double>::quiet_NaN();
    bool valid = false;
};

class SpectrumStitcher
{
public:
    explicit SpectrumStitcher(const SweepPlan& plan);

    // FFTW native order, DC at index zero. Detector values are linear powers.
    void AddSegment(double actualCenterHz, double actualRateHz, double actualBandwidthHz,
                    std::span<const float> power,
                    double actualLoHz = std::numeric_limits<double>::quiet_NaN());

    const std::vector<SweepPoint>& Points() const { return points_; }

private:
    double dcGuardHz_;
    std::vector<SweepPoint> points_;
    std::vector<double> quality_;
};
