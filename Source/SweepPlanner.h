#pragma once

#include "SweepConfig.h"

#include <span>
#include <vector>

struct SweepFrequencyRange
{
    double minHz;
    double maxHz;
    double stepHz = 0;
};

struct SweepSegment
{
    double centerHz;
    double captureSeconds;
};

struct SweepPlan
{
    std::vector<double> frequenciesHz;
    std::vector<SweepSegment> segments;
    double outputStepHz = 0;
    double usefulHalfBandwidthHz = 0;
    double dcGuardHz = 0;
    bool rbwUndersampled = false;
};

class SweepPlanner
{
public:
    static constexpr std::size_t maxSegments = 1024;

    static SweepPlan Plan(const SweepConfig& config, double sampleRateHz, double rfBandwidthHz,
                          std::span<const SweepFrequencyRange> frequencyRanges);

    static double UsefulHalfBandwidthHz(double sampleRateHz, double rfBandwidthHz);
};
