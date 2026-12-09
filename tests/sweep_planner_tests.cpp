#include "SpectrumStitcher.h"
#include "SweepPlanner.h"
#include "test_helpers.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string_view>
#include <vector>

namespace
{
constexpr double mhz = 1e6;
constexpr double sampleRate = 100 * mhz;
constexpr double bandwidth = 160 * mhz;
constexpr std::array ranges{SweepFrequencyRange{10 * mhz, 6000 * mhz}};

void Grid()
{
    const auto plan = SweepPlanner::Plan(SweepConfig{}, sampleRate, bandwidth, ranges);
    CHECK(plan.frequenciesHz.size() == 1001);
    CHECK(plan.frequenciesHz.front() == 950 * mhz);
    CHECK(plan.frequenciesHz.back() == 1050 * mhz);
    CHECK(plan.outputStepHz == 100e3);
    for (std::size_t i = 0; i < plan.frequenciesHz.size(); ++i)
        CHECK(plan.frequenciesHz[i] == 950 * mhz + i * 100e3);
    CHECK(!plan.rbwUndersampled);

    SweepConfig sparse;
    sparse.points = 101;
    CHECK(SweepPlanner::Plan(sparse, sampleRate, bandwidth, ranges).rbwUndersampled);
}

void CheckAllPoints(const SweepPlan& plan, double rate, double rfBandwidth)
{
    const double internalStep = (std::min)(plan.outputStepHz, plan.dcGuardHz / 8);
    const auto fftSize = static_cast<std::size_t>(std::ceil(rate / internalStep));
    const std::vector<float> syntheticPower(fftSize, 0.25f);
    SpectrumStitcher stitcher(plan);
    for (auto segment : plan.segments)
        stitcher.AddSegment(segment.centerHz, rate, rfBandwidth, syntheticPower);
    CHECK(stitcher.Points().size() == plan.frequenciesHz.size());
    for (std::size_t i = 0; i < stitcher.Points().size(); ++i)
    {
        const auto& point = stitcher.Points()[i];
        CHECK(point.frequencyHz == plan.frequenciesHz[i]);
        CHECK(point.valid);
        CHECK(std::abs(point.levelDbfs - 10 * std::log10(0.25)) < 1e-12);
    }
}

void Coverage()
{
    SweepConfig config;
    const auto plan = SweepPlanner::Plan(config, sampleRate, bandwidth, ranges);
    CHECK(plan.segments.size() == 2);
    CHECK(plan.usefulHalfBandwidthHz == 40 * mhz);
    CHECK(plan.segments.front().centerHz == 985 * mhz);
    CHECK(plan.segments.back().centerHz == 1015 * mhz);
    for (auto segment : plan.segments) CHECK(segment.captureSeconds == 0.05);
    CheckAllPoints(plan, sampleRate, bandwidth);

    // Stay inside the actual tuning limits, including on a discrete tune grid.
    constexpr std::array stepped{SweepFrequencyRange{950 * mhz, 1050 * mhz, 10 * mhz}};
    const auto steppedPlan = SweepPlanner::Plan(config, sampleRate, 70 * mhz, stepped);
    CHECK(steppedPlan.usefulHalfBandwidthHz == 28 * mhz);
    CHECK(steppedPlan.segments.size() > 2);
    double total = 0;
    for (auto segment : steppedPlan.segments)
    {
        CHECK(segment.centerHz >= 950 * mhz && segment.centerHz <= 1050 * mhz);
        CHECK(std::fmod(segment.centerHz - 950 * mhz, 10 * mhz) == 0);
        total += segment.captureSeconds;
    }
    CHECK(std::abs(total - config.captureSeconds) < 1e-12);
    CheckAllPoints(steppedPlan, sampleRate, 70 * mhz);

    // A single, offset capture covers a narrow grid clear of DC.
    config.spanHz = 10 * mhz;
    const auto single = SweepPlanner::Plan(config, sampleRate, bandwidth, ranges);
    CHECK(single.segments.size() == 1);
    CHECK(single.segments.front().captureSeconds == config.captureSeconds);
    CheckAllPoints(single, sampleRate, bandwidth);

    // With only two points a single tune can also put DC between them.
    config.points = 2;
    constexpr std::array tight{SweepFrequencyRange{995 * mhz, 1005 * mhz}};
    const auto coarse = SweepPlanner::Plan(config, sampleRate, bandwidth, tight);
    CHECK(coarse.segments.size() == 1);
    CheckAllPoints(coarse, sampleRate, bandwidth);

    config.points = 1001;
    constexpr std::array gapped{SweepFrequencyRange{995 * mhz, 999 * mhz},
                               SweepFrequencyRange{1001 * mhz, 1005 * mhz}};
    bool rejected = false;
    try
    {
        SweepPlanner::Plan(config, sampleRate, bandwidth, gapped);
    }
    catch (const std::invalid_argument&)
    {
        rejected = true;
    }
    CHECK(rejected);
}

void Stitching()
{
    const auto plan = SweepPlanner::Plan(SweepConfig{}, sampleRate, bandwidth, ranges);
    SpectrumStitcher stitched(plan);
    const std::vector<float> first(1000, 0.25f);
    const std::vector<float> second(1000, 0.5f);
    stitched.AddSegment(985 * mhz, sampleRate, bandwidth, first);
    CHECK(!stitched.Points()[350].valid); // DC of first segment
    CHECK(std::isnan(stitched.Points()[350].levelDbfs));
    CHECK(!stitched.Points().back().valid);
    stitched.AddSegment(1015 * mhz, sampleRate, bandwidth, second);

    for (const auto& point : stitched.Points()) CHECK(point.valid);
    CHECK(std::abs(stitched.Points()[350].levelDbfs - 10 * std::log10(0.5)) < 1e-12);
    CHECK(std::abs(stitched.Points()[700].levelDbfs - 10 * std::log10(0.25)) < 1e-12);
    // Both contributors have identical quality at 1000 MHz, so the first wins.
    CHECK(std::abs(stitched.Points()[500].levelDbfs - 10 * std::log10(0.25)) < 1e-12);
    CHECK(stitched.Points().back().frequencyHz == 1050 * mhz);
    CHECK(std::abs(stitched.Points().back().levelDbfs - 10 * std::log10(0.5)) < 1e-12);

    SweepPlan shiftedPlan;
    shiftedPlan.frequenciesHz = {990 * mhz, 1010 * mhz, 1025 * mhz, 1030 * mhz};
    shiftedPlan.dcGuardHz = 2 * mhz;
    SpectrumStitcher shifted(shiftedPlan);
    std::vector<float> bins(1000, 0.25f);
    // Actual sample rate gives 80 kHz bins. Actual center is 20 kHz above nominal.
    // 990 MHz is at signed bin -125.25, and 1010 MHz at bin 124.75.
    bins[874] = 0.25f;
    bins[875] = 0.01f;
    bins[124] = 0.04f;
    bins[125] = 0.16f;
    bins[312] = std::numeric_limits<float>::quiet_NaN();
    shifted.AddSegment(1000 * mhz + 20e3, 80 * mhz, 70 * mhz, bins);
    CHECK(shifted.Points()[0].valid && shifted.Points()[1].valid);
    CHECK(std::abs(shifted.Points()[0].levelDbfs - 10 * std::log10(0.07)) < 1e-6);
    CHECK(std::abs(shifted.Points()[1].levelDbfs - 10 * std::log10(0.13)) < 1e-6);
    CHECK(!shifted.Points()[2].valid); // Nonfinite detector data
    CHECK(std::isnan(shifted.Points()[2].levelDbfs));
    CHECK(!shifted.Points()[3].valid); // Outside actual RF-trimmed bandwidth

    SpectrumStitcher loGuard(shiftedPlan);
    loGuard.AddSegment(1000 * mhz + 20e3, 80 * mhz, bandwidth, bins, 1010 * mhz);
    CHECK(loGuard.Points()[0].valid);
    CHECK(!loGuard.Points()[1].valid); // Actual LO is offset from effective IQ center
    CHECK(std::isnan(loGuard.Points()[1].levelDbfs));

    SweepPlan rfPlan;
    rfPlan.frequenciesHz = {975 * mhz, 1030 * mhz};
    rfPlan.dcGuardHz = 2 * mhz;
    SpectrumStitcher rfPassband(rfPlan);
    rfPassband.AddSegment(1000 * mhz, sampleRate, 70 * mhz, first, 1010 * mhz);
    CHECK(!rfPassband.Points()[0].valid); // Inside IQ band, outside analog passband about the LO
    CHECK(rfPassband.Points()[1].valid);

    SweepPlan tonePlan;
    tonePlan.frequenciesHz = {1010.125 * mhz};
    tonePlan.dcGuardHz = 2 * mhz;
    SpectrumStitcher offBin(tonePlan);
    constexpr double carrierOffset = 10.125 * mhz;
    constexpr double rbw = mhz;
    constexpr double tonePower = 0.25;
    std::vector<float> gaussianPower(400);
    for (std::size_t k = 0; k < gaussianPower.size(); ++k)
    {
        const auto signedBin = k < 200 ? static_cast<int>(k) : static_cast<int>(k) - 400;
        const double delta = (signedBin * sampleRate / 400 - carrierOffset) / rbw;
        gaussianPower[k] = static_cast<float>(tonePower * std::exp(-4 * std::log(2.0) * delta * delta));
    }
    offBin.AddSegment(1000 * mhz, sampleRate, bandwidth, gaussianPower);
    CHECK(offBin.Points()[0].valid);
    CHECK(std::abs(offBin.Points()[0].levelDbfs - 10 * std::log10(tonePower)) < 0.25);
}
}

int main(int argc, char* argv[])
{
    try
    {
        const std::string_view test = argc > 1 ? argv[1] : "";
        if (test.empty() || test == "grid") Grid();
        if (test.empty() || test == "coverage") Coverage();
        if (test.empty() || test == "stitching") Stitching();
        if (!test.empty() && test != "grid" && test != "coverage" && test != "stitching")
            throw std::invalid_argument("Unknown sweep planner test");
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
