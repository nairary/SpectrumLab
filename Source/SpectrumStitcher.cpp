#include "SpectrumStitcher.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>

SpectrumStitcher::SpectrumStitcher(const SweepPlan& plan)
    : dcGuardHz_(plan.dcGuardHz), quality_(plan.frequenciesHz.size(), -1)
{
    points_.reserve(plan.frequenciesHz.size());
    for (double frequency : plan.frequenciesHz) points_.push_back({frequency});
}

void SpectrumStitcher::AddSegment(double actualCenterHz, double actualRateHz, double actualBandwidthHz,
                                  std::span<const float> power, double actualLoHz)
{
    if (!std::isfinite(actualCenterHz) || power.size() < 2)
        throw std::invalid_argument("Invalid sweep FFT segment");
    const double half = SweepPlanner::UsefulHalfBandwidthHz(actualRateHz, actualBandwidthHz);
    const double loOffset = actualLoHz - actualCenterHz;
    const double rfCenter = std::isfinite(loOffset) ? loOffset : 0;
    // IQ bandwidth is relative to the effective center. The analog passband
    // follows the RF oscillator, which may be offset by digital tuning.
    const double lowerEdge = (std::max)(-0.4 * actualRateHz, rfCenter - 0.4 * actualBandwidthHz);
    const double upperEdge = (std::min)(0.4 * actualRateHz, rfCenter + 0.4 * actualBandwidthHz);
    if (lowerEdge >= upperEdge) return;
    const auto fftSize = static_cast<std::ptrdiff_t>(power.size());
    const double binWidth = actualRateHz / static_cast<double>(fftSize);
    const auto binPower = [&](std::ptrdiff_t bin) {
        return static_cast<double>(power[static_cast<std::size_t>(bin < 0 ? fftSize + bin : bin)]);
    };
    const auto margin = [&](double offset) {
        double result = (std::min)({offset - lowerEdge, upperEdge - offset, std::abs(offset) - dcGuardHz_});
        if (std::isfinite(loOffset)) result = (std::min)(result, std::abs(offset - loOffset) - dcGuardHz_);
        return result;
    };

    auto point = std::lower_bound(points_.begin(), points_.end(), actualCenterHz + lowerEdge,
                                 [](const SweepPoint& value, double frequency) {
                                     return value.frequencyHz < frequency;
                                 });
    for (; point != points_.end() && point->frequencyHz <= actualCenterHz + upperEdge; ++point)
    {
        const double offset = point->frequencyHz - actualCenterHz;
        const double targetMargin = margin(offset);
        if (targetMargin < 0) continue;

        double gridPosition = offset / binWidth;
        const double nearest = std::round(gridPosition);
        const double roundoff = 8 * std::numeric_limits<double>::epsilon() *
                                (std::max)(std::abs(point->frequencyHz), std::abs(actualCenterHz));
        if (std::abs(offset - nearest * binWidth) <= roundoff) gridPosition = nearest;
        const auto low = static_cast<std::ptrdiff_t>(std::floor(gridPosition));
        const auto high = static_cast<std::ptrdiff_t>(std::ceil(gridPosition));
        if (low < -fftSize / 2 || high > (fftSize - 1) / 2) continue;
        const double lowOffset = low * binWidth;
        const double highOffset = high * binWidth;
        if ((lowOffset < 0 && highOffset > 0) ||
            (lowOffset < loOffset && highOffset > loOffset))
            continue;

        // Prefer the segment farthest from its closest excluded region. Reject
        // interpolation across a guard or through a nonfinite detector value.
        const double quality = (std::min)({targetMargin, margin(lowOffset), margin(highOffset)}) / half;
        const auto index = static_cast<std::size_t>(point - points_.begin());
        if (quality < 0 || quality <= quality_[index]) continue;
        const double left = binPower(low);
        const double right = binPower(high);
        if (!std::isfinite(left) || left < 0 || !std::isfinite(right) || right < 0) continue;

        const double interpolated = std::lerp(left, right, gridPosition - low);
        point->levelDbfs = 10 * std::log10((std::max)(interpolated, 1e-30));
        point->valid = true;
        quality_[index] = quality;
    }
}
