#include "SweepPlanner.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <optional>
#include <set>
#include <stdexcept>

namespace
{
struct UsefulBand
{
    double inner;
    double outer;
};

bool PositiveFinite(double value)
{
    return std::isfinite(value) && value > 0;
}

bool Contains(const SweepFrequencyRange& range, double frequency)
{
    return frequency >= range.minHz && frequency <= range.maxHz;
}

// Find a permitted tune center closest to the preferred frequency inside an interval.
std::optional<double> NearestCenter(const SweepFrequencyRange& range, double low,
                                    double high, double preferred)
{
    low = (std::max)(low, range.minHz);
    high = (std::min)(high, range.maxHz);
    if (low > high) return std::nullopt;
    preferred = std::clamp(preferred, low, high);
    if (range.stepHz == 0) return preferred;

    const long double base = range.minHz;
    const long double step = range.stepHz;
    const auto first = std::ceil((low - base) / step);
    const auto last = std::floor((high - base) / step);
    if (first > last) return std::nullopt;
    const auto nearest = std::round((preferred - base) / step);
    return static_cast<double>(base + std::clamp(nearest, first, last) * step);
}

std::optional<double> SingleCenter(const std::vector<double>& grid, UsefulBand band,
                                   std::span<const SweepFrequencyRange> ranges)
{
    // One capture must cover both endpoints and keep every point outside its DC guard.
    const double low = grid.back() - band.outer;
    const double high = grid.front() + band.outer;
    if (low > high) return std::nullopt;

    for (const auto& range : ranges)
    {
        double cursor = (std::max)(low, range.minHz);
        const double end = (std::min)(high, range.maxHz);
        auto point = std::lower_bound(grid.begin(), grid.end(), cursor - band.inner);
        while (cursor <= end && point != grid.end() && *point - band.inner <= end)
        {
            const double beforeGuard = *point - band.inner;
            if (const auto center = NearestCenter(range, cursor, beforeGuard,
                                                  std::midpoint(cursor, beforeGuard)))
                return center;
            cursor = (std::max)(cursor, *point + band.inner);
            ++point;
        }
        if (const auto center = NearestCenter(range, cursor, end, std::midpoint(cursor, end)))
            return center;
    }
    return std::nullopt;
}

void MarkCovered(const std::vector<double>& grid, std::set<std::size_t>& uncovered,
                 double center, UsefulBand band)
{
    const auto mark = [&](double low, double high) {
        const auto first = std::lower_bound(grid.begin(), grid.end(), low) - grid.begin();
        const auto last = std::upper_bound(grid.begin(), grid.end(), high) - grid.begin();
        uncovered.erase(uncovered.lower_bound(static_cast<std::size_t>(first)),
                        uncovered.lower_bound(static_cast<std::size_t>(last)));
    };
    mark(center - band.outer, center - band.inner);
    mark(center + band.inner, center + band.outer);
}

std::set<std::size_t> AllIndices(std::size_t count)
{
    std::set<std::size_t> result;
    for (std::size_t i = 0; i < count; ++i) result.insert(result.end(), i);
    return result;
}

std::vector<double> OverlappingCenters(const std::vector<double>& grid, UsefulBand band,
                                       double halfBandwidth, std::span<const SweepFrequencyRange> ranges)
{
    // A neighbor needs to span the full DC gap. Leave space between the neighboring
    // guards and the outer edges instead of stepping by the nominal band width.
    const double maxStep = band.outer - band.inner;
    const double minStep = 2 * band.inner;
    if (maxStep < minStep) return {};
    const double step = std::clamp(0.75 * halfBandwidth, minStep, maxStep);
    const double width = grid.back() - grid.front();
    const double count = (std::max)(2.0, std::ceil((width - 2 * band.outer) / step) + 1);
    if (count > SweepPlanner::maxSegments) return {};

    const double middle = std::midpoint(grid.front(), grid.back());
    const double start = middle - (count - 1) * step / 2;
    std::vector<double> centers;
    centers.reserve(static_cast<std::size_t>(count));
    for (std::size_t i = 0; i < static_cast<std::size_t>(count); ++i)
    {
        const double preferred = start + i * step;
        std::optional<double> nearest;
        for (const auto& range : ranges)
        {
            const auto candidate = NearestCenter(range, preferred - step / 2,
                                                 preferred + step / 2, preferred);
            if (candidate && (!nearest || std::abs(*candidate - preferred) <
                                         std::abs(*nearest - preferred)))
                nearest = candidate;
        }
        if (!nearest) return {};
        if (centers.empty() || *nearest != centers.back()) centers.push_back(*nearest);
    }

    auto uncovered = AllIndices(grid.size());
    for (double center : centers) MarkCovered(grid, uncovered, center, band);
    return uncovered.empty() ? centers : std::vector<double>{};
}

std::vector<double> GridCenters(const std::vector<double>& grid, UsefulBand band,
                                std::span<const SweepFrequencyRange> ranges)
{
    auto uncovered = AllIndices(grid.size());
    std::vector<double> centers;
    while (!uncovered.empty())
    {
        if (centers.size() == SweepPlanner::maxSegments)
            throw std::invalid_argument("Sweep needs more than 1024 frequency segments");

        // Extend coverage as far to the right as possible from the first missing
        // point. A center on either side can be necessary at a tuning limit.
        const auto first = *uncovered.begin();
        const double frequency = grid[first];
        std::optional<double> best;
        double furthest = -std::numeric_limits<double>::infinity();
        for (const auto& range : ranges)
        {
            const auto consider = [&](double low, double high, double upperOffset) {
                const auto center = NearestCenter(range, low, high, high);
                if (center && *center + upperOffset > furthest)
                {
                    best = center;
                    furthest = *center + upperOffset;
                }
            };
            consider(frequency + band.inner, frequency + band.outer, -band.inner);
            consider(frequency - band.outer, frequency - band.inner, band.outer);
        }

        if (!best) throw std::invalid_argument("A sweep point cannot be covered outside the receiver's edge and DC guards");
        centers.push_back(*best);
        MarkCovered(grid, uncovered, *best, band);
        // The coverage test and tune interval use opposite arithmetic directions.
        // The selected center already covers this point within floating-point precision.
        uncovered.erase(first);
    }
    std::sort(centers.begin(), centers.end());
    return centers;
}
}

double SweepPlanner::UsefulHalfBandwidthHz(double sampleRateHz, double rfBandwidthHz)
{
    if (!PositiveFinite(sampleRateHz) || !PositiveFinite(rfBandwidthHz))
        throw std::invalid_argument("Sweep requires a positive sample rate and RF bandwidth");
    return 0.4 * (std::min)(sampleRateHz, rfBandwidthHz);
}

SweepPlan SweepPlanner::Plan(const SweepConfig& config, double sampleRateHz, double rfBandwidthHz,
                             std::span<const SweepFrequencyRange> frequencyRanges)
{
    if (!std::isfinite(config.centerHz) || !PositiveFinite(config.spanHz) ||
        !PositiveFinite(config.rbwHz) || !PositiveFinite(config.captureSeconds) ||
        config.points < SweepConfig::minPoints || config.points > SweepConfig::maxPoints)
        throw std::invalid_argument("Invalid sweep frequency grid, RBW, points or useful capture time");

    if (frequencyRanges.empty() ||
        std::any_of(frequencyRanges.begin(), frequencyRanges.end(), [](const auto& range) {
            return !std::isfinite(range.minHz) || !std::isfinite(range.maxHz) ||
                   !std::isfinite(range.stepHz) || range.maxHz < range.minHz || range.stepHz < 0;
        }))
        throw std::invalid_argument("Invalid receiver tuning ranges");

    const double first = config.centerHz - config.spanHz / 2;
    const double last = config.centerHz + config.spanHz / 2;
    if (!std::isfinite(first) || !std::isfinite(last) || first >= last)
        throw std::invalid_argument("Sweep frequency endpoints are invalid");

    SweepPlan plan;
    plan.outputStepHz = config.spanHz / (config.points - 1);
    plan.rbwUndersampled = plan.outputStepHz > config.rbwHz / 2;
    plan.usefulHalfBandwidthHz = UsefulHalfBandwidthHz(sampleRateHz, rfBandwidthHz);
    plan.dcGuardHz = 2 * config.rbwHz;
    plan.frequenciesHz.reserve(config.points);
    for (std::size_t i = 0; i < config.points; ++i)
    {
        const double frequency = i + 1 == config.points ? last
            : std::fma(static_cast<double>(i), plan.outputStepHz, first);
        if (!plan.frequenciesHz.empty() && frequency <= plan.frequenciesHz.back())
            throw std::invalid_argument("Sweep points exceed frequency precision");
        if (std::none_of(frequencyRanges.begin(), frequencyRanges.end(),
                         [&](const auto& range) { return Contains(range, frequency); }))
            throw std::invalid_argument("Sweep grid extends outside available receiver frequencies");
        plan.frequenciesHz.push_back(frequency);
    }

    // Reserve room for both native FFT bins of a possible interpolation, plus
    // roundoff when subtracting a tuned center from an absolute RF frequency.
    const double roundingMargin = 8 * std::numeric_limits<double>::epsilon() *
                                  (std::max)(std::abs(first), std::abs(last));
    const double margin = (std::min)(plan.outputStepHz, config.rbwHz / 4) + roundingMargin;
    const UsefulBand band{plan.dcGuardHz + margin, plan.usefulHalfBandwidthHz - margin};
    if (band.inner >= band.outer)
        throw std::invalid_argument("RBW is too wide for the useful receiver bandwidth");

    const auto single = SingleCenter(plan.frequenciesHz, band, frequencyRanges);
    auto centers = single ? std::vector<double>{*single}
                          : OverlappingCenters(plan.frequenciesHz, band, plan.usefulHalfBandwidthHz,
                                               frequencyRanges);
    if (centers.empty()) centers = GridCenters(plan.frequenciesHz, band, frequencyRanges);
    const double dwell = config.captureSeconds / static_cast<double>(centers.size());
    for (double center : centers) plan.segments.push_back({center, dwell});
    return plan;
}
