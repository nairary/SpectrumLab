#include "SignalMeasurement.h"

#include <numeric>

namespace rx {

void SignalMeasurement::add(std::span<const std::complex<int16_t>> iq)
{
    while (!iq.empty())
    {
        const auto count = (std::min)(window_samples - pending_, iq.size());
        window_energy_ += signal_.add(iq.first(count));
        pending_ += count;
        iq = iq.subspan(count);
        if (pending_ == window_samples)
        {
            powers_.push_back(window_energy_ / (window_samples * sc16_scale * sc16_scale));
            pending_ = 0;
            window_energy_ = 0;
        }
    }
}

SignalMeasurement::Summary SignalMeasurement::finish()
{
    Summary result{};
    result.signal = signal_.snapshot();
    result.windows = powers_.size();
    if (powers_.empty()) return result;
    result.above_activity_threshold = std::ranges::count_if(powers_, [](double power) {
        return power > activity_threshold;
    });
    result.mean_window = std::accumulate(powers_.begin(), powers_.end(), 0.0) / powers_.size();
    result.peak_window = *std::ranges::max_element(powers_);

    auto first = powers_.begin();
    const auto percentile = [&](double p) {
        const double rank = p * (powers_.size() - 1);
        const auto lower = static_cast<size_t>(rank);
        const auto nth = powers_.begin() + lower;
        std::nth_element(first, nth, powers_.end());
        first = nth;
        return nth + 1 == powers_.end() ? *nth :
            std::lerp(*nth, *std::min_element(nth + 1, powers_.end()), rank - lower);
    };
    result.p10 = percentile(0.10);
    result.p50 = percentile(0.50);
    result.p90 = percentile(0.90);
    return result;
}

}
