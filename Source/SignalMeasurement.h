#pragma once

#include "RxDiagnostics.h"

#include <optional>
#include <vector>

namespace rx {

// Preserve the 256-sample window energy and interpolated linear percentiles
// used by the original measurement path. Each recording supplies contiguous IQ.
class SignalMeasurement
{
public:
    static constexpr size_t window_samples = 256;

    struct Summary
    {
        SignalQuality signal;
        size_t windows = 0;
        size_t above_activity_threshold = 0;
        std::optional<double> p10, p50, p90, mean_window, peak_window;
    };

    static constexpr double activity_threshold = 1e-6; // -60 dBFS-like

    void add(std::span<const std::complex<int16_t>> iq);
    Summary finish();

private:
    SignalAccumulator signal_;
    std::vector<double> powers_;
    uint64_t window_energy_ = 0;
    size_t pending_ = 0;
};

inline std::optional<double> powerDbfs(double linear)
{
    if (!std::isfinite(linear) || linear <= 0) return {};
    return 10 * std::log10(linear);
}

inline double fftLevelDbfs(float magnitude)
{
    return magnitude - 20 * std::log10(sc16_scale);
}

}
