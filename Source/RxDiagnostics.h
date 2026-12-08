#pragma once

#include <algorithm>
#include <cstddef>
#include <cmath>
#include <complex>
#include <cstdint>
#include <string>
#include <span>

namespace rx {

inline constexpr double sc16_scale = 32768.0;

struct Settings
{
    double frequency_hz = 0;
    double rate_hz = 0;
    double rx_gain_db = 0;
    size_t channel = 0;
    std::string antenna;
    bool operator==(const Settings&) const = default;
};

struct Integrity
{
    uint64_t received = 0;
    uint64_t expected = 0;
    uint64_t lost_samples = 0;
    uint64_t unknown_loss_events = 0;
    uint64_t untimestamped_samples = 0;
    uint64_t overruns = 0;
    uint64_t sequence_errors = 0;
    uint64_t timeouts = 0;
    uint64_t discontinuities = 0;
    uint64_t blocks = 0;
    uint64_t partial_blocks = 0;

    // UHD reports sequence errors as OVERFLOW with out_of_sequence set.
    void observe(size_t count, size_t requested, bool overflow, bool sequence, bool timeout,
                 bool timestamped)
    {
        blocks += count != 0;
        partial_blocks += count != 0 && count < requested;
        if (!timestamped)
            untimestamped_samples += count;
        overruns += overflow && !sequence;
        sequence_errors += sequence;
        timeouts += timeout;
    }
};

struct SignalQuality
{
    uint64_t samples = 0;
    double mean_power = 0;
    double peak_i = 0, peak_q = 0, peak_complex = 0;
    double rms_i = 0, rms_q = 0, dc_i = 0, dc_q = 0;
    uint64_t near_full_scale = 0;
    uint64_t saturated = 0; // IQ pairs with at least one saturated component.
    static constexpr double near_full_scale_threshold = 0.95;
    static constexpr double clipping_warning_percent = 0.1;

    double nearPercent() const { return samples ? 100.0 * near_full_scale / samples : 0; }
    bool clippingWarning() const { return saturated != 0 || (near_full_scale && nearPercent() >= clipping_warning_percent); }
};

// Fixed-size state, normalized once per snapshot. Return the energy of the
// input slice so the P10 window collector can reuse the same sum of squares.
class SignalAccumulator
{
public:
    uint64_t add(std::span<const std::complex<int16_t>> iq)
    {
        int64_t sum_i = 0, sum_q = 0;
        uint64_t energy_i = 0, energy_q = 0, near_count = 0, saturated = 0;
        int peak_i = peak_i_, peak_q = peak_q_;
        uint32_t peak_power = peak_power_;
        for (auto sample : iq)
        {
            const int i = sample.real(), q = sample.imag();
            const int abs_i = std::abs(i), abs_q = std::abs(q);
            const auto i2 = static_cast<uint32_t>(i * i), q2 = static_cast<uint32_t>(q * q);
            sum_i += i;
            sum_q += q;
            energy_i += i2;
            energy_q += q2;
            peak_i = (std::max)(peak_i, abs_i);
            peak_q = (std::max)(peak_q, abs_q);
            peak_power = (std::max)(peak_power, i2 + q2);
            near_count += (abs_i >= threshold_) | (abs_q >= threshold_);
            saturated += (i == 32767) | (i == -32768) | (q == 32767) | (q == -32768);
        }

        samples_ += iq.size();
        sum_i_ += sum_i;
        sum_q_ += sum_q;
        energy_i_ += energy_i;
        energy_q_ += energy_q;
        peak_i_ = peak_i;
        peak_q_ = peak_q;
        peak_power_ = peak_power;
        near_ += near_count;
        saturated_ += saturated;
        return energy_i + energy_q;
    }

    SignalQuality snapshot() const
    {
        SignalQuality result{};
        result.samples = samples_;
        if (samples_)
        {
            const double n = static_cast<double>(samples_);
            result.mean_power = (energy_i_ + energy_q_) / (n * sc16_scale * sc16_scale);
            result.peak_i = peak_i_ / sc16_scale;
            result.peak_q = peak_q_ / sc16_scale;
            result.peak_complex = std::sqrt(double(peak_power_)) / sc16_scale;
            result.rms_i = std::sqrt(energy_i_ / n) / sc16_scale;
            result.rms_q = std::sqrt(energy_q_ / n) / sc16_scale;
            result.dc_i = sum_i_ / (n * sc16_scale);
            result.dc_q = sum_q_ / (n * sc16_scale);
            result.near_full_scale = near_;
            result.saturated = saturated_;
        }
        return result;
    }

private:
    static constexpr int threshold_ = 31129; // ceil(0.95 * 32767).
    uint64_t samples_ = 0, energy_i_ = 0, energy_q_ = 0, near_ = 0, saturated_ = 0;
    int64_t sum_i_ = 0, sum_q_ = 0;
    int peak_i_ = 0, peak_q_ = 0;
    uint32_t peak_power_ = 0;
};

}
