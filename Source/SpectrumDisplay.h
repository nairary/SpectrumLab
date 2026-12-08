#pragma once

#include "RxDiagnostics.h"
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <deque>
#include <vector>

constexpr int DEFAULT_FFT_EXPONENT = 15;
constexpr int MIN_FFT_EXPONENT = 11;
constexpr int MAX_FFT_EXPONENT = 16;
constexpr std::size_t DEFAULT_FFT_SIZE = std::size_t{1} << DEFAULT_FFT_EXPONENT;

// Owned by the UI. Advance the window only when its source supplies a new FFT.
class SpectrumAverage
{
public:
    bool enabled = false;
    float seconds = 1.0f;

    void reset()
    {
        history_.clear();
        sum_.clear();
    }

    void update(const std::vector<float>& bins, double rate_hz)
    {
        if (!enabled || bins.empty() || rate_hz <= 0)
            return;
        if (sum_.size() != bins.size())
        {
            history_.clear();
            sum_.assign(bins.size(), 0);
            average_.resize(bins.size());
        }
        const auto limit = (std::max<std::size_t>)(1, static_cast<std::size_t>(std::ceil(seconds * rate_hz / bins.size())));
        auto& pending = history_.emplace_back(bins);
        for (std::size_t i = 0; i < bins.size(); ++i)
        {
            if (!std::isfinite(pending[i])) pending[i] = -100.0f;
            sum_[i] += pending[i];
        }
        while (history_.size() > limit)
        {
            for (std::size_t i = 0; i < bins.size(); ++i)
                sum_[i] -= history_.front()[i];
            history_.pop_front();
        }
        for (std::size_t i = 0; i < bins.size(); ++i)
            average_[i] = sum_[i] / static_cast<float>(history_.size());
    }

    const std::vector<float>& display(const std::vector<float>& raw) const
    {
        return enabled && !history_.empty() ? average_ : raw;
    }

private:
    std::deque<std::vector<float>> history_;
    std::vector<float> sum_, average_;
};

struct SpectrumDisplay
{
    std::vector<float> bins;
    rx::Settings settings;
    SpectrumAverage average;

    template<class Take>
    bool refresh(Take take)
    {
        const auto previous = settings;
        if (!take(bins, settings))
            return false;
        if (settings != previous)
            average.reset();
        average.update(bins, settings.rate_hz);
        return true;
    }
};
