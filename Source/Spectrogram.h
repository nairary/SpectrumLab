#pragma once

#include "SignalMeasurement.h"

#include <chrono>

// Display history derived from the same FFT snapshots as the spectrum plot.
class Spectrogram
{
public:
    using Clock = std::chrono::steady_clock;
    static constexpr int rows = 120;
    static constexpr int columns = 512;
    static constexpr auto row_period = std::chrono::milliseconds(100);
    static constexpr float display_floor = -120;

    void update(std::span<const float> bins, const rx::Settings& settings, Clock::time_point now = Clock::now())
    {
        if (bins.empty() || settings.rate_hz <= 0) return;
        const int width = static_cast<int>((std::min<size_t>)(columns, bins.size()));
        if (data_.empty() || settings != settings_ || bins.size() != fft_size_)
        {
            settings_ = settings;
            fft_size_ = bins.size();
            width_ = width;
            data_.assign(rows * width_, display_floor);
            latest_ = now - row_period;
        }
        const auto elapsed = (now - latest_) / row_period;
        if (elapsed < 1) return;
        latest_ += elapsed * row_period;
        const auto shift = static_cast<size_t>((std::min<decltype(elapsed)>)(elapsed, rows)) * width_;
        std::move_backward(data_.begin(), data_.end() - shift, data_.end());
        std::fill_n(data_.begin(), shift, display_floor);
        for (int col = 0; col < width_; ++col)
        {
            const size_t first = bins.size() * col / width_;
            const size_t end = bins.size() * (col + 1) / width_;
            auto level = display_floor;
            for (float bin : bins.subspan(first, end - first))
                if (std::isfinite(bin))
                    level = (std::max)(level, static_cast<float>(rx::fftLevelDbfs(bin)));
            data_[col] = level;
        }
    }

    void clear()
    {
        data_.clear();
        width_ = 0;
    }

    std::span<const float> data() const { return data_; }
    int width() const { return width_; }
    const rx::Settings& settings() const { return settings_; }

private:
    size_t fft_size_ = 0;
    int width_ = 0;
    rx::Settings settings_;
    Clock::time_point latest_;
    std::vector<float> data_;
};
