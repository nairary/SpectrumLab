#pragma once

#include "SignalMeasurement.h"

#include <atomic>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <string_view>

class IqRecording
{
public:
    struct Status
    {
        std::filesystem::path base;
        std::string issue;
    };

    explicit IqRecording(std::filesystem::path directory = "recordings") : directory_(std::move(directory)) {}

    bool active() const { return active_.load(); }
    Status status() const;

    bool start(double seconds, const rx::Settings& settings);
    void append(std::span<const std::complex<int16_t>> iq, const rx::Settings& settings);
    void finish(std::string_view reason);

private:
    void finishLocked(std::string_view reason);

    std::filesystem::path directory_;
    mutable std::mutex status_mutex_;
    Status status_;
    std::mutex mutex_;
    std::ofstream file_;
    std::atomic_bool active_ = false;
    rx::Settings settings_;
    uint64_t written_ = 0, target_ = 0;
    rx::SignalMeasurement measurement_;
};
