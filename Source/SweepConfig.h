#pragma once

#include <cstddef>

enum class SweepDetector { PositivePeak, RMS, Average };

struct SweepCaptureSettings
{
    int leadMs = 50;
    int drainMs = 20;
    int quietReads = 2;

    bool immediate = false, reuse = false, highResolution = false;
    bool backgroundProtection = false;
    bool setRxPriority = false;
    int rxPriority = 1; // Normal, Above normal, High
    int recvBufferMiB = 0; // UHD default
    bool autoRecover = true;
    bool fallbackToTimed = false;
    bool protectTimer = true, protectSpeed = true;
    bool operator==(const SweepCaptureSettings&) const = default;

    bool valid() const
    {
        return leadMs >= 2 && leadMs <= 50 && drainMs >= 1 && drainMs <= 20 &&
               quietReads >= 1 && quietReads <= 8 && rxPriority >= 0 && rxPriority <= 2 &&
               (recvBufferMiB == 0 || recvBufferMiB == 16 || recvBufferMiB == 32 || recvBufferMiB == 64);
    }
};

struct SweepConfig
{
    static constexpr std::size_t minPoints = 2;
    static constexpr std::size_t maxPoints = 100001;
    static constexpr double maxOverlap = 0.95;

    double centerHz = 1e9;
    double spanHz = 100e6;
    double rbwHz = 1e6;
    double captureSeconds = 0.1;
    std::size_t points = 1001;
    SweepDetector detector = SweepDetector::PositivePeak;
    double overlap = 0.5;
    double gainDb = 0;
    double sampleRateHz = 100e6;
    SweepCaptureSettings capture;
    bool operator==(const SweepConfig&) const = default;
};
