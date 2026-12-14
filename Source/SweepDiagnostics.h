#pragma once

#include "SweepConfig.h"
#include <algorithm>
#include <chrono>
#include <cstdint>
#include <deque>
#include <numeric>
#include <optional>
#include <string>
#include <vector>

using SweepClock = std::chrono::steady_clock;
inline double sweepMs(SweepClock::time_point from, SweepClock::time_point to = SweepClock::now())
{
    return std::chrono::duration<double, std::milli>(to - from).count();
}

// A measured call can throw. Record the time on either exit.
class SweepTimer
{
public:
    explicit SweepTimer(double* target) : target_(target)
    {
        if (target_) start_ = SweepClock::now();
    }
    void finish()
    {
        if (target_) *target_ += sweepMs(start_);
        target_ = nullptr;
    }
    ~SweepTimer() { finish(); }
    SweepTimer(const SweepTimer&) = delete;
private:
    double* target_;
    SweepClock::time_point start_;
};

struct SweepBlockMetadata
{
    bool hasTime, sob, eob, moreFragments;
    std::size_t fragmentOffset;
    int errorCode;
    double timeSeconds;
    std::optional<std::int64_t> firstSample, previousLastTick;
    std::int64_t fullSeconds;
    double fractionalSeconds;
    std::optional<std::int64_t> masterTicks;
    std::size_t count;
    bool outOfSequence;
};

struct SweepBoundary
{
    std::optional<SweepBlockMetadata> previous;
    SweepBlockMetadata current;
    std::uint64_t acceptedBefore;
    std::optional<std::int64_t> expected, actual;
    std::optional<double> difference;
    std::string reason;
};

struct SweepWindowState
{
    bool focused = false, minimized = false;
    std::int64_t changedUnixMs = 0;
    std::uint64_t transitions = 0;
};

struct SweepSegmentDiagnostics
{
    std::optional<SweepBlockMetadata> firstRead, firstAdmitted;
    std::optional<SweepBoundary> rejectedBoundary, roundingBoundary;
    double masterClockHz = 0;
    std::uint64_t generation = 0, roundingDifferences = 0;
    bool immediateStart = false, reusedStream = false;
    double maxRecvMs = 0, maxRecvGapMs = 0;
    std::uint64_t reuses = 0, fast = 0, cleanup = 0, immediate = 0, timed = 0, recovery = 0;
    double sleepMs = 0;
    std::uint64_t sleeps = 0;
    double tune = 0, lock = 0, settle = 0, create = 0, preDrain = 0, hwClock = 0, start = 0;
    double recv = 0, continuity = 0, stop = 0, postDrain = 0, destroy = 0, dsp = 0, stitch = 0;
    double drainRecv = 0, allRecv = 0;
    double capture = 0, firstReceived = 0, firstAccepted = 0, acceptedSpan = 0;
    double centerHz = 0, loHz = 0, rateHz = 0;
    std::uint64_t requested = 0, received = 0, accepted = 0, reads = 0, timeouts = 0;
    std::uint64_t overflows = 0, sequenceErrors = 0, discontinuities = 0, stale = 0, late = 0;
    std::uint64_t drains = 0, drainReads = 0, drainTimeouts = 0, drainDiscarded = 0, eob = 0;
    std::uint64_t drainOverflow = 0, drainSequence = 0, finalEob = 0;
};

struct SweepTimeField
{
    const char* name;
    double SweepSegmentDiagnostics::*member;
    bool independent;
};

inline constexpr SweepTimeField sweepTimes[] = {
    {"UHD tune + readback", &SweepSegmentDiagnostics::tune, true},
    {"LO sensor", &SweepSegmentDiagnostics::lock, true},
    {"RF settling", &SweepSegmentDiagnostics::settle, true},
    {"Create streamer", &SweepSegmentDiagnostics::create, true},
    {"Pre-drain", &SweepSegmentDiagnostics::preDrain, true},
    {"Hardware time", &SweepSegmentDiagnostics::hwClock, true},
    {"Send START", &SweepSegmentDiagnostics::start, true},
    {"Payload recv()", &SweepSegmentDiagnostics::recv, true},
    {"IQ validation", &SweepSegmentDiagnostics::continuity, true},
    {"Send STOP", &SweepSegmentDiagnostics::stop, true},
    {"Post-drain", &SweepSegmentDiagnostics::postDrain, true},
    {"Destroy streamer", &SweepSegmentDiagnostics::destroy, true},
    {"FFT + detector", &SweepSegmentDiagnostics::dsp, true},
    {"Stitch", &SweepSegmentDiagnostics::stitch, true},
    {"Drain recv() (nested)", &SweepSegmentDiagnostics::drainRecv, false},
    {"All recv() (nested)", &SweepSegmentDiagnostics::allRecv, false},
    {"Capture elapsed", &SweepSegmentDiagnostics::capture, false},
    {"START return to first received", &SweepSegmentDiagnostics::firstReceived, false},
    {"START return to first accepted", &SweepSegmentDiagnostics::firstAccepted, false},
    {"First to last accepted", &SweepSegmentDiagnostics::acceptedSpan, false}
};
struct SweepCountField
{
    const char* name;
    std::uint64_t SweepSegmentDiagnostics::*member;
};
inline constexpr SweepCountField sweepCounts[] = {
    {"Streamer reuse", &SweepSegmentDiagnostics::reuses}, {"Fast completion", &SweepSegmentDiagnostics::fast},
    {"Full cleanup", &SweepSegmentDiagnostics::cleanup}, {"Recovery", &SweepSegmentDiagnostics::recovery},
    {"Immediate starts", &SweepSegmentDiagnostics::immediate}, {"Timed starts", &SweepSegmentDiagnostics::timed},
    {"Absolute rounding differences", &SweepSegmentDiagnostics::roundingDifferences},
    {"Requested IQ", &SweepSegmentDiagnostics::requested}, {"Received IQ", &SweepSegmentDiagnostics::received},
    {"Accepted IQ", &SweepSegmentDiagnostics::accepted}, {"Payload recv calls", &SweepSegmentDiagnostics::reads},
    {"Timeouts", &SweepSegmentDiagnostics::timeouts}, {"Overflows", &SweepSegmentDiagnostics::overflows},
    {"Out of sequence", &SweepSegmentDiagnostics::sequenceErrors}, {"Discontinuities", &SweepSegmentDiagnostics::discontinuities},
    {"Stale IQ discarded", &SweepSegmentDiagnostics::stale}, {"Late commands", &SweepSegmentDiagnostics::late},
    {"Drain operations", &SweepSegmentDiagnostics::drains}, {"Drain recv calls", &SweepSegmentDiagnostics::drainReads},
    {"Drain timeouts", &SweepSegmentDiagnostics::drainTimeouts}, {"Drain IQ discarded", &SweepSegmentDiagnostics::drainDiscarded},
    {"Drain overflows", &SweepSegmentDiagnostics::drainOverflow}, {"Drain sequence errors", &SweepSegmentDiagnostics::drainSequence},
    {"Payload EOB observed", &SweepSegmentDiagnostics::eob}, {"EOB at requested N", &SweepSegmentDiagnostics::finalEob}
};

struct SweepTimingDiagnostics
{
    SweepConfig config;
    std::vector<SweepSegmentDiagnostics> segments;
    std::string status;
    std::string timerStatus, systemStatus;
    SweepWindowState windowStart, windowEnd;
    bool failed = false, retrying = false, fallbackActive = false;
    std::uint64_t session = 0;
    double sleepProbeMs = 0;
    double setup = 0, finalize = 0, total = 0;
    std::size_t fftCount = 0;

    SweepSegmentDiagnostics totals() const
    {
        SweepSegmentDiagnostics sum;
        for (const auto& segment : segments)
        {
            for (const auto& field : sweepTimes) sum.*field.member += segment.*field.member;
            for (const auto& field : sweepCounts) sum.*field.member += segment.*field.member;
        }
        return sum;
    }
    double residual() const
    {
        double accounted = setup + finalize;
        const auto sum = totals();
        for (const auto& field : sweepTimes)
            if (field.independent) accounted += sum.*field.member;
        return total - accounted;
    }
};

struct SweepWallStats
{
    double minimum = 0, mean = 0, median = 0, p95 = 0, maximum = 0;
};
inline SweepWallStats sweepWallStats(const std::deque<double>& times)
{
    if (times.empty()) return {};
    std::vector<double> sorted(times.begin(), times.end());
    std::ranges::sort(sorted);
    const auto n = sorted.size();
    return {sorted.front(), std::accumulate(sorted.begin(), sorted.end(), 0.0) / n,
            std::midpoint(sorted[(n - 1) / 2], sorted[n / 2]), sorted[(95 * n + 99) / 100 - 1], sorted.back()};
}
