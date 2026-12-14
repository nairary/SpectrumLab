#pragma once

#include "IqAccumulator.h"
#include "RxDiagnostics.h"
#include "RxTransport.h"

#include <chrono>
#include <functional>
#include <limits>
#include <optional>
#include <ostream>
#include <stdexcept>
#include <stop_token>
#include <string>

namespace rx {

enum class Error { None, Timeout, Overflow, Fatal };

struct Read
{
    size_t count = 0;
    Error error = Error::None;
    bool out_of_sequence = false;
    bool end_of_burst = false;
    std::string detail;
    std::optional<int64_t> first_sample{};
    Settings settings{};

    bool payloadUsable() const { return error != Error::Overflow && error != Error::Fatal && !out_of_sequence; }
    bool discontinuous() const { return !payloadUsable() || end_of_burst; }
};

// A UHD error marker and the subsequent timestamp jump describe the same
// gap. Count pending losses as unknown if a reliable pair never arrives.
class Continuity
{
public:
    bool observe(const Read& read, size_t requested, Integrity& integrity)
    {
        integrity.observe(read.count, requested, read.error == Error::Overflow, read.out_of_sequence,
                          read.error == Error::Timeout, read.first_sample.has_value());
        bool gap = false;
        if (!read.payloadUsable() || (!read.count && read.end_of_burst))
        {
            // UHD's overflow timestamp is the expected start of the missing
            // samples. It can supply an anchor even without a prior timed read.
            if (!timestamp_anchor_ && read.first_sample &&
                (read.error == Error::Overflow || read.out_of_sequence))
            {
                next_ = *read.first_sample;
                timestamp_anchor_ = true;
            }
            markGap(integrity);
            return true;
        }
        if (!read.count)
            return gap;

        const auto first = read.first_sample.value_or(0);
        const bool comparable = read.first_sample && timestamp_anchor_;
        const bool rewound = comparable && first < next_;
        if (comparable && first > next_)
        {
            const auto missing = uint64_t(first) - uint64_t(next_);
            integrity.lost_samples += missing;
            integrity.expected += missing;
            if (!pending_)
                ++integrity.discontinuities;
            gap = true;
        }
        else if (pending_)
        {
            ++integrity.unknown_loss_events;
            gap = true;
        }
        else if (rewound)
        {
            ++integrity.discontinuities;
            ++integrity.unknown_loss_events;
            gap = true;
        }

        pending_ = false;
        // A rewind might be a duplicate or a clock reset. Do not infer a
        // second gap from the next jump until a fresh timestamp anchors it.
        timestamp_anchor_ = read.first_sample && !rewound &&
            first <= (std::numeric_limits<int64_t>::max)() - static_cast<int64_t>(read.count);
        if (timestamp_anchor_)
            next_ = first + static_cast<int64_t>(read.count);
        integrity.received += read.count;
        integrity.expected += read.count;
        if (read.end_of_burst)
            markGap(integrity);
        return gap;
    }

    void finish(Integrity& integrity)
    {
        integrity.unknown_loss_events += pending_;
        pending_ = false;
    }

private:
    void markGap(Integrity& integrity)
    {
        if (!pending_)
            ++integrity.discontinuities;
        pending_ = true;
    }

    int64_t next_ = 0;
    bool timestamp_anchor_ = false;
    bool pending_ = false;
};

struct Statistics
{
    uint64_t samples = 0;
    uint64_t timeouts = 0;
    uint64_t overflows = 0;
    uint64_t sequence_errors = 0;
    uint64_t fft_blocks = 0;
    std::string last_error = "none";
    Integrity integrity;

    void observe(const Read& read)
    {
        samples += read.count;
        timeouts += read.error == Error::Timeout;
        overflows += read.error == Error::Overflow && !read.out_of_sequence;
        sequence_errors += read.out_of_sequence;
        if (!read.detail.empty())
            last_error = read.detail;
    }

    void summary(std::ostream& out) const
    {
        out << "samples " << samples << " | FFT blocks " << fft_blocks << " | timeouts " << timeouts
            << " | overruns " << overflows << " | sequence errors " << sequence_errors
            << " | expected IQ " << integrity.expected << " | known missing IQ " << integrity.lost_samples
            << " | unknown loss events " << integrity.unknown_loss_events
            << " | last metadata error " << last_error;
    }
};

// Run by the receive owner after STOP. recv consumes both buffered payload
// and deferred UHD errors. EOB alone can leave more metadata behind.
template<class Receive>
void drain(Receive&& receive, std::chrono::milliseconds budget = std::chrono::milliseconds(750),
           unsigned required_quiet_reads = 2)
{
    const auto until = std::chrono::steady_clock::now() + budget;
    unsigned quiet_reads = 0;
    do
    {
        const auto read = receive();
        if (read.error == Error::Fatal)
            throw FatalMetadata("Fatal UHD metadata during drain: " + read.detail);
        if (read.count == 0 && read.error == Error::Timeout && !read.discontinuous())
        {
            if (++quiet_reads == required_quiet_reads)
                return;
        }
        else
            quiet_reads = 0;
    } while (std::chrono::steady_clock::now() < until);
    throw std::runtime_error("UHD RX did not become quiet during drain");
}

// On a fresh stream, admit only IQ belonging to this hardware-timed start.
// Once anchored, ordinary short or untimestamped reads retain their meaning.
inline bool admitFirstBlock(Read& read, std::span<std::complex<int16_t>> samples, int64_t start_tick)
{
    if (read.count > samples.size())
        throw std::runtime_error("Invalid UHD sample count");
    if (!read.payloadUsable() || !read.count)
        return false;
    if (!read.first_sample)
    {
        read.count = 0;
        read.end_of_burst = false;
        read.detail = "Waiting for a timestamp on new IQ";
        return false;
    }
    if (*read.first_sample < start_tick)
    {
        const auto skip = (std::min<uint64_t>)(read.count, uint64_t(start_tick) - uint64_t(*read.first_sample));
        read.count -= static_cast<size_t>(skip);
        if (!read.count)
        {
            read.end_of_burst = false;
            read.detail = "Discarded IQ preceding the timed start";
            return false;
        }
        std::move(samples.begin() + skip, samples.begin() + skip + read.count, samples.begin());
        read.first_sample = start_tick;
    }
    return true;
}

class ReceiveProgress
{
public:
    using Clock = std::chrono::steady_clock;
    ReceiveProgress(const char* mode, uint64_t generation, Clock::time_point now = Clock::now())
        : mode_(mode), generation_(generation), start_(now), last_progress_(now) {}

    void observe(const Read& read, Clock::time_point now = Clock::now())
    {
        using namespace std::chrono_literals;
        if (read.error == Error::Fatal)
            throw FatalMetadata(std::string(mode_) + " gen " + std::to_string(generation_) +
                " | accepted samples " + std::to_string(samples_) + " | " + read.detail);
        const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(now - start_).count();
        if (read.count && read.payloadUsable())
        {
            if (!samples_)
                std::osyncstream(std::clog) << "[RX] " << mode_ << " gen " << generation_ << " | first IQ "
                    << read.count << " samples after " << ms << " ms\n";
            samples_ += read.count;
            last_progress_ = now;
            return;
        }
        if (!samples_ && initial_reports_ < 3 && !read.detail.empty() && read.detail != last_report_)
        {
            ++initial_reports_;
            last_report_ = read.detail;
            std::osyncstream(std::clog) << "[RX] " << mode_ << " gen " << generation_ << " | initial metadata +"
                                       << ms << " ms | " << read.detail << '\n';
        }
        // Includes the timed start lead. Several immediately returned cached
        // errors need not represent even one receive timeout of elapsed time.
        if (now - last_progress_ >= (samples_ ? 500ms : 750ms))
            throw NoProgress(std::string(mode_) + " gen " + std::to_string(generation_) +
                (samples_ ? " stopped delivering IQ" : " received no IQ after start") +
                " | elapsed ms " + std::to_string(ms) + " | accepted samples " + std::to_string(samples_) +
                " | last metadata " + read.detail);
    }

private:
    const char* mode_;
    uint64_t generation_;
    Clock::time_point start_, last_progress_;
    uint64_t samples_ = 0;
    unsigned initial_reports_ = 0;
    std::string last_report_;
};

// The FFT callback always receives a complete contiguous block from this stream.
template<class Receive, class Process>
void acquireSpectrum(std::stop_token stop, std::span<std::complex<int16_t>> buffer,
                     Receive&& receive, Process&& process, Statistics& stats,
                     ReceiveProgress progress = ReceiveProgress("Spectrum", 0),
                     const std::function<void()>& discontinuity = {})
{
    IqAccumulator pending(buffer.size());
    Continuity continuity;
    try
    {
        while (!stop.stop_requested())
        {
            const auto read = receive(buffer);
            stats.observe(read);
            const bool gap = continuity.observe(read, buffer.size(), stats.integrity);
            if (stop.stop_requested() && read.error != Error::Fatal)
                break;
            progress.observe(read);
            if (gap)
            {
                pending.reset();
                if (discontinuity) discontinuity();
            }
            if (read.payloadUsable() && read.count)
            {
                pending.process(buffer.first(read.count), [&](std::span<const std::complex<int16_t>> block) {
                    process(block);
                    ++stats.fft_blocks;
                });
            }
            if (read.end_of_burst)
            {
                pending.reset();
                if (read.count && discontinuity) discontinuity();
            }
        }
    }
    catch (...)
    {
        continuity.finish(stats.integrity);
        throw;
    }
    continuity.finish(stats.integrity);
}

}
