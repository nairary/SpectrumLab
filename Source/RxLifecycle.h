#pragma once

#include "RxTransport.h"

#include <atomic>
#include <cstdint>
#include <functional>
#include <mutex>
#include <optional>
#include <thread>
#include <utility>

namespace rx {

enum class State { Idle, SpectrumReceiving, SweepReceiving, Stopping, Faulted };
enum class Mode { Spectrum, Sweep };

inline const char* name(State state)
{
    switch (state)
    {
    case State::Idle: return "Idle";
    case State::SpectrumReceiving: return "Spectrum";
    case State::SweepReceiving: return "FFT Sweep";
    case State::Stopping: return "Stopping";
    case State::Faulted: return "Faulted";
    }
    return "Unknown";
}

inline bool canStart(State state)
{
    return state == State::Idle || state == State::Faulted;
}

enum class SpectrumState { Off, WaitingForFrame, Live, Failed };

// A single RX owner finishes work and hardware cleanup before reuse.
class Lifecycle
{
public:
    using Work = std::function<void(std::stop_token)>;
    using Quiesce = std::function<void()>;

    ~Lifecycle() { stopAndJoin(); }

    State state() const { return state_.load(); }
    SpectrumState spectrum() const { return spectrum_state_.load(); }
    std::string error(std::optional<Mode> mode = {}) const
    {
        std::lock_guard lock(mutex_);
        return !mode || mode_ == *mode ? error_ : std::string{};
    }

    bool start(Work work, Quiesce quiesce, Mode mode = Mode::Spectrum)
    {
        std::lock_guard thread_lock(thread_mutex_);
        std::lock_guard lock(mutex_);
        const auto previous = state();
        if (!canStart(previous))
            return false;
        // The worker has released mutex_ and published its terminal state.
        if (thread_.joinable())
            thread_.join();
        mode_ = mode;
        wanted_ = true;
        enter();
        try
        {
            thread_ = std::jthread([this, work = std::move(work), quiesce = std::move(quiesce), previous] {
                run(work, quiesce, previous == State::Faulted);
            });
            return true;
        }
        catch (const std::exception& e)
        {
            error_ = e.what();
            state_ = previous;
            wanted_ = false;
            spectrum_state_ = mode_ == Mode::Spectrum ? SpectrumState::Failed : SpectrumState::Off;
            return false;
        }
    }

    bool active(Mode mode) const
    {
        std::lock_guard lock(mutex_);
        return mode_ == mode && !canStart(state());
    }

    bool requestStop(std::optional<Mode> mode = {})
    {
        std::lock_guard lock(mutex_);
        if (mode && mode_ != *mode)
            return false;
        wanted_ = false;
        spectrum_state_ = SpectrumState::Off;
        if (!canStart(state()))
            cancelActive();
        return true;
    }

    // Keep monitoring enabled while replanning FFTW or reconfiguring RF.
    void restartSpectrum()
    {
        std::lock_guard lock(mutex_);
        if (wanted_ && state() == State::SpectrumReceiving)
        {
            spectrum_state_ = SpectrumState::WaitingForFrame;
            cancelActive();
        }
    }

    void spectrumRecovering()
    {
        auto live = SpectrumState::Live;
        spectrum_state_.compare_exchange_strong(live, SpectrumState::WaitingForFrame);
    }

    void spectrumFrameReady(uint64_t generation)
    {
        if (spectrum() != SpectrumState::WaitingForFrame)
            return;
        std::lock_guard lock(mutex_);
        if (wanted_ && state() == State::SpectrumReceiving && spectrum() == SpectrumState::WaitingForFrame)
        {
            spectrum_state_ = SpectrumState::Live;
            std::osyncstream(std::clog) << "[RX] Spectrum gen " << generation << " | first fresh FFT\n";
        }
    }

    void stopAndJoin(std::optional<Mode> mode = {})
    {
        std::lock_guard thread_lock(thread_mutex_);
        if (requestStop(mode) && thread_.joinable())
            thread_.join();
    }

private:
    void cancelActive()
    {
        state_ = State::Stopping;
        stop_.request_stop();
    }

    void enter()
    {
        stop_ = std::stop_source{};
        error_.clear();
        spectrum_state_ = mode_ == Mode::Spectrum ? SpectrumState::WaitingForFrame : SpectrumState::Off;
        state_ = mode_ == Mode::Spectrum ? State::SpectrumReceiving : State::SweepReceiving;
    }

    void run(const Work& work, const Quiesce& quiesce, bool retry_cleanup)
    {
        for (;;)
        {
            const auto stop = stop_.get_token();
            std::string issue;
            bool prepared = !retry_cleanup;
            bool hardware_fault = false;
            try
            {
                if (retry_cleanup)
                {
                    quiesce();
                    prepared = true;
                }
                work(stop);
            }
            catch (const RecoveryFailed& e)
            {
                issue = e.what();
                hardware_fault = true;
            }
            catch (const std::exception& e)
            {
                issue = e.what();
            }

            state_ = State::Stopping;
            if (prepared)
            {
                try { quiesce(); }
                catch (const std::exception& e)
                {
                    hardware_fault = true;
                    if (!issue.empty()) issue += ". ";
                    issue += std::string("RX cleanup: ") + e.what();
                }
            }

            std::lock_guard lock(mutex_);
            const auto completed = prepared && !hardware_fault ? State::Idle : State::Faulted;
            std::osyncstream(std::clog) << "[RX] " << (mode_ == Mode::Spectrum ? "Spectrum" : "FFT Sweep")
                << " session finished | " << name(completed)
                << (issue.empty() ? "" : " | ") << issue << '\n';
            if (completed == State::Idle && wanted_ && stop.stop_requested() && issue.empty())
            {
                retry_cleanup = false;
                enter();
            }
            else
            {
                error_ = std::move(issue);
                spectrum_state_ = wanted_ && mode_ == Mode::Spectrum ? SpectrumState::Failed : SpectrumState::Off;
                wanted_ = false;
                state_ = completed;
                return;
            }
        }
    }

    std::atomic<State> state_{State::Idle};
    std::atomic<SpectrumState> spectrum_state_{SpectrumState::Off};
    mutable std::mutex mutex_;
    Mode mode_ = Mode::Spectrum;
    bool wanted_ = false;
    std::stop_source stop_;
    std::string error_;
    std::mutex thread_mutex_;
    std::jthread thread_;
};

}
