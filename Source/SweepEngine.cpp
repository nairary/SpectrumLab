#include "SweepEngine.h"

#include "MeasurementFFT.h"
#include "SweepPlanner.h"
#include "SweepPowerPolicy.h"
#include <bit>
#include "USRPDevice.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <complex>
#include <cstdint>
#include <span>
#include <stdexcept>
#include <utility>

#ifdef _WIN32
#include <windows.h>
#include <mmsystem.h>
#endif

namespace
{
// Constructed on the sole Sweep worker. Never change the GUI thread priority.
class SessionPolicy
{
public:
    explicit SessionPolicy(const SweepCaptureSettings& settings)
    {
#ifdef _WIN32
        if (settings.backgroundProtection && (settings.protectSpeed || settings.protectTimer))
        {
            getPower_ = ReadPower(PROCESS_POWER_THROTTLING_CURRENT_VERSION);
            if (getPower_ == ERROR_INVALID_PARAMETER)
                getZero_ = ReadPower(0);
            power_.Apply(settings.protectSpeed, settings.protectTimer, SetPower);
        }
        originalPriority_ = GetThreadPriority(GetCurrentThread());
        if (originalPriority_ == THREAD_PRIORITY_ERROR_RETURN) getPriorityError_ = GetLastError();
        else if (settings.setRxPriority)
        {
            constexpr int levels[] = {THREAD_PRIORITY_NORMAL, THREAD_PRIORITY_ABOVE_NORMAL, THREAD_PRIORITY_HIGHEST};
            setPriority_ = SetThreadPriority(GetCurrentThread(), levels[settings.rxPriority]) ? 0 : GetLastError();
        }
        currentPriority_ = GetThreadPriority(GetCurrentThread());
        if (currentPriority_ == THREAD_PRIORITY_ERROR_RETURN) readbackError_ = GetLastError();
        if (settings.highResolution) begin_ = timeBeginPeriod(1);
#else
        requested_ = settings.highResolution;
#endif
    }

    ~SessionPolicy() { Restore(); }
    SessionPolicy(const SessionPolicy&) = delete;

    std::string TimerStatus() const
    {
#ifdef _WIN32
        return begin_ ? "timeBeginPeriod=" + Result(begin_) : "Off";
#else
        return requested_ ? "Unavailable on this OS" : "Off";
#endif
    }

    std::string Status() const
    {
#ifdef _WIN32
        return PowerStatus() +
            " | GetThreadPriority=" + Priority(originalPriority_, getPriorityError_) +
            " SetThreadPriority=" + Result(setPriority_) + " Readback=" + Priority(currentPriority_, readbackError_);
#else
        return "Windows power and priority APIs unavailable";
#endif
    }

    void Restore() noexcept
    {
#ifdef _WIN32
        if (restored_) return;
        restored_ = true;
        if (begin_ == TIMERR_NOERROR) end_ = timeEndPeriod(1);
        if (setPriority_ == 0)
            restorePriority_ = SetThreadPriority(GetCurrentThread(), originalPriority_) ? 0 : GetLastError();
        power_.Restore(SetPower);
#endif
    }

    std::string RestoreStatus() const
    {
#ifdef _WIN32
        return "timeEndPeriod=" + Result(end_) + " | Restore priority=" + Result(restorePriority_) +
               " | " + CallStatus(power_.original ? "Restore saved power policy" :
                                     "Reset to system-managed policy (original unknown)", power_.restore);
#else
        return "N/A";
#endif
    }
private:
#ifdef _WIN32
    static std::string Result(std::optional<DWORD> code)
    {
        if (!code) return "skipped";
        return *code == 0 ? "OK" : "error " + std::to_string(*code);
    }
    static std::string Priority(int value, DWORD error)
    {
        return value == THREAD_PRIORITY_ERROR_RETURN ? Result(error) : std::to_string(value);
    }
    using PowerState = PROCESS_POWER_THROTTLING_STATE;
    static_assert(sizeof(PowerState) == 3 * sizeof(ULONG));
    static_assert(SweepPowerPolicy::executionSpeed == PROCESS_POWER_THROTTLING_EXECUTION_SPEED);
#ifdef PROCESS_POWER_THROTTLING_IGNORE_TIMER_RESOLUTION
    static_assert(SweepPowerPolicy::ignoreTimer == PROCESS_POWER_THROTTLING_IGNORE_TIMER_RESOLUTION);
#endif
    DWORD ReadPower(ULONG version)
    {
        PowerState value{version, 0, 0};
        if (!GetProcessInformation(GetCurrentProcess(), ProcessPowerThrottling, &value, sizeof(value)))
            return GetLastError();
        power_.original = SweepPowerPolicy::Masks{value.ControlMask, value.StateMask};
        return 0;
    }

    static DWORD SetPower(SweepPowerPolicy::Masks masks)
    {
        PowerState value{PROCESS_POWER_THROTTLING_CURRENT_VERSION, masks.control, masks.state};
        if (!SetProcessInformation(GetCurrentProcess(), ProcessPowerThrottling, &value, sizeof(value)))
            return GetLastError();
        return 0;
    }

    static std::string MaskText(SweepPowerPolicy::Masks masks)
    {
        return " ControlMask=" + std::to_string(masks.control) + " StateMask=" + std::to_string(masks.state);
    }

    static std::string CallStatus(const char* label, const SweepPowerPolicy::Attempt& call)
    {
        if (!call.error) return std::string(label) + "=skipped";
        return std::string(label) + MaskText(call.masks) + " result=" + Result(call.error);
    }

    static std::string WindowsVersion()
    {
        const auto module = GetModuleHandleW(L"ntdll.dll");
        if (!module) return "ntdll unavailable";
        using GetVersionFn = LONG (WINAPI*)(OSVERSIONINFOW*);
        const auto getVersion = std::bit_cast<GetVersionFn>(GetProcAddress(module, "RtlGetVersion"));
        OSVERSIONINFOW version{};
        version.dwOSVersionInfoSize = sizeof(version);
        if (!getVersion || getVersion(&version) != 0) return "build unknown";
        return std::to_string(version.dwMajorVersion) + "." + std::to_string(version.dwMinorVersion) +
               " build " + std::to_string(version.dwBuildNumber);
    }

    std::string PowerStatus() const
    {
        if (!getPower_) return "ProcessPowerThrottling off";
        return "Windows " + WindowsVersion() + " | ProcessPowerThrottling size=" +
            std::to_string(sizeof(PowerState)) + " version=" + std::to_string(PROCESS_POWER_THROTTLING_CURRENT_VERSION) +
            " | GetProcessInformation(current)=" + Result(getPower_) + " Get(zero)=" + Result(getZero_) +
            (power_.original ? MaskText(*power_.original) : " original unknown") +
            "\nSetProcessInformation: " + CallStatus("EXECUTION_SPEED", power_.speed) + " | " +
            CallStatus("IGNORE_TIMER_RESOLUTION", power_.timer) + " | " + CallStatus("timer only", power_.timerOnly) +
            (power_.applied ? " | Last successful request" + MaskText(*power_.applied) : " | No request accepted");
    }

    SweepPowerPolicy power_;
    std::optional<DWORD> getPower_, getZero_, setPriority_, begin_, end_, restorePriority_;
    DWORD getPriorityError_ = 0, readbackError_ = 0;
    int originalPriority_ = 0, currentPriority_ = 0;
    bool restored_ = false;
#else
    bool requested_ = false;
#endif
};

using Clock = std::chrono::steady_clock;
using Sample = std::complex<std::int16_t>;
constexpr std::size_t maxSegmentSamples = 128 * 1024 * 1024 / sizeof(Sample);

double Elapsed(Clock::time_point start)
{
    return std::chrono::duration<double>(Clock::now() - start).count();
}

bool Positive(double value)
{
    return std::isfinite(value) && value > 0;
}

void Validate(const SweepConfig& config, const USRPDevice::ReceiverInfo& info)
{
    if (!config.capture.valid())
        throw std::invalid_argument("Check Sweep lead, drain timeout, quiet reads, RX priority and transport buffer.");
    if (!std::isfinite(config.centerHz) || !Positive(config.spanHz) || !Positive(config.rbwHz) ||
        !Positive(config.captureSeconds) || config.points < SweepConfig::minPoints ||
        config.points > SweepConfig::maxPoints || !std::isfinite(config.overlap) ||
        config.overlap < 0 || config.overlap > SweepConfig::maxOverlap)
        throw std::invalid_argument("Check frequency, span, RBW, time, point count and FFT overlap.");

    if (!std::isfinite(config.gainDb) || config.gainDb < info.gain_db.min ||
        config.gainDb > info.gain_db.max)
        throw std::invalid_argument("RX gain is outside the UHD range for this channel.");

    if (!Positive(config.sampleRateHz) ||
        std::ranges::none_of(info.sample_rates_hz, [&](double rate) {
            return std::abs(rate - config.sampleRateHz) <= 0.01;
        }))
        throw std::invalid_argument("Select a sample rate supported by the active UHD channel.");
}
}

SweepEngine::~SweepEngine()
{
    StopAndJoin();
}

bool SweepEngine::Start(USRPDevice& receiver, const SweepConfig& config, bool continuous)
{
    if (IsRunning())
        return false;
    StopAndJoin();
    {
        const std::lock_guard lock(mutex_);
        result_.reset();
        progress_ = {"Preparing sweep"};
    }

    try
    {
        Validate(config, receiver.GetReceiverInfo());
        receiver_ = &receiver;
        if (receiver.StartSweepRx([this, &receiver, config, continuous](std::stop_token stop) {
            Run(receiver, config, continuous, stop);
        }))
            return true;
        receiver_ = nullptr;
        const auto error = receiver.GetRxError();
        Fail(error.empty() ? "Stop Live Spectrum before starting FFT Sweep." : error);
    }
    catch (const std::exception& error)
    {
        receiver_ = nullptr;
        Fail(error.what());
    }
    return false;
}

void SweepEngine::UpdateWindow(bool focused, bool minimized)
{
    const std::lock_guard lock(mutex_);
    if (window_.transitions && window_.focused == focused && window_.minimized == minimized) return;
    window_.focused = focused;
    window_.minimized = minimized;
    window_.changedUnixMs = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count();
    ++window_.transitions;
}

SweepWindowState SweepEngine::WindowState() const
{
    const std::lock_guard lock(mutex_);
    return window_;
}

void SweepEngine::RequestStop()
{
    if (receiver_)
        receiver_->RequestSweepStop();
}

void SweepEngine::StopAndJoin()
{
    if (receiver_)
        receiver_->StopSweepRx();
    receiver_ = nullptr;
}

bool SweepEngine::IsRunning() const
{
    return receiver_ && receiver_->IsSweepRxActive();
}

SweepProgress SweepEngine::Progress() const
{
    SweepProgress progress;
    {
        const std::lock_guard lock(mutex_);
        progress = progress_;
    }
    if (!receiver_)
        return progress;
    if (receiver_->IsSweepRxActive())
    {
        if (receiver_->GetRxState() == rx::State::Stopping)
            progress.status = "Releasing RX";
    }
    else
    {
        const auto issue = receiver_->GetSweepRxError();
        if (!issue.empty())
        {
            if (progress.failed)
                progress.status += " | RX: " + issue;
            else
                progress.status = issue;
            progress.failed = true;
        }
    }
    return progress;
}

std::shared_ptr<const SweepResult> SweepEngine::Result() const
{
    const std::lock_guard lock(mutex_);
    return result_;
}

SweepDiagnosticsSnapshot SweepEngine::Diagnostics() const
{
    const std::lock_guard lock(mutex_);
    return diagnostics_;
}

void SweepEngine::RecordPass(SweepTimingDiagnostics report, bool successful,
                             std::shared_ptr<const SweepResult> result, const SweepProgress& progress)
{
    std::uint64_t sleeps = 0;
    double sleepMs = 0;
    for (const auto& segment : report.segments)
    {
        sleeps += segment.sleeps;
        sleepMs += segment.sleepMs;
    }
    if (sleeps) report.sleepProbeMs = sleepMs / sleeps;
    report.windowEnd = WindowState();
    auto snapshot = std::make_shared<const SweepTimingDiagnostics>(std::move(report));
    const std::lock_guard lock(mutex_);
    if (diagnostics_.latest && diagnostics_.latest->config != snapshot->config)
        diagnostics_.successfulWallMs.clear();
    diagnostics_.latest = snapshot;
    if (!diagnostics_.first) diagnostics_.first = snapshot;
    if (snapshot->failed)
    {
        diagnostics_.lastFailure = snapshot;
        ++diagnostics_.failedPasses;
        if (snapshot->retrying) ++diagnostics_.retries;
    }
    if (successful)
    {
        if (snapshot->retrying) ++diagnostics_.recoveredPasses;
        diagnostics_.lastSuccess = snapshot;
        ++diagnostics_.successfulPasses;
        if (diagnostics_.successfulWallMs.size() == 100) diagnostics_.successfulWallMs.pop_front();
        diagnostics_.successfulWallMs.push_back(snapshot->total);
    }
    if (result) result_ = std::move(result);
    progress_ = progress;
}

void SweepEngine::SetProgress(const SweepProgress& progress)
{
    const std::lock_guard lock(mutex_);
    progress_ = progress;
}

void SweepEngine::Fail(const std::string& issue)
{
    const std::lock_guard lock(mutex_);
    progress_.status = issue;
    progress_.failed = true;
}

void SweepEngine::Run(USRPDevice& receiver, SweepConfig config, bool continuous, std::stop_token stop)
{
    SweepProgress progress{"Preparing sweep"};
    auto passStart = Clock::now();
    SweepTimingDiagnostics report;
    SweepTimer setup(&report.setup);
    SessionPolicy policy(config.capture);
    std::uint64_t session;
    {
        const std::lock_guard lock(mutex_);
        session = ++diagnostics_.session;
        diagnostics_.restoreStatus.clear();
    }
    const auto systemStatus = policy.Status();
    const auto initReport = [&] {
        report.config = config;
        report.fallbackActive = progress.fallbackActive;
        report.timerStatus = policy.TimerStatus();
        report.systemStatus = systemStatus;
        report.session = session;
        report.windowStart = WindowState();
    };
    initReport();
    bool pending = true;
    try
    {
        if (stop.stop_requested()) throw std::runtime_error("Sweep stopped");
        auto phaseStart = Clock::now();
        const auto info = receiver.ConfigureSweepRx(config.sampleRateHz, config.gainDb);
        double initialTuneSeconds = Elapsed(phaseStart);
        if (!stop.stop_requested())
        {
            std::vector<SweepFrequencyRange> ranges;
            ranges.reserve(info.frequency_ranges_mhz.size());
            for (const auto& range : info.frequency_ranges_mhz)
                ranges.push_back({range.min * 1e6, range.max * 1e6, range.step * 1e6});
            const double rate = info.settings.rate_hz;
            const auto plan = SweepPlanner::Plan(config, rate, info.rf_bandwidth_hz, ranges);
            phaseStart = Clock::now();
            MeasurementFFT fft(rate, config.rbwHz, plan.outputStepHz, config.overlap);
            std::vector<std::size_t> segmentSamples;
            segmentSamples.reserve(plan.segments.size());
            std::size_t maxSamples = 0;
            double elapsedCapture = 0;
            double allocatedSamples = 0;
            // Round cumulative boundaries so the pass is accurate to one IQ
            // sample even when individual segments have fractional durations.
            for (std::size_t i = 0; i < plan.segments.size(); ++i)
            {
                elapsedCapture += plan.segments[i].captureSeconds;
                const double boundary = i + 1 == plan.segments.size() ? config.captureSeconds : elapsedCapture;
                const double totalSamples = std::round(boundary * rate);
                const double samples = totalSamples - allocatedSamples;
                if (!std::isfinite(samples) || samples > static_cast<double>(maxSegmentSamples))
                    throw std::invalid_argument("IQ capture exceeds the 128 MiB limit per segment.");
                if (samples < static_cast<double>(fft.windowLength()))
                    throw std::invalid_argument("Sweep Time is too short for a full RBW window in each segment.");
                const auto count = static_cast<std::size_t>(samples);
                maxSamples = (std::max)(maxSamples, count);
                segmentSamples.push_back(count);
                allocatedSamples = totalSamples;
            }
            std::vector<Sample> iq(maxSamples);
            double initialProcessingSeconds = Elapsed(phaseStart);
            progress.totalSegments = plan.segments.size();
            progress.actualRateHz = rate;

            unsigned consecutiveRetries = 0;
            constexpr unsigned maxRetries = 2;
            setup.finish();
            do
            {
                pending = true;
                SweepResult pass;
                pass.config = config;
                pass.segmentCount = plan.segments.size();
                pass.actualRateHz = rate;
                pass.actualGainDb = info.settings.rx_gain_db;
                pass.enbwHz = fft.enbw();
                pass.rbwUndersampled = plan.rbwUndersampled;
                pass.tuneSeconds = initialTuneSeconds;
                pass.processingSeconds = initialProcessingSeconds;
                initialTuneSeconds = initialProcessingSeconds = 0;
                SpectrumStitcher stitcher(plan);
                progress.completedSegments = 0;
                bool retry = false;

                for (std::size_t i = 0; i < plan.segments.size(); ++i)
                {
                    if (stop.stop_requested())
                        break;
                    progress.status = "Tuning receiver";
                    progress.actualCenterHz = progress.loHz = 0;
                    SetProgress(progress);
                    phaseStart = Clock::now();
                    auto& segment = report.segments.emplace_back();
                    segment.requested = segmentSamples[i];
                    const auto tuned = receiver.TuneSweepRx(plan.segments[i].centerHz, stop, &segment);
                    pass.tuneSeconds += Elapsed(phaseStart);
                    if (!tuned || stop.stop_requested())
                        break;
                    if (!Positive(tuned->rate_hz) || tuned->rate_hz != rate)
                        throw std::runtime_error("UHD changed the actual sample rate during the sweep.");

                    progress.actualCenterHz = tuned->center_hz;
                    progress.loHz = tuned->lo_hz;
                    progress.actualRateHz = tuned->rate_hz;
                    progress.status = "Capturing IQ";
                    SetProgress(progress);
                    const auto count = segmentSamples[i];
                    const auto capture = std::span(iq).first(count);
                    phaseStart = Clock::now();
                    try
                    {
                        if (!receiver.CaptureSweepIQ(capture, stop, config.capture, &segment))
                            break;
                    }
                    catch (const rx::TransportError& error)
                    {
                        if (stop.stop_requested()) break;
                        if (!continuous || !config.capture.autoRecover) throw;
                        if (consecutiveRetries >= maxRetries)
                            throw std::runtime_error(std::string("RX retry limit reached: ") + error.what());
                        ++consecutiveRetries;
                        ++progress.retries;
                        progress.warning = error.what();
                        progress.status = "Discarded incomplete pass, restarting from segment 1";
                        if (config.capture.immediate && config.capture.fallbackToTimed && consecutiveRetries == 2)
                        {
                            // The failed report retains its original start mode.
                            // The final retry gets a fresh stitcher and a new timing series.
                            config.capture.immediate = false;
                            progress.fallbackActive = true;
                            progress.status = "Two Immediate failures, restarting with Timed Start";
                        }
                        report.status = progress.warning;
                        report.failed = true;
                        report.retrying = true;
                        report.total = sweepMs(passStart);
                        RecordPass(std::move(report), false, {}, progress);
                        pending = false;
                        retry = true;
                        break;
                    }
                    pass.captureWallSeconds += Elapsed(phaseStart);
                    pass.captureSeconds += static_cast<double>(count) / tuned->rate_hz;

                    progress.status = "Processing FFT";
                    SetProgress(progress);
                    phaseStart = Clock::now();
                    SweepTimer dsp(&segment.dsp);
                    const auto spectrum = fft.measure(capture, config.detector, stop);
                    dsp.finish();
                    report.fftCount += spectrum.fftCount;
                    if (stop.stop_requested())
                        break;
                    if (spectrum.fftCount == 0)
                        throw std::runtime_error("The capture contains no complete FFT windows.");
                    SweepTimer stitching(&segment.stitch);
                    stitcher.AddSegment(tuned->center_hz, tuned->rate_hz, tuned->rf_bandwidth_hz,
                                        spectrum.power, tuned->lo_hz);
                    stitching.finish();
                    pass.fftCount += spectrum.fftCount;
                    pass.processingSeconds += Elapsed(phaseStart);
                    ++progress.completedSegments;
                }

                if (stop.stop_requested())
                    break;
                if (retry)
                {
                    report = {};
                    initReport();
                    passStart = Clock::now();
                    continue;
                }
                if (progress.completedSegments != progress.totalSegments)
                    throw std::runtime_error("The frequency sweep did not complete.");

                phaseStart = Clock::now();
                pass.points = stitcher.Points();
                const auto valid = std::ranges::count_if(pass.points, [](const auto& point) { return point.valid; });
                const auto missing = pass.points.size() - static_cast<std::size_t>(valid);
                if (missing)
                    throw std::runtime_error("Sweep rejected: " + std::to_string(missing) + " invalid points");
                pass.status = "Sweep complete";
                report.retrying = consecutiveRetries != 0;
                consecutiveRetries = 0;
                pass.processingSeconds += Elapsed(phaseStart);
                report.finalize = Elapsed(phaseStart) * 1000;
                pass.totalSeconds = Elapsed(passStart);
                report.total = pass.totalSeconds * 1000;
                report.status = pass.status;
                progress.status = pass.status;
                RecordPass(std::move(report), true, std::make_shared<const SweepResult>(std::move(pass)), progress);
                pending = false;
                report = {};
                initReport();
                passStart = Clock::now();
            } while (continuous && !stop.stop_requested());
        }
        if (stop.stop_requested()) progress.status = "Sweep stopped";
    }
    catch (const std::exception& error)
    {
        progress.failed = !stop.stop_requested();
        progress.status = progress.failed ? error.what() : "Sweep stopped";
    }
    if (pending)
    {
        setup.finish();
        report.total = sweepMs(passStart);
        report.status = progress.status;
        report.failed = progress.failed;
        RecordPass(std::move(report), false, {}, progress);
    }
    else if (stop.stop_requested())
        SetProgress(progress);
    policy.Restore();
    const std::lock_guard lock(mutex_);
    diagnostics_.restoreStatus = policy.RestoreStatus();
}
