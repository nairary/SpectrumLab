#include "USRPDevice.h"
#include "SpectrumDisplay.h"
#include <uhd/utils/thread.hpp>
#include <algorithm>
#include <cmath>
#include <exception>
#include <iomanip>
#include <sstream>
#include <stdexcept>

namespace {

using namespace std::chrono_literals;

bool validRate(double rate) { return std::isfinite(rate) && rate > 0; }

bool sameRate(double a, double b)
{
    return std::abs(a - b) <= (std::max)(1e-3, a * 1e-9);
}

USRPDevice::ControlRange controlRange(auto query, double scale, USRPDevice::ControlRange fallback,
                                    bool use_ubx_limits)
{
    try
    {
        const auto range = query();
        double min = range.start() * scale;
        double max = range.stop() * scale;
        if (use_ubx_limits)
        {
            min = (std::max)(min, fallback.min);
            max = (std::min)(max, fallback.max);
        }
        if (std::isfinite(min) && std::isfinite(max) && min <= max)
            return {min, max, range.step() * scale};
    }
    catch (const std::exception&)
    {
        // Range metadata is optional. Tuning and readback use the existing UHD path.
    }
    return fallback;
}

std::vector<USRPDevice::ControlRange> frontendRanges(uhd::usrp::multi_usrp& device, size_t channel, bool ubx)
{
    std::vector<USRPDevice::ControlRange> result;
    try
    {
        for (const auto& range : device.get_fe_rx_freq_range(channel))
        {
            double min = range.start(), max = range.stop();
            const double step = range.step();
            if (ubx)
            {
                min = (std::max)(min, 10e6);
                max = (std::min)(max, 6e9);
                if (step > 0 && min > range.start())
                    min = range.start() + std::ceil((min - range.start()) / step) * step;
            }
            if (std::isfinite(min) && std::isfinite(max) && std::isfinite(step) && min <= max && step >= 0)
                result.push_back({min / 1e6, max / 1e6, step / 1e6});
        }
    }
    catch (const std::exception&) {} // Sweep refuses to plan without UHD frequency bounds.
    return result;
}

std::vector<double> availableRates(uhd::usrp::multi_usrp& device, size_t channel, double current, double clock)
{
    std::vector<double> rates;
    try
    {
        for (const auto& range : device.get_rx_rates(channel))
        {
            const double first = range.start(), last = range.stop(), step = range.step();
            if (!validRate(first) || !validRate(last) || first > last || !std::isfinite(step) || step < 0)
                continue;
            rates.push_back(first);
            if (step == 0)
            {
                // A zero-step range is continuous (or a single discrete rate).
                for (const int decimation : {1024, 200, 60, 40, 20, 10, 5, 4, 3, 2, 1})
                {
                    const double candidate = clock / decimation;
                    if (candidate > first && candidate < last)
                        rates.push_back(candidate);
                }
                rates.push_back(last);
            }
            else
            {
                // UHD X310 enumerates rates. Bound the menu size if another
                // radio reports a large stepped range.
                const double steps = std::floor((last - first) / step + 1e-9);
                const double stride = (std::max)(1.0, std::ceil(steps / 1024));
                for (double i = stride; i < steps; i += stride)
                    rates.push_back(first + i * step);
                rates.push_back(first + steps * step);
            }
        }
    }
    catch (const std::exception&) {} // The current UHD readback remains a confirmed rate.
    if (validRate(current))
        rates.push_back(current);
    std::sort(rates.begin(), rates.end());
    rates.erase(std::unique(rates.begin(), rates.end(), sameRate), rates.end());
    return rates;
}

double frontendBandwidth(uhd::usrp::multi_usrp& device, size_t channel, const std::string& subdevice)
{
    try
    {
        const double bandwidth = device.get_rx_bandwidth(channel);
        if (validRate(bandwidth))
            return subdevice.find("UBX") == std::string::npos ? bandwidth : (std::min)(bandwidth, 160e6);
    }
    catch (const std::exception&) {} // Sweep needs a usable bandwidth readback.
    return 0;
}

void issueRxCommand(uhd::rx_streamer& stream, const uhd::stream_cmd_t& command, const char* name,
                    uint64_t generation, double* command_ms = nullptr)
{
    std::osyncstream line(std::clog);
    line << "[RX] UHD " << name << " gen " << generation;
    if (command.stream_now)
        line << " immediate";
    else
        line << " timed at device " << std::fixed << std::setprecision(6) << command.time_spec.get_real_secs() << " s";
    line << '\n';
    line.emit();
    try
    {
        SweepTimer timer(command_ms);
        stream.issue_stream_cmd(command);
    }
    catch (const std::exception& e)
    {
        throw rx::TransportError(std::string("UHD ") + name + " gen " + std::to_string(generation) + " | " + e.what());
    }
}

// Payload only. Measure gaps at the actual UHD boundary, including the time
// spent validating the previous block, and retain maxima if recv throws.
struct PayloadTiming
{
    SweepSegmentDiagnostics& stats;
    SweepClock::time_point lastReturn{};

    void finish(SweepClock::time_point entry)
    {
        const auto exit = SweepClock::now();
        if (stats.reads > 1)
            stats.maxRecvGapMs = (std::max)(stats.maxRecvGapMs, sweepMs(lastReturn, entry));
        stats.maxRecvMs = (std::max)(stats.maxRecvMs, sweepMs(entry, exit));
        stats.recv += sweepMs(entry, exit);
        lastReturn = exit;
    }
};

rx::Read readUhd(uhd::rx_streamer& stream, std::span<std::complex<int16_t>> buffer, double timeout,
                 uhd::rx_metadata_t& metadata, double* drain_ms = nullptr, PayloadTiming* payload = nullptr)
{
    rx::Read read;
    SweepTimer drainTimer(drain_ms);
    const auto entry = payload ? SweepClock::now() : SweepClock::time_point{};
    try { read.count = stream.recv(buffer.data(), buffer.size(), metadata, timeout); }
    catch (const std::exception& e)
    {
        if (payload) payload->finish(entry);
        throw rx::TransportError(std::string("UHD recv | ") + e.what());
    }
    if (payload) payload->finish(entry);
    drainTimer.finish();
    read.out_of_sequence = metadata.out_of_sequence;
    read.end_of_burst = metadata.end_of_burst;
    using Code = uhd::rx_metadata_t;
    switch (metadata.error_code)
    {
    case Code::ERROR_CODE_NONE: break;
    case Code::ERROR_CODE_TIMEOUT: read.error = rx::Error::Timeout; break;
    case Code::ERROR_CODE_OVERFLOW: read.error = rx::Error::Overflow; break;
    default: read.error = rx::Error::Fatal; break;
    }
    if (read.error != rx::Error::None || read.out_of_sequence)
        read.detail = metadata.strerror();
    return read;
}

void drainUhd(uhd::rx_streamer& stream, std::span<std::complex<int16_t>> scratch,
              SweepCaptureSettings settings, SweepSegmentDiagnostics* stats)
{
    if (stats) ++stats->drains;
    rx::Statistics drain_stats;
    std::string residual_error;
    rx::drain([&] {
        uhd::rx_metadata_t metadata;
        if (stats) ++stats->drainReads;
        auto read = readUhd(stream, scratch, settings.drainMs / 1000.0, metadata, stats ? &stats->drainRecv : nullptr);
        if (stats)
        {
            stats->drainDiscarded += read.count;
            stats->drainOverflow += read.error == rx::Error::Overflow;
            stats->drainSequence += read.out_of_sequence;
            stats->drainTimeouts += read.error == rx::Error::Timeout;
            stats->late += metadata.error_code == uhd::rx_metadata_t::ERROR_CODE_LATE_COMMAND;
        }
        drain_stats.observe(read);
        if (read.error != rx::Error::Timeout && !read.detail.empty())
            residual_error = read.detail;
        return read;
    }, 750ms, settings.quietReads);
    if (drain_stats.samples || !residual_error.empty())
        std::osyncstream(std::clog) << "[RX] Drained " << drain_stats.samples << " residual samples | "
            << drain_stats.overflows << " overruns | " << drain_stats.sequence_errors << " sequence errors"
            << (residual_error.empty() ? "" : " | last residual error ") << residual_error << '\n';
}

void finishCommands(rx::StreamCommands& commands, uhd::rx_streamer& stream,
                    std::span<std::complex<int16_t>> scratch, uint64_t generation,
                    SweepCaptureSettings settings, SweepSegmentDiagnostics* stats)
{
    commands.quiesce([&] {
        // X310 radio_rx_core handles immediate STOP outside the command FIFO.
        // It cancels a timed command that is waiting as well as an active burst.
        uhd::stream_cmd_t stop(uhd::stream_cmd_t::STREAM_MODE_STOP_CONTINUOUS);
        stop.stream_now = true;
        issueRxCommand(stream, stop, "STOP_CONTINUOUS", generation, stats ? &stats->stop : nullptr);
    }, [&] {
        SweepTimer timer(stats ? &stats->postDrain : nullptr);
        drainUhd(stream, scratch, settings, stats);
    });
}

}

USRPDevice::USRPDevice(const std::string& device_args)
    : device_address_(device_args), buffer_(DEFAULT_FFT_SIZE),
      fft_processor_(std::make_unique<RealTimeFFT>(DEFAULT_FFT_SIZE)), requested_fft_size_(DEFAULT_FFT_SIZE)
{
    if (!device_address_.has_key("type"))
        device_address_["type"] = "x300";
    info_.settings = {1000e6, 20e6, 30, 0, {}};
    OpenDevice();
    manual_controls_ = true;
}

USRPDevice::~USRPDevice()
{
    StopStream();
}

USRPDevice::ReceiverInfo USRPDevice::GetReceiverInfo() const
{
    std::lock_guard lock(info_mutex_);
    return info_;
}

void USRPDevice::PublishInfo(ReceiverInfo info)
{
    std::lock_guard lock(info_mutex_);
    info_ = std::move(info);
}

USRPDevice::ReceiverInfo USRPDevice::ReadReceiverInfo(size_t channel)
{
    const auto metadata = usrp_device_->get_usrp_rx_info(channel);
    ReceiverInfo info{{usrp_device_->get_rx_freq(channel), usrp_device_->get_rx_rate(channel),
             usrp_device_->get_rx_gain(channel), channel, usrp_device_->get_rx_antenna(channel)},
            usrp_device_->get_rx_num_channels(), usrp_device_->get_rx_antennas(channel),
            metadata.get("mboard_id", "USRP"), metadata.get("mboard_serial", ""),
            metadata.get("rx_subdev_name", ""), usrp_device_->get_master_clock_rate(),
            {10, 6000}, {0, 31.5}, {}, {}, 0};
    const bool ubx = info.subdevice.find("UBX") != std::string::npos;
    info.frequency_mhz = controlRange([&] { return usrp_device_->get_rx_freq_range(channel); },
                                      1e-6, info.frequency_mhz, ubx);
    info.gain_db = controlRange([&] { return usrp_device_->get_rx_gain_range(channel); },
                                1, info.gain_db, ubx);
    info.frequency_ranges_mhz = frontendRanges(*usrp_device_, channel, ubx);
    info.sample_rates_hz = availableRates(*usrp_device_, channel, info.settings.rate_hz, info.master_clock_hz);
    info.rf_bandwidth_hz = frontendBandwidth(*usrp_device_, channel, info.subdevice);
    return info;
}

void USRPDevice::ApplySettings(const rx::Settings& settings)
{
    const auto channel = settings.channel;
    if (channel >= usrp_device_->get_rx_num_channels())
        throw std::runtime_error("Selected UHD RX channel is unavailable");
    usrp_device_->set_rx_rate(settings.rate_hz, channel);
    usrp_device_->set_rx_freq(settings.frequency_hz, channel);
    usrp_device_->set_rx_gain(settings.rx_gain_db, channel);
    if (!settings.antenna.empty())
        usrp_device_->set_rx_antenna(settings.antenna, channel);
    PublishInfo(ReadReceiverInfo(channel));
}

void USRPDevice::OpenDevice(const rx::Settings* desired)
{
    const auto requested = desired ? *desired : GetReceiverInfo().settings;
    usrp_device_ = uhd::usrp::multi_usrp::make(device_address_);
    ApplySettings(requested);
    const auto info = GetReceiverInfo();
    if (!info.serial.empty() && info.serial != "n/a")
        device_address_["serial"] = info.serial;
    reopen_required_ = false;
    std::osyncstream(std::clog) << "[RX] " << info.model << " serial " << info.serial
        << " | " << info.subdevice << " | RX " << info.settings.channel << " " << info.settings.antenna << '\n';
}

void USRPDevice::AllowManualControls(bool allowed)
{
    std::lock_guard lock(rx_control_mutex_);
    manual_controls_ = allowed;
}

bool USRPDevice::CanAdjustRx() const
{
    const auto state = GetRxState();
    return manual_controls_ && (state == rx::State::Idle || state == rx::State::SpectrumReceiving);
}

void USRPDevice::CreateStream(int recvBufferMiB)
{
    if (reopen_required_ || !usrp_device_)
        ReopenDevice();
    if (rx_stream_)
        throw std::logic_error("Previous UHD streamer still owns the RX path");
    uhd::stream_args_t args("sc16", "sc16");
    args.channels = {GetReceiverInfo().settings.channel};
    if (recvBufferMiB)
        args.args["recv_buff_size"] = std::to_string(recvBufferMiB * 1024 * 1024);
    rx_stream_ = usrp_device_->get_rx_stream(args);
    previous_last_tick_.reset();
    std::osyncstream(std::clog) << "[RX] Created RX streamer gen " << ++streamer_generation_ << '\n';
}

void USRPDevice::CloseStream(SweepCaptureSettings settings, SweepSegmentDiagnostics* stats)
{
    reusable_burst_complete_ = false;
    previous_last_tick_.reset();
    if (!rx_stream_) return;
    finishCommands(commands_, *rx_stream_, buffer_, streamer_generation_, settings, stats);
    SweepTimer timer(stats ? &stats->destroy : nullptr);
    rx_stream_.reset();
    timer.finish();
    continuous_start_.reset();
    std::osyncstream(std::clog) << "[RX] Released RX streamer gen " << streamer_generation_ << '\n';
}

void USRPDevice::ReopenDevice(const rx::Settings* desired)
{
    reopen_required_ = true;
    previous_last_tick_.reset();
    try { CloseStream(); }
    catch (const std::exception& e)
    {
        std::osyncstream(std::clog) << "[RX] Could not quiesce old transport before reopening: " << e.what() << '\n';
        rx_stream_.reset();
    }
    commands_ = {};
    continuous_start_.reset();
    usrp_device_.reset();
    OpenDevice(desired);
}

void USRPDevice::RepairTransport(rx::Repair repair)
{
    AllowManualControls(false);
    if (repair == rx::Repair::Device) ReopenDevice();
    else CloseStream();
    CreateStream();
}

void USRPDevice::StartContinuous()
{
    const auto settings = GetReceiverInfo().settings;
    std::osyncstream(std::clog) << std::fixed << std::setprecision(3) << "[RX] Actual "
        << settings.frequency_hz / 1e6 << " MHz | " << settings.rate_hz / 1e6
        << " MS/s | " << settings.rx_gain_db << " dB | RX " << settings.channel << " " << settings.antenna << '\n';
    uhd::stream_cmd_t command(uhd::stream_cmd_t::STREAM_MODE_START_CONTINUOUS);
    command.stream_now = false;
    command.time_spec = usrp_device_->get_time_now() + uhd::time_spec_t(0.05);
    continuous_start_ = command.time_spec;
    commands_.begin();
    issueRxCommand(*rx_stream_, command, "START_CONTINUOUS", streamer_generation_);
    AllowManualControls(true);
}

bool USRPDevice::StartStream()
{
    return lifecycle_.start([this](std::stop_token stop) {
        AllowManualControls(false);
        if (stop.stop_requested()) return;
        PrepareFFT();
        rx::Statistics stats;
        rx::RecoveryBudget recovery;
        const auto publish = [&] {
            std::lock_guard lock(stats_mutex_);
            latest_stats_ = stats;
        };
        publish();
        try
        {
            while (!stop.stop_requested())
            {
                try
                {
                    if (!rx_stream_) CreateStream();
                    StartContinuous();
                }
                catch (const std::exception& e)
                {
                    recovery.recover(stop, e.what(), [this](auto repair) { RepairTransport(repair); });
                    continue;
                }
                try
                {
                    GetUSRPData(stop, stats);
                    break;
                }
                catch (const rx::TransportError& e)
                {
                    lifecycle_.spectrumRecovering();
                    recording_.finish("UHD RX interrupted");
                    publish();
                    recovery.recover(stop, e.what(), [this](auto repair) { RepairTransport(repair); });
                }
            }
        }
        catch (...)
        {
            reopen_required_ = true;
            publish();
            throw;
        }
        publish();
        std::osyncstream log(std::clog);
        log << "[RX] Spectrum totals | ";
        stats.summary(log);
        log << '\n';
    }, [this] { QuiesceRx(); });
}

void USRPDevice::StopStream()
{
    lifecycle_.stopAndJoin();
}

bool USRPDevice::StartSweepRx(rx::Lifecycle::Work work)
{
    return lifecycle_.start([this, work = std::move(work)](std::stop_token stop) {
        {
            std::lock_guard lock(rx_control_mutex_);
            manual_controls_ = false;
            sweep_owner_ = std::this_thread::get_id();
        }
        sweep_restore_ = GetReceiverInfo().settings;
        work(stop);
    }, [this] { QuiesceRx(); }, rx::Mode::Sweep);
}

void USRPDevice::CheckSweepOwner()
{
    std::lock_guard lock(rx_control_mutex_);
    if (sweep_owner_ != std::this_thread::get_id())
        throw std::logic_error("Sweep controls require the active RX owner");
}

USRPDevice::ReceiverInfo USRPDevice::ConfigureSweepRx(double rate_hz, double gain_db)
{
    CheckSweepOwner();
    if (!validRate(rate_hz) || !std::isfinite(gain_db))
        throw std::invalid_argument("Invalid Sweep RX gain or sampling rate");
    if (reopen_required_ || !usrp_device_)
        ReopenDevice(&*sweep_restore_);
    const auto before = GetReceiverInfo();
    const auto rate = std::ranges::find_if(before.sample_rates_hz,
        [rate_hz](double candidate) { return sameRate(candidate, rate_hz); });
    if (rate == before.sample_rates_hz.end() || gain_db < before.gain_db.min || gain_db > before.gain_db.max)
        throw std::invalid_argument("Sweep RX gain or sampling rate is outside supported UHD settings");
    CloseStream();
    previous_last_tick_.reset();
    sweep_tuned_ = false;
    const auto channel = before.settings.channel;
    usrp_device_->set_rx_rate(*rate, channel);
    usrp_device_->set_rx_gain(gain_db, channel);
    auto info = ReadReceiverInfo(channel);
    if (!validRate(info.settings.rate_hz) || !std::isfinite(info.settings.rx_gain_db))
        throw std::runtime_error("Invalid Sweep RX rate or gain reported by UHD");
    PublishInfo(info);
    return info;
}

std::optional<USRPDevice::SweepTune> USRPDevice::TuneSweepRx(double center_hz, std::stop_token stop,
                                                            SweepSegmentDiagnostics* stats)
{
    CheckSweepOwner();
    sweep_tuned_ = false;
    if (stop.stop_requested()) return std::nullopt;
    if (!validRate(center_hz))
        throw std::invalid_argument("Invalid Sweep tuning frequency");

    if (!reusable_burst_complete_) CloseStream();
    auto info = GetReceiverInfo();
    const auto channel = info.settings.channel;
    const double center_mhz = center_hz / 1e6;
    if (!std::ranges::any_of(info.frequency_ranges_mhz, [center_mhz](ControlRange range) {
        return center_mhz >= range.min && center_mhz <= range.max;
    }))
        throw std::invalid_argument("Sweep tune is outside the UHD frontend range");

    SweepTimer tune(stats ? &stats->tune : nullptr);
    const auto tuned = usrp_device_->set_rx_freq(center_hz, channel);
    info.settings.frequency_hz = usrp_device_->get_rx_freq(channel);
    info.settings.rate_hz = usrp_device_->get_rx_rate(channel);
    info.rf_bandwidth_hz = frontendBandwidth(*usrp_device_, channel, info.subdevice);
    const SweepTune result{info.settings.frequency_hz, tuned.actual_rf_freq, info.settings.rate_hz,
                           info.rf_bandwidth_hz};
    tune.finish();
    if (stats)
    {
        stats->centerHz = result.center_hz;
        stats->loHz = result.lo_hz;
        stats->rateHz = result.rate_hz;
    }
    PublishInfo(std::move(info));
    if (!validRate(result.center_hz) || !validRate(result.lo_hz) || !validRate(result.rate_hz) ||
        !validRate(result.rf_bandwidth_hz))
        throw std::runtime_error("Invalid Sweep tuning or bandwidth readback from UHD");

    SweepTimer lock(stats ? &stats->lock : nullptr);
    const auto sensors = usrp_device_->get_rx_sensor_names(channel);
    const bool has_lo_sensor = std::ranges::find(sensors, "lo_locked") != sensors.end();
    if (has_lo_sensor)
    {
        const auto deadline = std::chrono::steady_clock::now() + 250ms;
        while (!stop.stop_requested() && !usrp_device_->get_rx_sensor("lo_locked", channel).to_bool())
        {
            if (std::chrono::steady_clock::now() >= deadline)
                throw std::runtime_error("UHD lo_locked did not assert within 250 ms");
            std::this_thread::sleep_for(5ms);
        }
    }
    // Allow RF transients to settle. If there is no sensor use a conservative
    // fixed wait, followed by the device-timed lead in CaptureSweepIQ.
    lock.finish();
    SweepTimer settleTime(stats ? &stats->settle : nullptr);
    const auto settle = std::chrono::steady_clock::now() + (has_lo_sensor ? 5ms : 25ms);
    while (!stop.stop_requested() && std::chrono::steady_clock::now() < settle)
    {
        SweepTimer sleep(stats ? &stats->sleepMs : nullptr);
        std::this_thread::sleep_for(1ms);
        sleep.finish();
        if (stats) ++stats->sleeps;
    }
    if (stop.stop_requested()) return std::nullopt;
    sweep_tuned_ = true;
    return result;
}

bool USRPDevice::CaptureSweepIQ(std::span<std::complex<int16_t>> destination, std::stop_token stop,
                                SweepCaptureSettings settings, SweepSegmentDiagnostics* diagnostics)
{
    CheckSweepOwner();
    if (!settings.valid()) throw std::invalid_argument("Invalid sweep capture settings");
    SweepSegmentDiagnostics local;
    auto& stats = diagnostics ? *diagnostics : local;
    if (stats.reads || stats.accepted || stats.finalEob || stats.capture)
        throw std::logic_error("Each burst requires a fresh segment diagnostics record");
    SweepTimer capture(&stats.capture);
    stats.requested = destination.size();
    if (stop.stop_requested()) return false;
    if (!sweep_tuned_ || destination.empty())
        throw std::logic_error("A Sweep capture needs a settled tune and a nonempty IQ buffer");
    sweep_tuned_ = false;
    std::exception_ptr failure;
    try
    {
        const bool reused = settings.reuse && reusable_burst_complete_;
        if (reused)
            ++stats.reuses;
        else
        {
            CloseStream();
            SweepTimer create(&stats.create);
            CreateStream(settings.recvBufferMiB);
        }
        reusable_burst_complete_ = false;
        ReceiveSweepBurst(destination, stop, settings, reused, stats);
    }
    catch (...) { failure = std::current_exception(); }

    // Keep cleanup on the RX owner, including partial bursts and pending START.
    // If quiescence cannot be proved, lifecycle recovery reopens the device.
    const bool confirmed = !failure && !stop.stop_requested() && stats.finalEob && stats.accepted == destination.size();
    if (confirmed && settings.reuse && !stats.drainOverflow && !stats.drainSequence && !stats.late)
    {
        commands_.completeFiniteBurst();
        reusable_burst_complete_ = true;
        ++stats.fast;
        stats.allRecv = stats.recv + stats.drainRecv;
        return true;
    }
    if (rx_stream_) ++stats.cleanup;
    if (!confirmed) ++stats.recovery;
    try { CloseStream(settings, &stats); }
    catch (...)
    {
        cleanup_failed_ = true;
        if (!failure && !stop.stop_requested()) failure = std::current_exception();
    }
    stats.allRecv = stats.recv + stats.drainRecv;
    // A failed STOP/drain must reach lifecycle recovery before any new START.
    if (cleanup_failed_ && !stop.stop_requested())
        throw rx::RecoveryFailed("Sweep cleanup failed, reopening RX before releasing the session");
    if (failure) std::rethrow_exception(failure);
    return !stop.stop_requested();
}

void USRPDevice::ReceiveSweepBurst(std::span<std::complex<int16_t>> destination, std::stop_token stop,
                                  SweepCaptureSettings settings, bool reused, SweepSegmentDiagnostics& stats)
{
    const auto info = GetReceiverInfo();
    const double rate = info.settings.rate_hz;
    stats.masterClockHz = info.master_clock_hz;
    stats.generation = streamer_generation_;
    stats.immediateStart = settings.immediate;
    stats.reusedStream = reused;
    const double ratio = info.master_clock_hz / rate;
    const bool integerRatio = std::isfinite(ratio) && ratio >= 1 && ratio == std::round(ratio);
    if (!reused)
    {
        SweepTimer preDrain(&stats.preDrain);
        drainUhd(*rx_stream_, buffer_, settings, &stats);
    }
    if (stop.stop_requested()) return;
    uhd::stream_cmd_t command(uhd::stream_cmd_t::STREAM_MODE_NUM_SAMPS_AND_DONE);
    command.num_samps = destination.size();
    command.stream_now = settings.immediate;
    int64_t start_tick = 0;
    if (settings.immediate)
        ++stats.immediate;
    else
    {
        ++stats.timed;
        SweepTimer hwClock(&stats.hwClock);
        const auto now = usrp_device_->get_time_now();
        hwClock.finish();
        start_tick = (now + uhd::time_spec_t(settings.leadMs / 1000.0)).to_ticks(rate);
        command.time_spec = uhd::time_spec_t::from_ticks(start_tick, rate);
    }
    commands_.begin();
    issueRxCommand(*rx_stream_, command, "SWEEP_NUM_SAMPS_AND_DONE", streamer_generation_, &stats.start);
    const auto issued = SweepClock::now();
    SweepClock::time_point firstAccepted;
    rx::Continuity continuity;
    rx::Integrity integrity;
    const auto fresh_deadline = issued + 750ms;
    PayloadTiming payload{stats};
    std::optional<SweepBlockMetadata> previous;
    std::optional<int64_t> expected;
    uhd::time_spec_t origin;
    int64_t anchor = 0;
    const auto block_limit = static_cast<size_t>(std::clamp(rate * 0.02, 1.0, 64.0 * 1024));
    while (stats.accepted < destination.size())
    {
        if (stop.stop_requested()) return;
        auto remaining = destination.subspan(stats.accepted);
        auto output = remaining.first((std::min)(remaining.size(), block_limit));
        uhd::rx_metadata_t metadata;
        ++stats.reads;
        auto read = readUhd(*rx_stream_, output, stats.accepted ? 0.05 : 0.1, metadata, nullptr, &payload);
        const auto arrived = payload.lastReturn;
        if (metadata.has_time_spec) read.first_sample = metadata.time_spec.to_ticks(rate);
        const auto& time = metadata.time_spec;
        const SweepBlockMetadata block{metadata.has_time_spec, metadata.start_of_burst, metadata.end_of_burst,
            metadata.more_fragments, metadata.fragment_offset, static_cast<int>(metadata.error_code),
            time.get_real_secs(), read.first_sample, previous_last_tick_, time.get_full_secs(), time.get_frac_secs(),
            metadata.has_time_spec && validRate(info.master_clock_hz)
                ? std::optional<int64_t>(time.to_ticks(info.master_clock_hz)) : std::nullopt,
            read.count, read.out_of_sequence};
        if (!stats.firstRead) stats.firstRead = block;
        if (read.count && !stats.received) stats.firstReceived = sweepMs(issued, arrived);
        stats.received += read.count;
        stats.timeouts += read.error == rx::Error::Timeout;
        stats.overflows += read.error == rx::Error::Overflow;
        stats.sequenceErrors += read.out_of_sequence;
        stats.late += metadata.error_code == uhd::rx_metadata_t::ERROR_CODE_LATE_COMMAND;
        stats.eob += read.end_of_burst;
        if (stop.stop_requested()) return;
        SweepTimer check(&stats.continuity);
        std::optional<double> difference;
        auto actual = read.first_sample;
        if (expected && actual)
            difference = static_cast<double>(static_cast<long double>(*actual) - *expected);
        const auto acceptedBefore = stats.accepted;
        const auto reject = [&](const std::string& reason) -> rx::TransportError {
            stats.rejectedBoundary = SweepBoundary{previous, block, acceptedBefore, expected, actual, difference, reason};
            return rx::TransportError("UHD Sweep IQ rejected: " + reason);
        };
        if (read.out_of_sequence) throw reject("out-of-sequence: " + read.detail);
        if (read.error == rx::Error::Overflow) throw reject("overflow: " + read.detail);
        if (read.error != rx::Error::None) throw reject(read.detail);
        if (!read.count || read.count > output.size()) throw reject("invalid sample count");
        if (!read.first_sample) throw reject("missing timestamp");
        if (settings.immediate)
        {
            // UHD 4.10 rx_streamer_zero_copy explicitly sets SOB=false. The first
            // packet must follow either a fresh drain or an exact, confirmed EOB.
            if (!stats.accepted && metadata.fragment_offset != 0)
                throw reject("Immediate burst: first block starts inside a packet");
            if (stats.accepted && metadata.start_of_burst && metadata.fragment_offset == 0)
                throw reject("Immediate burst: unexpected second SOB");
            if (!stats.accepted && reused)
            {
                if (!previous_last_tick_)
                    throw reject("Immediate burst: previous EOB timestamp unavailable");
                if (*read.first_sample <= *previous_last_tick_)
                {
                    expected = *previous_last_tick_ + 1;
                    difference = static_cast<double>(static_cast<long double>(*actual) - *expected);
                    ++stats.discontinuities;
                    throw reject("Immediate burst: timestamp overlaps previous burst or device clock reset");
                }
            }
        }
        else if (!stats.accepted)
        {
            const auto before = read.count;
            const bool fresh = rx::admitFirstBlock(read, output, start_tick);
            stats.stale += before - read.count;
            if (!fresh)
            {
                if (SweepClock::now() >= fresh_deadline)
                    throw reject("stale IQ after timed start");
                continue;
            }
            if (*read.first_sample > start_tick + 1)
            {
                expected = start_tick;
                difference = static_cast<double>(*actual - start_tick);
                ++stats.discontinuities;
                throw reject("missing samples at timed start");
            }
        }
        if (!stats.accepted)
        {
            origin = time;
            anchor = *read.first_sample;
        }
        else if (settings.immediate)
        {
            // Absolute timestamps at half an IQ period can round in opposite
            // directions. Subtract the split UHD time before converting to ticks.
            const auto elapsed = time - origin;
            const auto relative = elapsed.to_ticks(rate);
            difference = static_cast<double>(relative) - static_cast<double>(stats.accepted);
            if (integerRatio)
            {
                // A one-master-tick phase change must also fail even if rounding
                // the elapsed time to IQ ticks would hide it.
                const auto ticks = elapsed.to_ticks(info.master_clock_hz);
                difference = (static_cast<double>(ticks) - stats.accepted * ratio) / ratio;
            }
            if ((relative > 0 && anchor > (std::numeric_limits<int64_t>::max)() - relative) ||
                (relative < 0 && anchor < (std::numeric_limits<int64_t>::min)() - relative))
                throw reject("timestamp outside IQ tick range");
            actual = anchor + relative;
            read.first_sample = actual;
        }
        if (continuity.observe(read, output.size(), integrity) || difference.value_or(0) != 0)
        {
            ++stats.discontinuities;
            throw reject(difference.value_or(0) < 0 ? "data discontinuity: timestamp rewind" :
                                                       "data discontinuity: timestamp jump");
        }
        if (settings.immediate && previous &&
            static_cast<std::uint64_t>(*block.firstSample) - static_cast<std::uint64_t>(*previous->firstSample) != previous->count)
        {
            ++stats.roundingDifferences;
            if (!stats.roundingBoundary)
                stats.roundingBoundary = SweepBoundary{previous, block, stats.accepted, expected, actual, difference,
                                                       "Absolute IQ rounding differs, burst-relative grid continuous"};
        }
        if (!stats.accepted)
        {
            stats.firstAdmitted = block;
            firstAccepted = arrived;
            stats.firstAccepted = sweepMs(issued, arrived);
        }
        if (*read.first_sample > (std::numeric_limits<int64_t>::max)() - static_cast<int64_t>(read.count))
            throw reject("invalid IQ timestamp");
        const auto next = *read.first_sample + static_cast<int64_t>(read.count);
        stats.accepted += read.count;
        stats.acceptedSpan = sweepMs(firstAccepted, arrived);
        if (read.end_of_burst)
        {
            if (stats.accepted != destination.size())
                throw reject("incomplete burst");
            previous_last_tick_ = next - 1;
            stats.finalEob = 1;
        }
        else if ((settings.immediate || settings.reuse) && stats.accepted == destination.size())
            throw reject("Finite burst: missing final EOB");
        expected = next;
        previous = block;
    }
}

rx::Statistics USRPDevice::GetRxStatistics() const
{
    std::lock_guard lock(stats_mutex_);
    return latest_stats_;
}

bool USRPDevice::TakeSpectrumFrame(std::vector<float>& output, rx::Settings& settings)
{
    std::lock_guard lock(spectrum_mutex_);
    if (GetSpectrumState() != rx::SpectrumState::Live || !spectrum_ready_) return false;
    output.swap(spectrum_frame_);
    settings = spectrum_frame_settings_;
    spectrum_ready_ = false;
    return true;
}

void USRPDevice::QuiesceRx()
{
    {
        std::lock_guard lock(rx_control_mutex_);
        manual_controls_ = false;
        sweep_owner_ = {};
    }
    sweep_tuned_ = false;
    recording_.finish("RX stopped or reconfigured");
    try
    {
        if (sweep_restore_)
        {
            try
            {
                if (cleanup_failed_ || reopen_required_)
                    ReopenDevice(&*sweep_restore_);
                else
                {
                    CloseStream();
                    ApplySettings(*sweep_restore_);
                }
            }
            catch (const std::exception& e)
            {
                std::osyncstream(std::clog) << "[RX] Could not restore Live settings: " << e.what() << '\n';
                ReopenDevice(&*sweep_restore_);
            }
            sweep_restore_.reset();
        }
        else if (cleanup_failed_) ReopenDevice();
        else CloseStream();
        cleanup_failed_ = false;
        AllowManualControls(!reopen_required_ && usrp_device_ != nullptr);
    }
    catch (...)
    {
        cleanup_failed_ = true;
        throw;
    }
}

bool USRPDevice::StartRecording(double seconds)
{
    std::lock_guard lock(rx_control_mutex_);
    return manual_controls_ && GetSpectrumState() == rx::SpectrumState::Live &&
        recording_.start(seconds, GetReceiverInfo().settings);
}

rx::Read USRPDevice::ReceiveContinuous(std::span<std::complex<int16_t>> samples, std::stop_token stop)
{
    std::lock_guard lock(rx_control_mutex_);
    if (stop.stop_requested()) return {};
    uhd::rx_metadata_t metadata;
    auto read = readUhd(*rx_stream_, samples, 0.05, metadata);
    {
        std::lock_guard info_lock(info_mutex_);
        read.settings = info_.settings;
    }
    if (metadata.has_time_spec && read.settings.rate_hz > 0 &&
        (read.count || read.error == rx::Error::Overflow || read.out_of_sequence))
        read.first_sample = metadata.time_spec.to_ticks(read.settings.rate_hz);
    if (continuous_start_ && rx::admitFirstBlock(read, samples, continuous_start_->to_ticks(read.settings.rate_hz)))
        continuous_start_.reset();
    return read;
}

void USRPDevice::GetUSRPData(std::stop_token stop, rx::Statistics& stats)
{
    rx::Settings settings;
    auto next_publish = std::chrono::steady_clock::now();
    rx::acquireSpectrum(stop, std::span(buffer_), [&](auto buffer) {
        const auto now = std::chrono::steady_clock::now();
        if (now >= next_publish)
        {
            std::lock_guard lock(stats_mutex_);
            latest_stats_ = stats;
            next_publish = now + 250ms;
        }
        auto read = ReceiveContinuous(buffer, stop);
        settings = read.settings;
        return read;
    }, [&](auto block) {
        recording_.append(block, settings);
        fft_processor_->processBlock(block.data(), block.size());
        std::lock_guard lock(spectrum_mutex_);
        spectrum_frame_ = fft_processor_->getLatestMagnitudes();
        spectrum_frame_settings_ = settings;
        spectrum_ready_ = true;
        lifecycle_.spectrumFrameReady(streamer_generation_);
    }, stats, rx::ReceiveProgress("Spectrum", streamer_generation_),
       [this] { recording_.finish("IQ discontinuity"); });
}

void USRPDevice::SetFFTSize(size_t points)
{
    if (points < (size_t{1} << MIN_FFT_EXPONENT) || points > (size_t{1} << MAX_FFT_EXPONENT) ||
        (points & (points - 1)) != 0)
        throw std::invalid_argument("FFT size must be a power of two from 2^11 through 2^16");
    if (requested_fft_size_.exchange(points) != points)
        lifecycle_.restartSpectrum();
}

void USRPDevice::PrepareFFT()
{
    const auto size = requested_fft_size_.load();
    if (fft_processor_->getFFTSize() != size)
    {
        auto prepared = std::make_unique<RealTimeFFT>(size);
        buffer_.resize(size);
        fft_processor_ = std::move(prepared);
    }
}

bool USRPDevice::SetRxChannel(size_t channel)
{
    std::lock_guard lock(rx_control_mutex_);
    if (GetRxState() != rx::State::Idle || !manual_controls_) return false;
    auto requested = GetReceiverInfo().settings;
    if (requested.channel == channel) return true;
    requested.channel = channel;
    requested.antenna.clear();
    ApplySettings(requested);
    return true;
}

bool USRPDevice::SetRxAntenna(const std::string& antenna)
{
    std::lock_guard lock(rx_control_mutex_);
    if (GetRxState() != rx::State::Idle || !manual_controls_) return false;
    auto info = GetReceiverInfo();
    usrp_device_->set_rx_antenna(antenna, info.settings.channel);
    info.settings.antenna = usrp_device_->get_rx_antenna(info.settings.channel);
    PublishInfo(std::move(info));
    return true;
}

double USRPDevice::SetFrequency(double mhz)
{
    std::lock_guard lock(rx_control_mutex_);
    auto info = GetReceiverInfo();
    if (!CanAdjustRx()) return info.settings.frequency_hz / 1e6;
    if (!std::isfinite(mhz) || mhz <= 0 || !std::isfinite(mhz * 1e6))
        throw std::invalid_argument("RX frequency must be positive and finite");
    usrp_device_->set_rx_freq(mhz * 1e6, info.settings.channel);
    const auto hz = usrp_device_->get_rx_freq(info.settings.channel);
    info.settings.frequency_hz = hz;
    PublishInfo(std::move(info));
    lifecycle_.restartSpectrum();
    return hz / 1e6;
}

double USRPDevice::SetSamplingRate(double mega_samples_per_second)
{
    std::lock_guard lock(rx_control_mutex_);
    auto info = GetReceiverInfo();
    if (!CanAdjustRx()) return info.settings.rate_hz / 1e6;
    if (!std::isfinite(mega_samples_per_second) || mega_samples_per_second <= 0 ||
        !std::isfinite(mega_samples_per_second * 1e6))
        throw std::invalid_argument("RX sampling rate must be positive");
    usrp_device_->set_rx_rate(mega_samples_per_second * 1e6, info.settings.channel);
    const auto rate = usrp_device_->get_rx_rate(info.settings.channel);
    info.settings.rate_hz = rate;
    PublishInfo(std::move(info));
    lifecycle_.restartSpectrum();
    return rate / 1e6;
}

double USRPDevice::SetRXGain(double db)
{
    std::lock_guard lock(rx_control_mutex_);
    auto info = GetReceiverInfo();
    if (!CanAdjustRx()) return info.settings.rx_gain_db;
    if (!std::isfinite(db)) throw std::invalid_argument("RX gain must be finite");
    usrp_device_->set_rx_gain(db, info.settings.channel);
    const auto gain = usrp_device_->get_rx_gain(info.settings.channel);
    info.settings.rx_gain_db = gain;
    PublishInfo(std::move(info));
    lifecycle_.restartSpectrum();
    return gain;
}

std::vector<double> USRPDevice::GetAvailableSamplingRates() const
{
    const auto clock = GetReceiverInfo().master_clock_hz;
    constexpr int decimations[] = {1024, 200, 60, 40, 20, 10, 5, 4, 3, 2, 1};
    std::vector<double> rates;
    for (const int decimation : decimations) rates.push_back(clock / decimation / 1e6);
    return rates;
}
