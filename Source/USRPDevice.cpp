#include "USRPDevice.h"
#include "SpectrumDisplay.h"
#include <uhd/utils/thread.hpp>
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <stdexcept>

namespace {

using namespace std::chrono_literals;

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
            return {min, max};
    }
    catch (const std::exception&)
    {
        // Range metadata is optional. Tuning and readback use the existing UHD path.
    }
    return fallback;
}

void issueRxCommand(uhd::rx_streamer& stream, const uhd::stream_cmd_t& command, const char* name,
                    uint64_t generation)
{
    std::osyncstream line(std::clog);
    line << "[RX] UHD " << name << " gen " << generation;
    if (command.stream_now)
        line << " immediate";
    else
        line << " timed at device " << std::fixed << std::setprecision(6) << command.time_spec.get_real_secs() << " s";
    line << '\n';
    line.emit();
    try { stream.issue_stream_cmd(command); }
    catch (const std::exception& e)
    {
        throw rx::TransportError(std::string("UHD ") + name + " gen " + std::to_string(generation) + " | " + e.what());
    }
}

rx::Read readUhd(uhd::rx_streamer& stream, std::span<std::complex<int16_t>> buffer, double timeout,
                 uhd::rx_metadata_t& metadata)
{
    rx::Read read;
    try { read.count = stream.recv(buffer.data(), buffer.size(), metadata, timeout); }
    catch (const std::exception& e) { throw rx::TransportError(std::string("UHD recv | ") + e.what()); }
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

void drainUhd(uhd::rx_streamer& stream, std::span<std::complex<int16_t>> scratch)
{
    rx::Statistics drain_stats;
    std::string residual_error;
    rx::drain([&] {
        uhd::rx_metadata_t metadata;
        auto read = readUhd(stream, scratch, 0.02, metadata);
        drain_stats.observe(read);
        if (read.error != rx::Error::Timeout && !read.detail.empty())
            residual_error = read.detail;
        return read;
    });
    if (drain_stats.samples || !residual_error.empty())
        std::osyncstream(std::clog) << "[RX] Drained " << drain_stats.samples << " residual samples | "
            << drain_stats.overflows << " overruns | " << drain_stats.sequence_errors << " sequence errors"
            << (residual_error.empty() ? "" : " | last residual error ") << residual_error << '\n';
}

void finishCommands(rx::StreamCommands& commands, uhd::rx_streamer& stream,
                    std::span<std::complex<int16_t>> scratch, uint64_t generation)
{
    commands.quiesce([&] {
        // X310 radio_rx_core handles immediate STOP outside the command FIFO.
        // It cancels a timed command that is waiting as well as an active burst.
        uhd::stream_cmd_t stop(uhd::stream_cmd_t::STREAM_MODE_STOP_CONTINUOUS);
        stop.stream_now = true;
        issueRxCommand(stream, stop, "STOP_CONTINUOUS", generation);
    }, [&] { drainUhd(stream, scratch); });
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
            metadata.get("rx_subdev_name", ""), usrp_device_->get_master_clock_rate()};
    const bool ubx = info.subdevice.find("UBX") != std::string::npos;
    info.frequency_mhz = controlRange([&] { return usrp_device_->get_rx_freq_range(channel); },
                                      1e-6, info.frequency_mhz, ubx);
    info.gain_db = controlRange([&] { return usrp_device_->get_rx_gain_range(channel); },
                                1, info.gain_db, ubx);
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

void USRPDevice::OpenDevice()
{
    const auto requested = GetReceiverInfo().settings;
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

void USRPDevice::CreateStream()
{
    if (reopen_required_ || !usrp_device_)
        ReopenDevice();
    if (rx_stream_)
        throw std::logic_error("Previous UHD streamer still owns the RX path");
    uhd::stream_args_t args("sc16", "sc16");
    args.channels = {GetReceiverInfo().settings.channel};
    rx_stream_ = usrp_device_->get_rx_stream(args);
    std::osyncstream(std::clog) << "[RX] Created RX streamer gen " << ++streamer_generation_ << '\n';
}

void USRPDevice::CloseStream()
{
    if (!rx_stream_) return;
    finishCommands(commands_, *rx_stream_, buffer_, streamer_generation_);
    rx_stream_.reset();
    continuous_start_.reset();
    std::osyncstream(std::clog) << "[RX] Released RX streamer gen " << streamer_generation_ << '\n';
}

void USRPDevice::ReopenDevice()
{
    reopen_required_ = true;
    try { CloseStream(); }
    catch (const std::exception& e)
    {
        std::osyncstream(std::clog) << "[RX] Could not quiesce old transport before reopening: " << e.what() << '\n';
        rx_stream_.reset();
    }
    commands_ = {};
    continuous_start_.reset();
    usrp_device_.reset();
    OpenDevice();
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
    AllowManualControls(false);
    recording_.finish("RX stopped or reconfigured");
    try
    {
        if (cleanup_failed_) ReopenDevice();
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
