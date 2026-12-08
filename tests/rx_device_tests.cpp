#include "USRPDevice.h"
#include "SpectrumDisplay.h"
#include "test_helpers.h"

#include <array>
#include <iostream>
#include <numbers>

using namespace std::chrono_literals;
using Sample = std::complex<int16_t>;
using Phase = rx::SpectrumState;
using State = rx::State;

namespace {
struct Radio
{
    std::atomic_int devices = 0, opens = 0, starts = 0, streams = 0;
    std::atomic_int active_channel = 0, starve_starts = 0, clock = 1;
    std::atomic_bool overlap = false, fatal = false;
    std::array<rx::Settings, 2> settings;
} radio;
}

namespace uhd {
std::string rx_metadata_t::strerror() const
{
    switch (error_code)
    {
    case ERROR_CODE_NONE: return "NONE";
    case ERROR_CODE_TIMEOUT: return "TIMEOUT";
    case ERROR_CODE_OVERFLOW: return "OVERFLOW";
    default: return "BROKEN_CHAIN";
    }
}

usrp::multi_usrp::sptr usrp::multi_usrp::make(const device_addr_t& address)
{
    CHECK(address.get("type", "") == "x300");
    if (radio.opens++) CHECK(address.get("serial", "") == "X310-test");
    if (radio.devices++ || radio.streams) radio.overlap = true;
    for (auto& settings : radio.settings) settings = {0, 0, 0, 0, "RX2"};
    return std::make_shared<multi_usrp>();
}

usrp::multi_usrp::~multi_usrp()
{
    if (--radio.devices != 0 || radio.streams != 0) radio.overlap = true;
}

device_addr_t usrp::multi_usrp::get_usrp_rx_info(size_t channel) const
{
    device_addr_t info;
    info["mboard_id"] = "Mock X310";
    info["mboard_serial"] = "X310-test";
    info["rx_subdev_name"] = channel == 0 ? "UBX slot A" : "UBX slot B";
    return info;
}

void usrp::multi_usrp::set_rx_freq(double hz, size_t channel) { radio.settings.at(channel).frequency_hz = hz; }
void usrp::multi_usrp::set_rx_rate(double hz, size_t channel) { radio.settings.at(channel).rate_hz = hz; }
void usrp::multi_usrp::set_rx_gain(double db, size_t channel) { radio.settings.at(channel).rx_gain_db = db; }
double usrp::multi_usrp::get_rx_freq(size_t channel) const { return radio.settings.at(channel).frequency_hz; }
double usrp::multi_usrp::get_rx_rate(size_t channel) const { return radio.settings.at(channel).rate_hz; }
double usrp::multi_usrp::get_rx_gain(size_t channel) const { return radio.settings.at(channel).rx_gain_db; }
range_t usrp::multi_usrp::get_rx_freq_range(size_t channel) const
{
    return channel == 0 ? range_t{0, 6.1e9} : range_t{50e6, 5.7e9};
}
range_t usrp::multi_usrp::get_rx_gain_range(size_t channel) const
{
    if (channel == 0) throw std::runtime_error("No mock gain range");
    return {2, 30};
}
std::string usrp::multi_usrp::get_rx_antenna(size_t channel) const { return radio.settings.at(channel).antenna; }
void usrp::multi_usrp::set_rx_antenna(const std::string& antenna, size_t channel)
{
    CHECK(antenna == "RX2" || antenna == "TX/RX");
    radio.settings.at(channel).antenna = antenna;
}
time_spec_t usrp::multi_usrp::get_time_now() const { return time_spec_t(radio.clock++); }

rx_streamer::sptr usrp::multi_usrp::get_rx_stream(const stream_args_t& args)
{
    CHECK(args.channels.size() == 1);
    const auto channel = args.channels.front();
    CHECK(channel < radio.settings.size());
    return std::make_shared<rx_streamer>(channel);
}

rx_streamer::rx_streamer(size_t channel) : channel_(channel)
{
    if (radio.streams++ || radio.devices != 1) radio.overlap = true;
    radio.active_channel = static_cast<int>(channel);
}
rx_streamer::~rx_streamer()
{
    if (owner_ != std::this_thread::get_id() || --radio.streams != 0) radio.overlap = true;
}

void rx_streamer::issue_stream_cmd(const stream_cmd_t& cmd)
{
    CHECK(owner_ == std::this_thread::get_id());
    if (cmd.stream_mode == stream_cmd_t::STREAM_MODE_START_CONTINUOUS)
    {
        CHECK(cmd_.stream_mode == stream_cmd_t::STREAM_MODE_STOP_CONTINUOUS && !cmd.stream_now);
        sequence_ = 0;
        offset_ = 0;
        starved_ = radio.starve_starts > 0;
        if (starved_) --radio.starve_starts;
        ++radio.starts;
    }
    else
    {
        CHECK(cmd_.stream_mode == stream_cmd_t::STREAM_MODE_START_CONTINUOUS && cmd.stream_now);
        residual_ = 1;
    }
    cmd_ = cmd;
}

size_t rx_streamer::recv(Sample* dst, size_t size, rx_metadata_t& md, double)
{
    CHECK(owner_ == std::this_thread::get_id());
    const auto timeout = [&]() -> size_t { md.error_code = rx_metadata_t::ERROR_CODE_TIMEOUT; return 0; };
    if (cmd_.stream_mode == stream_cmd_t::STREAM_MODE_STOP_CONTINUOUS)
    {
        if (residual_-- > 0) { md.error_code = rx_metadata_t::ERROR_CODE_OVERFLOW; return 0; }
        return timeout();
    }
    if (radio.fatal.exchange(false)) { md.error_code = rx_metadata_t::ERROR_CODE_BROKEN_CHAIN; return 0; }
    if (starved_) { std::this_thread::sleep_for(12ms); return timeout(); }

    const double rate = radio.settings[channel_].rate_hz;
    const bool stale = sequence_++ == 0;
    md.has_time_spec = true;
    md.time_spec = stale ? time_spec_t(cmd_.time_spec.get_real_secs() - 0.04) :
        cmd_.time_spec + time_spec_t::from_ticks(offset_, rate);
    const int bin = stale ? 97 : static_cast<int>(9 + channel_);
    for (size_t i = 0; i < size; ++i)
    {
        const auto value = std::polar(5000.0, 2 * std::numbers::pi * bin * i / size);
        dst[i] = {static_cast<int16_t>(value.real()), static_cast<int16_t>(value.imag())};
    }
    if (!stale) offset_ += size;
    std::this_thread::sleep_for(1ms);
    return size;
}
}

namespace {
void requireFrame(USRPDevice& device, SpectrumDisplay& view, size_t channel)
{
    waitFor([&] { return view.refresh([&](auto& bins, auto& settings) {
        return device.TakeSpectrumFrame(bins, settings);
    }); });
    CHECK(device.GetSpectrumState() == Phase::Live && view.settings.channel == channel);
    CHECK(view.bins.size() == device.GetFFTSize());
    CHECK(std::ranges::max_element(view.bins) - view.bins.begin() == static_cast<ptrdiff_t>(view.bins.size() / 2 + 9 + channel));
}

void selectFrontend(USRPDevice& device)
{
    const auto initial = device.GetReceiverInfo();
    CHECK(initial.channels == 2);
    CHECK(initial.frequency_mhz.min == 10 && initial.frequency_mhz.max == 6000);
    CHECK(initial.gain_db.min == 0 && initial.gain_db.max == 31.5);
    CHECK(device.SetRxChannel(1));
    const auto selected = device.GetReceiverInfo();
    CHECK(selected.subdevice == "UBX slot B");
    CHECK(selected.frequency_mhz.min == 50 && selected.frequency_mhz.max == 5700);
    CHECK(selected.gain_db.min == 2 && selected.gain_db.max == 30);
    CHECK(device.SetRxAntenna("TX/RX"));
    CHECK(device.SetFrequency(918) == 918);
    CHECK(device.SetSamplingRate(10) == 10);
    CHECK(device.SetRXGain(18) == 18);
    device.SetFFTSize(2048);
}

void checkSettings(const SpectrumDisplay& view)
{
    CHECK(view.settings == rx::Settings{918e6, 10e6, 18, 1, "TX/RX"});
}

void testFrontend(USRPDevice& device)
{
    selectFrontend(device);
    CHECK(device.StartStream());
    SpectrumDisplay view;
    requireFrame(device, view, 1);
    checkSettings(view);
    CHECK(radio.active_channel == 1 && !device.SetRxChannel(0) && !device.SetRxAntenna("RX2"));
    CHECK(device.StartRecording(0.1));
    waitFor([&] { return !device.IsRecording(); });
    const auto recording = device.GetRecordingStatus();
    CHECK(recording.issue.empty() && !recording.base.empty());
    auto data = recording.base;
    auto metadata = recording.base;
    data += ".bin";
    metadata += ".txt";
    CHECK(std::filesystem::file_size(data) == 4'000'000);
    CHECK(std::filesystem::is_regular_file(metadata));
    std::filesystem::remove(data);
    std::filesystem::remove(metadata);
    const int previous = radio.starts;
    CHECK(device.SetFrequency(920) == 920);
    requireFrame(device, view, 1);
    CHECK(radio.starts == previous + 1 && view.settings.frequency_hz == 920e6);
    device.SetFFTSize(4096);
    requireFrame(device, view, 1);
    CHECK(view.bins.size() == 4096);
    device.DisableSpectrum();
    waitFor([&] { return device.GetRxState() == State::Idle; });
    CHECK(device.SetRxChannel(0) && device.GetReceiverInfo().settings.antenna == "RX2");
    CHECK(device.StartStream());
    requireFrame(device, view, 0);
    CHECK(radio.active_channel == 0);
}

void testRecovery(USRPDevice& device)
{
    selectFrontend(device);
    radio.starve_starts = 2;
    CHECK(device.StartStream());
    SpectrumDisplay view;
    requireFrame(device, view, 1);
    checkSettings(view);
    CHECK(radio.opens == 2 && radio.starts == 3);
    radio.fatal = true;
    waitFor([&] { return device.GetSpectrumState() == Phase::Failed; });
    CHECK(device.GetRxError().find("BROKEN_CHAIN") != std::string::npos);
    CHECK(!device.TakeSpectrumFrame(view.bins, view.settings));
    CHECK(device.StartStream());
    requireFrame(device, view, 1);
    checkSettings(view);
    CHECK(radio.opens == 3);
}
}

int main(int argc, char** argv)
{
    try
    {
        CHECK(argc == 2);
        {
            USRPDevice device;
            const std::string suite = argv[1];
            if (suite == "frontend") testFrontend(device);
            else if (suite == "recovery") testRecovery(device);
            else throw std::runtime_error("Unknown test suite");
        }
        CHECK(radio.devices == 0 && radio.streams == 0 && !radio.overlap);
        return 0;
    }
    catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
}
