#include "mock_uhd_controls.h"
#include "../test_helpers.h"

#include <uhd/usrp/multi_usrp.hpp>
#include <numbers>

using namespace std::chrono_literals;
using mock_uhd::radio;
using mock_uhd::SweepFault;
using Sample = std::complex<int16_t>;

mock_uhd::Radio mock_uhd::radio;

namespace uhd {
std::string rx_metadata_t::strerror() const
{
    switch (error_code)
    {
    case ERROR_CODE_NONE: return "NONE";
    case ERROR_CODE_TIMEOUT: return "TIMEOUT";
    case ERROR_CODE_OVERFLOW: return out_of_sequence ? "OUT_OF_SEQUENCE" : "OVERFLOW";
    case ERROR_CODE_LATE_COMMAND: return "LATE_COMMAND";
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

tune_result_t usrp::multi_usrp::set_rx_freq(double hz, size_t channel)
{
    radio.settings.at(channel).frequency_hz = hz;
    return {hz + 2e3};
}
void usrp::multi_usrp::set_rx_rate(double hz, size_t channel)
{
    radio.settings.at(channel).rate_hz = hz == 100e6 ? radio.rate_100msps_readback.load() : hz;
}
void usrp::multi_usrp::set_rx_gain(double db, size_t channel) { radio.settings.at(channel).rx_gain_db = db; }
double usrp::multi_usrp::get_rx_freq(size_t channel) const { return radio.settings.at(channel).frequency_hz; }
double usrp::multi_usrp::get_rx_rate(size_t channel) const { return radio.settings.at(channel).rate_hz; }
double usrp::multi_usrp::get_rx_gain(size_t channel) const { return radio.settings.at(channel).rx_gain_db; }
meta_range_t usrp::multi_usrp::get_rx_freq_range(size_t channel) const
{
    return channel == 0 ? meta_range_t{{0, 6.1e9}} : meta_range_t{{50e6, 5.7e9}};
}
meta_range_t usrp::multi_usrp::get_rx_rates(size_t) const
{
    return {{10e6, 20e6, 10e6}, {50e6, 50e6}, {100e6, 100e6}, {200e6, 200e6}};
}
double usrp::multi_usrp::get_rx_bandwidth(size_t channel) const { return channel == 0 ? 180e6 : 80e6; }
std::vector<std::string> usrp::multi_usrp::get_rx_sensor_names(size_t) const
{
    return radio.lo_sensor ? std::vector<std::string>{"lo_locked"} : std::vector<std::string>{};
}
sensor_value_t usrp::multi_usrp::get_rx_sensor(const std::string& name, size_t) const
{
    CHECK(name == "lo_locked" && radio.lo_sensor);
    return {radio.sweep_fault != SweepFault::Unlocked};
}
range_t usrp::multi_usrp::get_rx_gain_range(size_t channel) const
{
    if (channel == 0) throw std::runtime_error("No mock gain range");
    return {2, 30, 0.5};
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
    ++radio.stream_creations;
    radio.last_buffer_bytes = std::stoi(args.args.get("recv_buff_size", "0"));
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
    if (cmd.stream_mode != stream_cmd_t::STREAM_MODE_STOP_CONTINUOUS)
    {
        CHECK(cmd_.stream_mode == stream_cmd_t::STREAM_MODE_STOP_CONTINUOUS ||
              (cmd_.stream_mode == stream_cmd_t::STREAM_MODE_NUM_SAMPS_AND_DONE && offset_ == cmd_.num_samps));
        sequence_ = 0;
        offset_ = 0;
        starved_ = radio.starve_starts > 0;
        if (starved_) --radio.starve_starts;
        if (cmd.stream_mode == stream_cmd_t::STREAM_MODE_NUM_SAMPS_AND_DONE)
        {
            CHECK(cmd.num_samps > 0);
            radio.last_lead_ms = std::lround(1000 * (cmd.time_spec.get_real_secs() - (radio.clock - 1)));
            ++radio.sweep_starts;
        }
        else
            ++radio.starts;
    }
    else
    {
        CHECK(cmd_.stream_mode != stream_cmd_t::STREAM_MODE_STOP_CONTINUOUS && cmd.stream_now);
        residual_ = 1;
    }
    cmd_ = cmd;
    if (cmd.stream_now && cmd.stream_mode == stream_cmd_t::STREAM_MODE_NUM_SAMPS_AND_DONE)
        cmd_.time_spec = time_spec_t(radio.clock++);
}

size_t rx_streamer::recv(Sample* dst, size_t size, rx_metadata_t& md, double timeout_seconds)
{
    CHECK(owner_ == std::this_thread::get_id());
    const auto timeout = [&]() -> size_t { md.error_code = rx_metadata_t::ERROR_CODE_TIMEOUT; return 0; };
    if (cmd_.stream_mode == stream_cmd_t::STREAM_MODE_STOP_CONTINUOUS)
    {
        radio.last_drain_ms = std::lround(1000 * timeout_seconds);
        if (residual_ > 0 && radio.fail_drain.exchange(false))
        {
            md.error_code = rx_metadata_t::ERROR_CODE_BROKEN_CHAIN;
            return 0;
        }
        if (residual_-- > 0) { md.error_code = rx_metadata_t::ERROR_CODE_OVERFLOW; return 0; }
        return timeout();
    }
    if (radio.fatal.exchange(false)) { md.error_code = rx_metadata_t::ERROR_CODE_BROKEN_CHAIN; return 0; }
    if (starved_) { std::this_thread::sleep_for(12ms); return timeout(); }

    const double rate = radio.settings[channel_].rate_hz;
    const bool stale = sequence_++ == 0 && !cmd_.stream_now;
    const bool finite = cmd_.stream_mode == stream_cmd_t::STREAM_MODE_NUM_SAMPS_AND_DONE;
    if (finite && offset_ == cmd_.num_samps) return timeout();
    auto fault = finite && !stale ? radio.sweep_fault.load() : SweepFault::None;
    if (radio.fault_immediate_only && !cmd_.stream_now) fault = SweepFault::None;
    if (finite && offset_ >= 4096 && radio.sweep_starts.load() == radio.fail_at_burst.load())
        fault = SweepFault::Sequence;
    if (fault == SweepFault::Late)
    {
        md.error_code = rx_metadata_t::ERROR_CODE_LATE_COMMAND;
        return 0;
    }
    if (fault == SweepFault::Timeout) return timeout();
    if (fault == SweepFault::Overflow || fault == SweepFault::Sequence)
    {
        md.error_code = rx_metadata_t::ERROR_CODE_OVERFLOW;
        md.out_of_sequence = fault == SweepFault::Sequence;
        return 0;
    }

    md.start_of_burst = !stale && offset_ == 0 && fault != SweepFault::NoSob;
    if (fault == SweepFault::SecondSob && offset_) md.start_of_burst = true;
    if (fault == SweepFault::Fragment && !offset_) md.fragment_offset = 13;
    md.has_time_spec = true;
    const size_t gap = fault == SweepFault::Gap && offset_ != 0 ? 12 : 0;
    md.time_spec = stale ? time_spec_t(cmd_.time_spec.get_real_secs() - 0.04) :
        cmd_.time_spec + time_spec_t::from_ticks(offset_ + gap, rate);
    if (finite && cmd_.stream_now && (radio.immediate_phase_ticks || radio.timestamp_shift_ticks || radio.split_packets))
    {
        // A 200 MHz timebase and 100 MS/s stream. UHD timestamps the packet,
        // then advances by the fragment offset at the sample rate.
        const auto fragment = radio.split_packets && offset_ ? 37 : 0;
        const int64_t ticks = radio.immediate_phase_ticks + 2 * (static_cast<int64_t>(offset_) - fragment)
                              + (offset_ ? radio.timestamp_shift_ticks.load() : 0);
        md.time_spec = cmd_.time_spec + time_spec_t::from_ticks(ticks, 200e6)
                     + time_spec_t::from_ticks(fragment, rate);
        md.fragment_offset = fragment;
        md.more_fragments = radio.split_packets && !offset_;
    }
    if (fault == SweepFault::ReplayedBurst) md.time_spec = time_spec_t::from_ticks(offset_, rate);
    if (fault == SweepFault::Untimed) md.has_time_spec = false;
    if (finite)
    {
        size = (std::min)({size, static_cast<size_t>(cmd_.num_samps) - offset_, static_cast<size_t>(radio.block_samples.load())});
        if (fault == SweepFault::EarlyEnd)
            size = (std::max)(size_t{1}, size / 2);
    }

    const int bin = stale ? 97 : static_cast<int>(9 + channel_);
    for (size_t i = 0; i < size; ++i)
    {
        const auto value = finite ?
            std::polar(stale ? 24000.0 : 8000.0, 2 * std::numbers::pi * 0.06 * (offset_ + i)) :
            std::polar(5000.0, 2 * std::numbers::pi * bin * i / size);
        dst[i] = {static_cast<int16_t>(value.real()), static_cast<int16_t>(value.imag())};
    }
    if (!stale)
    {
        offset_ += size;
        if (finite)
        {
            radio.sweep_samples += size;
            md.end_of_burst = fault != SweepFault::NoEob && (offset_ == cmd_.num_samps || fault == SweepFault::EarlyEnd);
        }
    }
    std::this_thread::sleep_for(1ms);
    return size;
}
}
