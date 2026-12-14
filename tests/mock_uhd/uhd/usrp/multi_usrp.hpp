#pragma once

// The subset of UHD used by the offline device and sweep tests.
#include <cmath>
#include <complex>
#include <cstdint>
#include <map>
#include <memory>
#include <string>
#include <thread>
#include <vector>

namespace uhd {
class time_spec_t
{
public:
    time_spec_t(double seconds = 0) : time_spec_t(0, seconds) {}
    time_spec_t(int64_t full, double fraction)
        : full_(full + static_cast<int64_t>(std::floor(fraction))), fraction_(fraction - std::floor(fraction)) {}
    double get_real_secs() const { return full_ + fraction_; }
    int64_t get_full_secs() const { return full_; }
    double get_frac_secs() const { return fraction_; }
    int64_t to_ticks(double rate) const
    {
        const auto whole = static_cast<int64_t>(rate);
        return full_ * whole + static_cast<int64_t>(full_ * (rate - whole) + fraction_ * rate + 0.5);
    }
    static time_spec_t from_ticks(int64_t tick, double rate)
    {
        const auto seconds = tick / static_cast<int64_t>(rate);
        return {seconds, (tick - seconds * rate) / rate};
    }
    time_spec_t operator+(time_spec_t rhs) const { return {full_ + rhs.full_, fraction_ + rhs.fraction_}; }
    time_spec_t operator-(time_spec_t rhs) const { return {full_ - rhs.full_, fraction_ - rhs.fraction_}; }
private:
    int64_t full_;
    double fraction_;
};

struct stream_cmd_t
{
    enum stream_mode_t { STREAM_MODE_START_CONTINUOUS, STREAM_MODE_STOP_CONTINUOUS, STREAM_MODE_NUM_SAMPS_AND_DONE };
    explicit stream_cmd_t(stream_mode_t mode) : stream_mode(mode) {}
    stream_mode_t stream_mode;
    bool stream_now = true;
    uint64_t num_samps = 0;
    time_spec_t time_spec;
};

struct rx_metadata_t
{
    enum code { ERROR_CODE_NONE, ERROR_CODE_TIMEOUT, ERROR_CODE_OVERFLOW, ERROR_CODE_BROKEN_CHAIN, ERROR_CODE_LATE_COMMAND };
    code error_code = ERROR_CODE_NONE;
    bool start_of_burst = false, more_fragments = false;
    size_t fragment_offset = 0;
    bool out_of_sequence = false, end_of_burst = false, has_time_spec = false;
    time_spec_t time_spec;
    std::string strerror() const;
};

struct device_addr_t : std::map<std::string, std::string>
{
    explicit device_addr_t(const std::string& args = "") { (*this)["args"] = args; }
    bool has_key(const std::string& key) const { return contains(key); }
    std::string get(const std::string& key, const std::string& fallback) const
    {
        const auto it = find(key);
        return it == end() ? fallback : it->second;
    }
};
struct stream_args_t { stream_args_t(const char*, const char*) {} std::vector<size_t> channels; device_addr_t args; };

class rx_streamer
{
public:
    using sptr = std::shared_ptr<rx_streamer>;
    explicit rx_streamer(size_t channel);
    ~rx_streamer();
    void issue_stream_cmd(const stream_cmd_t& cmd);
    size_t recv(std::complex<int16_t>* dst, size_t size, rx_metadata_t& md, double timeout);
private:
    const std::thread::id owner_ = std::this_thread::get_id();
    stream_cmd_t cmd_{stream_cmd_t::STREAM_MODE_STOP_CONTINUOUS};
    int sequence_ = 0, residual_ = 0;
    size_t channel_;
    size_t offset_ = 0;
    bool starved_ = false;
};

struct range_t
{
    double first, last;
    double increment = 0;
    double start() const { return first; }
    double stop() const { return last; }
    double step() const { return increment; }
};

struct meta_range_t : std::vector<range_t>
{
    using std::vector<range_t>::vector;
    double start() const { return front().start(); }
    double stop() const { return back().stop(); }
    double step() const { return front().step(); }
};

struct tune_result_t { double actual_rf_freq; };
struct sensor_value_t
{
    bool value;
    bool to_bool() const { return value; }
};

namespace usrp {
class multi_usrp
{
public:
    using sptr = std::shared_ptr<multi_usrp>;
    static sptr make(const device_addr_t& address);
    ~multi_usrp();
    device_addr_t get_usrp_rx_info(size_t channel = 0) const;
    tune_result_t set_rx_freq(double hz, size_t channel);
    void set_rx_rate(double hz, size_t channel);
    void set_rx_gain(double db, size_t channel);
    double get_rx_freq(size_t channel) const;
    double get_rx_rate(size_t channel) const;
    double get_rx_gain(size_t channel) const;
    meta_range_t get_rx_freq_range(size_t channel) const;
    meta_range_t get_fe_rx_freq_range(size_t channel) const { return get_rx_freq_range(channel); }
    meta_range_t get_rx_rates(size_t channel) const;
    range_t get_rx_gain_range(size_t channel) const;
    double get_rx_bandwidth(size_t channel) const;
    std::vector<std::string> get_rx_sensor_names(size_t channel) const;
    sensor_value_t get_rx_sensor(const std::string& name, size_t channel) const;
    size_t get_rx_num_channels() const { return 2; }
    std::string get_rx_antenna(size_t channel) const;
    std::vector<std::string> get_rx_antennas(size_t) const { return {"RX2", "TX/RX"}; }
    void set_rx_antenna(const std::string& antenna, size_t channel);
    double get_master_clock_rate() const { return 200e6; }
    time_spec_t get_time_now() const;
    rx_streamer::sptr get_rx_stream(const stream_args_t&);
};
}
}
