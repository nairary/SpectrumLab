#include "IqRecording.h"

#include <chrono>
#include <ctime>
#include <iomanip>
#include <locale>
#include <limits>
#include <sstream>

namespace {

std::filesystem::path withExtension(std::filesystem::path base, const char* extension)
{
    base += extension;
    return base;
}

}

IqRecording::Status IqRecording::status() const
{
    std::lock_guard lock(status_mutex_);
    return status_;
}

bool IqRecording::start(double seconds, const rx::Settings& settings)
{
    std::lock_guard lock(mutex_);
    if (active()) return false;
    std::lock_guard status_lock(status_mutex_);
    status_.issue.clear();
    if (!std::isfinite(seconds) || seconds < 0.1 || seconds > 10 || !(settings.rate_hz > 0) ||
        settings.rate_hz >= static_cast<double>((std::numeric_limits<long long>::max)()) / 10)
    {
        status_.issue = "IQ recording requires an actual rate and a duration between 0.1 and 10 seconds";
        return false;
    }
    try
    {
        const auto now = std::chrono::system_clock::now();
        const auto time = std::chrono::system_clock::to_time_t(now);
        std::tm utc{};
#if defined(_WIN32)
        gmtime_s(&utc, &time);
#else
        gmtime_r(&time, &utc);
#endif
        std::ostringstream name;
        name << "iq_recording_" << std::put_time(&utc, "%Y%m%d_%H%M%SZ");
        std::filesystem::create_directories(directory_);
        auto base = directory_ / name.str();
        for (size_t suffix = 1; std::filesystem::exists(withExtension(base, ".bin")) ||
                                std::filesystem::exists(withExtension(base, ".txt")); ++suffix)
            base = directory_ / (name.str() + "_" + std::to_string(suffix));

        settings_ = settings;
        measurement_ = {};
        written_ = 0;
        target_ = static_cast<uint64_t>(std::llround(seconds * settings.rate_hz));
        file_.open(withExtension(base, ".bin"), std::ios::binary);
        if (!file_)
        {
            status_.issue = "Could not open IQ recording file";
            return false;
        }
        status_.base = std::move(base);
        active_ = true;
        return true;
    }
    catch (const std::exception& e)
    {
        status_.issue = e.what();
        return false;
    }
}

void IqRecording::append(std::span<const std::complex<int16_t>> iq, const rx::Settings& settings)
{
    if (!active()) return;
    std::lock_guard lock(mutex_);
    if (!active()) return;
    if (settings != settings_)
    {
        finishLocked("RX settings changed");
        return;
    }
    static_assert(sizeof(std::complex<int16_t>) == 4);
    const auto count = static_cast<size_t>((std::min<uint64_t>)(iq.size(), target_ - written_));
    file_.write(reinterpret_cast<const char*>(iq.data()), static_cast<std::streamsize>(count * sizeof(iq[0])));
    if (!file_)
    {
        finishLocked("IQ file write failed");
        return;
    }
    written_ += count;
    try
    {
        measurement_.add(iq.first(count));
    }
    catch (const std::exception& e)
    {
        finishLocked(e.what());
        return;
    }
    if (written_ == target_) finishLocked({});
}

void IqRecording::finish(std::string_view reason)
{
    if (!active()) return;
    std::lock_guard lock(mutex_);
    if (active()) finishLocked(reason);
}

void IqRecording::finishLocked(std::string_view reason)
{
    file_.close();
    if (!file_ && reason.empty())
        reason = "IQ file close failed";

    std::string issue(reason);
    try
    {
        std::ofstream metadata(withExtension(status().base, ".txt"));
        metadata.exceptions(std::ios::badbit | std::ios::failbit);
        metadata.imbue(std::locale::classic());
        const auto report = measurement_.finish();
        const auto& signal = report.signal;
        metadata << std::setprecision(15)
            << "Central frequency, Hz: " << settings_.frequency_hz << '\n'
            << "Sampling rate, Hz: " << settings_.rate_hz << '\n'
            << "RX gain, dB: " << settings_.rx_gain_db << '\n'
            << "UHD RX channel: " << settings_.channel << '\n'
            << "RX antenna: " << settings_.antenna << '\n'
            << "Duration, s: " << written_ / settings_.rate_hz << '\n'
            << "Requested / recorded IQ: " << target_ << " / " << written_ << '\n'
            << "IQ format: interleaved little-endian signed 16-bit I/Q (sc16)\n"
            << "Status: " << (reason.empty() && written_ == target_ ? "complete" : "partial") << '\n';
        if (!reason.empty()) metadata << "Stopped: " << reason << '\n';
        const auto power = [&](const char* name, std::optional<double> value) {
            metadata << name << " (dBFS-like): ";
            if (const auto db = rx::powerDbfs(value.value_or(0))) metadata << *db;
            else metadata << "N/A";
            metadata << '\n';
        };
        power("Mean IQ power", signal.mean_power);
        power("All-window power P10", report.p10);
        power("All-window power P50", report.p50);
        power("All-window power P90", report.p90);
        power("Mean window power", report.mean_window);
        power("Maximum window-average power", report.peak_window);
        metadata << "Valid 256-sample windows: " << report.windows << '\n'
            << "Windows above -60 dBFS-like: " << report.above_activity_threshold << '\n';
        if (signal.samples)
            metadata << "Measured IQ: " << signal.samples << '\n'
                << "RMS I / Q: " << signal.rms_i << " / " << signal.rms_q << '\n'
                << "DC I / Q: " << signal.dc_i << " / " << signal.dc_q << '\n'
                << "Peak I / Q / complex: " << signal.peak_i << " / " << signal.peak_q << " / " << signal.peak_complex << '\n'
                << "Near full scale, percent: " << signal.nearPercent() << '\n'
                << "Saturated IQ pairs: " << signal.saturated << '\n'
                << "Possible clipping: " << (signal.clippingWarning() ? "yes" : "no") << '\n';
        metadata.close();
    }
    catch (const std::exception& e)
    {
        if (!issue.empty()) issue += ". ";
        issue += std::string("Recording metadata: ") + e.what();
    }
    measurement_ = {};
    {
        std::lock_guard lock(status_mutex_);
        status_.issue = std::move(issue);
    }
    active_ = false;
}
