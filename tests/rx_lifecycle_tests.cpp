#include "IqQueue.h"
#include "IqRecording.h"
#include "ReaTimeFFT.h"
#include "RxLifecycle.h"
#include "RxStream.h"
#include "Spectrogram.h"
#include "SpectrumDisplay.h"
#include "test_helpers.h"

#include <array>
#include <fstream>
#include <iostream>
#include <iterator>
#include <numbers>

namespace {
using namespace std::chrono_literals;
using Sample = std::complex<int16_t>;

void testLifecycle()
{
    rx::Lifecycle lifecycle;
    std::atomic_int starts = 0, stops = 0, owners = 0;
    std::atomic_bool overlap = false;
    const auto acquire = [&](std::stop_token stop) {
        if (owners.fetch_add(1) != 0) overlap = true;
        lifecycle.spectrumFrameReady(++starts);
        while (!stop.stop_requested()) std::this_thread::sleep_for(1ms);
    };
    const auto cleanup = [&] {
        --owners;
        ++stops;
    };
    CHECK(lifecycle.start(acquire, cleanup));
    waitFor([&] { return lifecycle.spectrum() == rx::SpectrumState::Live; });
    CHECK(!lifecycle.start(acquire, cleanup));
    for (int i = 0; i < 20; ++i)
    {
        lifecycle.restartSpectrum();
        waitFor([&] { return starts == i + 2 && lifecycle.spectrum() == rx::SpectrumState::Live; });
    }
    lifecycle.requestStop();
    waitFor([&] { return lifecycle.state() == rx::State::Idle; });
    CHECK(starts == 21 && stops == 21 && !overlap && owners == 0);

    CHECK(lifecycle.start([](auto) { throw rx::RecoveryFailed("stalled"); }, [] {}));
    waitFor([&] { return lifecycle.state() == rx::State::Faulted; });
    CHECK(lifecycle.error() == "stalled");
    CHECK(lifecycle.start(acquire, [&] { if (owners) cleanup(); })); // Retry cleanup on the new worker.
    waitFor([&] { return lifecycle.spectrum() == rx::SpectrumState::Live; });
    lifecycle.stopAndJoin();
    CHECK(lifecycle.state() == rx::State::Idle && lifecycle.spectrum() == rx::SpectrumState::Off && owners == 0);

    rx::StreamCommands commands;
    commands.begin();
    int stop_count = 0;
    try
    {
        commands.quiesce([&] { ++stop_count; }, [] { throw std::runtime_error("drain failed"); });
        CHECK(false);
    }
    catch (const std::runtime_error& e) { CHECK(std::string(e.what()) == "drain failed"); }
    commands.quiesce([&] { ++stop_count; }, [] {});
    CHECK(stop_count == 1);

    const auto start = rx::ReceiveProgress::Clock::time_point{};
    rx::ReceiveProgress progress("Spectrum", 1, start);
    rx::Read timeout;
    timeout.error = rx::Error::Timeout;
    for (int i = 0; i < 15; ++i) progress.observe(timeout, start + i * 10ms);
    bool stalled = false;
    try { progress.observe(timeout, start + 751ms); }
    catch (const rx::NoProgress&) { stalled = true; }
    CHECK(stalled);
}

void testSpectrum()
{
    constexpr auto points = 2048;
    constexpr int tone_bin = 19;
    RealTimeFFT fft(points);
    std::vector<Sample> tone(points);
    for (size_t i = 0; i < tone.size(); ++i)
    {
        const auto value = std::polar(1200.0, 2 * std::numbers::pi * tone_bin * i / points);
        tone[i] = {static_cast<int16_t>(value.real()), static_cast<int16_t>(value.imag())};
    }
    IqAccumulator pending(points);
    bool produced = false;
    const auto fft_block = [&](auto block) {
        CHECK(std::ranges::equal(tone, block));
        fft.processBlock(block.data(), block.size());
        produced = true;
    };
    pending.process(std::span(tone).first(90), fft_block);
    CHECK(!produced);
    pending.process(std::span(tone).subspan(90), fft_block);
    const auto bins = fft.getLatestMagnitudes();
    CHECK(produced && std::ranges::max_element(bins) - bins.begin() == points / 2 + tone_bin);

    Spectrogram view;
    auto time = Spectrogram::Clock::time_point{};
    rx::Settings rf{915e6, 20e6, 16, 1, "RX2"};
    view.update(bins, rf, time);
    CHECK(view.width() == 512 && view.data().size() == 512 * Spectrogram::rows);
    CHECK(std::ranges::max_element(view.data().first(512)) - view.data().begin() == (points / 2 + tone_bin) / 4);
    view.update(bins, rf, time + 300ms);
    CHECK(std::ranges::all_of(view.data().subspan(512, 2 * 512), [](auto level) { return level == Spectrogram::display_floor; }));
    rf.antenna = "TX/RX";
    view.update(bins, rf, time + 305ms);
    CHECK(view.settings() == rf);
    CHECK(std::ranges::all_of(view.data().subspan(512), [](auto level) { return level == Spectrogram::display_floor; }));

    IqQueue queue(1);
    CHECK(queue.push(std::span(tone).first(16), 0));
    CHECK(!queue.push(std::span(tone).first(16), 16));
    IqBlock block;
    CHECK(queue.pop(block) && !block.discontinuity);
    CHECK(queue.push(std::span(tone).first(16), 32));
    CHECK(queue.pop(block) && block.discontinuity && block.first == 32);
    queue.close();
    CHECK(!queue.pop(block));

    rx::Continuity timing;
    rx::Integrity counts;
    rx::Read read;
    read.count = 100;
    read.first_sample = 0;
    CHECK(!timing.observe(read, 100, counts));
    read.first_sample = 150;
    CHECK(timing.observe(read, 100, counts));
    CHECK(counts.received == 200 && counts.expected == 250 && counts.lost_samples == 50);
}

void testMeasurement()
{
    rx::SignalMeasurement metrics;
    std::vector<Sample> samples(1024);
    std::fill_n(samples.begin() + 256, 256, Sample{16384, 0});
    std::fill_n(samples.begin() + 512, 256, Sample{16384, 16384});
    std::fill_n(samples.begin() + 768, 256, Sample{-32768, 0});
    metrics.add(std::span(samples).first(85));
    metrics.add(std::span(samples).subspan(85));
    const auto result = metrics.finish();
    CHECK(result.windows == 4 && result.above_activity_threshold == 3);
    CHECK(std::abs(*result.p10 - 0.075) < 1e-10);
    CHECK(std::abs(*result.p50 - 0.375) < 1e-10);
    CHECK(std::abs(*result.p90 - 0.85) < 1e-10);
    CHECK(result.signal.saturated == 256 && result.signal.clippingWarning());
    CHECK(result.signal.mean_power == result.mean_window && result.peak_window == 1);
    CHECK(!rx::powerDbfs(0) && std::abs(*rx::powerDbfs(0.25) + 6.020599913279624) < 1e-6);
}

void testRecording()
{
    const auto base = std::filesystem::current_path() /
        ("recording-test-" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    IqRecording recording(base);
    const rx::Settings rf{915e6, 4096, 17, 1, "RX2"};
    const std::vector<Sample> block(512, Sample{100, -200});
    CHECK(recording.start(0.1, rf));
    CHECK(!recording.start(0.1, rf));
    recording.append(block, rf);
    CHECK(!recording.active());
    const auto first = recording.status().base;
    CHECK(std::filesystem::file_size(first.string() + ".bin") == 410 * sizeof(Sample));
    const auto contents = [](const std::filesystem::path& path) {
        std::ifstream in(path);
        return std::string(std::istreambuf_iterator<char>(in), {});
    };
    auto header = contents(first.string() + ".txt");
    CHECK(header.find("UHD RX channel: 1") != std::string::npos && header.find("RX antenna: RX2") != std::string::npos);
    CHECK(header.find("Status: complete") != std::string::npos && header.find("All-window power P50") != std::string::npos);
    CHECK(recording.start(0.3, rf));
    recording.append(block, rf);
    recording.finish("IQ discontinuity");
    const auto partial = recording.status();
    CHECK(partial.base != first && partial.issue == "IQ discontinuity");
    CHECK(std::filesystem::file_size(partial.base.string() + ".bin") == block.size() * sizeof(Sample));
    CHECK(contents(partial.base.string() + ".txt").find("Status: partial") != std::string::npos);
    std::filesystem::remove_all(base);
}
}

int main(int argc, char** argv)
{
    try
    {
        CHECK(argc == 2);
        const std::string suite = argv[1];
        if (suite == "lifecycle") testLifecycle();
        else if (suite == "spectrum") testSpectrum();
        else if (suite == "measurement") testMeasurement();
        else if (suite == "recording") testRecording();
        else throw std::runtime_error("Unknown test suite");
        return 0;
    }
    catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
}
