#include "SweepEngine.h"
#include "USRPDevice.h"
#include "mock_uhd_controls.h"
#include "test_helpers.h"

#include <cmath>
#include <iostream>

namespace
{
void TestSweepPassAndLiveSwitch(USRPDevice& receiver, SweepEngine& sweep, const SweepConfig& config)
{
    const auto original = receiver.GetReceiverInfo().settings;
    auto editable = config;
    const auto before = mock_uhd::radio.sweep_samples.load();
    CHECK(sweep.Start(receiver, editable, false));
    editable.points = 10;
    editable.centerHz = 2e9;
    CHECK(!receiver.StartStream());
    waitFor([&] { return !sweep.IsRunning(); });
    CHECK(!sweep.Progress().failed);
    const auto result = sweep.Result();
    CHECK(result);
    CHECK(result->points.size() == config.points);
    CHECK(result->config.centerHz == config.centerHz);
    CHECK(result->points.front().frequencyHz == 950e6);
    CHECK(result->points.back().frequencyHz == 1050e6);
    CHECK(result->segmentCount == 2);
    CHECK(result->fftCount > 0);
    CHECK(result->actualRateHz == config.sampleRateHz);
    CHECK(mock_uhd::radio.sweep_samples - before == 200001);
    CHECK(std::abs(result->captureSeconds - config.captureSeconds) < 1e-12);
    CHECK(result->totalSeconds >= result->processingSeconds);
    for (const auto& point : result->points)
        CHECK(point.valid && std::isfinite(point.levelDbfs));

    CHECK(sweep.Start(receiver, config, true));
    waitFor([&] { return sweep.Result() || !sweep.IsRunning(); });
    CHECK(sweep.Result());
    CHECK(sweep.IsRunning());
    sweep.RequestStop();
    waitFor([&] { return !sweep.IsRunning(); });
    CHECK(sweep.Progress().status == "Sweep stopped");
    sweep.StopAndJoin();
    CHECK(receiver.GetReceiverInfo().settings == original);
    CHECK(receiver.StartStream());
    waitFor([&] { return receiver.GetSpectrumState() == rx::SpectrumState::Live; });
    CHECK(!sweep.Start(receiver, config, false));
    CHECK(sweep.Progress().failed);
    receiver.StopStream();
}

void TestActualRate(USRPDevice& receiver, SweepEngine& sweep, const SweepConfig& config)
{
    constexpr int actualRate = 96'000'000;
    mock_uhd::radio.rate_100msps_readback = actualRate;
    const auto before = mock_uhd::radio.sweep_samples.load();
    CHECK(sweep.Start(receiver, config, false));
    waitFor([&] { return !sweep.IsRunning(); });
    const auto result = sweep.Result();
    CHECK(result && result->actualRateHz == actualRate);
    CHECK(result->config.sampleRateHz == 100e6);
    const auto expected = static_cast<std::size_t>(std::llround(config.captureSeconds * actualRate));
    CHECK(mock_uhd::radio.sweep_samples - before == expected);
    mock_uhd::radio.rate_100msps_readback = 100'000'000;
}

void TestStopDuringProcessing(USRPDevice& receiver, SweepEngine& sweep, SweepConfig config)
{
    const auto live = receiver.GetReceiverInfo().settings;
    config.points = 15001;
    config.captureSeconds = 0.01;
    const auto before = mock_uhd::radio.sweep_starts.load();
    CHECK(sweep.Start(receiver, config, false));
    waitFor([&] { return sweep.Progress().status == "Processing FFT"; });
    sweep.RequestStop();
    waitFor([&] { return !sweep.IsRunning(); });
    CHECK(sweep.Progress().status == "Sweep stopped");
    CHECK(mock_uhd::radio.sweep_starts == before + 1 && !sweep.Result());
    CHECK(receiver.GetReceiverInfo().settings == live);
}

void TestFailedPass(USRPDevice& receiver, SweepEngine& sweep, const SweepConfig& config)
{
    mock_uhd::radio.sweep_fault = mock_uhd::SweepFault::Overflow;
    CHECK(sweep.Start(receiver, config, false));
    waitFor([&] { return !sweep.IsRunning(); });
    CHECK(sweep.Progress().failed);
    CHECK(!sweep.Result());
    sweep.StopAndJoin();
    mock_uhd::radio.sweep_fault = mock_uhd::SweepFault::None;
    CHECK(sweep.Start(receiver, config, false));
    waitFor([&] { return !sweep.IsRunning(); });
    CHECK(!sweep.Progress().failed);
    CHECK(sweep.Result());
}
}

int main()
{
    try
    {
        USRPDevice receiver;
        SweepEngine sweep;
        SweepConfig config;
        // The odd sample budget must be shared between two segments without
        // rounding each segment independently and changing the total dwell.
        config.captureSeconds = 200001.0 / config.sampleRateHz;
        TestSweepPassAndLiveSwitch(receiver, sweep, config);
        TestActualRate(receiver, sweep, config);
        TestStopDuringProcessing(receiver, sweep, config);
        TestFailedPass(receiver, sweep, config);
        CHECK(!mock_uhd::radio.overlap);
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
