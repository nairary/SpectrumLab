#include "SweepEngine.h"
#include "USRPDevice.h"
#include "mock_uhd_controls.h"
#include "test_helpers.h"

#include <cmath>
#include <iostream>
#include <string_view>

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

void TestDiagnostics(USRPDevice& receiver, SweepConfig config)
{
    SweepEngine engine;
    auto& radio = mock_uhd::radio;
    CHECK(config.capture.leadMs == 50 && config.capture.drainMs == 20 && config.capture.quietReads == 2);
    const int leads[] = {50, 20, 10, 5, 2};
    const int drains[] = {20, 10, 5, 2, 1};
    for (int i = 0; i < 5; ++i)
    {
        config.capture = {leads[i], drains[i], i + 1};
        CHECK(engine.Start(receiver, config, false));
        waitFor([&] { return !engine.IsRunning(); });
        const auto snapshot = engine.Diagnostics();
        const auto report = snapshot.latest;
        CHECK(engine.Result() && report && report->segments.size() == 2);
        CHECK(snapshot.successfulWallMs.size() == static_cast<size_t>(i + 1));
        CHECK(snapshot.first->config.capture.leadMs == 50);
        CHECK(radio.last_lead_ms == leads[i] && radio.last_drain_ms == drains[i]);
        CHECK(report->total == engine.Result()->totalSeconds * 1000 && report->fftCount == engine.Result()->fftCount);
        CHECK(report->residual() >= 0 && report->residual() < report->total);
        for (const auto& segment : report->segments)
        {
            CHECK(segment.accepted == segment.requested && segment.eob == 1 && segment.finalEob == 1 && segment.stale == 4096);
            CHECK(segment.received == segment.accepted + segment.stale && segment.reads > 2);
            CHECK(segment.firstReceived <= segment.firstAccepted && segment.acceptedSpan > 0);
            CHECK(segment.drains == 2 && segment.drainTimeouts == 2u * config.capture.quietReads);
            CHECK(segment.drainReads == segment.drainTimeouts + 1 && segment.drainDiscarded == 0);
            CHECK(segment.drainOverflow == 1 && segment.allRecv == segment.recv + segment.drainRecv);
            CHECK(segment.recv > 0 && segment.capture >= segment.recv && segment.dsp > 0);
            CHECK(segment.loHz == segment.centerHz + 2000 && segment.rateHz == 100e6);
        }
        CHECK(report->totals().accepted == 200001);
    }
    for (auto fault : {mock_uhd::SweepFault::Late, mock_uhd::SweepFault::Sequence,
                       mock_uhd::SweepFault::Gap, mock_uhd::SweepFault::Timeout, mock_uhd::SweepFault::EarlyEnd})
    {
        radio.sweep_fault = fault;
        CHECK(engine.Start(receiver, config, false));
        waitFor([&] { return !engine.IsRunning(); });
        const auto snapshot = engine.Diagnostics();
        CHECK(!engine.Result() && engine.Progress().failed && snapshot.successfulWallMs.size() == 5);
        CHECK(snapshot.latest->segments.size() == 1 && snapshot.latest->fftCount == 0);
        const auto& segment = snapshot.latest->segments.front();
        CHECK(segment.drains == 2 && segment.accepted < segment.requested && segment.stale == 4096);
        CHECK(segment.late == (fault == mock_uhd::SweepFault::Late));
        CHECK(segment.sequenceErrors == (fault == mock_uhd::SweepFault::Sequence));
        CHECK(segment.overflows == segment.sequenceErrors);
        CHECK(segment.discontinuities == (fault == mock_uhd::SweepFault::Gap));
        CHECK(segment.timeouts == (fault == mock_uhd::SweepFault::Timeout));
        CHECK(segment.eob == (fault == mock_uhd::SweepFault::EarlyEnd) && segment.finalEob == 0);
    }
    radio.sweep_fault = mock_uhd::SweepFault::None;
    config.capture.quietReads = 0;
    CHECK(!engine.Start(receiver, config, false));
    config.capture = {};
    config.spanHz = 2e6;
    config.points = 21;
    config.captureSeconds = 0.00005;
    CHECK(engine.Start(receiver, config, true));
    waitFor([&] { return engine.Diagnostics().successfulPasses >= 106 || !engine.IsRunning(); });
    engine.StopAndJoin();
    const auto history = engine.Diagnostics();
    CHECK(history.successfulPasses >= 106 && history.successfulWallMs.size() == 100);
    CHECK(history.first->config.spanHz == 100e6);
    const auto stats = sweepWallStats({4, 1, 10, 2});
    CHECK(stats.minimum == 1 && stats.mean == 4.25 && stats.median == 3 && stats.p95 == 10 && stats.maximum == 10);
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
    const auto completed = sweep.Diagnostics().successfulWallMs.size();
    CHECK(sweep.Start(receiver, config, false));
    waitFor([&] { return sweep.Progress().status == "Processing FFT"; });
    sweep.RequestStop();
    waitFor([&] { return !sweep.IsRunning(); });
    CHECK(sweep.Progress().status == "Sweep stopped");
    CHECK(sweep.Diagnostics().latest->status == "Sweep stopped" && sweep.Diagnostics().successfulWallMs.size() == completed);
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

int main(int argc, char** argv)
{
    try
    {
        USRPDevice receiver;
        SweepEngine sweep;
        SweepConfig config;
        // The odd sample budget must be shared between two segments without
        // rounding each segment independently and changing the total dwell.
        config.captureSeconds = 200001.0 / config.sampleRateHz;
        if (argc == 2 && std::string_view(argv[1]) == "diagnostics")
        {
            TestDiagnostics(receiver, config);
            return 0;
        }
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
