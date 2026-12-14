#include "SweepEngine.h"
#include "SweepPowerPolicy.h"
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
        CHECK(snapshot.successfulWallMs.size() == 1);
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
        CHECK(!engine.Result() && engine.Progress().failed && snapshot.successfulWallMs.size() == 1 && snapshot.lastSuccess);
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
    for (bool reuse : {false, true})
        for (bool immediate : {false, true})
        {
            config.capture.reuse = reuse;
            config.capture.immediate = immediate;
            config.capture.highResolution = true;
            CHECK(engine.Start(receiver, config, false));
            waitFor([&] { return !engine.IsRunning(); });
            CHECK(engine.Result());
            const auto report = engine.Diagnostics().latest;
            const auto counts = report->totals();
            CHECK(counts.accepted == 200001 && counts.fast == (reuse ? 2 : 0));
            CHECK(counts.reuses == (reuse ? 1 : 0) && counts.immediate == (immediate ? 2 : 0));
            CHECK(counts.timed + counts.immediate == 2 && (!immediate || counts.hwClock == 0));
            CHECK(report->sleepProbeMs > 0 && report->timerStatus != "Off");
        }
    radio.sweep_fault = mock_uhd::SweepFault::NoSob;
    CHECK(engine.Start(receiver, config, false));
    waitFor([&] { return !engine.IsRunning(); });
    CHECK(engine.Result() && !engine.Progress().failed);
    const auto successful = engine.Diagnostics().lastSuccess;
    CHECK(successful->segments.size() == 2);
    const auto& first = successful->segments.front();
    const auto& second = successful->segments.back();
    CHECK(first.firstAdmitted && !first.firstAdmitted->sob && first.firstAdmitted->hasTime);
    CHECK(!first.firstAdmitted->previousLastTick && second.firstAdmitted->previousLastTick);
    CHECK(second.firstAdmitted->firstSample > second.firstAdmitted->previousLastTick);
    CHECK(second.maxRecvMs > 0 && second.maxRecvGapMs > 0 && second.maxRecvMs <= second.recv);
    for (auto fault : {mock_uhd::SweepFault::SecondSob, mock_uhd::SweepFault::Fragment,
                       mock_uhd::SweepFault::Untimed, mock_uhd::SweepFault::NoEob,
                       mock_uhd::SweepFault::ReplayedBurst, mock_uhd::SweepFault::Gap})
    {
        radio.sweep_fault = fault;
        CHECK(engine.Start(receiver, config, false));
        waitFor([&] { return !engine.IsRunning(); });
        const auto snapshot = engine.Diagnostics();
        CHECK(engine.Progress().failed && !engine.Result() && snapshot.lastSuccess == successful);
        CHECK(snapshot.latest->totals().recovery == 1 && snapshot.latest->totals().cleanup == 1);
        CHECK(snapshot.lastFailure == snapshot.latest && snapshot.latest->segments.back().firstRead);
        if (fault == mock_uhd::SweepFault::Fragment)
            CHECK(snapshot.latest->segments.back().firstRead->fragmentOffset == 13);
        if (fault == mock_uhd::SweepFault::Untimed)
            CHECK(!snapshot.latest->segments.back().firstRead->hasTime);
        if (fault == mock_uhd::SweepFault::ReplayedBurst)
            CHECK(snapshot.latest->status.find("clock reset") != std::string::npos);
    }
    radio.sweep_fault = mock_uhd::SweepFault::None;
    config.captureSeconds = 0.1;
    const auto starts = radio.sweep_starts.load();
    CHECK(engine.Start(receiver, config, true));
    waitFor([&] { return radio.sweep_starts > starts; });
    engine.RequestStop();
    waitFor([&] { return !engine.IsRunning(); });
    CHECK(!engine.Result() && engine.Diagnostics().lastSuccess == successful);
    CHECK(engine.Diagnostics().latest->totals().cleanup == 1);
    CHECK(receiver.StartStream());
    waitFor([&] { return receiver.GetSpectrumState() == rx::SpectrumState::Live; });
    receiver.StopStream();
    config.capture.quietReads = 0;
    CHECK(!engine.Start(receiver, config, false));
    config.capture = {};
    config.spanHz = 2e6;
    config.points = 21;
    config.captureSeconds = 0.00005;
    CHECK(engine.Start(receiver, config, true));
    waitFor([&] { return engine.Diagnostics().successfulWallMs.size() == 100 || !engine.IsRunning(); });
    engine.StopAndJoin();
    const auto history = engine.Diagnostics();
    CHECK(history.successfulPasses >= 106 && history.successfulWallMs.size() == 100);
    CHECK(history.first->config.spanHz == 100e6);
    const auto stats = sweepWallStats({4, 1, 10, 2});
    CHECK(stats.minimum == 1 && stats.mean == 4.25 && stats.median == 3 && stats.p95 == 10 && stats.maximum == 10);
}

void TestBackgroundRecovery(USRPDevice& receiver, SweepConfig config)
{
    auto& radio = mock_uhd::radio;
    SweepEngine engine;
    config.capture.reuse = true;
    config.capture.immediate = true;
    config.capture.backgroundProtection = true;
    config.capture.setRxPriority = true;
    config.capture.recvBufferMiB = 32;
    engine.UpdateWindow(true, false);
    const auto starts = radio.sweep_starts.load();
    const auto streams = radio.stream_creations.load();
    // Fail on the second segment of pass two after some valid payload.
    radio.fail_at_burst = starts + 4;
    CHECK(engine.Start(receiver, config, true));
    waitFor([&] { return engine.Result() != nullptr; });
    const auto previous = engine.Result();
    engine.UpdateWindow(false, true);
    waitFor([&] { return engine.Diagnostics().retries > 0 || !engine.IsRunning(); });
    const auto failed = engine.Diagnostics();
    CHECK(engine.IsRunning() && engine.Result() == previous && failed.failedPasses == 1);
    CHECK(failed.lastFailure && failed.lastFailure->segments.size() == 2);
    CHECK(failed.lastFailure->windowEnd.minimized && !failed.lastFailure->windowEnd.focused);
    CHECK(failed.lastFailure->windowEnd.changedUnixMs > 0 && failed.lastFailure->windowEnd.transitions == 2);
    CHECK(failed.lastFailure->segments.back().accepted == 4096 && failed.lastFailure->totals().sequenceErrors == 1);
    waitFor([&] { return engine.Diagnostics().recoveredPasses == 1 || !engine.IsRunning(); });
    const auto recovered = engine.Diagnostics();
    CHECK(engine.IsRunning() && recovered.retries == 1 && recovered.successfulPasses >= 2);
    CHECK(recovered.lastSuccess->segments.size() == 2 && recovered.lastSuccess->totals().accepted == 200001);
    CHECK(engine.Result()->fftCount == previous->fftCount && engine.Result() != previous);
    CHECK(radio.stream_creations == streams + 2 && radio.last_buffer_bytes == 32 * 1024 * 1024);
    CHECK(!engine.Progress().warning.empty());
    engine.StopAndJoin();
    CHECK(!engine.Diagnostics().restoreStatus.empty());
    radio.fail_at_burst = 0;
    radio.sweep_fault = mock_uhd::SweepFault::Sequence;
    for (bool enabled : {true, false})
    {
        config.capture.autoRecover = enabled;
        const int before = radio.sweep_starts;
        CHECK(engine.Start(receiver, config, true));
        waitFor([&] { return !engine.IsRunning(); });
        CHECK(engine.Progress().failed && !engine.Result());
        CHECK(radio.sweep_starts == before + (enabled ? 3 : 1));
        CHECK(engine.Progress().retries == (enabled ? 2u : 0u));
    }
    config.capture.autoRecover = true;
    const int before = radio.sweep_starts;
    CHECK(engine.Start(receiver, config, false));
    waitFor([&] { return !engine.IsRunning(); });
    CHECK(engine.Progress().failed && radio.sweep_starts == before + 1);
    // A failed post-drain leaves transport state uncertain. Recovery belongs
    // to RxLifecycle, not to the loop issuing consecutive finite commands.
    const int opens = radio.opens;
    radio.fail_drain = true;
    CHECK(engine.Start(receiver, config, true));
    waitFor([&] { return !engine.IsRunning(); });
    CHECK(engine.Progress().failed && engine.Progress().retries == 0 && radio.opens > opens);
    CHECK(radio.sweep_starts == before + 2 && !engine.Result());
    radio.sweep_fault = mock_uhd::SweepFault::None;
    CHECK(receiver.StartStream());
    waitFor([&] { return receiver.GetSpectrumState() == rx::SpectrumState::Live; });
    CHECK(radio.last_buffer_bytes == 0);
    receiver.StopStream();
}

void TestTimestampGrid(USRPDevice& receiver, SweepConfig config)
{
    auto& radio = mock_uhd::radio;
    SweepEngine engine;
    config.centerHz = 800e6;
    config.captureSeconds = 0.008;
    config.capture.immediate = config.capture.reuse = true;
    radio.block_samples = 65536;
    const auto run = [&] {
        CHECK(engine.Start(receiver, config, false));
        waitFor([&] { return !engine.IsRunning(); });
        return engine.Diagnostics().latest;
    };

    const auto integral = run();
    CHECK(engine.Result() && integral->totals().accepted == 800000);
    CHECK(integral->totals().roundingDifferences == 0);
    radio.immediate_phase_ticks = 1;
    const auto half = run();
    CHECK(engine.Result() && half->totals().accepted == 800000);
    CHECK(half->fftCount == integral->fftCount && half->totals().discontinuities == 0);
    const auto& rounded = half->segments.front().roundingBoundary;
    CHECK(rounded && rounded->previous && rounded->difference == 0 && rounded->expected == rounded->actual);
    CHECK(*rounded->current.masterTicks - *rounded->previous->masterTicks == 131072);
    CHECK(*rounded->current.firstSample - *rounded->previous->firstSample != 65536);

    // With UHD 4.10 split-time rounding these synthetic start phases put
    // the first absolute mismatch at the reported recv boundaries.
    for (const auto& [phase, accepted] : {std::pair{21, 458752u}, std::pair{47, 1769472u}})
    {
        radio.immediate_phase_ticks = phase;
        config.captureSeconds = 0.04;
        const auto continuous = run();
        CHECK(engine.Result() && continuous->totals().accepted == 4000000);
        const auto& event = continuous->segments.front().roundingBoundary;
        CHECK(event && event->previous && event->acceptedBefore == accepted);
        CHECK(event->difference == 0 && *event->current.masterTicks == *event->previous->masterTicks + 131072);
        CHECK(*event->current.firstSample == *event->previous->firstSample + 65535);
    }
    config.captureSeconds = 0.008;
    // Cross a whole-second boundary with a non-zero packet fragment offset.
    radio.immediate_phase_ticks = 199950001;
    radio.split_packets = true;
    const auto fragmented = run();
    CHECK(engine.Result() && fragmented->totals().accepted == 800000);
    CHECK(fragmented->fftCount == integral->fftCount);
    for (const int shift : {1, -1, 2, 8192, -131072, -131074})
    {
        radio.timestamp_shift_ticks = shift;
        const auto failure = run();
        CHECK(!engine.Result() && failure->failed && failure->segments.size() == 1);
        const auto& seg = failure->segments.front();
        CHECK(seg.masterClockHz == 200e6 && seg.rateHz == 100e6 && seg.generation > 0);
        CHECK(seg.immediateStart && !seg.reusedStream && seg.discontinuities == 1);
        const auto& event = seg.rejectedBoundary;
        CHECK(event && event->previous && event->acceptedBefore == 65536 && seg.accepted == 65536);
        CHECK(event->previous->count == 65536 && event->current.count == 65536);
        CHECK(event->previous->moreFragments && event->current.fragmentOffset == 37);
        CHECK(event->difference == shift / 2.0);
        CHECK(*event->current.masterTicks - *event->previous->masterTicks == 131072 + shift);
        CHECK(event->reason.find(shift < 0 ? "rewind" : "jump") != std::string::npos);
    }
    radio.timestamp_shift_ticks = 0;
    radio.split_packets = false;
    radio.immediate_phase_ticks = 0;
    radio.block_samples = 4096;
}

void TestStartFallback(USRPDevice& receiver, SweepConfig config)
{
    auto& radio = mock_uhd::radio;
    SweepEngine engine;
    config.capture.immediate = config.capture.reuse = config.capture.fallbackToTimed = true;
    CHECK(engine.Start(receiver, config, false));
    waitFor([&] { return !engine.IsRunning(); });
    CHECK(engine.Result() && engine.Result()->config.capture.immediate);
    radio.fault_immediate_only = true;
    radio.sweep_fault = mock_uhd::SweepFault::Gap;
    CHECK(engine.Start(receiver, config, true));
    waitFor([&] { return engine.Result() || !engine.IsRunning(); });
    const auto snapshot = engine.Diagnostics();
    CHECK(engine.IsRunning() && engine.Progress().fallbackActive && engine.Progress().retries == 2);
    CHECK(snapshot.failedPasses == 2 && snapshot.lastFailure->config.capture.immediate);
    CHECK(snapshot.lastFailure->totals().accepted == 4096 && snapshot.lastFailure->totals().timed == 0);
    CHECK(snapshot.lastSuccess->fallbackActive && !snapshot.lastSuccess->config.capture.immediate);
    CHECK(snapshot.lastSuccess->totals().timed == 2 && snapshot.lastSuccess->totals().accepted == 200001);
    CHECK(snapshot.successfulWallMs.size() == snapshot.successfulPasses - 1);
    CHECK(!engine.Result()->config.capture.immediate);
    engine.StopAndJoin();
    CHECK(engine.Start(receiver, config, false));
    waitFor([&] { return !engine.IsRunning(); });
    CHECK(engine.Progress().failed && !engine.Progress().fallbackActive && !engine.Result());
    radio.fault_immediate_only = false;
    radio.sweep_fault = mock_uhd::SweepFault::None;
}

void TestPowerPolicy()
{
    using Masks = SweepPowerPolicy::Masks;
    for (const auto supported : {0u, 1u, 4u, 5u})
    {
        SweepPowerPolicy policy; // GetProcessInformation failed, original unknown.
        const auto set = [=](Masks masks) { return (masks.control & ~supported) ? 87u : 0u; };
        policy.Apply(true, true, set);
        CHECK(policy.applied.has_value() == (supported != 0));
        if (supported) CHECK(policy.applied == Masks{supported, 0});
        policy.Restore(set);
        CHECK(!policy.original && policy.restore.masks == Masks{});
        CHECK(policy.restore.error.has_value() == (supported != 0));
    }
    SweepPowerPolicy saved;
    saved.original = Masks{1, 1};
    const auto accept = [](Masks) { return 0u; };
    saved.Apply(false, true, accept);
    CHECK(saved.applied == Masks{5, 1});
    saved.Restore(accept);
    CHECK(saved.restore.error == 0 && saved.restore.masks == *saved.original);
    SweepPowerPolicy separate;
    separate.Apply(true, true, [](Masks masks) { return masks.control == 5 ? 87u : 0u; });
    CHECK(separate.timer.error == 87 && separate.timerOnly.error == 0 && separate.applied == Masks{4, 0});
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
    const auto completed = sweep.Diagnostics().successfulPasses;
    CHECK(sweep.Start(receiver, config, false));
    waitFor([&] { return sweep.Progress().status == "Processing FFT"; });
    sweep.RequestStop();
    waitFor([&] { return !sweep.IsRunning(); });
    CHECK(sweep.Progress().status == "Sweep stopped");
    CHECK(sweep.Diagnostics().latest->status == "Sweep stopped" && sweep.Diagnostics().successfulPasses == completed);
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
        if (argc == 2 && std::string_view(argv[1]) == "continuity")
        {
            TestTimestampGrid(receiver, config);
            TestStartFallback(receiver, config);
            TestPowerPolicy();
            return 0;
        }
        if (argc == 2 && std::string_view(argv[1]) == "recovery")
        {
            TestBackgroundRecovery(receiver, config);
            return 0;
        }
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
