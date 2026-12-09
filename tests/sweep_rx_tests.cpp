#include "USRPDevice.h"
#include "mock_uhd_controls.h"
#include "test_helpers.h"

#include <iostream>

namespace {

using Sample = std::complex<int16_t>;
using mock_uhd::radio;
using mock_uhd::SweepFault;

void waitForIdle(USRPDevice& device)
{
    waitFor([&] { return !device.IsSweepRxActive(); });
    CHECK(device.GetRxState() == rx::State::Idle);
    CHECK(device.GetSpectrumState() == rx::SpectrumState::Off);
}

void checkBurstAndFrontend(USRPDevice& device)
{
    const auto live = device.GetReceiverInfo().settings;
    const auto receiver = device.GetReceiverInfo();
    CHECK(receiver.frequency_ranges_mhz.size() == 1);
    CHECK(receiver.frequency_ranges_mhz.front().min == 10);
    CHECK(receiver.frequency_ranges_mhz.front().max == 6000);
    CHECK(receiver.rf_bandwidth_hz == 160e6);
    CHECK(receiver.sample_rates_hz == std::vector<double>{10e6, 20e6, 50e6, 100e6, 200e6});

    radio.lo_sensor = false;
    CHECK(device.StartSweepRx([&](std::stop_token stop) {
        const auto info = device.ConfigureSweepRx(100e6, 17);
        CHECK(info.settings.rate_hz == 100e6 && info.settings.rx_gain_db == 17);
        const auto tuned = device.TuneSweepRx(985e6, stop);
        CHECK(tuned && tuned->center_hz == 985e6 && tuned->lo_hz == 985.002e6);
        CHECK(tuned->rf_bandwidth_hz == 160e6);
        std::vector<Sample> samples(8193);
        CHECK(device.CaptureSweepIQ(samples, stop));
        CHECK(samples.front() == Sample(8000, 0));
        const auto last = samples.back();
        CHECK(std::abs(std::hypot(last.real(), last.imag()) - 8000) < 2);
    }));
    waitForIdle(device);
    if (const auto error = device.GetSweepRxError(); !error.empty())
        throw std::runtime_error(error);
    CHECK(radio.sweep_samples == 8193);
    CHECK(device.GetReceiverInfo().settings == live);
    radio.lo_sensor = true;
}

void checkFaults(USRPDevice& device)
{
    const auto live = device.GetReceiverInfo().settings;
    for (const auto& [fault, issue] : {
        std::pair{SweepFault::Timeout, "TIMEOUT"},
        std::pair{SweepFault::Overflow, "OVERFLOW"},
        std::pair{SweepFault::Sequence, "OUT_OF_SEQUENCE"},
        std::pair{SweepFault::Gap, "discontinuity"},
        std::pair{SweepFault::Untimed, "timestamp"},
        std::pair{SweepFault::EarlyEnd, "incomplete burst"},
        std::pair{SweepFault::Unlocked, "lo_locked"},
    })
    {
        radio.sweep_fault = fault;
        std::atomic_bool complete = false;
        CHECK(device.StartSweepRx([&](std::stop_token stop) {
            device.ConfigureSweepRx(100e6, 17);
            if (device.TuneSweepRx(985e6, stop))
            {
                std::vector<Sample> samples(8193);
                complete = device.CaptureSweepIQ(samples, stop);
            }
        }));
        waitForIdle(device);
        CHECK(!complete);
        CHECK(device.GetSweepRxError().find(issue) != std::string::npos);
        CHECK(device.GetReceiverInfo().settings == live && radio.streams == 0);
    }
    radio.sweep_fault = SweepFault::None;
}

void checkStopAndSwitch(USRPDevice& device)
{
    const auto live = device.GetReceiverInfo().settings;
    const int previous = radio.sweep_starts;
    const int opens = radio.opens;
    // Fail the drain after cancelling the timed burst. Cleanup must reopen
    // with the saved Live settings before another owner is allowed to start.
    radio.fail_drain = true;
    std::atomic_bool sawStop = false;
    CHECK(device.StartSweepRx([&](std::stop_token stop) {
        device.ConfigureSweepRx(100e6, 21);
        CHECK(device.TuneSweepRx(985e6, stop));
        std::vector<Sample> samples(1'000'000);
        sawStop = !device.CaptureSweepIQ(samples, stop) && stop.stop_requested();
    }));
    waitFor([&] { return radio.sweep_starts > previous; });
    CHECK(!device.StartStream());
    CHECK(!device.SetRxChannel(1));
    CHECK(device.SetFrequency(900) == 985);
    device.DisableSpectrum();
    CHECK(device.IsSweepRxActive());
    device.RequestSweepStop();
    device.StopSweepRx();
    CHECK(sawStop && device.GetSweepRxError().empty());
    waitForIdle(device);
    CHECK(!radio.fail_drain && radio.opens == opens + 1);
    CHECK(device.GetReceiverInfo().settings == live);

    CHECK(device.StartStream());
    waitFor([&] { return device.GetSpectrumState() == rx::SpectrumState::Live; });
    CHECK(!device.StartSweepRx([](std::stop_token) {}));
    device.RequestSweepStop();
    CHECK(device.GetSpectrumState() == rx::SpectrumState::Live);
    std::vector<float> output;
    rx::Settings settings;
    waitFor([&] { return device.TakeSpectrumFrame(output, settings); });
    CHECK(settings == live && !output.empty());
    device.StopStream();
}

}

int main()
{
    try
    {
        {
            USRPDevice receiver;
            checkBurstAndFrontend(receiver);
            checkFaults(receiver);
            checkStopAndSwitch(receiver);
        }
        CHECK(radio.devices == 0 && radio.streams == 0 && !radio.overlap);
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
