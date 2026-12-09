#include "USRPDevice.h"
#include "SpectrumDisplay.h"
#include "mock_uhd/mock_uhd_controls.h"
#include "test_helpers.h"

#include <iostream>

using namespace std::chrono_literals;
using Phase = rx::SpectrumState;
using State = rx::State;

using mock_uhd::radio;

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
