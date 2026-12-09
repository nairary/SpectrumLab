#pragma once

#include "PlotFunctions.h"
#include "SpectrumDisplay.h"
#include "SweepEngine.h"
#include "USRPDevice.h"

#include <array>
#include <atomic>
#include <memory>
#include <thread>

struct GLFWwindow;

class Application
{
public:
    Application(int width = 1440, int height = 900);
    ~Application();
    void Run();

private:
    enum class Mode { Live, Sweep };

    void ConnectReceiver();
    void ShowReceiver();
    void ShowSweepControls(const USRPDevice::ReceiverInfo* receiver);
    void ShowSpectrum();
    void ShowSweepSpectrum();

    GLFWwindow* window_ = nullptr;
    std::unique_ptr<USRPDevice> usrp_;
    std::jthread connection_;
    SweepEngine sweep_;
    std::atomic_bool connected_ = false, connecting_ = false;
    std::array<char, 256> device_args_{};
    std::string connection_error_, control_error_;
    SpectrumDisplay spectrum_;
    Spectrogram spectrogram_;
    bool marker_ = false, narrow_span_ = false, show_spectrogram_ = false;
    bool editing_frequency_ = false, editing_gain_ = false;
    double frequency_ = 0, gain_ = 0;
    float recording_seconds_ = 1.0f;
    Mode mode_ = Mode::Live;
    SweepConfig sweep_config_;
    bool sweep_marker_ = false;
};
