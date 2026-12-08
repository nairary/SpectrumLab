#pragma once

#include "PlotFunctions.h"
#include "SpectrumDisplay.h"
#include "USRPDevice.h"

#include <array>
#include <atomic>
#include <memory>
#include <thread>

struct GLFWwindow;
#if defined(_WIN32)
#include "EspSdrReceiver.h"
#endif

class Application
{
public:
    Application(int width = 1440, int height = 900);
    ~Application();
    void Run();

private:
    void ConnectReceiver();
    void ShowReceiver();
    void ShowSpectrum();

    GLFWwindow* window_ = nullptr;
    std::unique_ptr<USRPDevice> usrp_;
    std::jthread connection_;
    std::atomic_bool connected_ = false, connecting_ = false;
    std::array<char, 256> device_args_{};
    std::string connection_error_, control_error_;
    SpectrumDisplay spectrum_;
    Spectrogram spectrogram_;
    bool marker_ = false, narrow_span_ = false, legacy_correction_ = false;
    float recording_seconds_ = 1.0f;

#if defined(_WIN32)
    void ShowEsp();
    void StartEsp();
    void StopEsp();

    MonitorParameters esp_monitor_{67500.0, 60.0, 2200, 1125};
    std::unique_ptr<EspSdrReceiver> esp_;
    std::jthread esp_capture_;
    std::mutex esp_mutex_;
    std::atomic_bool esp_fft_ready_ = false, esp_image_ready_ = false;
    std::vector<float> esp_fft_, esp_bins_;
    cv::Mat esp_image_;
    unsigned int esp_texture_ = 0;
    SpectrumAverage esp_average_;
    std::array<char, 64> esp_port_{"COM4"};
    std::string esp_info_, esp_limits_;
    int esp_frequency_ = 2400, esp_bandwidth_ = 48, esp_gain_ = 10, esp_mode_ = 0;
    int esp_rate_ = 2;
#endif
};
