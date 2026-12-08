#include "Application.h"
#include "imgui/imgui.h"
#include "imgui/imgui_impl_glfw.h"
#include "imgui/imgui_impl_opengl3.h"
#include <GLFW/glfw3.h>
#include "imgui/implot.h"

#include <algorithm>
#include <cstdio>
#include <stdexcept>

namespace {

void layoutWindow(float x, float y, float width, float height)
{
    const auto* viewport = ImGui::GetMainViewport();
    ImGui::SetNextWindowPos(ImVec2(viewport->WorkPos.x + x, viewport->WorkPos.y + y), ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowSize(ImVec2(width, height), ImGuiCond_FirstUseEver);
}

const char* spectrumStatus(rx::SpectrumState status)
{
    switch (status)
    {
    case rx::SpectrumState::Off: return "Monitoring off";
    case rx::SpectrumState::WaitingForFrame: return "Waiting for a fresh FFT";
    case rx::SpectrumState::Live: return "Live";
    case rx::SpectrumState::Failed: return "RX failed";
    }
    return "";
}

}

Application::Application(int width, int height)
{
    if (!glfwInit()) throw std::runtime_error("GLFW initialization failed");
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 0);
    const float scale = ImGui_ImplGlfw_GetContentScaleForMonitor(glfwGetPrimaryMonitor());
    window_ = glfwCreateWindow(static_cast<int>(width * scale), static_cast<int>(height * scale),
                               "SpectrumLab", nullptr, nullptr);
    if (!window_)
    {
        glfwTerminate();
        throw std::runtime_error("Could not create the SpectrumLab OpenGL window");
    }
    glfwMakeContextCurrent(window_);
    glfwSwapInterval(1);

    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImPlot::CreateContext();
    auto& io = ImGui::GetIO();
    io.IniFilename = "SpectrumLab.imgui.ini";
    io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard | ImGuiConfigFlags_NavEnableGamepad |
                      ImGuiConfigFlags_DockingEnable | ImGuiConfigFlags_ViewportsEnable;
    io.ConfigDpiScaleFonts = true;
    io.ConfigDpiScaleViewports = true;
    ImGui::StyleColorsDark();
    auto& style = ImGui::GetStyle();
    style.ScaleAllSizes(scale);
    style.FontScaleDpi = scale;
    style.WindowRounding = 0;
    style.Colors[ImGuiCol_WindowBg].w = 1;
    ImGui_ImplGlfw_InitForOpenGL(window_, true);
    ImGui_ImplOpenGL3_Init("#version 130");

#if defined(_WIN32)
    esp_ = std::make_unique<EspSdrReceiver>(esp_monitor_);
#endif
}

Application::~Application()
{
    if (connection_.joinable()) connection_.join();
    if (usrp_) usrp_->StopStream();
#if defined(_WIN32)
    StopEsp();
    if (esp_texture_) glDeleteTextures(1, &esp_texture_);
#endif
    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImPlot::DestroyContext();
    ImGui::DestroyContext();
    glfwDestroyWindow(window_);
    glfwTerminate();
}

void Application::ConnectReceiver()
{
    if (connection_.joinable()) connection_.join();
    connecting_ = true;
    connection_error_.clear();
    try
    {
        connection_ = std::jthread([this, args = std::string(device_args_.data())] {
            try
            {
                usrp_ = std::make_unique<USRPDevice>(args);
                connected_ = true;
            }
            catch (const std::exception& e) { connection_error_ = e.what(); }
            connecting_ = false;
        });
    }
    catch (const std::exception& e)
    {
        connection_error_ = e.what();
        connecting_ = false;
    }
}

void Application::ShowReceiver()
{
    layoutWindow(12, 12, 382, 540);
    if (ImGui::Begin("Receiver"))
    {
        if (!connected_.load())
        {
            const bool connecting = connecting_.load();
            ImGui::BeginDisabled(connecting);
            ImGui::InputTextWithHint("UHD device arguments", "Optional, e.g. addr=192.168.10.2",
                                     device_args_.data(), device_args_.size());
            if (ImGui::Button("Connect SDR")) ConnectReceiver();
            ImGui::EndDisabled();
            if (connecting_.load()) ImGui::TextDisabled("Discovering UHD receiver...");
            else if (!connection_error_.empty()) ImGui::TextWrapped("%s", connection_error_.c_str());
        }
        else
        {
            const auto info = usrp_->GetReceiverInfo();
            const auto state = usrp_->GetRxState();
            const auto status = usrp_->GetSpectrumState();
            ImGui::TextWrapped("%s  %s  %s", info.model.c_str(), info.subdevice.c_str(), info.serial.c_str());
            const auto apply = [&](auto operation) {
                try { operation(); control_error_.clear(); }
                catch (const std::exception& e) { control_error_ = e.what(); }
            };

            ImGui::BeginDisabled(state != rx::State::Idle);
            const auto channel = std::to_string(info.settings.channel);
            if (ImGui::BeginCombo("UHD RX channel", channel.c_str()))
            {
                for (size_t i = 0; i < info.channels; ++i)
                    if (ImGui::Selectable(std::to_string(i).c_str(), i == info.settings.channel))
                        apply([&] { usrp_->SetRxChannel(i); });
                ImGui::EndCombo();
            }
            if (ImGui::BeginCombo("RX antenna", info.settings.antenna.c_str()))
            {
                for (const auto& antenna : info.antennas)
                    if (ImGui::Selectable(antenna.c_str(), antenna == info.settings.antenna))
                        apply([&] { usrp_->SetRxAntenna(antenna); });
                ImGui::EndCombo();
            }
            ImGui::EndDisabled();
            if (state != rx::State::Idle) ImGui::TextDisabled("Stop monitoring to change the RX channel or antenna");

            ImGui::BeginDisabled(state != rx::State::Idle && status != rx::SpectrumState::Live);
            // Keep each edit in ImGui until Enter or the next deactivation.
            static double frequency = 0, gain = 0;
            static bool editing_frequency = false, editing_gain = false;
            if (!editing_frequency) frequency = info.settings.frequency_hz / 1e6;
            if (!editing_gain) gain = info.settings.rx_gain_db;
            ImGui::InputDouble("Frequency (MHz)", &frequency, 0, 0, "%.6f");
            if (ImGui::IsItemDeactivatedAfterEdit()) apply([&] { usrp_->SetFrequency(frequency); });
            editing_frequency = ImGui::IsItemActive();
            ImGui::InputDouble("RX gain (dB)", &gain, 0, 0, "%.1f");
            if (ImGui::IsItemDeactivatedAfterEdit()) apply([&] { usrp_->SetRXGain(gain); });
            editing_gain = ImGui::IsItemActive();

            char label[32];
            std::snprintf(label, sizeof(label), "%.3f MS/s", info.settings.rate_hz / 1e6);
            if (ImGui::BeginCombo("Sample rate", label))
            {
                for (const auto rate : usrp_->GetAvailableSamplingRates())
                {
                    std::snprintf(label, sizeof(label), "%.3f MS/s", rate);
                    if (ImGui::Selectable(label, std::abs(rate - info.settings.rate_hz / 1e6) < 1e-6))
                        apply([&] { usrp_->SetSamplingRate(rate); });
                }
                ImGui::EndCombo();
            }
            std::snprintf(label, sizeof(label), "%zu", usrp_->GetFFTSize());
            if (ImGui::BeginCombo("FFT points", label))
            {
                for (int exponent = MIN_FFT_EXPONENT; exponent <= MAX_FFT_EXPONENT; ++exponent)
                {
                    const size_t points = size_t{1} << exponent;
                    std::snprintf(label, sizeof(label), "%zu", points);
                    if (ImGui::Selectable(label, points == usrp_->GetFFTSize())) usrp_->SetFFTSize(points);
                }
                ImGui::EndCombo();
            }
            ImGui::EndDisabled();

            if (rx::canStart(state))
            {
                if (ImGui::Button(status == rx::SpectrumState::Failed ? "Retry monitoring" : "Start monitoring"))
                    usrp_->StartStream();
            }
            else if (ImGui::Button("Stop monitoring"))
                usrp_->DisableSpectrum();
            ImGui::SameLine();
            ImGui::TextDisabled("%s", spectrumStatus(status));
            if (!control_error_.empty()) ImGui::TextWrapped("%s", control_error_.c_str());
            if (const auto error = usrp_->GetRxError(); !error.empty()) ImGui::TextWrapped("%s", error.c_str());

            ImGui::SeparatorText("IQ recording");
            ImGui::BeginDisabled(status != rx::SpectrumState::Live || usrp_->IsRecording());
            ImGui::SliderFloat("Duration (s)", &recording_seconds_, 0.1f, 10.0f, "%.1f");
            if (ImGui::Button("Record raw IQ")) usrp_->StartRecording(recording_seconds_);
            ImGui::EndDisabled();
            const auto recording = usrp_->GetRecordingStatus();
            if (usrp_->IsRecording()) ImGui::TextUnformatted("Recording IQ...");
            else if (!recording.base.empty()) ImGui::TextWrapped("Saved %s", recording.base.string().c_str());
            if (!recording.issue.empty()) ImGui::TextWrapped("%s", recording.issue.c_str());

            if (ImGui::CollapsingHeader("RX diagnostics"))
            {
                const auto stats = usrp_->GetRxStatistics();
                const auto& iq = stats.integrity;
                using N = unsigned long long;
                ImGui::Text("Received / expected IQ   %llu / %llu", N(iq.received), N(iq.expected));
                ImGui::Text("Known missing IQ   %llu", N(iq.lost_samples));
                ImGui::Text("Unquantified losses   %llu", N(iq.unknown_loss_events));
                ImGui::Text("Overruns   %llu   Sequence errors   %llu", N(stats.overflows), N(stats.sequence_errors));
                ImGui::Text("Timeouts   %llu   FFT blocks   %llu", N(stats.timeouts), N(stats.fft_blocks));
                ImGui::TextWrapped("Last UHD metadata   %s", stats.last_error.c_str());
            }
        }
    }
    ImGui::End();
}

void Application::ShowSpectrum()
{
    if (connected_ && spectrum_.refresh([&](auto& bins, auto& settings) {
            return usrp_->TakeSpectrumFrame(bins, settings);
        }))
        spectrogram_.update(spectrum_.bins, spectrum_.settings);

    const auto viewport_size = ImGui::GetMainViewport()->WorkSize;
    const auto width = (std::max)(280.0f, viewport_size.x - 418);
    const auto height = (std::max)(220.0f, viewport_size.y / 2 - 22);
    layoutWindow(406, 12, width, height);
    if (ImGui::Begin("Spectrum"))
    {
        ImGui::Checkbox("Peak marker", &marker_);
        ImGui::SameLine();
        ImGui::Checkbox("20 kHz span", &narrow_span_);
        ImGui::SameLine();
        if (ImGui::Checkbox("Average", &spectrum_.average.enabled)) spectrum_.average.reset();
        if (spectrum_.average.enabled && ImGui::SliderFloat("Averaging time (s)", &spectrum_.average.seconds, 0.1f, 30))
            spectrum_.average.reset();
        ImGui::Checkbox("Legacy display correction", &legacy_correction_);
        if (spectrum_.bins.empty()) ImGui::TextDisabled("Start monitoring to display FFT data");
        else
        {
            const auto& rf = spectrum_.settings;
            ImGui::Text("%.6f MHz  |  %.3f MS/s  |  %.1f dB  |  RX %zu %s",
                        rf.frequency_hz / 1e6, rf.rate_hz / 1e6, rf.rx_gain_db, rf.channel, rf.antenna.c_str());
            FFTPlot(spectrum_.average.display(spectrum_.bins), rf, narrow_span_, marker_, legacy_correction_);
        }
    }
    ImGui::End();

    layoutWindow(406, height + 24, width, height);
    if (ImGui::Begin("Spectrogram"))
    {
        if (spectrogram_.data().empty()) ImGui::TextDisabled("Waiting for spectrum history");
        else SpectrogramPlot(spectrogram_);
    }
    ImGui::End();
}

#if defined(_WIN32)
void Application::StartEsp()
{
    if (esp_capture_.joinable()) esp_capture_.join();
    esp_->startStream();
    if (esp_mode_ == 0)
        esp_capture_ = std::jthread(&EspSdrReceiver::StreamIQData, esp_.get(),
            std::ref(esp_fft_), std::ref(esp_fft_ready_), std::ref(esp_mutex_));
    else
        esp_capture_ = std::jthread(&EspSdrReceiver::StreamImages, esp_.get(),
            std::ref(esp_image_), std::ref(esp_image_ready_), std::ref(esp_mutex_));
}

void Application::StopEsp()
{
    esp_->stopStream();
    if (esp_capture_.joinable()) esp_capture_.join();
}

void Application::ShowEsp()
{
    layoutWindow(12, 564, 382, 300);
    if (ImGui::Begin("ESP-SDR"))
    {
        if (!esp_->isConnected())
        {
            ImGui::InputText("Serial port", esp_port_.data(), esp_port_.size());
            if (ImGui::Button("Connect ESP-SDR") && esp_->connect(esp_port_.data()))
            {
                esp_rate_ = static_cast<int>(esp_->getSampleRate());
                esp_info_ = esp_->getInfo();
                esp_limits_ = esp_->getLimits();
            }
            if (!esp_->lastError().empty()) ImGui::TextWrapped("%s", esp_->lastError().c_str());
        }
        else
        {
            const bool streaming = esp_->isStreaming();
            // Wait for the worker after a device/read error before sending serial commands.
            if (!streaming && esp_capture_.joinable()) esp_capture_.join();
            if (ImGui::CollapsingHeader("Device information"))
            {
                ImGui::TextWrapped("%s", esp_info_.c_str());
                ImGui::TextWrapped("%s", esp_limits_.c_str());
            }
            ImGui::SliderInt("Frequency (MHz)", &esp_frequency_, 100, 6000);
            const bool retune = ImGui::IsItemDeactivatedAfterEdit();
            ImGui::SliderInt("Bandwidth (MHz)", &esp_bandwidth_, 11, 48);
            const bool change_bandwidth = ImGui::IsItemDeactivatedAfterEdit();
            ImGui::SliderInt("Gain", &esp_gain_, 0, 81);
            const bool change_gain = ImGui::IsItemDeactivatedAfterEdit();
            constexpr const char* rates[] = {"80 MS/s", "40 MS/s", "20 MS/s", "10 MS/s", "8 MS/s", "4 MS/s"};
            const bool change_rate = ImGui::Combo("Sample rate", &esp_rate_, rates, IM_ARRAYSIZE(rates));
            const int previous_mode = esp_mode_;
            ImGui::RadioButton("FFT", &esp_mode_, 0);
            ImGui::SameLine();
            ImGui::RadioButton("Image", &esp_mode_, 1);
            if (retune || change_bandwidth || change_gain || change_rate || previous_mode != esp_mode_)
            {
                if (streaming) StopEsp();
                if (retune) esp_->setFrequency(esp_frequency_);
                if (change_bandwidth) esp_->setBandwidth(esp_bandwidth_);
                if (change_gain) esp_->setManualGain(esp_gain_);
                if (change_rate) esp_->setSampleRate(esp_rate_);
                esp_average_.reset();
                esp_fft_ready_ = false;
                esp_image_ready_ = false;
                if (streaming) StartEsp();
            }
            if (!streaming && ImGui::Button("Start ESP-SDR")) StartEsp();
            if (streaming && ImGui::Button("Stop ESP-SDR")) StopEsp();
            ImGui::SameLine();
            if (ImGui::Button("Disconnect ESP-SDR"))
            {
                StopEsp();
                esp_->disconnect();
            }
            if (!esp_->isStreaming() && !esp_->lastError().empty())
                ImGui::TextWrapped("%s", esp_->lastError().c_str());
        }
    }
    ImGui::End();

    if (!esp_->isStreaming()) return;
    if (esp_mode_ == 0)
    {
        if (ImGui::Begin("ESP-SDR Spectrum"))
        {
            const auto rate = EspSdrReceiver::sampleRate(esp_rate_);
            if (ImGui::Checkbox("Average", &esp_average_.enabled)) esp_average_.reset();
            if (esp_fft_ready_)
            {
                std::lock_guard lock(esp_mutex_);
                esp_bins_.swap(esp_fft_);
                esp_fft_ready_ = false;
                esp_average_.update(esp_bins_, rate);
            }
            FFTPlot(esp_average_.display(esp_bins_), {esp_frequency_ * 1e6, rate, 0, 0, {}}, false, false, true);
        }
        ImGui::End();
    }
    else
    {
        if (ImGui::Begin("ESP-SDR Image"))
        {
            if (esp_image_ready_)
            {
                cv::Mat image;
                {
                    std::lock_guard lock(esp_mutex_);
                    image = esp_image_;
                    esp_image_ready_ = false;
                }
                if (!image.empty())
                {
                    if (!esp_texture_) glGenTextures(1, &esp_texture_);
                    glBindTexture(GL_TEXTURE_2D, esp_texture_);
                    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
                    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
                    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
                    const auto format = image.channels() == 1 ? GL_LUMINANCE : GL_RGB;
                    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, image.cols, image.rows, 0, format, GL_UNSIGNED_BYTE, image.ptr());
                    glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
                    glBindTexture(GL_TEXTURE_2D, 0);
                }
            }
            if (esp_texture_) ImGui::Image((ImTextureID)(intptr_t)esp_texture_, ImGui::GetContentRegionAvail());
        }
        ImGui::End();
    }
}
#endif

void Application::Run()
{
    while (!glfwWindowShouldClose(window_))
    {
        glfwPollEvents();
        if (glfwGetWindowAttrib(window_, GLFW_ICONIFIED))
        {
            ImGui_ImplGlfw_Sleep(10);
            continue;
        }
        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();
        ImGui::DockSpaceOverViewport();
        ShowReceiver();
        ShowSpectrum();
#if defined(_WIN32)
        ShowEsp();
#endif
        ImGui::Render();

        int width, height;
        glfwGetFramebufferSize(window_, &width, &height);
        glViewport(0, 0, width, height);
        glClearColor(0.10f, 0.11f, 0.12f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT);
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
        if (ImGui::GetIO().ConfigFlags & ImGuiConfigFlags_ViewportsEnable)
        {
            auto* context = glfwGetCurrentContext();
            ImGui::UpdatePlatformWindows();
            ImGui::RenderPlatformWindowsDefault();
            glfwMakeContextCurrent(context);
        }
        glfwSwapBuffers(window_);
    }
}
