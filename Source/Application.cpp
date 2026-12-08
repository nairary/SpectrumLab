#include "Application.h"
#include "imgui/imgui.h"
#include "imgui/imgui_internal.h"
#include "imgui/imgui_impl_glfw.h"
#include "imgui/imgui_impl_opengl3.h"
#include <GLFW/glfw3.h>
#include "imgui/implot.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <stdexcept>

namespace {

void showWorkspace()
{
    const ImGuiID workspace = ImHashStr("SpectrumLab UHD workspace");
    const auto* viewport = ImGui::GetMainViewport();
    if (!ImGui::DockBuilderGetNode(workspace))
    {
        ImGui::DockBuilderAddNode(workspace, ImGuiDockNodeFlags_DockSpace);
        ImGui::DockBuilderSetNodeSize(workspace, viewport->WorkSize);
        ImGuiID receiver, spectrum;
        const float fraction = std::clamp(382.0f / viewport->WorkSize.x, 0.2f, 0.42f);
        ImGui::DockBuilderSplitNode(workspace, ImGuiDir_Left, fraction, &receiver, &spectrum);
        ImGui::DockBuilderDockWindow("Receiver", receiver);
        ImGui::DockBuilderDockWindow("Spectrum", spectrum);
        ImGui::DockBuilderFinish(workspace);
    }
    ImGui::DockSpaceOverViewport(workspace, viewport);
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

}

Application::~Application()
{
    if (connection_.joinable()) connection_.join();
    if (usrp_) usrp_->StopStream();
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

            const bool can_edit = state == rx::State::Idle || status == rx::SpectrumState::Live;
            ImGui::BeginDisabled(!can_edit);
            const auto actual_frequency = info.settings.frequency_hz / 1e6;
            if (!editing_frequency_) frequency_ = actual_frequency;
            if (!editing_gain_) gain_ = info.settings.rx_gain_db;
            constexpr auto slider_flags = ImGuiSliderFlags_AlwaysClamp;
            const auto& frequency_range = info.frequency_mhz;
            ImGui::BeginDisabled(frequency_range.min == frequency_range.max);
            ImGui::SliderScalar("Frequency (MHz)", ImGuiDataType_Double, &frequency_,
                                &frequency_range.min, &frequency_range.max, "%.6f", slider_flags);
            if (can_edit && frequency_range.min != frequency_range.max && ImGui::IsItemDeactivatedAfterEdit() && frequency_ != actual_frequency)
                apply([&] { frequency_ = usrp_->SetFrequency(frequency_); });
            editing_frequency_ = ImGui::IsItemActive();
            ImGui::EndDisabled();

            const auto& gain_range = info.gain_db;
            ImGui::BeginDisabled(gain_range.min == gain_range.max);
            if (ImGui::SliderScalar("RX gain (dB)", ImGuiDataType_Double, &gain_,
                                    &gain_range.min, &gain_range.max, "%.1f", slider_flags))
                gain_ = std::clamp(std::round(gain_ * 2) / 2, gain_range.min, gain_range.max);
            if (can_edit && gain_range.min != gain_range.max && ImGui::IsItemDeactivatedAfterEdit() && gain_ != info.settings.rx_gain_db)
                apply([&] { gain_ = usrp_->SetRXGain(gain_); });
            editing_gain_ = ImGui::IsItemActive();
            ImGui::EndDisabled();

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
    const bool fresh_frame = connected_ && spectrum_.refresh([&](auto& bins, auto& settings) {
        return usrp_->TakeSpectrumFrame(bins, settings);
    });

    if (ImGui::Begin("Spectrum"))
    {
        ImGui::Checkbox("Peak marker", &marker_);
        ImGui::SameLine();
        ImGui::Checkbox("20 kHz span", &narrow_span_);
        ImGui::SameLine();
        if (ImGui::Checkbox("Average", &spectrum_.average.enabled)) spectrum_.average.reset();
        ImGui::SameLine();
        if (ImGui::Checkbox("Spectrogram", &show_spectrogram_) && !show_spectrogram_)
            spectrogram_.clear();
        if (spectrum_.average.enabled && ImGui::SliderFloat("Averaging time (s)", &spectrum_.average.seconds, 0.1f, 30))
            spectrum_.average.reset();

        if (show_spectrogram_ && fresh_frame)
            spectrogram_.update(spectrum_.bins, spectrum_.settings);

        if (spectrum_.bins.empty()) ImGui::TextDisabled("Start monitoring to display FFT data");
        else
        {
            const auto& rf = spectrum_.settings;
            ImGui::Text("%.6f MHz  |  %.3f MS/s  |  %.1f dB  |  RX %zu %s",
                        rf.frequency_hz / 1e6, rf.rate_hz / 1e6, rf.rx_gain_db, rf.channel, rf.antenna.c_str());
            const float plot_height = show_spectrogram_ ? ImGui::GetContentRegionAvail().y * 0.46f : -1;
            FFTPlot(spectrum_.average.display(spectrum_.bins), rf, narrow_span_, marker_, plot_height);
        }
        if (show_spectrogram_)
        {
            ImGui::SeparatorText("Spectrogram");
            if (spectrogram_.data().empty()) ImGui::TextDisabled("Waiting for a fresh FFT");
            else SpectrogramPlot(spectrogram_);
        }
    }
    ImGui::End();
}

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
        showWorkspace();
        ShowReceiver();
        ShowSpectrum();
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
