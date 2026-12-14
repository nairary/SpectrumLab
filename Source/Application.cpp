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
#include <numeric>
#include <sstream>
#include <iomanip>
#include <type_traits>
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

constexpr double hz_per_mhz = 1e6;
constexpr double ms_per_second = 1000;

const char* detectorName(SweepDetector detector)
{
    switch (detector)
    {
    case SweepDetector::PositivePeak: return "Positive Peak";
    case SweepDetector::RMS: return "RMS";
    case SweepDetector::Average: return "Average";
    }
    return "";
}

bool inputScaled(const char* label, double& value, double scale, const char* format)
{
    double displayed = value / scale;
    if (!ImGui::InputDouble(label, &displayed, 0, 0, format))
        return false;
    const double edited = displayed * scale;
    if (!std::isfinite(edited))
        return false;
    value = edited;
    return true;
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
    glfwSetWindowUserPointer(window_, &sweep_);
    const auto windowChanged = [](GLFWwindow* window, int) {
        auto* sweep = static_cast<SweepEngine*>(glfwGetWindowUserPointer(window));
        sweep->UpdateWindow(glfwGetWindowAttrib(window, GLFW_FOCUSED), glfwGetWindowAttrib(window, GLFW_ICONIFIED));
    };
    windowChanged(window_, 0);
    glfwSetWindowFocusCallback(window_, windowChanged);
    glfwSetWindowIconifyCallback(window_, windowChanged);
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
    sweep_.StopAndJoin();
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
        constexpr const char* modes[] = {"Live Spectrum", "FFT Sweep"};
        int mode = static_cast<int>(mode_);
        if (ImGui::Combo("Mode", &mode, modes, IM_ARRAYSIZE(modes)))
        {
            mode_ = static_cast<Mode>(mode);
            if (mode_ == Mode::Sweep)
            {
                if (connected_) usrp_->DisableSpectrum();
            }
            else
                sweep_.RequestStop();
        }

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
            if (mode_ == Mode::Sweep) ShowSweepControls(nullptr);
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

            const bool sweep_running = sweep_.IsRunning();
            ImGui::BeginDisabled(state != rx::State::Idle || sweep_running);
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
            if (mode_ == Mode::Live && (state != rx::State::Idle || sweep_running))
                ImGui::TextDisabled("Stop RX to change the channel or antenna");

            if (mode_ == Mode::Sweep || sweep_running)
            {
                if (!control_error_.empty()) ImGui::TextWrapped("%s", control_error_.c_str());
                if (mode_ == Mode::Sweep) ShowSweepControls(&info);
                else ImGui::TextDisabled("Waiting for Sweep to release the receiver");
                ImGui::End();
                return;
            }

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

void Application::ShowSweepControls(const USRPDevice::ReceiverInfo* receiver)
{
    ImGui::SeparatorText("FFT Sweep");
    const bool running = sweep_.IsRunning();
    const auto progress = sweep_.Progress();
    auto& config = sweep_config_;
    const bool has_rates = receiver && !receiver->sample_rates_hz.empty();
    if (receiver && !running)
    {
        const auto& gain = receiver->gain_db;
        config.gainDb = std::isfinite(config.gainDb) ? std::clamp(config.gainDb, gain.min, gain.max) : gain.min;
        if (has_rates)
        {
            const auto& rates = receiver->sample_rates_hz;
            config.sampleRateHz = *std::min_element(rates.begin(), rates.end(), [&](double lhs, double rhs) {
                return std::abs(lhs - config.sampleRateHz) < std::abs(rhs - config.sampleRateHz);
            });
        }
    }

    ImGui::PushItemWidth(ImGui::GetContentRegionAvail().x * 0.48f);
    ImGui::BeginDisabled(running);
    inputScaled("Center Frequency (MHz)", config.centerHz, hz_per_mhz, "%.6f");
    inputScaled("Span (MHz)", config.spanHz, hz_per_mhz, "%.6f");
    double start = config.centerHz - config.spanHz / 2;
    double stop = config.centerHz + config.spanHz / 2;
    const bool start_edited = inputScaled("Start Frequency (MHz)", start, hz_per_mhz, "%.6f");
    const bool stop_edited = inputScaled("Stop Frequency (MHz)", stop, hz_per_mhz, "%.6f");
    if (start_edited || stop_edited)
    {
        config.centerHz = std::midpoint(start, stop);
        config.spanHz = stop - start;
    }
    inputScaled("RBW (MHz)", config.rbwHz, hz_per_mhz, "%.6f");
    inputScaled("Sweep Time (ms)", config.captureSeconds, 1 / ms_per_second, "%.3f");

    int points = static_cast<int>(config.points);
    if (ImGui::InputInt("Sweep Points", &points, 0))
        config.points = static_cast<std::size_t>(std::clamp(points, static_cast<int>(SweepConfig::minPoints),
                                                           static_cast<int>(SweepConfig::maxPoints)));

    if (ImGui::BeginCombo("Detector", detectorName(config.detector)))
    {
        for (const auto detector : {SweepDetector::PositivePeak, SweepDetector::RMS, SweepDetector::Average})
            if (ImGui::Selectable(detectorName(detector), config.detector == detector))
                config.detector = detector;
        ImGui::EndCombo();
    }
    double percent = config.overlap * 100;
    constexpr double min_percent = 0, max_percent = SweepConfig::maxOverlap * 100;
    if (ImGui::SliderScalar("FFT Overlap", ImGuiDataType_Double, &percent, &min_percent, &max_percent,
                            "%.1f%%", ImGuiSliderFlags_AlwaysClamp) && std::isfinite(percent))
        config.overlap = percent / 100;

    ImGui::BeginDisabled(!receiver);
    if (receiver)
    {
        const auto& gain = receiver->gain_db;
        ImGui::BeginDisabled(gain.min == gain.max);
        auto value = config.gainDb;
        if (ImGui::SliderScalar("RX gain (dB)", ImGuiDataType_Double, &value, &gain.min, &gain.max,
                                "%.1f", ImGuiSliderFlags_AlwaysClamp) && std::isfinite(value))
            config.gainDb = std::clamp(value, gain.min, gain.max);
        ImGui::EndDisabled();
    }
    else
        ImGui::InputDouble("RX gain (dB)", &config.gainDb);
    ImGui::EndDisabled();

    ImGui::BeginDisabled(!has_rates);
    char rate_label[32];
    std::snprintf(rate_label, sizeof(rate_label), "%.6f MS/s", config.sampleRateHz / hz_per_mhz);
    if (ImGui::BeginCombo("Sample Rate", rate_label))
    {
        if (has_rates)
        {
            for (std::size_t index = 0; index < receiver->sample_rates_hz.size(); ++index)
            {
                const double rate = receiver->sample_rates_hz[index];
                std::snprintf(rate_label, sizeof(rate_label), "%.6f MS/s", rate / hz_per_mhz);
                ImGui::PushID(static_cast<int>(index));
                if (ImGui::Selectable(rate_label, rate == config.sampleRateHz)) config.sampleRateHz = rate;
                ImGui::PopID();
            }
        }
        ImGui::EndCombo();
    }
    ImGui::EndDisabled();
    if (ImGui::TreeNode("Advanced capture settings"))
    {
        ImGui::Checkbox("Immediate Start (off: Timed Start)", &config.capture.immediate);
        ImGui::Checkbox("Reuse RX streamer", &config.capture.reuse);
        ImGui::Checkbox("High-resolution Windows timer", &config.capture.highResolution);
        ImGui::Checkbox("Background RX protection", &config.capture.backgroundProtection);
        ImGui::BeginDisabled(!config.capture.backgroundProtection);
        ImGui::Checkbox("Honor timer resolution", &config.capture.protectTimer);
        ImGui::Checkbox("Disable speed throttling", &config.capture.protectSpeed);
        ImGui::EndDisabled();
        ImGui::Checkbox("Set RX thread priority", &config.capture.setRxPriority);
        ImGui::BeginDisabled(!config.capture.setRxPriority);
        ImGui::Combo("RX priority", &config.capture.rxPriority, "Normal\0Above normal\0High\0");
        ImGui::EndDisabled();
        constexpr int sizes[] = {0, 16, 32, 64};
        int selected = static_cast<int>(std::ranges::find(sizes, config.capture.recvBufferMiB) - sizes);
        if (ImGui::Combo("UHD RX buffer", &selected, "UHD default\0" "16 MiB\0" "32 MiB\0" "64 MiB\0"))
            config.capture.recvBufferMiB = sizes[selected];
        ImGui::Checkbox("Auto-recover Continuous Sweep", &config.capture.autoRecover);
        ImGui::BeginDisabled(!config.capture.autoRecover || !config.capture.immediate);
        ImGui::Checkbox("Fall back to Timed after 2 failures", &config.capture.fallbackToTimed);
        ImGui::EndDisabled();
        ImGui::SliderInt("Timed Start Lead (ms)", &config.capture.leadMs, 2, 50, "%d", ImGuiSliderFlags_AlwaysClamp);
        ImGui::SliderInt("Drain Timeout (ms)", &config.capture.drainMs, 1, 20, "%d", ImGuiSliderFlags_AlwaysClamp);
        ImGui::SliderInt("Required Quiet Reads", &config.capture.quietReads, 1, 8, "%d", ImGuiSliderFlags_AlwaysClamp);
        ImGui::TreePop();
    }
    ImGui::EndDisabled();
    ImGui::PopItemWidth();

    const char* invalid = nullptr;
    if (!std::isfinite(config.spanHz) || config.spanHz <= 0 || !std::isfinite(start) || !std::isfinite(stop)
        || start < 0 || stop <= start)
        invalid = "Set a positive Span with Start Frequency below Stop Frequency.";
    else if (!std::isfinite(config.rbwHz) || config.rbwHz <= 0)
        invalid = "Set a positive RBW.";
    else if (!std::isfinite(config.captureSeconds) || config.captureSeconds <= 0)
        invalid = "Set a positive Sweep Time.";
    else if (receiver && (start / hz_per_mhz < receiver->frequency_mhz.min
                          || stop / hz_per_mhz > receiver->frequency_mhz.max))
        invalid = "Sweep frequencies exceed the UHD receiver range.";

    const auto state = receiver ? usrp_->GetRxState() : rx::State::Idle;
    const bool available = receiver && rx::canStart(state);
    ImGui::BeginDisabled(running || !available || !has_rates || invalid);
    if (ImGui::Button("Single Sweep")) sweep_.Start(*usrp_, config, false);
    ImGui::SameLine();
    if (ImGui::Button("Continuous Sweep")) sweep_.Start(*usrp_, config, true);
    ImGui::EndDisabled();
    ImGui::SameLine();
    ImGui::BeginDisabled(!running);
    if (ImGui::Button("Stop")) sweep_.RequestStop();
    ImGui::EndDisabled();

    if (invalid) ImGui::TextWrapped("%s", invalid);
    else if (!receiver) ImGui::TextDisabled("Connect the receiver to start a Sweep");
    else if (!has_rates) ImGui::TextWrapped("UHD reported no supported RX sample rates.");
    else if (!available && !running) ImGui::TextDisabled("Waiting for Live Spectrum to release RX");
    else if (config.spanHz / static_cast<double>(config.points - 1) > config.rbwHz / 2)
        ImGui::TextWrapped("The output grid is coarser than half the RBW. Narrow peaks may be undersampled.");

    if (running || progress.totalSegments != 0)
    {
        char segments[48];
        std::snprintf(segments, sizeof(segments), "%zu / %zu segments",
                      progress.completedSegments, progress.totalSegments);
        const float fraction = progress.totalSegments > 0
            ? static_cast<float>(progress.completedSegments) / static_cast<float>(progress.totalSegments) : 0.0f;
        ImGui::ProgressBar(fraction, ImVec2(-1, 0), segments);
    }
    if (!progress.status.empty()) ImGui::TextWrapped("%s", progress.status.c_str());
    if (progress.retries)
        ImGui::TextColored(ImVec4(1, 0.75f, 0.25f, 1), "RX retries this session: %u", progress.retries);
    if (progress.fallbackActive)
        ImGui::TextColored(ImVec4(1, 0.75f, 0.25f, 1), "Immediate failed twice. Using Timed Start.");
    if (!progress.warning.empty()) ImGui::TextWrapped("Last RX warning: %s", progress.warning.c_str());
    if (running && progress.actualCenterHz > 0)
    {
        ImGui::Text("Actual tuned center %.6f MHz", progress.actualCenterHz / hz_per_mhz);
        if (progress.loHz > 0) ImGui::Text("Actual SDR LO %.6f MHz", progress.loHz / hz_per_mhz);
        ImGui::Text("Actual sample rate %.3f MS/s", progress.actualRateHz / hz_per_mhz);
    }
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

namespace
{
template<class Fields>
void diagnosticsTable(const char* label, const Fields& fields, const SweepTimingDiagnostics& report,
                      const SweepSegmentDiagnostics& sum, std::ostream* copy)
{
    const float height = copy ? 0 : ImGui::GetFrameHeightWithSpacing() *
        static_cast<float>((std::min)(report.segments.size() + 3, std::size_t{9}));
    const bool visible = !copy && ImGui::BeginTable(label, 1 + std::size(fields),
        ImGuiTableFlags_RowBg | ImGuiTableFlags_Borders | ImGuiTableFlags_ScrollX |
        ImGuiTableFlags_SizingFixedFit | ImGuiTableFlags_Resizable | ImGuiTableFlags_ScrollY, ImVec2(0, height));
    if (!copy && !visible) return;
    if (copy) *copy << label << "\nSegment";
    else
    {
        ImGui::TableSetupScrollFreeze(1, 1);
        ImGui::TableSetupColumn("Segment");
    }
    for (const auto& field : fields)
    {
        if (copy) *copy << '\t' << field.name;
        else ImGui::TableSetupColumn(field.name);
    }
    if (copy) *copy << '\n';
    else ImGui::TableHeadersRow();

    for (size_t i = 0; i <= report.segments.size(); ++i)
    {
        const bool total = i == report.segments.size();
        const auto& segment = total ? sum : report.segments[i];
        const auto row = total ? "Sum" : std::to_string(i + 1);
        if (copy) *copy << row;
        else
        {
            ImGui::TableNextRow();
            ImGui::TableNextColumn();
            ImGui::TextUnformatted(row.c_str());
        }
        for (const auto& field : fields)
        {
            const auto value = segment.*field.member;
            if (copy) *copy << '\t' << value;
            else if (ImGui::TableNextColumn())
            {
                if constexpr (std::is_floating_point_v<decltype(value)>) ImGui::Text("%.3f", value);
                else ImGui::Text("%llu", static_cast<unsigned long long>(value));
            }
        }
        if (copy) *copy << '\n';
    }
    if (!copy) ImGui::EndTable();
}

void showSweepDiagnostics(const SweepEngine& sweep)
{
    if (!ImGui::CollapsingHeader("Sweep diagnostics")) return;
    const auto history = sweep.Diagnostics();
    if (!history.latest)
    {
        ImGui::TextDisabled("Waiting for the first pass");
        return;
    }
    static int view = 0;
    constexpr const char* views[] = {"Latest pass", "First pass", "Last successful pass", "Last failed pass"};
    ImGui::Combo("Report", &view, views, 4);
    const SweepTimingDiagnostics* reports[] = {history.latest.get(), history.first.get(), history.lastSuccess.get(), history.lastFailure.get()};
    const auto* selected = reports[view];
    if (!selected) { ImGui::TextDisabled("No matching pass yet"); return; }
    const auto& report = *selected;
    const auto& config = report.config;
    const auto sum = report.totals();
    const auto stats = sweepWallStats(history.successfulWallMs);
    std::ostringstream details;
    details << std::fixed << std::setprecision(3)
            << views[view] << " | " << report.status
            << "\nSweep center " << config.centerHz / 1e6 << " MHz | Span " << config.spanHz / 1e6
            << " MHz | RBW " << config.rbwHz / 1e6 << " MHz | Requested rate " << config.sampleRateHz / 1e6
            << " MS/s | " << config.points << " points | Gain " << config.gainDb << " dB | "
            << detectorName(config.detector) << " | Overlap " << config.overlap * 100 << "%"
            << "\nRequested IQ time " << config.captureSeconds * 1000 << " ms | FFT count " << report.fftCount
            << " | START lead " << config.capture.leadMs << " ms | Drain timeout " << config.capture.drainMs
            << " ms | Quiet reads " << config.capture.quietReads
            << " | " << (config.capture.immediate ? "Immediate" : "Timed")
            << " | Reuse " << config.capture.reuse << " | Timer " << report.timerStatus
            << " | Mean RF sleep_for(1 ms): " << report.sleepProbeMs << " ms"
            << "\nWall " << report.total << " ms | Setup " << report.setup << " ms | Finalize " << report.finalize
            << " ms | Unexplained residual " << report.residual() << " ms";
    constexpr const char* priorities[] = {"Normal", "Above normal", "High"};
    details << "\nBackground protection " << config.capture.backgroundProtection
            << " | RX priority " << (config.capture.setRxPriority ? priorities[config.capture.rxPriority] : "Inherited")
            << " | Timer protection " << config.capture.protectTimer << " | Speed protection " << config.capture.protectSpeed
            << " | Fallback enabled " << config.capture.fallbackToTimed << " | Fallback active " << report.fallbackActive
            << " | Auto recovery " << config.capture.autoRecover << "\n" << report.systemStatus;
    if (report.session == history.session && !history.restoreStatus.empty())
        details << "\n" << history.restoreStatus;
    details << "\nUHD recv_buff_size request: ";
    if (config.capture.recvBufferMiB) details << config.capture.recvBufferMiB << " MiB";
    else details << "default";
    details << " | Actual size unavailable via rx_streamer";
    const auto windowLine = [&](const char* label, const SweepWindowState& state) {
        details << "\n" << label << " | Focused " << state.focused << " | Minimized " << state.minimized
                << " | Last change (Unix ms) " << state.changedUnixMs << " | Event " << state.transitions;
    };
    windowLine("Window at start", report.windowStart);
    windowLine("Window at end", report.windowEnd);
    const auto blockLine = [&](const char* label, const SweepBlockMetadata& block) {
        details << "\n" << label << " | has_time_spec=" << block.hasTime << " time_spec=";
        if (block.hasTime) details << std::setprecision(9) << block.timeSeconds << std::setprecision(3);
        else details << "N/A";
        details << " start_of_burst=" << block.sob << " end_of_burst=" << block.eob
                << " fragment_offset=" << block.fragmentOffset << " more_fragments=" << block.moreFragments
                << " first_sample=" << (block.firstSample ? std::to_string(*block.firstSample) : "N/A")
                << " previous_last_tick=" << (block.previousLastTick ? std::to_string(*block.previousLastTick) : "N/A")
                << " metadata.error_code=" << block.errorCode << " out_of_sequence=" << block.outOfSequence
                << " count=" << block.count;
        if (block.hasTime)
            details << " full_secs=" << block.fullSeconds << " frac_secs=" << std::defaultfloat
                    << std::setprecision(17) << block.fractionalSeconds << std::fixed << std::setprecision(3)
                    << " master_ticks=" << (block.masterTicks ? std::to_string(*block.masterTicks) : "N/A");
    };
    const auto boundaryLines = [&](const SweepBoundary& event) {
        details << "\n" << event.reason << " | accepted_before=" << event.acceptedBefore
                << " expected_first_sample=" << (event.expected ? std::to_string(*event.expected) : "N/A")
                << " actual_first_sample=" << (event.actual ? std::to_string(*event.actual) : "N/A")
                << " signed_delta_samples=";
        if (event.difference)
            details << std::showpos << std::setprecision(9) << *event.difference << std::noshowpos << std::setprecision(3);
        else details << "N/A";
        if (event.previous && event.previous->firstSample && event.current.firstSample)
        {
            const auto absoluteDelta = static_cast<long double>(*event.current.firstSample) -
                                       *event.previous->firstSample - event.previous->count;
            details << " absolute_tick_delta_samples=" << std::showpos << absoluteDelta << std::noshowpos;
        }
        if (event.previous) blockLine("Previous block", *event.previous);
        blockLine("Current block", event.current);
    };
    double acceptedMs = 0;
    for (std::size_t i = 0; i < report.segments.size(); ++i)
    {
        const auto& seg = report.segments[i];
        details << "\nSegment " << i + 1;
        if (seg.rateHz > 0)
        {
            const double dwell = seg.accepted * 1000.0 / seg.rateHz;
            acceptedMs += dwell;
            details << " | Tuned " << seg.centerHz / 1e6 << " MHz | LO " << seg.loHz / 1e6
                    << " MHz | Fs " << seg.rateHz / 1e6 << " MS/s | Accepted IQ " << dwell << " ms";
        }
        else details << " | No tune readback";
        details << " | Max recv gap " << seg.maxRecvGapMs << " ms | Max recv duration " << seg.maxRecvMs << " ms";
        if (seg.firstRead && (!seg.firstAdmitted || seg.stale)) blockLine("First read", *seg.firstRead);
        if (seg.generation)
            details << "\nGeneration " << seg.generation << " | " << (seg.reusedStream ? "Reused" : "Fresh")
                    << " | " << (seg.immediateStart ? "Immediate" : "Timed") << " | Fs " << seg.rateHz
                    << " Hz | Master clock " << seg.masterClockHz << " Hz";
        if (seg.firstAdmitted) blockLine("First accepted", *seg.firstAdmitted);
        if (seg.rejectedBoundary) boundaryLines(*seg.rejectedBoundary);
        if (seg.roundingBoundary) boundaryLines(*seg.roundingBoundary);
    }
    details << "\nCapture elapsed " << sum.capture << " ms | Accepted IQ " << acceptedMs
            << " ms | Capture overhead " << sum.capture - acceptedMs << " ms";
    details << "\nSuccessful passes since launch (all modes): " << history.successfulPasses
            << " | Failed " << history.failedPasses << " | Auto retries " << history.retries
            << " | Recovered passes " << history.recoveredPasses
            << " (latest configuration rolling statistics, n=" << history.successfulWallMs.size() << ")";
    if (report.config == history.latest->config && !history.successfulWallMs.empty())
        details << " | Wall ms: min " << stats.minimum << ", mean " << stats.mean << ", median " << stats.median
                << ", P95 " << stats.p95 << ", max " << stats.maximum;
    details << "\nFirst pass since launch: " << history.first->total << " ms | " << history.first->status;
    ImGui::BeginChild("Report details", ImVec2(0, ImGui::GetTextLineHeightWithSpacing() * 10));
    ImGui::TextWrapped("%s", details.str().c_str());
    ImGui::EndChild();
    ImGui::TextWrapped("Times in ms. Drain recv, all recv, capture elapsed and IQ arrival intervals overlap other timings. "
                       "Arrival intervals require a corresponding received or accepted IQ block.");
    if (ImGui::Button("Copy diagnostics report"))
    {
        details << '\n';
        diagnosticsTable("Timing (ms; final six columns nested)", sweepTimes, report, sum, &details);
        diagnosticsTable("IQ counters", sweepCounts, report, sum, &details);
        ImGui::SetClipboardText(details.str().c_str());
    }
    ImGui::TextUnformatted("Timing (ms)");
    diagnosticsTable("Timing (ms)", sweepTimes, report, sum, nullptr);
    ImGui::TextUnformatted("IQ counters");
    diagnosticsTable("IQ counters", sweepCounts, report, sum, nullptr);
}
}

void Application::ShowSweepSpectrum()
{
    if (ImGui::Begin("Spectrum"))
    {
        showSweepDiagnostics(sweep_);
        const auto result = sweep_.Result();
        if (!result)
        {
            ImGui::TextDisabled("Start an FFT Sweep to display the measured trace");
        }
        else
        {
            if (sweep_.IsRunning() || sweep_.Progress().failed)
                ImGui::TextDisabled("Last completed Sweep");
            const auto& config = result->config;
            ImGui::TextWrapped("Center %.6f MHz | Span %.6f MHz | RBW %.6f MHz | Sweep Time %.3f ms",
                               config.centerHz / hz_per_mhz, config.spanHz / hz_per_mhz,
                               config.rbwHz / hz_per_mhz, config.captureSeconds * ms_per_second);
            ImGui::TextWrapped("%s | %zu points | %zu segments | %zu FFTs", detectorName(config.detector),
                               result->points.size(), result->segmentCount, result->fftCount);
            ImGui::TextWrapped("Capture %.3f ms IQ (%.3f ms elapsed) | Tuning %.3f ms | DSP %.3f ms | Total %.3f ms",
                               result->captureSeconds * ms_per_second, result->captureWallSeconds * ms_per_second,
                               result->tuneSeconds * ms_per_second, result->processingSeconds * ms_per_second,
                               result->totalSeconds * ms_per_second);
            ImGui::TextWrapped("Actual RX %.3f MS/s | Gain %.1f dB | ENBW %.6f MHz",
                               result->actualRateHz / hz_per_mhz, result->actualGainDb, result->enbwHz / hz_per_mhz);
            if (std::ranges::any_of(result->points, [](const auto& point) { return !point.valid; }))
                ImGui::TextWrapped("%s", result->status.c_str());
            ImGui::Checkbox("Peak marker", &sweep_marker_);
            ImGui::SameLine();
            SweepPlot(*result, sweep_marker_);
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
        if (mode_ == Mode::Sweep) ShowSweepSpectrum();
        else ShowSpectrum();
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
