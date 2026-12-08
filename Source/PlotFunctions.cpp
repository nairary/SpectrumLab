#include "PlotFunctions.h"
#include "imgui/implot.h"

#include <cstdio>

namespace {

void drawPeakLabel(double frequency_khz, double level_dbfs)
{
    char label[80];
    std::snprintf(label, sizeof(label), "%.6f MHz | %.2f dBFS-like", frequency_khz / 1e3, level_dbfs);
    const auto bounds = ImPlot::GetPlotSize();
    const auto origin = ImPlot::GetPlotPos();
    const auto size = ImGui::CalcTextSize(label);
    constexpr float horizontal_padding = 4;
    if (size.x + 2 * horizontal_padding > bounds.x || size.y > bounds.y)
        return;

    const float peak_x = ImPlot::PlotToPixels(frequency_khz, level_dbfs).x;
    const float x = std::clamp(peak_x - size.x / 2, origin.x + horizontal_padding,
        origin.x + bounds.x - size.x - horizontal_padding);
    const float y = origin.y + (std::min)(18.0f, bounds.y - size.y);
    ImPlot::PushPlotClipRect();
    ImPlot::GetPlotDrawList()->AddText(ImVec2(x, y), ImGui::GetColorU32(ImGuiCol_Text), label);
    ImPlot::PopPlotClipRect();
}

}

void FFTPlot(const std::vector<float>& bins, const rx::Settings& rf,
             bool narrow_span, bool marker_to_peak, float height)
{
    if (bins.empty() || rf.rate_hz <= 0) return;
    const double center_khz = rf.frequency_hz / 1e3;
    const double bin_hz = rf.rate_hz / bins.size();
    std::vector<double> frequency(bins.size());
    std::vector<double> level(bins.size());
    for (size_t i = 0; i < bins.size(); ++i)
    {
        frequency[i] = (rf.frequency_hz - rf.rate_hz / 2 + i * bin_hz) / 1e3;
        level[i] = rx::fftLevelDbfs(bins[i]);
    }

    auto* options = ImGui::GetStateStorage();
    const auto x_id = ImGui::GetID("##spectrumAutoX");
    const auto y_id = ImGui::GetID("##spectrumAutoY");
    int x_axis = options->GetInt(x_id, ImPlotAxisFlags_AutoFit);
    int y_axis = options->GetInt(y_id, ImPlotAxisFlags_None);
    if (ImGui::CheckboxFlags("Auto fit frequency", &x_axis, ImPlotAxisFlags_AutoFit))
        options->SetInt(x_id, x_axis);
    ImGui::SameLine();
    if (ImGui::CheckboxFlags("Auto fit level", &y_axis, ImPlotAxisFlags_AutoFit))
        options->SetInt(y_id, y_axis);

    if (ImPlot::BeginPlot("##Spectrum", ImVec2(-1, height), ImPlotFlags_NoLegend))
    {
        ImPlot::SetupAxes("Frequency (kHz)", "FFT magnitude (dBFS-like)", x_axis, y_axis);
        ImPlot::SetupAxisLimits(ImAxis_Y1, -120, 0, ImPlotCond_Once);
        if (narrow_span)
            ImPlot::SetupAxisLimits(ImAxis_X1, center_khz - 10.0, center_khz + 10.0, ImGuiCond_Always);
        ImPlot::PlotLine("Spectrum", frequency.data(), level.data(), static_cast<int>(bins.size()));
        if (marker_to_peak)
        {
            const auto peak = std::max_element(level.begin(), level.end());
            if (peak != level.end() && std::isfinite(*peak))
            {
                const auto x = frequency[peak - level.begin()];
                ImPlot::PlotScatter("Peak", &x, &*peak, 1);
                drawPeakLabel(x, *peak);
            }
        }
        ImPlot::EndPlot();
    }
}

void SpectrogramPlot(const Spectrogram& history)
{
    if (history.data().empty()) return;
    const auto& rf = history.settings();
    const auto left = (rf.frequency_hz - rf.rate_hz / 2) / 1e3;
    const auto right = (rf.frequency_hz + rf.rate_hz / 2) / 1e3;
    const auto seconds = std::chrono::duration<double>(Spectrogram::row_period * Spectrogram::rows).count();
    ImPlot::PushColormap(ImPlotColormap_Viridis);
    if (ImPlot::BeginPlot("##Spectrogram", ImVec2(-1, -1), ImPlotFlags_NoLegend))
    {
        ImPlot::SetupAxes("Frequency (kHz)", "Time relative to latest row (s)",
                          ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
        ImPlot::PlotHeatmap("FFT magnitude (dBFS-like)", history.data().data(), Spectrogram::rows, history.width(),
                            Spectrogram::display_floor, 0, nullptr, ImPlotPoint(left, -seconds), ImPlotPoint(right, 0));
        ImPlot::EndPlot();
    }
    ImPlot::PopColormap();
}
