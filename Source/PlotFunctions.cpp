#include "PlotFunctions.h"
#include "imgui/implot.h"

namespace {

const std::vector<double> FREQUENCIES = std::vector<double>{5, 10, 60, 100, 200, 300, 400, 500, 600, 700, 800, 900, 1000, 1100, 1200, 1300, 1400, 1500, 1600, 1700, 1800, 1900, 2000, 2100, 2200,
2300, 2400, 2500, 2600, 2700, 2800, 2900, 3000, 3100, 3200, 3300, 3400, 3500, 3600, 3700, 3800, 3900, 4000, 4100, 4200, 4300, 4400, 4500, 4600, 4700, 4800, 4900,
5000, 5100, 5200, 5300, 5400, 5500, 5600, 5700, 5800, 5900, 6000, 6100 };



const std::vector<double> CALIBRATION_COEFFICIENTS = std::vector<double>{ -89.25,-89.25, -85.34, -85.26,-83.87,-84.35,-84.12,-90.93,-91.42,-90.74,-88.92,-88.76,-88.78,-86.92,-87.25,-86.40,-84.09,-88.26,-87.70,-86.66,-87.57,-87.00,-84.34,-85.24,-84.23,-82.33,-83.05,-81.93,-80.66,-81.13,-80.41,-78.67,-79.06,-79.49,-79.38,
-79.98,-79.33,-78.71,-80.38,-79.19,-77.03,-77.82,-76.49,-75.89,-75.33,-73.47,-73.95,-73.14,-72.52,-72.86,-72.66,-72.43,-72.73,-73.22,-71.93,-72.42,-72.88,-70.58,-71.29,-70.49,-67.79,-66.98,-63.42 };

template<typename T>
std::vector<T> log_lin_interp(const std::vector<T>& frequencies)
{
	std::vector<T> result(frequencies.size());
	for (size_t i = 0; i < result.size(); i++)
	{
		T f = frequencies[i];
		for (size_t j = 0; j < FREQUENCIES.size()-1; j++)
		{
			if (f >= FREQUENCIES[j] && f < FREQUENCIES[j + 1])
			{
				T a = CALIBRATION_COEFFICIENTS[j];
				T b = CALIBRATION_COEFFICIENTS[j + 1];
				T f_a = FREQUENCIES[j];
				T f_b = FREQUENCIES[j + 1];
				result[i] = (b*std::log10(f/f_a) + a*std::log10(f_b/f))/std::log10(f_b / f_a);
				break;
			}
		}
	}
	return result;
}

}

void FFTPlot(const std::vector<float>& bins, const rx::Settings& rf,
             bool narrow_span, bool marker_to_peak, bool legacy_correction)
{
    if (bins.empty() || rf.rate_hz <= 0) return;
    const double center_khz = rf.frequency_hz / 1e3;
    const double bin_hz = rf.rate_hz / bins.size();
    std::vector<double> frequency(bins.size());
    std::vector<double> level(bins.size());
    std::vector<double> mhz;
    if (legacy_correction) mhz.resize(bins.size());
    for (size_t i = 0; i < bins.size(); ++i)
    {
        frequency[i] = (rf.frequency_hz - rf.rate_hz / 2 + i * bin_hz) / 1e3;
        level[i] = rx::fftLevelDbfs(bins[i]);
        if (legacy_correction) mhz[i] = frequency[i] / 1e3;
    }
    if (legacy_correction)
    {
        const auto correction = log_lin_interp(mhz);
        for (size_t i = 0; i < bins.size(); ++i)
            level[i] = bins[i] + correction[i] - rf.rx_gain_db;
    }

    auto* options = ImGui::GetStateStorage();
    const auto x_id = ImGui::GetID("##spectrumAutoX");
    const auto y_id = ImGui::GetID("##spectrumAutoY");
    int x_axis = options->GetInt(x_id, ImPlotAxisFlags_AutoFit);
    int y_axis = options->GetInt(y_id, ImPlotAxisFlags_AutoFit);
    if (ImGui::CheckboxFlags("Auto fit frequency", &x_axis, ImPlotAxisFlags_AutoFit))
        options->SetInt(x_id, x_axis);
    ImGui::SameLine();
    if (ImGui::CheckboxFlags("Auto fit level", &y_axis, ImPlotAxisFlags_AutoFit))
        options->SetInt(y_id, y_axis);

    if (ImPlot::BeginPlot("##Spectrum", ImVec2(-1, -1), ImPlotFlags_NoLegend))
    {
        ImPlot::SetupAxes("Frequency (kHz)", legacy_correction ? "Legacy corrected level (dB)" : "FFT magnitude (dBFS-like)",
                          x_axis, y_axis);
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
                ImPlot::Annotation(x, *peak, ImVec4(0.15f, 0.15f, 0.15f, 1), ImVec2(0, -10),
                                   true, "%.3f MHz | %.2f dB", x / 1e3, *peak);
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
