#pragma once
#include "Spectrogram.h"

void FFTPlot(const std::vector<float>& bins, const rx::Settings& rf,
             bool narrow_span = false, bool marker_to_peak = false, bool legacy_correction = false);
void SpectrogramPlot(const Spectrogram& history);
