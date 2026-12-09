#pragma once
#include "Spectrogram.h"

struct SweepResult;

void FFTPlot(const std::vector<float>& bins, const rx::Settings& rf,
             bool narrow_span = false, bool marker_to_peak = false, float height = -1);
void SpectrogramPlot(const Spectrogram& history);
void SweepPlot(const SweepResult& result, bool marker_to_peak);
