#pragma once

#include "SweepConfig.h"

#include <complex>
#include <cstddef>
#include <cstdint>
#include <span>
#include <stop_token>
#include <vector>

#include <fftw3.h>

struct MeasurementFFTResult
{
    // Native FFTW order, with DC at index zero. Average is the squared mean
    // amplitude, so 10*log10(power) yields the correct level for every detector.
    std::span<const float> power;
    std::size_t fftCount = 0;
};

class MeasurementFFT
{
public:
    MeasurementFFT(double sampleRate, double rbw, double outputStep, double overlap);
    ~MeasurementFFT();
    MeasurementFFT(const MeasurementFFT&) = delete;
    MeasurementFFT& operator=(const MeasurementFFT&) = delete;

    std::size_t windowLength() const { return window_.size(); }
    std::size_t fftSize() const { return power_.size(); }
    std::size_t hop() const { return hop_; }
    double enbw() const { return enbw_; }
    double binWidth() const { return binWidth_; }

    // Only full windows are processed. The result remains valid until the
    // next call on this instance. Cancellation or no full window yields {}.
    MeasurementFFTResult measure(std::span<const std::complex<std::int16_t>> iq,
                                 SweepDetector detector, std::stop_token stop = {});

private:
    void accumulate(SweepDetector detector, std::size_t windows);

    std::vector<float> window_;
    std::vector<float> power_;
    std::vector<double> sums_;
    std::size_t hop_ = 0;
    std::size_t batchSize_ = 0;
    double enbw_ = 0.0;
    double binWidth_ = 0.0;
    double powerScale_ = 0.0;
    fftwf_complex* input_ = nullptr;
    fftwf_complex* output_ = nullptr;
    fftwf_plan plan_ = nullptr;
};
