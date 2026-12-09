#include "MeasurementFFT.h"

#include "FFTWPlanning.h"
#include "RxDiagnostics.h"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>

namespace
{
constexpr std::size_t maxFFTSize = 1U << 20;
constexpr std::size_t maxBatchElements = 1U << 20;
constexpr std::size_t maxBatchSize = 32;
constexpr auto fftSizeLimit = "FFT size exceeds the CPU sweep limit of 1,048,576 bins";

// Avoid large prime factors without constraining the FFT to powers of two.
std::size_t smoothLength(std::size_t length)
{
    for (; length <= maxFFTSize; ++length)
    {
        std::size_t remaining = length;
        for (const std::size_t radix : {2, 3, 5})
            while (remaining % radix == 0) remaining /= radix;
        if (remaining == 1) return length;
    }
    throw std::invalid_argument(fftSizeLimit);
}

double gaussian(double position, double sigma)
{
    const double scaled = position / sigma;
    return std::exp(-0.5 * scaled * scaled);
}

double halfRbwResponse(std::size_t halfLength, double sigma, double phaseStep)
{
    double amplitude = 1.0;
    double sum = 1.0;
    for (std::size_t offset = 1; offset <= halfLength; ++offset)
    {
        const double weight = 2.0 * gaussian(static_cast<double>(offset), sigma);
        amplitude += weight * std::cos(phaseStep * static_cast<double>(offset));
        sum += weight;
    }
    return amplitude / sum;
}

double calibratedSigma(double sigma, std::size_t halfLength, double phaseStep)
{
    constexpr double targetAmplitude = 0.7071067811865475244;
    constexpr double tolerance = 0.0004;
    if (std::abs(halfRbwResponse(halfLength, sigma, phaseStep) - targetAmplitude) <= tolerance)
        return sigma;

    // Sampling affects very short Gaussian windows. Keep the nominal length
    // and adjust sigma to match the discrete response at half the requested RBW.
    double lower = sigma * 0.5;
    double upper = sigma * 2.0;
    if (halfRbwResponse(halfLength, lower, phaseStep) < targetAmplitude ||
        halfRbwResponse(halfLength, upper, phaseStep) > targetAmplitude)
        throw std::invalid_argument("RBW cannot be represented by the discrete window");
    for (int step = 0; step < 24; ++step)
    {
        const double mid = (lower + upper) * 0.5;
        if (halfRbwResponse(halfLength, mid, phaseStep) > targetAmplitude)
            lower = mid;
        else
            upper = mid;
    }
    return (lower + upper) * 0.5;
}
}

MeasurementFFT::MeasurementFFT(double sampleRate, double rbw, double outputStep, double overlap)
{
    if (!std::isfinite(sampleRate) || !std::isfinite(rbw) || !std::isfinite(outputStep) ||
        !std::isfinite(overlap) || sampleRate <= 0.0 || rbw <= 0.0 || rbw > sampleRate ||
        outputStep <= 0.0 || overlap < 0.0 || overlap >= 1.0)
        throw std::invalid_argument("Invalid sample rate, RBW, frequency step or FFT overlap");

    const double sigma = std::sqrt(std::numbers::ln2) / std::numbers::pi * (sampleRate / rbw);
    const double halfLength = std::round(4.0 * sigma);
    const double windowLength = 2.0 * halfLength + 1.0;
    const double gridLength = std::ceil(sampleRate / std::min(outputStep, rbw * 0.25));
    if (windowLength > maxFFTSize || gridLength > maxFFTSize)
        throw std::invalid_argument(fftSizeLimit);

    const std::size_t length = static_cast<std::size_t>(windowLength);
    const std::size_t bins = smoothLength(std::max(length, static_cast<std::size_t>(gridLength)));
    hop_ = std::max<std::size_t>(1, static_cast<std::size_t>(std::floor(length * (1.0 - overlap))));
    batchSize_ = std::min(maxBatchSize, maxBatchElements / bins);
    binWidth_ = sampleRate / static_cast<double>(bins);

    window_.resize(length);
    power_.resize(bins);
    sums_.resize(bins);
    // Calibrate the response independently of zero-padding and the output grid.
    const double actualSigma = calibratedSigma(sigma, length / 2, std::numbers::pi * (rbw / sampleRate));
    double sum = 0.0;
    double sumSquares = 0.0;
    for (std::size_t n = 0; n < length; ++n)
    {
        window_[n] = static_cast<float>(gaussian(static_cast<double>(n) - halfLength, actualSigma)
                                        / rx::sc16_scale);
        const double weight = static_cast<double>(window_[n]) * rx::sc16_scale;
        sum += weight;
        sumSquares += weight * weight;
    }
    powerScale_ = 1.0 / (sum * sum);
    enbw_ = (sumSquares * powerScale_) * sampleRate;

    const std::size_t batchElements = bins * batchSize_;
    std::unique_lock lock(fftwPlanningMutex());
    input_ = fftwf_alloc_complex(batchElements);
    output_ = fftwf_alloc_complex(batchElements);
    if (input_ && output_)
    {
        const int shape = static_cast<int>(bins);
        plan_ = fftwf_plan_many_dft(1, &shape, static_cast<int>(batchSize_), input_,
                                   nullptr, 1, shape, output_, nullptr, 1, shape,
                                   FFTW_FORWARD, FFTW_ESTIMATE);
    }
    if (!plan_)
    {
        fftwf_free(input_);
        fftwf_free(output_);
        throw std::runtime_error("Could not allocate the sweep FFT buffers or create the FFTW plan");
    }
    // FFTW_ESTIMATE leaves the arrays unchanged. Clear padding once.
    for (std::size_t index = 0; index < batchElements; ++index)
    {
        input_[index][0] = 0.0f;
        input_[index][1] = 0.0f;
    }
}

MeasurementFFT::~MeasurementFFT()
{
    std::unique_lock lock(fftwPlanningMutex());
    fftwf_destroy_plan(plan_);
    fftwf_free(input_);
    fftwf_free(output_);
}

void MeasurementFFT::accumulate(SweepDetector detector, std::size_t windows)
{
    const std::size_t bins = fftSize();
    for (std::size_t row = 0; row < windows; ++row)
    {
        const fftwf_complex* spectrum = output_ + row * bins;
        switch (detector)
        {
        case SweepDetector::PositivePeak:
            for (std::size_t bin = 0; bin < bins; ++bin)
            {
                const auto& value = spectrum[bin];
                const float squared = value[0] * value[0] + value[1] * value[1];
                power_[bin] = std::max(power_[bin], squared);
            }
            break;
        case SweepDetector::RMS:
            for (std::size_t bin = 0; bin < bins; ++bin)
            {
                const auto& value = spectrum[bin];
                sums_[bin] += value[0] * value[0] + value[1] * value[1];
            }
            break;
        case SweepDetector::Average:
            for (std::size_t bin = 0; bin < bins; ++bin)
            {
                const auto& value = spectrum[bin];
                sums_[bin] += std::sqrt(value[0] * value[0] + value[1] * value[1]);
            }
            break;
        }
    }
}

MeasurementFFTResult MeasurementFFT::measure(std::span<const std::complex<std::int16_t>> iq,
                                             SweepDetector detector, std::stop_token stop)
{
    const std::size_t length = windowLength();
    if (iq.size() < length || stop.stop_requested()) return {};
    const std::size_t totalWindows = 1 + (iq.size() - length) / hop_;
    const std::size_t bins = fftSize();
    std::ranges::fill(power_, 0.0f);
    if (detector != SweepDetector::PositivePeak) std::ranges::fill(sums_, 0.0);

    for (std::size_t batchStart = 0; batchStart < totalWindows; batchStart += batchSize_)
    {
        if (stop.stop_requested()) return {};
        const std::size_t rows = std::min(batchSize_, totalWindows - batchStart);
        for (std::size_t row = 0; row < rows; ++row)
        {
            const auto* samples = iq.data() + (batchStart + row) * hop_;
            auto* input = input_ + row * bins;
            for (std::size_t n = 0; n < length; ++n)
            {
                input[n][0] = static_cast<float>(samples[n].real()) * window_[n];
                input[n][1] = static_cast<float>(samples[n].imag()) * window_[n];
            }
        }
        {
            std::shared_lock lock(fftwPlanningMutex());
            fftwf_execute(plan_);
        }
        accumulate(detector, rows);
    }

    for (std::size_t bin = 0; bin < bins; ++bin)
    {
        double value = power_[bin];
        if (detector != SweepDetector::PositivePeak)
        {
            value = sums_[bin] / static_cast<double>(totalWindows);
            if (detector == SweepDetector::Average) value *= value;
        }
        power_[bin] = static_cast<float>(value * powerScale_);
    }
    if (stop.stop_requested()) return {};
    return {power_, totalWindows};
}
