#include "MeasurementFFT.h"
#include "SpectrumStitcher.h"
#include "test_helpers.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <numbers>
#include <random>
#include <string_view>

namespace
{
using Sample = std::complex<std::int16_t>;
constexpr double fs = 100.0e6;
constexpr double rbw = 1.0e6;
constexpr double gridStep = 100.0e3;
constexpr double overlap = 0.5;
constexpr double fullScale = 32768.0;

std::vector<Sample> tone(std::size_t count, double frequency, double amplitude)
{
    std::vector<Sample> samples(count);
    const double phaseStep = 2.0 * std::numbers::pi * frequency / fs;
    for (std::size_t n = 0; n < count; ++n)
    {
        const double phase = phaseStep * static_cast<double>(n);
        samples[n] = {static_cast<std::int16_t>(std::lround(amplitude * fullScale * std::cos(phase))),
                      static_cast<std::int16_t>(std::lround(amplitude * fullScale * std::sin(phase)))};
    }
    return samples;
}

double db(double power)
{
    return 10.0 * std::log10(power);
}

void testTone()
{
    MeasurementFFT fft(fs, rbw, gridStep, overlap);
    CHECK(fft.windowLength() == 213);
    CHECK(fft.fftSize() == 1000);
    CHECK(fft.hop() == 106);
    CHECK(std::abs(fft.enbw() / rbw - 1.0645) < 0.001);

    constexpr double amplitude = 0.25;
    constexpr int toneBin = -123;
    const std::size_t nativeBin = fft.fftSize() - static_cast<std::size_t>(-toneBin);
    const auto samples = tone(100'000, toneBin * fft.binWidth(), amplitude);
    const auto result = fft.measure(samples, SweepDetector::PositivePeak);
    CHECK(result.fftCount == 1 + (samples.size() - fft.windowLength()) / fft.hop());
    CHECK(result.power.size() == fft.fftSize());
    const auto peak = std::max_element(result.power.begin(), result.power.end());
    CHECK(static_cast<std::size_t>(peak - result.power.begin()) == nativeBin);
    CHECK(std::abs(db(*peak) - 20.0 * std::log10(amplitude)) < 0.001);

    const auto previousPeak = *peak;
    const auto quiet = tone(1'000, toneBin * fft.binWidth(), amplitude * 0.5);
    const auto next = fft.measure(quiet, SweepDetector::PositivePeak);
    const float nextPeak = next.power[nativeBin];
    CHECK(std::abs(nextPeak / previousPeak - 0.25f) < 0.0001f);

    CHECK(fft.measure(std::span(samples).first(fft.windowLength() - 1), SweepDetector::RMS).power.empty());
    std::stop_source stop;
    stop.request_stop();
    const auto cancelled = fft.measure(samples, SweepDetector::PositivePeak, stop.get_token());
    CHECK(cancelled.power.empty());
    CHECK(cancelled.fftCount == 0);
}

void testRbw()
{
    for (const double bandwidth : {0.1e6, 1.0e6, 30.0e6, 0.9 * fs})
    {
        MeasurementFFT fft(fs, bandwidth, bandwidth * 0.125, overlap);
        const auto center = tone(fft.windowLength(), 0.0, 0.5);
        const auto inner = tone(fft.windowLength(), bandwidth * 0.45, 0.5);
        const auto edge = tone(fft.windowLength(), bandwidth * 0.5, 0.5);
        const auto outer = tone(fft.windowLength(), bandwidth * 0.55, 0.5);
        double centerPower = fft.measure(center, SweepDetector::RMS).power.front();
        double innerPower = fft.measure(inner, SweepDetector::RMS).power.front();
        double edgePower = fft.measure(edge, SweepDetector::RMS).power.front();
        double outerPower = fft.measure(outer, SweepDetector::RMS).power.front();
        CHECK(std::abs(db(edgePower / centerPower) - db(0.5)) < 0.006);
        CHECK(innerPower > edgePower);
        CHECK(outerPower < edgePower);
    }
}

void testOffBin()
{
    MeasurementFFT fft(fs, rbw, gridStep, overlap);
    constexpr std::size_t lowerBin = 253;
    const double amplitude = 0.5;
    const double frequency = (static_cast<double>(lowerBin) + 0.5) * fft.binWidth();
    const auto samples = tone(30'000, frequency, amplitude);
    const auto result = fft.measure(samples, SweepDetector::RMS);
    const double expectedLoss = db(0.5) * std::pow(fft.binWidth() / rbw, 2.0);
    for (const std::size_t bin : {lowerBin, lowerBin + 1})
    {
        const double relativeDb = db(result.power[bin] / (amplitude * amplitude));
        CHECK(std::abs(relativeDb - expectedLoss) < 0.004);
    }
    CHECK(std::abs(db(result.power[lowerBin]) - db(result.power[lowerBin + 1])) < 0.002);
    CHECK(result.power[lowerBin - 1] < result.power[lowerBin]);
    CHECK(result.power[lowerBin + 2] < result.power[lowerBin + 1]);
}

void testPoints()
{
    MeasurementFFT coarseGrid(fs, rbw, 1.0e6, overlap);
    MeasurementFFT denseGrid(fs, rbw, 10.0e3, overlap);
    CHECK(coarseGrid.fftSize() < denseGrid.fftSize());
    CHECK(coarseGrid.binWidth() <= rbw / 4.0);
    CHECK(denseGrid.binWidth() <= 10.0e3);
    CHECK(coarseGrid.windowLength() == denseGrid.windowLength());
    CHECK(coarseGrid.hop() == denseGrid.hop());
    CHECK(coarseGrid.enbw() == denseGrid.enbw());

    const auto edge = tone(coarseGrid.windowLength(), rbw * 0.5, 0.5);
    const double coarse = coarseGrid.measure(edge, SweepDetector::RMS).power.front();
    const double dense = denseGrid.measure(edge, SweepDetector::RMS).power.front();
    CHECK(std::abs(db(dense / coarse)) < 1.0e-5);
}

void testDetectors()
{
    MeasurementFFT fft(fs, rbw, gridStep, 0.0);
    const auto loud = tone(fft.windowLength(), 0.0, 0.5);
    const auto quiet = tone(fft.windowLength(), 0.0, 0.125);
    std::vector<Sample> samples(loud);
    samples.insert(samples.end(), quiet.begin(), quiet.end());
    const auto peak = fft.measure(samples, SweepDetector::PositivePeak);
    CHECK(peak.fftCount == 2);
    CHECK(std::abs(peak.power.front() - 0.25) < 1.0e-6);
    const auto rms = fft.measure(samples, SweepDetector::RMS);
    CHECK(std::abs(rms.power.front() - (0.25 + 0.015625) / 2.0) < 1.0e-6);
    const auto average = fft.measure(samples, SweepDetector::Average);
    CHECK(std::abs(average.power.front() - std::pow((0.5 + 0.125) / 2.0, 2.0)) < 1.0e-6);
    const std::vector<Sample> zeros(samples.size());
    const auto silence = fft.measure(zeros, SweepDetector::Average);
    CHECK(silence.fftCount == 2);
    CHECK(std::ranges::all_of(silence.power, [](float power) { return power == 0.0f; }));
}

double meanPower(std::span<const float> spectrum)
{
    double sum = 0.0;
    for (const auto value : spectrum) sum += value;
    return sum / static_cast<double>(spectrum.size());
}

void testNoise()
{
    MeasurementFFT narrow(fs, rbw, gridStep, overlap);
    MeasurementFFT wide(fs, 2.0 * rbw, gridStep, overlap);
    std::mt19937 generator(1253);
    constexpr double sigma = 0.025;
    std::normal_distribution<double> normal(0.0, sigma * fullScale);
    std::vector<Sample> iq(150'000);
    for (auto& sample : iq)
    {
        sample = {static_cast<std::int16_t>(std::lround(normal(generator))),
                  static_cast<std::int16_t>(std::lround(normal(generator)))};
    }
    const double narrowPower = meanPower(narrow.measure(iq, SweepDetector::RMS).power);
    const double widePower = meanPower(wide.measure(iq, SweepDetector::RMS).power);
    CHECK(std::abs(db(widePower / narrowPower) - db(wide.enbw() / narrow.enbw())) < 0.15);
    CHECK(std::abs(db(narrowPower / (2.0 * sigma * sigma * narrow.enbw() / fs))) < 0.15);
}

using Clock = std::chrono::steady_clock;

double elapsedMs(Clock::time_point start)
{
    return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
}

void benchmark(SweepDetector detector)
{
    constexpr double rfBandwidth = 160.0e6;
    constexpr double amplitude = 0.2;
    SweepConfig config;
    config.detector = detector;
    if (detector == SweepDetector::RMS) config.centerHz = 2437e6;
    const std::array range{SweepFrequencyRange{10.0e6, 6.0e9}};
    const auto planStart = Clock::now();
    const auto plan = SweepPlanner::Plan(config, fs, rfBandwidth, range);
    MeasurementFFT fft(fs, config.rbwHz, plan.outputStepHz, config.overlap);
    const double planMs = elapsedMs(planStart);
    CHECK(plan.segments.size() == 2);

    std::vector<std::vector<Sample>> iq;
    for (const auto& segment : plan.segments)
    {
        const auto count = static_cast<std::size_t>(std::llround(segment.captureSeconds * fs));
        CHECK(count == 5'000'000);
        iq.push_back(tone(count, config.centerHz - segment.centerHz, amplitude));
    }

    std::array<double, 3> dspTimings{};
    std::array<double, 3> totalTimings{};
    std::size_t fftCount = 0;
    for (std::size_t run = 0; run < totalTimings.size(); ++run)
    {
        fftCount = 0;
        const auto start = Clock::now();
        SpectrumStitcher stitcher(plan);
        for (std::size_t segment = 0; segment < plan.segments.size(); ++segment)
        {
            const auto dspStart = Clock::now();
            const auto result = fft.measure(iq[segment], config.detector);
            dspTimings[run] += elapsedMs(dspStart);
            CHECK(!result.power.empty());
            const double center = plan.segments[segment].centerHz;
            stitcher.AddSegment(center, fs, rfBandwidth, result.power, center);
            fftCount += result.fftCount;
        }
        totalTimings[run] = elapsedMs(start);
        CHECK(stitcher.Points().size() == config.points);
        CHECK(std::ranges::all_of(stitcher.Points(), &SweepPoint::valid));
        CHECK(std::abs(stitcher.Points()[config.points / 2].levelDbfs -
                       20.0 * std::log10(amplitude)) < 0.005);
    }
    std::cout << std::fixed << std::setprecision(3)
              << "Synthetic " << (detector == SweepDetector::RMS ? "RMS" : "positive-peak")
              << " sweep (100 MHz span, 1 MHz RBW, 1001 points, "
                 "100 MS/s, 50% overlap, 100 ms useful IQ)\n"
              << plan.segments.size() << " segments, " << iq.front().size() << " samples per segment; "
              << "Nw=" << fft.windowLength() << ", Nfft=" << fft.fftSize() << ", H=" << fft.hop()
              << ", ENBW=" << fft.enbw() << " Hz, " << fftCount << " FFTs per sweep\n"
              << "Sweep planning and FFTW initialization: " << planMs << " ms\n"
              << "FFT and detectors: " << dspTimings[0] << ", " << dspTimings[1] << ", "
              << dspTimings[2] << " ms\n"
              << "FFT, detectors and stitching: " << totalTimings[0] << ", " << totalTimings[1]
              << ", " << totalTimings[2] << " ms\n";
    std::ranges::sort(dspTimings);
    std::ranges::sort(totalTimings);
    std::cout << "Median FFT and detector time: " << dspTimings[1] << " ms\n"
              << "Median with stitching: " << totalTimings[1] << " ms\n";
}
}

int main(int argc, char** argv)
{
    try
    {
        const std::string_view selected = argc > 1 ? argv[1] : "";
        if (selected == "--benchmark" || selected == "--benchmark-rms")
        {
            benchmark(selected == "--benchmark-rms" ? SweepDetector::RMS : SweepDetector::PositivePeak);
            return 0;
        }

        const std::array<std::pair<std::string_view, void (*)()>, 6> suites{{
            {"tone", testTone}, {"rbw", testRbw}, {"off_bin", testOffBin},
            {"points", testPoints}, {"detectors", testDetectors}, {"noise", testNoise},
        }};
        bool ran = false;
        for (const auto& [name, run] : suites)
        {
            if (selected.empty() || selected == name)
            {
                run();
                ran = true;
            }
        }
        if (!ran) throw std::invalid_argument("Unknown sweep DSP test");
        return 0;
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
