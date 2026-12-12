#pragma once

#include "IqRecording.h"
#include "SweepDiagnostics.h"
#include "ReaTimeFFT.h"
#include "RxLifecycle.h"
#include "RxStream.h"

#include <uhd/usrp/multi_usrp.hpp>
#include <memory>

class USRPDevice
{
public:
    struct ControlRange
    {
        double min, max;
        double step = 0;
    };

    struct ReceiverInfo
    {
        rx::Settings settings;
        size_t channels = 0;
        std::vector<std::string> antennas;
        std::string model, serial, subdevice;
        double master_clock_hz = 0;
        ControlRange frequency_mhz{10, 6000};
        ControlRange gain_db{0, 31.5};
        std::vector<ControlRange> frequency_ranges_mhz;
        std::vector<double> sample_rates_hz;
        double rf_bandwidth_hz = 0;
    };

    struct SweepTune
    {
        double center_hz, lo_hz, rate_hz, rf_bandwidth_hz;
    };

    explicit USRPDevice(const std::string& device_args = {});
    ~USRPDevice();

    bool StartStream();
    void StopStream();
    void DisableSpectrum() { lifecycle_.requestStop(rx::Mode::Spectrum); }
    rx::SpectrumState GetSpectrumState() const { return lifecycle_.spectrum(); }
    rx::State GetRxState() const { return lifecycle_.state(); }
    std::string GetRxError() const { return lifecycle_.error(); }
    rx::Statistics GetRxStatistics() const;
    bool TakeSpectrumFrame(std::vector<float>& output, rx::Settings& settings);

    // The Sweep callback runs on the sole RX owner. RX settings are restored
    // before ownership is released, including when the callback throws.
    bool StartSweepRx(rx::Lifecycle::Work work);
    void RequestSweepStop() { lifecycle_.requestStop(rx::Mode::Sweep); }
    void StopSweepRx() { lifecycle_.stopAndJoin(rx::Mode::Sweep); }
    bool IsSweepRxActive() const { return lifecycle_.active(rx::Mode::Sweep); }
    std::string GetSweepRxError() const { return lifecycle_.error(rx::Mode::Sweep); }
    ReceiverInfo ConfigureSweepRx(double rate_hz, double gain_db);
    std::optional<SweepTune> TuneSweepRx(double center_hz, std::stop_token stop,
                                        SweepSegmentDiagnostics* stats = nullptr);
    // Returns false if cancelled. A failed or partial burst throws and must not be used.
    bool CaptureSweepIQ(std::span<std::complex<int16_t>> destination, std::stop_token stop,
                        SweepCaptureSettings settings = {}, SweepSegmentDiagnostics* stats = nullptr);

    ReceiverInfo GetReceiverInfo() const;
    std::vector<double> GetAvailableSamplingRates() const; // MS/s
    bool SetRxChannel(size_t channel);
    bool SetRxAntenna(const std::string& antenna);
    double SetFrequency(double mhz);
    double SetSamplingRate(double mega_samples_per_second);
    double SetRXGain(double db);
    void SetFFTSize(size_t points);
    size_t GetFFTSize() const { return requested_fft_size_.load(); }

    bool IsRecording() const { return recording_.active(); }
    IqRecording::Status GetRecordingStatus() const { return recording_.status(); }
    bool StartRecording(double seconds);

private:
    bool CanAdjustRx() const;
    void AllowManualControls(bool allowed);
    void OpenDevice(const rx::Settings* desired = nullptr);
    ReceiverInfo ReadReceiverInfo(size_t channel);
    void ApplySettings(const rx::Settings& settings);
    void PublishInfo(ReceiverInfo info);
    void CreateStream(int recvBufferMiB = 0);
    void CloseStream(SweepCaptureSettings settings = {}, SweepSegmentDiagnostics* stats = nullptr);
    void ReceiveSweepBurst(std::span<std::complex<int16_t>> destination, std::stop_token stop,
                           SweepCaptureSettings settings, bool reused, SweepSegmentDiagnostics& stats);
    void ReopenDevice(const rx::Settings* desired = nullptr);
    void RepairTransport(rx::Repair repair);
    void StartContinuous();
    void PrepareFFT();
    void QuiesceRx();
    void CheckSweepOwner();
    rx::Read ReceiveContinuous(std::span<std::complex<int16_t>> samples, std::stop_token stop);
    void GetUSRPData(std::stop_token stop, rx::Statistics& stats);

    uhd::usrp::multi_usrp::sptr usrp_device_;
    uhd::device_addr_t device_address_;
    uhd::rx_streamer::sptr rx_stream_;
    rx::StreamCommands commands_;
    uint64_t streamer_generation_ = 0;
    std::optional<uhd::time_spec_t> continuous_start_;
    std::mutex rx_control_mutex_;
    std::thread::id sweep_owner_;
    std::optional<rx::Settings> sweep_restore_;
    bool reusable_burst_complete_ = false;
    std::optional<int64_t> previous_last_tick_;
    bool sweep_tuned_ = false;
    bool manual_controls_ = false;
    bool cleanup_failed_ = false;
    bool reopen_required_ = false;

    mutable std::mutex info_mutex_;
    ReceiverInfo info_;
    mutable std::mutex stats_mutex_;
    rx::Statistics latest_stats_;

    std::vector<std::complex<int16_t>> buffer_;
    std::unique_ptr<RealTimeFFT> fft_processor_;
    std::atomic<size_t> requested_fft_size_;
    std::mutex spectrum_mutex_;
    std::vector<float> spectrum_frame_;
    rx::Settings spectrum_frame_settings_;
    bool spectrum_ready_ = false;
    IqRecording recording_;
    rx::Lifecycle lifecycle_;
};
