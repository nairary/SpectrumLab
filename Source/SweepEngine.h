#pragma once

#include "SpectrumStitcher.h"
#include "SweepDiagnostics.h"

#include <memory>
#include <mutex>
#include <stop_token>
#include <string>
#include <vector>

class USRPDevice;

struct SweepProgress
{
    std::string status = "Ready";
    bool failed = false;
    std::size_t completedSegments = 0;
    std::size_t totalSegments = 0;
    double actualCenterHz = 0;
    double loHz = 0;
    double actualRateHz = 0;
    unsigned retries = 0;
    bool fallbackActive = false;
    std::string warning = {};
};

struct SweepResult
{
    SweepConfig config;
    std::vector<SweepPoint> points;
    std::size_t segmentCount = 0;
    std::size_t fftCount = 0;
    double captureSeconds = 0;
    double captureWallSeconds = 0;
    double tuneSeconds = 0;
    double processingSeconds = 0;
    double totalSeconds = 0;
    double actualRateHz = 0;
    double actualGainDb = 0;
    double enbwHz = 0;
    bool rbwUndersampled = false;
    std::string status;
};

struct SweepDiagnosticsSnapshot
{
    std::shared_ptr<const SweepTimingDiagnostics> latest, first, lastSuccess, lastFailure;
    std::deque<double> successfulWallMs;
    std::uint64_t successfulPasses = 0, failedPasses = 0, retries = 0, recoveredPasses = 0;
    std::uint64_t session = 0;
    std::string restoreStatus;
};

// Session control and polling are called on the controller thread. The receiver
// must outlive the session; StopAndJoin detaches it before disconnect/replacement.
class SweepEngine
{
public:
    ~SweepEngine();

    bool Start(USRPDevice& receiver, const SweepConfig& config, bool continuous);
    void RequestStop();
    void UpdateWindow(bool focused, bool minimized);
    void StopAndJoin();
    bool IsRunning() const;
    SweepProgress Progress() const;
    SweepDiagnosticsSnapshot Diagnostics() const;
    std::shared_ptr<const SweepResult> Result() const;

private:
    void Run(USRPDevice& receiver, SweepConfig config, bool continuous, std::stop_token stop);
    void RecordPass(SweepTimingDiagnostics report, bool successful,
                    std::shared_ptr<const SweepResult> result, const SweepProgress& progress);
    SweepWindowState WindowState() const;
    void SetProgress(const SweepProgress& progress);
    void Fail(const std::string& issue);

    USRPDevice* receiver_ = nullptr;
    mutable std::mutex mutex_;
    SweepProgress progress_;
    SweepWindowState window_;
    SweepDiagnosticsSnapshot diagnostics_;
    std::shared_ptr<const SweepResult> result_;
};
