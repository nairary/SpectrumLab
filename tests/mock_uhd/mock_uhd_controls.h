#pragma once

#include "../../Source/RxDiagnostics.h"

#include <array>
#include <atomic>

namespace mock_uhd {

enum class SweepFault { None, Timeout, Overflow, Sequence, Gap, Untimed, EarlyEnd, NoSob, SecondSob, Fragment, NoEob, ReplayedBurst, Late, Unlocked };

struct Radio
{
    std::atomic_int devices = 0, opens = 0, starts = 0, streams = 0;
    std::atomic_int active_channel = 0, starve_starts = 0, clock = 1;
    std::atomic_bool overlap = false, fatal = false, lo_sensor = true;
    std::atomic_bool fail_drain = false;
    std::atomic_int rate_100msps_readback = 100'000'000;
    std::atomic<SweepFault> sweep_fault = SweepFault::None;
    std::atomic_int last_lead_ms = 0, last_drain_ms = 0;
    std::atomic_int immediate_phase_ticks = 0, timestamp_shift_ticks = 0, block_samples = 4096;
    std::atomic_bool split_packets = false, fault_immediate_only = false;
    std::atomic_int fail_at_burst = 0, last_buffer_bytes = 0, stream_creations = 0;
    std::atomic_int sweep_starts = 0;
    std::atomic_size_t sweep_samples = 0;
    std::array<rx::Settings, 2> settings;
};

extern Radio radio;

}
