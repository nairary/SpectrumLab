#pragma once

#include <mutex>
#include <shared_mutex>

// FFTW plans and their buffers are managed under an exclusive lock.
inline std::shared_mutex& fftwPlanningMutex()
{
    static std::shared_mutex mutex;
    return mutex;
}
