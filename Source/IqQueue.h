#pragma once
#include <complex>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <mutex>
#include <span>
#include <stdexcept>
#include <vector>

struct IqBlock
{
    std::vector<std::complex<int16_t>> samples;
    uint64_t first = 0;
    bool discontinuity = false;
};

// Single producer, single consumer. Mark the next accepted block after a drop.
class IqQueue
{
public:
    explicit IqQueue(size_t capacity) : capacity_(capacity)
    {
        if (!capacity) throw std::invalid_argument("zero queue capacity");
    }

    bool push(std::span<const std::complex<int16_t>> samples, uint64_t first)
    {
        std::lock_guard lock(mutex_);
        if (closed_) return false;
        if (queue_.size() == capacity_)
        {
            gap_ = true;
            return false;
        }
        queue_.push_back({{samples.begin(), samples.end()}, first, gap_});
        gap_ = false;
        cv_.notify_one();
        return true;
    }

    bool pop(IqBlock& block)
    {
        std::unique_lock lock(mutex_);
        cv_.wait(lock, [&] { return closed_ || !queue_.empty(); });
        if (queue_.empty()) return false;
        block = std::move(queue_.front());
        queue_.pop_front();
        return true;
    }

    void close()
    {
        std::lock_guard lock(mutex_);
        closed_ = true;
        cv_.notify_one();
    }

private:
    const size_t capacity_;
    std::mutex mutex_;
    std::condition_variable cv_;
    std::deque<IqBlock> queue_;
    bool closed_ = false, gap_ = false;
};
