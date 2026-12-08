#pragma once

#include <chrono>
#include <stdexcept>
#include <string>
#include <thread>

inline void check(bool valid, const char* expression, int line)
{
    if (!valid) throw std::runtime_error(std::string(expression) + " at line " + std::to_string(line));
}
#define CHECK(...) check(static_cast<bool>((__VA_ARGS__)), #__VA_ARGS__, __LINE__)

template<class Condition>
void waitFor(Condition done)
{
    using namespace std::chrono_literals;
    const auto deadline = std::chrono::steady_clock::now() + 6s;
    while (!done())
    {
        CHECK(std::chrono::steady_clock::now() < deadline);
        std::this_thread::sleep_for(1ms);
    }
}
