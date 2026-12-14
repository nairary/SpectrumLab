#pragma once

#include <cstdint>
#include <optional>

// SetProcessInformation replaces both masks. A second successful call must
// include the flags selected by the first one.
struct SweepPowerPolicy
{
    static constexpr std::uint32_t executionSpeed = 1;
    static constexpr std::uint32_t ignoreTimer = 4;
    struct Masks
    {
        std::uint32_t control = 0, state = 0;

        Masks disable(std::uint32_t flags) const
        {
            return {control | flags, state & ~flags};
        }
        bool operator==(const Masks&) const = default;
    };
    struct Attempt
    {
        Masks masks;
        std::optional<std::uint32_t> error;
    };

    std::optional<Masks> original, applied;
    Attempt speed, timer, timerOnly, restore;

    template<class Set>
    void Apply(bool protectSpeed, bool protectTimer, Set set)
    {
        const auto initial = original.value_or(Masks{});
        const auto attempt = [&](Attempt& call, Masks masks) {
            call.masks = masks;
            call.error = set(masks);
            if (call.error == 0) applied = masks;
        };
        if (protectSpeed) attempt(speed, initial.disable(executionSpeed));
        if (protectTimer)
        {
            attempt(timer, applied.value_or(initial).disable(ignoreTimer));
            // If the combination is rejected, try timer protection by itself.
            // A rejected call leaves the already applied speed policy in force.
            if (timer.error != 0 && timer.masks != initial.disable(ignoreTimer))
                attempt(timerOnly, initial.disable(ignoreTimer));
        }
    }

    template<class Set>
    void Restore(Set set)
    {
        if (!applied || restore.error.has_value()) return;
        restore.masks = original.value_or(Masks{});
        restore.error = set(restore.masks);
    }
};
