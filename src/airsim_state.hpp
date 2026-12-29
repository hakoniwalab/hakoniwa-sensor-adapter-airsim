#pragma once

#include "hakoniwa/sensor_adapter/sensor_state.hpp"

namespace hakoniwa::sensor_adapter::airsim {

// The host can change the period between two steps.
inline std::uint64_t clock_state(IStateIo& io, std::uint64_t step_ns,
                                 std::uint64_t& period_ns, std::uint64_t& next_ns)
{
    const auto most = UINT64_MAX - UINT64_MAX % step_ns;
    auto period = period_ns;
    const auto saved = state::value(io, "period_ns", period, most);
    if (saved == 0 || saved % step_ns != 0)
        io.refuse("the update period must be a positive multiple of the physics step");
    else if (io.mode() == StateMode::load)
        period_ns = saved;

    const auto next = state::value(io, "next_time_ns", next_ns, most);
    if (next % step_ns != 0)
        io.refuse("the next time is off the physics step");
    return next == 0 ? 0 : next - step_ns;
}

inline void vector_state(IStateIo& io, const char* x, const char* y, const char* z, Vector3& v)
{
    state::value(io, x, v.x);
    state::value(io, y, v.y);
    state::value(io, z, v.z);
}

struct NoiseSeed {
    std::uint64_t seed{};
    std::uint64_t generator_seed{};

    void reset(const SensorAdapterSetup& setup)
    {
        seed = generator_seed = setup.has_random_seed ? setup.random_seed : 0;
    }

    void state(IStateIo& io)
    {
        state::value(io, "generator_seed", generator_seed);
        state::check_random_library(io);
    }

    void noise(IStateIo& io)
    {
        state::value(io, "seed", seed);
    }

    template <class Setup>
    Setup reseed(const Setup& setup)
    {
        Setup result = setup;
        result.has_random_seed = true;
        result.random_seed = seed;
        reset(result);
        return result;
    }
};

}  // namespace hakoniwa::sensor_adapter::airsim
