// Opens the shared library of the implementation by name, as a host does, and compares it with the
// implementation linked in: the same sensor types, and the same IMU values bit for bit.
// Arguments: the library, an IMU configuration file.
#include <array>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "hakoniwa/sensor_adapter/host/implementation_loader.hpp"

HAKO_SENSOR_ADAPTER_DECLARE_IMPLEMENTATION(airsim);

namespace sa = hakoniwa::sensor_adapter;

namespace {

int failures = 0;

void check(bool condition, const std::string& what)
{
    if (!condition) {
        std::fprintf(stderr, "FAIL: %s\n", what.c_str());
        ++failures;
    }
}

// The IMU values of 3000 steps, one line of numbers per step. One implementation runs to its end before
// the other starts: some draw their random numbers from one sequence of the process.
std::vector<std::array<double, 8>> run_imu(const sa::SensorAdapterImplementation& implementation,
                                           const std::string& config)
{
    sa::ImuAdapterSetup setup;
    setup.config_path = config;
    setup.vehicle_name = "Drone";
    setup.physics_step_ns = 1000000;
    setup.has_random_seed = true;
    setup.random_seed = 9201;
    std::string error;
    const auto imu = implementation.create_imu(setup, error);
    check(imu != nullptr, "the IMU is created " + error);
    std::vector<std::array<double, 8>> values;
    for (int k = 0; imu && k < 3000; ++k) {
        sa::ImuTruth truth;
        truth.sim_time_ns = static_cast<std::uint64_t>(k) * 1000000;
        truth.angular_velocity = {0.5 * std::sin(0.007 * k), -0.3 * std::cos(0.003 * k), 0.2};
        truth.specific_force = {0.8 * std::sin(0.002 * k), 0.0, 9.80665};
        sa::ImuSample s;
        if (!imu->step(truth, s, error)) {
            check(false, "the IMU steps: " + error);
            break;
        }
        values.push_back({s.gyro.updated ? 1.0 : 0.0, s.gyro.value.x, s.gyro.value.y, s.gyro.value.z,
                          s.accel.updated ? 1.0 : 0.0, s.accel.value.x, s.accel.value.y, s.accel.value.z});
    }
    return values;
}

void compare_imu(const sa::SensorAdapterImplementation& opened, const sa::SensorAdapterImplementation& linked,
                 const std::string& config)
{
    const auto a = run_imu(opened, config);
    const auto b = run_imu(linked, config);
    check(a.size() == 3000 && a == b, "the IMU values are the same");
    int measured = 0;
    for (const auto& value : a) {
        measured += value[0] == 1.0 ? 1 : 0;
    }
    check(measured > 0, "the IMU measures");
}

}  // namespace

int main(int argc, char** argv)
{
    if (argc != 3) {
        std::fprintf(stderr, "usage: %s <library> <IMU configuration>\n", argv[0]);
        return 2;
    }
    const std::string name = "airsim";
    sa::host::ImplementationLoader loader;
    std::string error;
    check(loader.add_library(name, argv[1], error), error);
    const auto* opened = loader.find(name, error);
    check(opened != nullptr, "the library is opened: " + error);
    if (opened != nullptr) {
        const auto* linked = HAKO_SENSOR_ADAPTER_IMPLEMENTATION_ENTRY(airsim)();
        check(opened->adapters != linked, "the table is the library's own");
        check(sa::provided_sensor_types(*opened->adapters) == sa::provided_sensor_types(*linked), "sensor types");
        compare_imu(*opened->adapters, *linked, argv[2]);
    }
    if (failures == 0) {
        std::puts("implementation library: OK");
    }
    return failures == 0 ? 0 : 1;
}
