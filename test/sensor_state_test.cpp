#include "hakoniwa/sensor_adapter/sensor_adapter_implementation.hpp"
#include "hakoniwa/sensor_adapter/sensor_state.hpp"

#include <cstdio>
#include <cstring>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

HAKO_SENSOR_ADAPTER_DECLARE_IMPLEMENTATION(airsim);
HAKO_SENSOR_STATE_PROVIDER_DECLARE(airsim);

namespace sa = hakoniwa::sensor_adapter;
namespace {

constexpr std::uint64_t step_ns = 1000000;
constexpr std::uint64_t alternate_seed = 0x123456789abcdef0ULL;
const auto& provider = *HAKO_SENSOR_STATE_PROVIDER_ENTRY(airsim)();

void require(bool ok, const std::string& reason)
{
    if (!ok) throw std::runtime_error(reason);
}

struct Snapshot {
    std::vector<std::uint8_t> data;
    std::map<std::string, std::size_t> offsets;

    template <class T>
    void put(const char* name, T value)
    {
        std::memcpy(data.data() + offsets.at(name), &value, sizeof(value));
    }

    std::uint8_t& first_character(const char* name)
    {
        return data.at(offsets.at(name) + sizeof(std::uint64_t));
    }

    std::string text(const std::string& name) const
    {
        const auto* start = data.data() + offsets.at(name);
        std::uint64_t size;
        std::memcpy(&size, start, sizeof(size));
        return std::string(reinterpret_cast<const char*>(start + sizeof(size)), size);
    }

    std::vector<std::uint8_t> noise() const
    {
        return {data.begin() + offsets.at("seed"), data.end()};
    }
};

class Io final : public sa::IStateIo {
public:
    Io(sa::StateMode mode, Snapshot& snapshot) : mode_(mode), snapshot_(snapshot) {}
    sa::StateMode mode() const noexcept override { return mode_; }
    void refuse(const std::string& reason) override { if (error.empty()) error = reason; }

    std::uint64_t value(const char* name, sa::StateType type, void* field, std::uint64_t most) override
    {
        using T = sa::StateType;
        const std::size_t size = type == T::u8 || type == T::boolean ? 1 :
                                 type == T::u16 ? 2 :
                                 type == T::u32 || type == T::s32 || type == T::f32 ? 4 : 8;
        const bool reading = mode_ == sa::StateMode::check || mode_ == sa::StateMode::load;
        std::uint64_t bits = 0;
        if (reading) {
            if (size > snapshot_.data.size() - pos_) {
                refuse("short snapshot");
                return 0;
            }
            std::memcpy(&bits, snapshot_.data.data() + pos_, size);
            pos_ += size;
        } else {
            std::memcpy(&bits, field, size);
        }
        const bool floating = type == T::f32 || type == T::f64;
        if (!floating && type != T::s32 && type != T::s64 && bits > most) {
            refuse(std::string(name) + " exceeds its limit");
            return 0;
        }
        if (mode_ == sa::StateMode::save) {
            if (type != T::u8) snapshot_.offsets.emplace(name, snapshot_.data.size());
            const auto* bytes = static_cast<const std::uint8_t*>(field);
            snapshot_.data.insert(snapshot_.data.end(), bytes, bytes + size);
        } else if (mode_ == sa::StateMode::load && field) {
            std::memcpy(field, &bits, size);
        }
        return floating ? 0 : bits;
    }

    void bytes(const char*, void*, std::size_t) override { refuse("unexpected byte array"); }
    std::string error;
    std::size_t pos_{};

private:
    sa::StateMode mode_;
    Snapshot& snapshot_;
};

sa::ISensorState& state_of(sa::ISensorAdapter& sensor)
{
    auto* state = provider.find(sensor);
    require(state != nullptr, "missing sensor state");
    return *state;
}

std::string transfer(sa::ISensorAdapter& sensor, sa::StateMode mode, Snapshot& snapshot)
{
    Io io(mode, snapshot);
    auto& state = state_of(sensor);
    state.state(io);
    if (state.info().noise) state.noise(io);
    if (mode == sa::StateMode::check || mode == sa::StateMode::load)
        require(io.pos_ == snapshot.data.size() || !io.error.empty(), "unread state");
    return io.error;
}

Snapshot save(sa::ISensorAdapter& sensor)
{
    Snapshot result;
    auto error = transfer(sensor, sa::StateMode::ask, result);
    require(error.empty() && result.data.empty(), "ask: " + error);
    error = transfer(sensor, sa::StateMode::save, result);
    require(error.empty(), "save: " + error);
    return result;
}

void restore(sa::ISensorAdapter& sensor, Snapshot& snapshot)
{
    auto error = transfer(sensor, sa::StateMode::check, snapshot);
    require(error.empty(), "check: " + error);
    error = transfer(sensor, sa::StateMode::load, snapshot);
    require(error.empty(), "load: " + error);
    state_of(sensor).loaded();
}

void reject(sa::ISensorAdapter& sensor, Snapshot& bad, const char* name)
{
    const auto error = transfer(sensor, sa::StateMode::check, bad);
    require(!error.empty(), std::string("accepted damaged ") + name);
}

void check_damage(sa::ISensorAdapter& sensor, const Snapshot& saved, const char* generator)
{
    auto bad = saved;
    bad.put("period_ns", std::uint64_t{0});
    reject(sensor, bad, "period");
    if (!generator) {
        bad = saved;
        bad.put("fix_type", std::uint32_t{4});
        reject(sensor, bad, "fix type");
        return;
    }
    bad = saved;
    bad.first_character("random_library") = 'X';
    reject(sensor, bad, "library");
    bad = saved;
    bad.first_character(generator) = 'X';
    reject(sensor, bad, "generator");
    bad = saved;
    bad.put(generator, UINT64_MAX);
    reject(sensor, bad, "generator length");
}

template <class T>
bool same(const T& a, const T& b)
{
    return std::memcmp(&a, &b, sizeof(T)) == 0;
}

bool same(const sa::Vector3& a, const sa::Vector3& b)
{
    return same(a.x, b.x) && same(a.y, b.y) && same(a.z, b.z);
}

template <class Sample>
bool same_header(const Sample& a, const Sample& b)
{
    return a.updated == b.updated && a.sample_time_ns == b.sample_time_ns && a.flags == b.flags;
}

bool same(const sa::ImuChannel& a, const sa::ImuChannel& b)
{
    return same_header(a, b) && same(a.value, b.value);
}

bool same(const sa::ImuSample& a, const sa::ImuSample& b)
{
    return same(a.gyro, b.gyro) && same(a.accel, b.accel);
}

bool same(const sa::MagSample& a, const sa::MagSample& b)
{
    return same_header(a, b) && same(a.value, b.value);
}

bool same(const sa::BaroSample& a, const sa::BaroSample& b)
{
    return same_header(a, b) && same(a.pressure_pa, b.pressure_pa) &&
           same(a.temperature_c, b.temperature_c) && same(a.pressure_altitude_m, b.pressure_altitude_m);
}

bool same(const sa::GpsSample& a, const sa::GpsSample& b)
{
    return same_header(a, b) && same(a.position.latitude_deg, b.position.latitude_deg) &&
           same(a.position.longitude_deg, b.position.longitude_deg) &&
           same(a.position.altitude_m, b.position.altitude_m) && same(a.velocity_nwu, b.velocity_nwu) &&
           same(a.ground_speed_mps, b.ground_speed_mps) && same(a.course_deg, b.course_deg) &&
           a.course_valid == b.course_valid && same(a.horizontal_accuracy_m, b.horizontal_accuracy_m) &&
           same(a.vertical_accuracy_m, b.vertical_accuracy_m) && same(a.speed_accuracy_mps, b.speed_accuracy_mps) &&
           a.satellites_visible == b.satellites_visible && a.fix_type == b.fix_type;
}

template <class Adapter, class Truth, class Sample>
void step(Adapter& sensor, const Truth& truth, Sample& sample)
{
    std::string error;
    if (!sensor.step(truth, sample, error)) throw std::runtime_error(error);
}

void input(sa::ImuTruth& truth, double t)
{
    truth.angular_velocity = {t, -t, 0.5};
    truth.specific_force = {-t, 2 * t, 9.8};
}

void input(sa::MagTruth& truth, double t)
{
    truth.magnetic_field = {10000 + t, -15000 + t, 40000 - t};
}

void input(sa::BaroTruth& truth, double t)
{
    truth.altitude_m = 100 + t;
}

void input(sa::GpsTruth& truth, double t)
{
    truth.position = {35 + t, 139 - t, 100 + t};
    truth.velocity_nwu = {t, -t, 0.5};
}

void compare_logs(const sa::ISensorAdapter& a, const sa::ISensorAdapter& b)
{
    std::vector<double> left, right;
    a.log_values(left);
    b.log_values(right);
    require(left.size() == a.log_columns().size() && left.size() == right.size(), "log size");
    for (std::size_t i = 0; i < left.size(); ++i)
        require(same(left[i], right[i]), "log value");
}

template <class Sample, class Truth, class Adapter>
void check_seed(Adapter& source, Adapter& changed, Adapter& fresh, Snapshot saved, std::uint64_t time)
{
    saved.put("seed", alternate_seed);
    restore(changed, saved);
    compare_logs(source, changed);
    const auto reseeded = save(changed);
    require(saved.noise() == reseeded.noise(), "seed or drift changed");
    const auto initial = save(fresh);
    for (const auto& entry : initial.offsets) {
        const auto& name = entry.first;
        // The startup draw has already been made on the fresh magnetometer.
        if (name.find("bias_") == 0) continue;
        if ((name.find("generator") != std::string::npos && name != "generator_seed") ||
            name.find("distribution") != std::string::npos)
            require(reseeded.text(name) == initial.text(name), "new stream: " + name);
    }
    std::uint64_t period;
    require(source.update_period_ns(period), "missing period");
    Sample original{}, other{};
    do {
        Truth truth{};
        truth.sim_time_ns = time;
        step(source, truth, original);
        step(changed, truth, other);
        if (time % period == 0) break;
        time += step_ns;
    } while (true);
    require(!same(original, other), "new seed did not change noise");
}

template <class Sample, class Truth, class Adapter, class Setup>
void test(const char* file, sa::SensorAdapterFactory<Adapter, Setup> create, const char* generator)
{
    Setup setup;
    setup.config_path = std::string(HAKO_AIRSIM_CONFIG_DIR) + "/" + file;
    setup.physics_step_ns = step_ns;
    setup.vehicle_name = "vehicle";
    setup.vehicle_index = 7;
    setup.has_random_seed = true;
    setup.random_seed = 42;
    auto make = [&] {
        std::string error;
        auto sensor = create(setup, error);
        require(bool(sensor), error);
        return sensor;
    };
    for (int cut : {0, 1, 2, 3, 1000, 3037}) {
        auto control = make();
        auto source = make();
        auto restored = make();
        const auto info = state_of(*source).info();
        require(info.type && info.version == 1 && info.noise == bool(generator), "state info");
        std::string error;
        Sample expected{}, actual{}, replay{};
        for (int i = 0; i < cut + 5000; ++i) {
            if (i == 123) {
                require(control->set_update_period_ns(7 * step_ns, error), error);
                require(source->set_update_period_ns(7 * step_ns, error), error);
                if (i > cut) require(restored->set_update_period_ns(7 * step_ns, error), error);
            }
            if (i == cut) {
                auto saved = save(*source);
                check_damage(*source, saved, generator);
                require(save(*source).data == saved.data, "check changed state");
                const auto before = save(*restored);
                const auto reason = transfer(*restored, sa::StateMode::check, saved);
                require(reason.empty(), reason);
                require(save(*restored).data == before.data, "check assigned saved values");
                restore(*restored, saved);
                require(save(*restored).data == saved.data, "different bytes after restore");
                compare_logs(*control, *restored);
                if (generator) {
                    auto changed = make();
                    auto original = make();
                    restore(*original, saved);
                    setup.random_seed = alternate_seed;
                    auto fresh = make();
                    setup.random_seed = 42;
                    check_seed<Sample, Truth>(*original, *changed, *fresh, saved, i * step_ns);
                }
            }
            Truth truth{};
            truth.sim_time_ns = i * step_ns;
            input(truth, i * 0.001);
            step(*control, truth, expected);
            step(*source, truth, actual);
            require(same(expected, actual), "save or check changed the run");
            compare_logs(*control, *source);
            if (i >= cut) {
                step(*restored, truth, replay);
                require(same(expected, replay), "restored sample");
                compare_logs(*control, *restored);
            }
        }
        std::printf("%s after %d steps: OK\n", file, cut);
    }
}

}  // namespace

int main()
{
    try {
        const auto& impl = *HAKO_SENSOR_ADAPTER_IMPLEMENTATION_ENTRY(airsim)();
        require(provider.version == sa::kSensorStateProviderVersion && std::strcmp(provider.name, impl.name) == 0,
                "provider name or version");
        test<sa::ImuSample, sa::ImuTruth>("imu-noisy.json", impl.create_imu, "generator_x");
        test<sa::MagSample, sa::MagTruth>("mag-noise.json", impl.create_mag, "white_generator_x");
        test<sa::BaroSample, sa::BaroTruth>("baro-noise.json", impl.create_baro, "markov_generator");
        test<sa::GpsSample, sa::GpsTruth>("gps-default.json", impl.create_gps, nullptr);
    } catch (const std::exception& e) {
        std::fprintf(stderr, "FAIL: %s\n", e.what());
        return 1;
    }
    return 0;
}
