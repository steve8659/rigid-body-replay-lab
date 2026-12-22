#include "physics.hpp"

#include <algorithm>
#include <charconv>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <random>
#include <string_view>
#include <system_error>
#include <vector>

namespace {

constexpr std::uint32_t seed = 739391;
constexpr std::size_t warmup_frames = 32;
constexpr double gravity = -9.81;

struct BodyArrays {
    explicit BodyArrays(const std::vector<physics::Body>& bodies)
        : id(bodies.size()), x(bodies.size()), y(bodies.size()),
          vx(bodies.size()), vy(bodies.size()), radius(bodies.size()),
          inverse_mass(bodies.size()), restitution(bodies.size()) {
        for (std::size_t i = 0; i < bodies.size(); ++i) {
            const auto& body = bodies[i];
            id[i] = body.id;
            x[i] = body.position.x;
            y[i] = body.position.y;
            vx[i] = body.velocity.x;
            vy[i] = body.velocity.y;
            radius[i] = body.radius;
            inverse_mass[i] = body.inverse_mass;
            restitution[i] = body.restitution;
        }
    }

    [[nodiscard]] std::size_t storage_bytes() const {
        const auto double_capacity = x.capacity() + y.capacity() + vx.capacity() +
            vy.capacity() + radius.capacity() + inverse_mass.capacity() +
            restitution.capacity();
        return id.capacity() * sizeof(std::uint32_t) + double_capacity * sizeof(double);
    }

    std::vector<std::uint32_t> id;
    std::vector<double> x, y, vx, vy, radius, inverse_mass, restitution;
};

double unit_sample(std::mt19937& random) {
    return static_cast<double>(random()) / 4294967296.0;
}

std::vector<physics::Body> make_bodies(std::size_t count) {
    std::mt19937 random(seed);
    std::vector<physics::Body> bodies(count);
    for (std::size_t i = 0; i < count; ++i) {
        bodies[i] = {
            static_cast<std::uint32_t>(i + 1),
            {100.0 * unit_sample(random), 100.0 * unit_sample(random)},
            {10.0 * unit_sample(random) - 5.0, 10.0 * unit_sample(random) - 5.0},
            0.1 + unit_sample(random),
            0.2 + unit_sample(random),
            unit_sample(random),
        };
    }
    return bodies;
}

void integrate(double& x, double& y, double vx, double& vy) {
    vy += gravity * physics::fixed_dt;
    x += vx * physics::fixed_dt;
    y += vy * physics::fixed_dt;
}

void step(std::vector<physics::Body>& bodies) {
    for (auto& body : bodies) {
        integrate(body.position.x, body.position.y, body.velocity.x, body.velocity.y);
    }
}

void step(BodyArrays& bodies) {
    for (std::size_t i = 0; i < bodies.x.size(); ++i) {
        integrate(bodies.x[i], bodies.y[i], bodies.vx[i], bodies.vy[i]);
    }
}

template <typename Storage>
double time_frame(Storage& bodies) {
    using Clock = std::chrono::steady_clock;
    const auto start = Clock::now();
    step(bodies);
    return std::chrono::duration<double, std::micro>(Clock::now() - start).count();
}

bool compare(const std::vector<physics::Body>& aos, const BodyArrays& soa, double& checksum) {
    for (std::size_t i = 0; i < aos.size(); ++i) {
        const auto& body = aos[i];
        if (body.id != soa.id[i] || body.position.x != soa.x[i] ||
            body.position.y != soa.y[i] || body.velocity.x != soa.vx[i] ||
            body.velocity.y != soa.vy[i] || body.radius != soa.radius[i] ||
            body.inverse_mass != soa.inverse_mass[i] || body.restitution != soa.restitution[i]) {
            std::cerr << "The layouts produced different state for body " << body.id << '\n';
            return false;
        }
        checksum += body.position.x + body.position.y + body.velocity.x + body.velocity.y;
    }
    return std::isfinite(checksum);
}

double percentile(const std::vector<double>& sorted, std::size_t percent) {
    const auto rank = (sorted.size() * percent + 99) / 100;
    return sorted[rank - 1];
}

void report_layout(std::string_view name, std::vector<double>& samples, std::size_t bytes) {
    std::sort(samples.begin(), samples.end());
    const double p50 = percentile(samples, 50);
    const double p99 = percentile(samples, 99);
    std::cout << "  \"" << name << "\": {\n"
              << "    \"storage_bytes\": " << bytes << ",\n"
              << "    \"p50_us\": " << p50 << ",\n"
              << "    \"p95_us\": " << percentile(samples, 95) << ",\n"
              << "    \"p99_us\": " << p99 << ",\n"
              << "    \"p99_minus_p50_us\": " << p99 - p50 << "\n  }";
}

bool read_count(std::string_view argument, std::size_t min, std::size_t max, std::size_t& result) {
    const auto end = argument.data() + argument.size();
    const auto [next, error] = std::from_chars(argument.data(), end, result);
    return error == std::errc{} && next == end && result >= min && result <= max;
}

int run_benchmark(std::size_t body_count, std::size_t frames) {
    auto aos = make_bodies(body_count);
    BodyArrays soa(aos);
    for (std::size_t i = 0; i < warmup_frames; ++i) {
        step(aos);
        step(soa);
    }

    std::vector<double> aos_samples(frames);
    std::vector<double> soa_samples(frames);
    for (std::size_t i = 0; i < frames; ++i) {
        // Alternate first position to distribute timer and cache effects across layouts.
        if (i % 2 == 0) {
            aos_samples[i] = time_frame(aos);
            soa_samples[i] = time_frame(soa);
        } else {
            soa_samples[i] = time_frame(soa);
            aos_samples[i] = time_frame(aos);
        }
    }

    double checksum = 0.0;
    if (!compare(aos, soa, checksum)) {
        std::cerr << "Benchmark state verification failed\n";
        return 1;
    }

    std::cout << std::setprecision(17)
              << "{\n  \"workload\": \"free_flight_integration\",\n"
              << "  \"bodies\": " << body_count << ",\n"
              << "  \"seed\": " << seed << ",\n"
              << "  \"warmup_frames\": " << warmup_frames << ",\n"
              << "  \"timed_frames\": " << frames << ",\n"
              << "  \"timestep_s\": " << physics::fixed_dt << ",\n"
              << "  \"states_match\": true,\n"
              << "  \"final_state_checksum\": " << checksum << ",\n";
    std::cout << std::fixed << std::setprecision(3);
    report_layout("array_of_structs", aos_samples, aos.capacity() * sizeof(physics::Body));
    std::cout << ",\n";
    report_layout("struct_of_arrays", soa_samples, soa.storage_bytes());
    std::cout << "\n}\n";
    return 0;
}

} // namespace

int main(int argc, char* argv[]) {
    std::size_t body_count = 262144;
    std::size_t frames = 240;
    if (argc > 3 || (argc > 1 && !read_count(argv[1], 1, 1048576, body_count)) ||
        (argc > 2 && !read_count(argv[2], 100, 1000, frames))) {
        std::cerr << "Usage: physics_benchmark [body_count: 1..1048576 [timed_frames: 100..1000]]\n";
        return 2;
    }
    return run_benchmark(body_count, frames);
}
