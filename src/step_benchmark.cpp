#include "physics.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <charconv>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <random>
#include <stdexcept>
#include <string_view>
#include <vector>

namespace {

constexpr std::array<std::size_t, 3> disk_counts{100, 1000, 10000};
constexpr std::uint32_t scene_seed = 20261221;
constexpr std::size_t warmup_ticks = 5;
constexpr double pitch = 1.02;

struct Tick {
    physics::StepStats stats;
    double ms;
};

struct Trial {
    std::vector<double> sweep_ms;
    std::vector<double> all_pairs_ms;
    std::uint64_t sweep_candidates{};
    std::uint64_t all_pairs_candidates{};
    std::uint64_t contacts{};
    std::uint64_t wall_contacts{};
};

double uniform(std::mt19937& generator) {
    return static_cast<double>(generator()) / (static_cast<double>(generator.max()) + 1.0);
}

physics::World make_scene(std::size_t count) {
    std::size_t columns = 1;
    while (columns * columns < count) {
        ++columns;
    }
    const double extent = static_cast<double>(columns) * pitch + 1.0;
    physics::World world({{0.0, 0.0}, {extent, extent}});
    std::mt19937 generator(scene_seed);
    for (std::size_t i = 0; i < count; ++i) {
        const double x = 0.55 + pitch * static_cast<double>(i % columns);
        const double y = 0.55 + pitch * static_cast<double>(i / columns);
        const double jitter_x = (uniform(generator) - 0.5) * 0.07;
        const double jitter_y = (uniform(generator) - 0.5) * 0.07;
        const double dx = (uniform(generator) - 0.5) * 2.5;
        const double dy = (uniform(generator) - 0.5) * 2.5;
        const double radius = 0.465 + uniform(generator) * 0.05;
        world.add_circle({x + jitter_x, y + jitter_y}, {dx, dy}, radius, 1.0, 0.35);
    }
    return world;
}

Tick time_step(physics::World& world, physics::PairSearch search) {
    const auto start = std::chrono::steady_clock::now();
    const auto stats = world.step(search);
    const auto elapsed = std::chrono::steady_clock::now() - start;
    return {stats, std::chrono::duration<double, std::milli>(elapsed).count()};
}

bool same_bits(double first, double second) {
    return std::bit_cast<std::uint64_t>(first) == std::bit_cast<std::uint64_t>(second);
}

bool same_vector(physics::Vec2 first, physics::Vec2 second) {
    return same_bits(first.x, second.x) && same_bits(first.y, second.y);
}

bool same_body(const physics::Body& first, const physics::Body& second) {
    return first.id == second.id && same_vector(first.position, second.position) &&
           same_vector(first.velocity, second.velocity) &&
           same_bits(first.radius, second.radius) &&
           same_bits(first.inverse_mass, second.inverse_mass) &&
           same_bits(first.restitution, second.restitution);
}

Trial run_trial(std::size_t size, std::size_t samples, std::size_t trial_index) {
    auto sweep = make_scene(size);
    auto all_pairs = sweep;
    Trial result;
    result.sweep_ms.reserve(samples);
    result.all_pairs_ms.reserve(samples);

    for (std::size_t tick = 0; tick < warmup_ticks + samples; ++tick) {
        Tick a{};
        Tick b{};
        if ((tick + trial_index) % 2 == 0) {
            a = time_step(sweep, physics::PairSearch::sweep_and_prune);
            b = time_step(all_pairs, physics::PairSearch::all_pairs);
        } else {
            b = time_step(all_pairs, physics::PairSearch::all_pairs);
            a = time_step(sweep, physics::PairSearch::sweep_and_prune);
        }
        const auto expected_pairs = static_cast<std::uint64_t>(size) * (size - 1) / 2;
        if (b.stats.candidate_pairs != expected_pairs ||
            a.stats.candidate_pairs > b.stats.candidate_pairs ||
            a.stats.circle_contacts != b.stats.circle_contacts ||
            a.stats.wall_contacts != b.stats.wall_contacts ||
            !std::ranges::equal(sweep.bodies(), all_pairs.bodies(), same_body)) {
            throw std::runtime_error("pair search modes did not produce equivalent physics");
        }
        if (tick >= warmup_ticks) {
            result.sweep_ms.push_back(a.ms);
            result.all_pairs_ms.push_back(b.ms);
            result.sweep_candidates += a.stats.candidate_pairs;
            result.all_pairs_candidates += b.stats.candidate_pairs;
            result.contacts += a.stats.circle_contacts;
            result.wall_contacts += a.stats.wall_contacts;
        }
    }
    return result;
}

void print_timings(std::string_view name, const std::vector<double>& times,
                   std::uint64_t candidates) {
    auto sorted = times;
    std::ranges::sort(sorted);
    const auto count = sorted.size();
    const double median = (sorted[(count - 1) / 2] + sorted[count / 2]) / 2.0;
    const double p95 = sorted[(95 * count + 99) / 100 - 1];
    std::cout << '"' << name << "\":{\"p50_ms\":" << median << ",\"p95_ms\":" << p95
              << ",\"max_ms\":" << sorted.back() << ",\"narrowphase_tests\":" << candidates
              << ",\"samples_ms\":[";
    for (std::size_t i = 0; i < times.size(); ++i) {
        std::cout << (i == 0 ? "" : ",") << times[i];
    }
    std::cout << "]}";
}

std::size_t read_limit(std::string_view text, std::size_t max) {
    std::size_t number{};
    const auto [end, error] = std::from_chars(text.data(), text.data() + text.size(), number);
    if (error != std::errc{} || end != text.data() + text.size() || number < 1 || number > max) {
        throw std::invalid_argument("expected a positive integer within the usage bounds");
    }
    return number;
}

void print_report(std::size_t steps, std::size_t trials) {
    std::cout << std::fixed << std::setprecision(6);
    std::cout << "{\n  \"scene\":\"jittered near-contact lattice with downward gravity\","
              << "\n  \"scene_seed\":" << scene_seed << ",\n  \"linear_pitch_m\":" << pitch
              << ",\n  \"warmup_ticks_per_trial\":" << warmup_ticks
              << ",\n  \"sample_ticks_per_trial\":" << steps << ",\n  \"runs\":[";
    bool first = true;
    for (const auto size : disk_counts) {
        for (std::size_t index = 0; index < trials; ++index) {
            const auto result = run_trial(size, steps, index);
            std::cout << (first ? "\n" : ",\n") << "    {\"disks\":" << size
                      << ",\"trial\":" << index + 1 << ",\"circle_contacts\":" << result.contacts
                      << ",\"wall_contacts\":" << result.wall_contacts
                      << ",\"verified_identical_states\":" << warmup_ticks + steps << ',';
            first = false;
            print_timings("sweep", result.sweep_ms, result.sweep_candidates);
            std::cout << ',';
            print_timings("all_pairs", result.all_pairs_ms, result.all_pairs_candidates);
            std::cout << '}';
        }
    }
    std::cout << "\n  ]\n}\n";
}

} // namespace

int main(int argc, char* argv[]) {
    try {
        if (argc > 3) {
            throw std::invalid_argument("too many arguments");
        }
        const auto steps = argc >= 2 ? read_limit(argv[1], 60) : 30;
        const auto trials = argc >= 3 ? read_limit(argv[2], 6) : 3;
        print_report(steps, trials);
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "Step benchmark: " << error.what()
                  << "\nUsage: step-benchmark [sample_ticks=30 (1-60)] [trials=3 (1-6)]\n";
        return 1;
    }
}
