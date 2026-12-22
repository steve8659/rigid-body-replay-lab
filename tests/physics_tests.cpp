#include "physics.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <iomanip>
#include <iostream>
#include <random>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace {

using physics::Arena;
using physics::Body;
using physics::Vec2;
using physics::World;
using CandidatePair = std::pair<std::uint32_t, std::uint32_t>;

void require(bool condition, std::string_view message) {
    if (!condition) {
        throw std::runtime_error(std::string(message));
    }
}

void require_near(double actual, double expected, double tolerance,
                  std::string_view message) {
    require(std::isfinite(actual) && std::abs(actual - expected) <= tolerance, message);
}

std::vector<CandidatePair> exhaustive_candidates(const std::vector<Body>& bodies) {
    std::vector<CandidatePair> expected;
    for (std::size_t first = 0; first < bodies.size(); ++first) {
        for (std::size_t second = first + 1; second < bodies.size(); ++second) {
            const Body& left = bodies[first];
            const Body& right = bodies[second];
            const double reach = left.radius + right.radius;
            if (std::abs(left.position.x - right.position.x) <= reach &&
                std::abs(left.position.y - right.position.y) <= reach) {
                expected.emplace_back(std::min(left.id, right.id), std::max(left.id, right.id));
            }
        }
    }
    std::sort(expected.begin(), expected.end());
    return expected;
}

void broadphase_matches_the_all_pairs_oracle() {
    const Arena room{{-100.0, -100.0}, {100.0, 100.0}};
    std::mt19937 random(703265U);
    std::uniform_int_distribution<int> coordinate(-48, 48);
    std::uniform_int_distribution<int> size(2, 12);

    for (int trial = 0; trial < 24; ++trial) {
        World world(room, {0.0, 0.0});
        for (int index = 0; index < 48; ++index) {
            // Quarter units make inclusive boundary comparisons exact.
            const Vec2 center{coordinate(random) / 4.0, coordinate(random) / 4.0};
            world.add_circle(center, {0.0, 0.0}, size(random) / 4.0);
        }
        const auto expected = exhaustive_candidates(world.bodies());
        const auto stats = world.step();
        require(stats.candidate_pairs == expected.size(), "broad phase count differs from oracle");
        require(world.last_candidates() == expected, "broad phase pair membership or order differs");
    }
}

void exactly_touching_disks_remain_contacts() {
    World world({}, {0.0, 0.0});
    world.add_circle({1.5, 0.0}, {0.0, 0.0}, 0.75);
    world.add_circle({0.0, 0.0}, {0.0, 0.0}, 0.75);
    const auto stats = world.step();
    const std::vector<CandidatePair> expected{{1U, 2U}};
    require(world.last_candidates() == expected, "touching boxes must survive sweep pruning");
    require(stats.circle_contacts == 1, "touching disks must make contact");
}

void narrowphase_rejects_a_diagonal_box_overlap() {
    World world({}, {0.0, 0.0});
    world.add_circle({0.0, 0.0}, {0.0, 0.0}, 1.0);
    world.add_circle({1.75, 1.75}, {0.0, 0.0}, 1.0);
    const auto stats = world.step();
    require(stats.candidate_pairs == 1, "overlapping boxes should yield one candidate");
    require(stats.circle_contacts == 0, "separated disks should yield no contact");
    require_near(world.bodies()[1].position.x, 1.75, 0.0, "false positive moved a disk");
}

void contact_classification_survives_squared_distance_limits() {
    for (const double radius : {1e-200, 1e155}) {
        const Arena room{{-8.0 * radius, -8.0 * radius},
                         {8.0 * radius, 8.0 * radius}};
        World overlapping(room, {0.0, 0.0});
        World separated(room, {0.0, 0.0});
        overlapping.add_circle({0.0, 0.0}, {0.0, 0.0}, radius);
        overlapping.add_circle({1.25 * radius, 1.25 * radius}, {0.0, 0.0}, radius);
        separated.add_circle({0.0, 0.0}, {0.0, 0.0}, radius);
        separated.add_circle({1.75 * radius, 1.75 * radius}, {0.0, 0.0}, radius);

        const auto inside = overlapping.step();
        const auto outside = separated.step();
        require(inside.candidate_pairs == 1 && outside.candidate_pairs == 1,
                "both finite-radius fixtures must reach narrowphase");
        require(inside.circle_contacts == 1 && outside.circle_contacts == 0,
                "underflow or overflow changed contact classification");
    }
}

void unequal_mass_impact_matches_analytic_solution() {
    World world({}, {0.0, 0.0});
    world.add_circle({-0.509, 0.0}, {2.0, 0.0}, 0.5, 2.0, 0.8);
    world.add_circle({0.509, 0.0}, {-1.0, 0.0}, 0.5, 1.0, 0.5);
    const auto stats = world.step();
    require(stats.circle_contacts > 0, "approaching circles must make contact");

    const double first_velocity = world.bodies()[0].velocity.x;
    const double second_velocity = world.bodies()[1].velocity.x;
    require_near(first_velocity, 0.5, 1e-10, "two-unit mass has wrong post-impact velocity");
    require_near(second_velocity, 2.0, 1e-10, "one-unit mass has wrong post-impact velocity");
    require_near(2.0 * first_velocity + second_velocity, 3.0, 1e-10, "momentum changed");
    require_near(second_velocity - first_velocity, 1.5, 1e-10, "restitution changed");

    // Initial energy is 2 * 2² / 2 + 1 * 1² / 2 = 4.5 J. A restitution
    // of 0.5 (the lower body coefficient) predicts velocities of 0.5 and 2
    // m/s, which leave 2.25 J.
    const double final_energy = first_velocity * first_velocity +
                                0.5 * second_velocity * second_velocity;
    require_near(final_energy, 2.25, 1e-10, "inelastic impact lost the wrong energy");
}

void elastic_impact_conserves_momentum_and_kinetic_energy() {
    World world({}, {0.0, 0.0});
    world.add_circle({-0.509, 0.0}, {2.0, 0.0}, 0.5, 2.0, 1.0);
    world.add_circle({0.509, 0.0}, {-1.0, 0.0}, 0.5, 1.0, 1.0);
    const auto stats = world.step();
    require(stats.circle_contacts == 1 && stats.wall_contacts == 0,
            "expected exactly one isolated disk collision");

    // Momentum gives 2v₁ + v₂ = 3. An elastic bounce gives v₂ - v₁ = 3.
    // Hence v₁ = 0 and v₂ = 3, with 4.5 J of kinetic energy before and after.
    const double first_velocity = world.bodies()[0].velocity.x;
    const double second_velocity = world.bodies()[1].velocity.x;
    require_near(first_velocity, 0.0, 1e-10, "heavy disk should come to a stop");
    require_near(second_velocity, 3.0, 1e-10, "light disk should leave at 3 m/s");
    require_near(2.0 * first_velocity + second_velocity, 3.0, 1e-10, "momentum changed");
    require_near(first_velocity * first_velocity + 0.5 * second_velocity * second_velocity,
                 4.5, 1e-10, "elastic impact changed kinetic energy");
}

void extreme_mass_ratio_preserves_small_velocity_change() {
    World world({}, {0.0, 0.0});
    world.add_circle({-0.5, 0.0}, {1.0, 0.0}, 0.5, 1.0, 1.0);
    world.add_circle({0.5, 0.0}, {0.0, 0.0}, 0.5, 1e16, 1.0);
    world.step();

    const double light_velocity = world.bodies()[0].velocity.x;
    const double heavy_velocity = world.bodies()[1].velocity.x;
    require_near(light_velocity, -1.0, 1e-12, "light disk did not reverse");
    require_near(heavy_velocity, 2e-16, 1e-28, "small velocity change was lost to rounding");
    require_near(light_velocity + 1e16 * heavy_velocity, 1.0, 1e-12,
                 "extreme mass ratio changed momentum");
}

void inelastic_body_rests_against_floor() {
    const Arena room{{-6.0, 0.0}, {6.0, 8.0}};
    World world(room, {0.0, -9.81});
    world.add_circle({0.0, 3.0}, {0.0, 0.0}, 0.5, 1.0, 0.0);
    std::size_t floor_contacts = 0;
    for (int tick = 0; tick < 240; ++tick) {
        floor_contacts += world.step().wall_contacts;
        require(world.bodies()[0].position.y >= 0.5 - 1e-10, "body crossed the floor");
    }
    const Body& landed = world.bodies()[0];
    require(floor_contacts > 0, "falling disk never reported wall contact");
    require_near(landed.position.y, 0.5, 1e-10, "disk did not settle at its radius");
    require_near(landed.velocity.y, 0.0, 1e-10, "inelastic disk did not come to rest");
}

void floor_bounce_matches_normal_restitution_and_preserves_tangential_speed() {
    const Arena room{{-6.0, 0.0}, {6.0, 8.0}};
    World world(room, {0.0, 0.0});
    world.add_circle({0.0, 0.51}, {3.0, -2.0}, 0.5, 2.0, 0.5);
    const auto stats = world.step();
    require(stats.wall_contacts == 1 && stats.circle_contacts == 0,
            "expected exactly one floor contact");

    const Body& bounced = world.bodies()[0];
    require_near(bounced.position.y, 0.5, 1e-10, "floor position differs from one radius");
    require_near(bounced.velocity.y, 1.0, 1e-10, "normal speed should reverse and halve");
    require_near(bounced.velocity.x, 3.0, 1e-10, "frictionless wall changed tangential speed");
    // The 2 kg disk starts with 9 + 4 J and leaves with 9 + 1 J.
    require_near(bounced.velocity.x * bounced.velocity.x +
                     bounced.velocity.y * bounced.velocity.y,
                 10.0, 1e-10, "floor bounce lost the wrong energy");
}

void disk_contact_correction_keeps_floor_supported_body_in_bounds() {
    const Arena room{{-6.0, 0.0}, {6.0, 8.0}};
    World world(room, {0.0, 0.0});
    world.add_circle({0.0, 0.5}, {0.0, 0.0}, 0.5, 1.0, 0.0);
    world.add_circle({0.0, 1.25}, {0.0, 0.0}, 0.5, 1.0, 0.0);
    const auto stats = world.step();
    require(stats.circle_contacts > 0, "the disks should overlap during correction");
    require(world.bodies()[0].position.y >= 0.5 - 1e-10,
            "disk correction pushed the supported disk through the floor");
}

void floor_supported_pair_relaxes_over_successive_ticks() {
    const Arena room{{-6.0, 0.0}, {6.0, 8.0}};
    World world(room, {0.0, 0.0});
    world.add_circle({0.0, 0.5}, {0.0, 0.0}, 0.5, 1.0, 0.0);
    world.add_circle({0.0, 1.2}, {0.0, 0.0}, 0.5, 1.0, 0.0);
    const auto overlap = [&world] {
        return std::max(0.0, 1.0 - (world.bodies()[1].position.y - world.bodies()[0].position.y));
    };
    require(world.step().circle_contacts == 1, "fixture must produce one disk contact");
    const double first_tick_overlap = overlap();
    require_near(world.bodies()[0].position.y, 0.5, 1e-10,
                 "lower disk left its floor support on the first tick");
    for (int tick = 1; tick < 10; ++tick) {
        world.step();
        require_near(world.bodies()[0].position.y, 0.5, 1e-10,
                     "lower disk left its floor support during relaxation");
    }
    require(overlap() <= first_tick_overlap + 1e-10, "the supported pair gained overlap");
    require(overlap() < 0.002, "the supported pair did not relax within ten ticks");
}

void ten_disk_stack_limits_height_loss_and_neighbor_overlap() {
    const Arena room{{-3.0, 0.0}, {3.0, 30.0}};
    World world(room);
    constexpr int disk_count = 10;
    constexpr double radius = 0.5;
    constexpr double diameter = 2.0 * radius;
    for (int index = 0; index < disk_count; ++index) {
        world.add_circle({0.0, radius + index * diameter}, {0.0, 0.0}, radius, 1.0, 0.0);
    }
    double peak_overlap = 0.0;
    for (int tick = 0; tick < 1'200; ++tick) {
        world.step();
        require_near(world.bodies().front().position.y, radius, 1e-10,
                     "bottom disk left the floor during the resting-stack test");
        for (std::size_t index = 1; index < world.bodies().size(); ++index) {
            const Vec2& lower = world.bodies()[index - 1].position;
            const Vec2& upper = world.bodies()[index].position;
            require(upper.y > lower.y, "adjacent disks reversed order in the stack");
            peak_overlap = std::max(
                peak_overlap, diameter - std::hypot(upper.x - lower.x, upper.y - lower.y));
        }
    }

    // Ten disks in perfect contact would put the top center at 9.5 m.
    // Allow a small solver residual while rejecting the old 0.566 m of collapse.
    constexpr double nominal_top = radius + (disk_count - 1) * diameter;
    require_near(world.bodies().back().position.y, nominal_top, 0.03,
                 "the stack settled more than 0.03 m from nominal height");
    require(peak_overlap < 0.02, "neighboring disks overlap by at least 2% of a diameter");
}

enum class StressScenario { pile, elastic };

constexpr int stress_ticks = 2'400;
constexpr int overlap_sample_interval = 60;
constexpr std::array pile_sizes{60, 120, 200};
constexpr std::uint32_t stress_seed_count = 10U;

struct StressResult {
    double final_overlap{};
    double sampled_peak_overlap{};
    double minimum_relative_energy_change{};
    double maximum_relative_energy_change{};
    double final_relative_energy_change{};
    double maximum_relative_energy_gain_in_one_tick{};
    std::size_t disk_contacts{};
    std::size_t wall_responses{};
};

double sample_unit(std::mt19937& random) {
    return static_cast<double>(random()) / 4'294'967'296.0;
}

World make_stress_world(StressScenario scenario, int disk_count, std::uint32_t seed,
                        double restitution) {
    const bool elastic = scenario == StressScenario::elastic;
    const Arena room{{-6.0, elastic ? -6.0 : 0.0}, {6.0, elastic ? 6.0 : 45.0}};
    World world(room, {0.0, elastic ? 0.0 : -9.81});
    std::mt19937 random(seed);
    const double pitch = elastic ? 1.13 : 1.15;
    const double jitter = elastic ? 0.035 : 0.06;
    constexpr int columns = 10;

    std::vector<Vec2> positions;
    for (int index = 0; index < disk_count; ++index) {
        const double x = pitch * (index % columns - 4.5) + (2.0 * sample_unit(random) - 1.0) * jitter;
        const double y = (elastic ? -5.1 : 2.5) + pitch * (index / columns) +
                         (2.0 * sample_unit(random) - 1.0) * jitter;
        positions.push_back({x, y});
    }
    for (const Vec2 position : positions) {
        const Vec2 velocity = elastic ? Vec2{6.0 * (sample_unit(random) - 0.5),
                                             6.0 * (sample_unit(random) - 0.5)}
                                      : Vec2{};
        world.add_circle(position, velocity, 0.5, 1.0, elastic ? restitution : 0.0);
    }
    return world;
}

double worst_disk_overlap(const World& world) {
    // These fixtures contain only disks of diameter 1 m. Find the closest
    // centers directly, independent of the engine's contact candidates.
    double minimum_distance_squared = 1.0;
    const auto& bodies = world.bodies();
    for (std::size_t first = 0; first < bodies.size(); ++first) {
        for (std::size_t second = first + 1; second < bodies.size(); ++second) {
            const double dx = bodies[first].position.x - bodies[second].position.x;
            const double dy = bodies[first].position.y - bodies[second].position.y;
            minimum_distance_squared = std::min(minimum_distance_squared, dx * dx + dy * dy);
        }
    }
    return 1.0 - std::sqrt(minimum_distance_squared);
}

double kinetic_energy(const World& world) {
    double energy = 0.0;
    for (const auto& body : world.bodies()) {
        const auto velocity = body.velocity;
        energy += (velocity.x * velocity.x + velocity.y * velocity.y) / (2.0 * body.inverse_mass);
    }
    return energy;
}

StressResult measure_stress_case(StressScenario scenario, int disk_count, std::uint32_t seed,
                                 double restitution = 1.0) {
    World world = make_stress_world(scenario, disk_count, seed, restitution);
    const bool elastic = scenario == StressScenario::elastic;
    const double initial_energy = kinetic_energy(world);
    double previous_energy = initial_energy;
    StressResult result;
    for (int tick = 1; tick <= stress_ticks; ++tick) {
        const auto stats = world.step();
        result.disk_contacts += stats.circle_contacts;
        result.wall_responses += stats.wall_contacts;
        if (tick % overlap_sample_interval == 0) {
            result.final_overlap = worst_disk_overlap(world);
            result.sampled_peak_overlap = std::max(result.sampled_peak_overlap, result.final_overlap);
        }
        if (elastic) {
            const double energy = kinetic_energy(world);
            result.final_relative_energy_change = (energy - initial_energy) / initial_energy;
            result.minimum_relative_energy_change =
                std::min(result.minimum_relative_energy_change, result.final_relative_energy_change);
            result.maximum_relative_energy_change =
                std::max(result.maximum_relative_energy_change, result.final_relative_energy_change);
            const double reference_energy = previous_energy > 0.0 ? previous_energy : initial_energy;
            result.maximum_relative_energy_gain_in_one_tick = std::max(
                result.maximum_relative_energy_gain_in_one_tick, (energy - previous_energy) / reference_energy);
            previous_energy = energy;
        }
    }
    return result;
}

void write_stress_case(StressScenario scenario, int disk_count, std::uint32_t seed,
                       double restitution = 1.0) {
    const auto result = measure_stress_case(scenario, disk_count, seed, restitution);
    std::cout << "    {"
              << "\"disks\": " << disk_count << ", \"seed\": " << seed
              << ", \"final_overlap_m\": " << result.final_overlap
              << ", \"sampled_peak_overlap_m\": " << result.sampled_peak_overlap
              << ", \"disk_contacts\": " << result.disk_contacts
              << ", \"wall_responses\": " << result.wall_responses;
    if (scenario == StressScenario::elastic) {
        std::cout << ", \"restitution\": " << restitution
                  << ", \"min_relative_energy_change\": " << result.minimum_relative_energy_change
                  << ", \"max_relative_energy_change\": " << result.maximum_relative_energy_change
                  << ", \"final_relative_energy_change\": " << result.final_relative_energy_change
                  << ", \"max_relative_energy_gain_in_one_tick\": "
                  << result.maximum_relative_energy_gain_in_one_tick;
    }
    std::cout << '}';
}

void write_stress_report() {
    std::cout << std::setprecision(12)
              << "{\n  \"ticks\": " << stress_ticks
              << ",\n  \"simulated_seconds\": " << stress_ticks * physics::fixed_dt
              << ",\n  \"overlap_sample_interval_ticks\": " << overlap_sample_interval
              << ",\n  \"pile\": [\n";
    bool first = true;
    for (int disk_count : pile_sizes) {
        for (std::uint32_t seed = 1U; seed <= stress_seed_count; ++seed) {
            if (!first) {
                std::cout << ",\n";
            }
            write_stress_case(StressScenario::pile, disk_count, seed);
            first = false;
        }
    }
    std::cout << "\n  ],\n  \"elastic\": [\n";
    for (std::uint32_t seed = 1U; seed <= stress_seed_count; ++seed) {
        if (seed > 1U) {
            std::cout << ",\n";
        }
        write_stress_case(StressScenario::elastic, 100, seed);
    }
    std::cout << "\n  ],\n  \"near_elastic\": [\n";
    first = true;
    for (double restitution : {0.99, 0.999}) {
        for (std::uint32_t seed = 1U; seed <= stress_seed_count; ++seed) {
            if (!first) {
                std::cout << ",\n";
            }
            write_stress_case(StressScenario::elastic, 100, seed, restitution);
            first = false;
        }
    }
    std::cout << "\n  ]\n}\n";
}

void wide_pile_does_not_collapse_into_overlapping_disks() {
    for (const auto& [disk_count, seed] : {std::pair{120, 2U}, std::pair{200, 1U}}) {
        const auto result = measure_stress_case(StressScenario::pile, disk_count, seed);
        require(result.disk_contacts > 1'000 && result.wall_responses > 1'000,
                "pile must exercise repeated disk and wall contact");
        require(result.final_overlap < 0.06, "settled pile penetration reached 6% of a diameter");
        require(result.sampled_peak_overlap < 0.08, "sampled pile penetration reached 8% of a diameter");
    }
}

void elastic_many_body_scene_preserves_kinetic_energy() {
    const auto result = measure_stress_case(StressScenario::elastic, 100, 1U);
    require(result.disk_contacts > 1'000 && result.wall_responses > 100,
            "energy case must exercise repeated disk and wall impacts");
    constexpr double energy_tolerance = 1e-8;
    require(std::isfinite(result.final_relative_energy_change) &&
                result.minimum_relative_energy_change >= -energy_tolerance &&
                result.maximum_relative_energy_change <= energy_tolerance,
            "force-free elastic system changed kinetic energy during the run");
}

void near_elastic_many_body_scene_cannot_gain_kinetic_energy() {
    constexpr double energy_tolerance = 1e-8;
    for (double restitution : {0.99, 0.999}) {
        const auto result = measure_stress_case(StressScenario::elastic, 100, 1U, restitution);
        require(result.disk_contacts > 1'000 && result.wall_responses > 100,
                "near-elastic case must exercise repeated disk and wall impacts");
        require(std::isfinite(result.final_relative_energy_change) &&
                    result.maximum_relative_energy_gain_in_one_tick <= energy_tolerance,
                "force-free near-elastic system gained kinetic energy in one tick");
        require(result.final_relative_energy_change < -energy_tolerance,
                "near-elastic collisions must dissipate kinetic energy");
    }
}

void coincident_centers_resolve_without_nonfinite_state() {
    World world({}, {0.0, 0.0});
    world.add_circle({0.0, 0.0}, {0.0, 0.0}, 0.5);
    world.add_circle({0.0, 0.0}, {0.0, 0.0}, 0.5);
    const auto stats = world.step();
    const Vec2 a = world.bodies()[0].position;
    const Vec2 b = world.bodies()[1].position;
    const double separation = std::hypot(a.x - b.x, a.y - b.y);
    require(stats.circle_contacts > 0, "coinciding circles must make contact");
    require(std::isfinite(separation) && separation > 0.0, "coincident disks did not separate");
    for (const Body& body : world.bodies()) {
        require(std::isfinite(body.velocity.x) && std::isfinite(body.velocity.y),
                "zero-length contact normal produced a nonfinite velocity");
    }
}

void finite_unobstructed_body_obeys_the_fixed_timestep() {
    World world({}, {0.0, -12.0});
    const auto id = world.add_circle({1.0, 2.0}, {3.0, 0.0}, 0.5, 2.0);
    world.apply_impulse(id, {2.0, 0.0});
    const auto stats = world.step();
    const Body& advanced = world.bodies()[0];
    require_near(advanced.velocity.x, 4.0, 1e-12, "impulse ignored inverse mass");
    require_near(advanced.velocity.y, -12.0 * physics::fixed_dt, 1e-12, "gravity update differs");
    require_near(advanced.position.x, 1.0 + 4.0 * physics::fixed_dt, 1e-12,
                 "horizontal integration did not use fixed timestep");
    require_near(advanced.position.y, 2.0 - 12.0 * physics::fixed_dt * physics::fixed_dt, 1e-12,
                 "position update differs from semi-implicit Euler");
    require(stats.circle_contacts == 0 && stats.wall_contacts == 0, "free disk made a contact");
}

bool same_bits(double left, double right) {
    return std::bit_cast<std::uint64_t>(left) == std::bit_cast<std::uint64_t>(right);
}

void require_matching_states(const World& first, const World& second) {
    require(first.bodies().size() == second.bodies().size(), "body counts differ");
    for (std::size_t index = 0; index < first.bodies().size(); ++index) {
        const Body& a = first.bodies()[index];
        const Body& b = second.bodies()[index];
        require(a.id == b.id && same_bits(a.position.x, b.position.x) &&
                    same_bits(a.position.y, b.position.y) &&
                    same_bits(a.velocity.x, b.velocity.x) &&
                    same_bits(a.velocity.y, b.velocity.y),
                "simulations diverged within the same build");
    }
}

void sweep_and_all_pairs_match_in_a_scene_with_disk_and_wall_contacts() {
    const Arena room{{-6.0, 0.0}, {6.0, 8.0}};
    World sweep(room);
    World brute(room);
    for (World* world : {&sweep, &brute}) {
        world->add_circle({-0.75, 2.0}, {2.0, 0.0}, 0.5, 1.5, 0.4);
        world->add_circle({0.0, 2.0}, {0.0, 0.0}, 0.5, 2.0, 0.2);
        world->add_circle({0.75, 2.0}, {-2.0, 0.0}, 0.5, 1.0, 0.6);
        world->add_circle({0.0, 0.6}, {0.0, 0.0}, 0.55, 1.2, 0.0);
        world->add_circle({4.0, 7.0}, {-0.5, 0.0}, 0.35, 0.8, 0.5);
    }

    std::size_t disk_contacts = 0;
    std::size_t wall_contacts = 0;
    bool pruned_pair = false;
    for (int tick = 0; tick < 240; ++tick) {
        const auto filtered = sweep.step();
        const auto unfiltered = brute.step(physics::PairSearch::all_pairs);
        require(filtered.circle_contacts == unfiltered.circle_contacts &&
                    filtered.wall_contacts == unfiltered.wall_contacts,
                "pair search changed the reported contacts");
        require_matching_states(sweep, brute);
        disk_contacts += filtered.circle_contacts;
        wall_contacts += filtered.wall_contacts;
        pruned_pair = pruned_pair || filtered.candidate_pairs < unfiltered.candidate_pairs;
    }
    require(disk_contacts > 0 && wall_contacts > 0, "fixture must exercise disk and wall contacts");
    require(pruned_pair, "fixture must exercise pair pruning");
}

void identical_worlds_produce_identical_state_every_tick() {
    const Arena room{{-6.0, 0.0}, {6.0, 8.0}};
    World first(room);
    World second(room);
    for (World* world : {&first, &second}) {
        world->add_circle({-1.25, 2.0}, {3.0, 0.0}, 0.45, 1.5, 0.2);
        world->add_circle({1.25, 2.0}, {-3.0, 0.0}, 0.45, 2.0, 0.2);
        world->add_circle({0.0, 1.0}, {0.0, 0.0}, 0.6, 2.0, 0.4);
    }

    for (int tick = 0; tick < 600; ++tick) {
        if (tick == 120) {
            first.apply_impulse(2U, {0.0, 3.0});
            second.apply_impulse(2U, {0.0, 3.0});
        }
        const auto first_stats = first.step();
        const auto second_stats = second.step();
        require(first_stats.candidate_pairs == second_stats.candidate_pairs &&
                    first_stats.circle_contacts == second_stats.circle_contacts &&
                    first_stats.wall_contacts == second_stats.wall_contacts,
                "matching simulations reported different contact statistics");
        require(first.last_candidates() == second.last_candidates(),
                "matching simulations produced different candidate ordering");
        require_matching_states(first, second);
    }
}

struct Test {
    std::string_view name;
    void (*function)();
};

}  // namespace

int main(int argc, char** argv) {
    if (argc == 2 && std::string_view(argv[1]) == "--stress-report") {
        write_stress_report();
        return 0;
    }
    if (argc != 1) {
        std::cerr << "usage: physics-tests [--stress-report]\n";
        return 2;
    }

    const std::array tests{
        Test{"broadphase_matches_the_all_pairs_oracle", broadphase_matches_the_all_pairs_oracle},
        Test{"exactly_touching_disks_remain_contacts", exactly_touching_disks_remain_contacts},
        Test{"narrowphase_rejects_a_diagonal_box_overlap", narrowphase_rejects_a_diagonal_box_overlap},
        Test{"contact_classification_survives_squared_distance_limits",
             contact_classification_survives_squared_distance_limits},
        Test{"unequal_mass_impact_matches_analytic_solution", unequal_mass_impact_matches_analytic_solution},
        Test{"elastic_impact_conserves_momentum_and_kinetic_energy",
             elastic_impact_conserves_momentum_and_kinetic_energy},
        Test{"extreme_mass_ratio_preserves_small_velocity_change",
             extreme_mass_ratio_preserves_small_velocity_change},
        Test{"inelastic_body_rests_against_floor", inelastic_body_rests_against_floor},
        Test{"floor_bounce_matches_normal_restitution_and_preserves_tangential_speed",
             floor_bounce_matches_normal_restitution_and_preserves_tangential_speed},
        Test{"disk_contact_correction_keeps_floor_supported_body_in_bounds",
             disk_contact_correction_keeps_floor_supported_body_in_bounds},
        Test{"floor_supported_pair_relaxes_over_successive_ticks",
             floor_supported_pair_relaxes_over_successive_ticks},
        Test{"ten_disk_stack_limits_height_loss_and_neighbor_overlap",
             ten_disk_stack_limits_height_loss_and_neighbor_overlap},
        Test{"wide_pile_does_not_collapse_into_overlapping_disks",
             wide_pile_does_not_collapse_into_overlapping_disks},
        Test{"elastic_many_body_scene_preserves_kinetic_energy",
             elastic_many_body_scene_preserves_kinetic_energy},
        Test{"near_elastic_many_body_scene_cannot_gain_kinetic_energy",
             near_elastic_many_body_scene_cannot_gain_kinetic_energy},
        Test{"coincident_centers_resolve_without_nonfinite_state", coincident_centers_resolve_without_nonfinite_state},
        Test{"finite_unobstructed_body_obeys_the_fixed_timestep", finite_unobstructed_body_obeys_the_fixed_timestep},
        Test{"sweep_and_all_pairs_match_in_a_scene_with_disk_and_wall_contacts",
             sweep_and_all_pairs_match_in_a_scene_with_disk_and_wall_contacts},
        Test{"identical_worlds_produce_identical_state_every_tick", identical_worlds_produce_identical_state_every_tick},
    };

    std::size_t failures = 0;
    for (const Test& test : tests) {
        try {
            test.function();
            std::cout << "PASS " << test.name << '\n';
        } catch (const std::exception& error) {
            ++failures;
            std::cerr << "FAIL " << test.name << ": " << error.what() << '\n';
        }
    }
    std::cout << tests.size() - failures << '/' << tests.size() << " physics checks passed\n";
    return failures == 0 ? 0 : 1;
}
