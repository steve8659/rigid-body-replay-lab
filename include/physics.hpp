#pragma once

#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

namespace physics {

inline constexpr double fixed_dt = 1.0 / 120.0;

struct Vec2 {
    double x{};
    double y{};
};

struct Body {
    std::uint32_t id;
    Vec2 position;
    Vec2 velocity;
    double radius;
    double inverse_mass;
    double restitution;
};

struct Arena {
    Vec2 min{-20.0, -12.0};
    Vec2 max{20.0, 12.0};
};

struct StepStats {
    std::uint64_t candidate_pairs{};
    std::size_t circle_contacts{};
    std::size_t wall_contacts{};
};

using BodyPair = std::pair<std::uint32_t, std::uint32_t>;

enum class PairSearch { sweep_and_prune, all_pairs };

class World {
public:
    explicit World(Arena arena = {}, Vec2 gravity = {0.0, -9.81});

    // IDs begin at one and remain stable for the lifetime of this world.
    std::uint32_t add_circle(Vec2 position, Vec2 velocity, double radius,
                             double mass = 1.0, double restitution = 0.5);
    void apply_impulse(std::uint32_t id, Vec2 impulse);

    // Advance by exactly one fixed_dt interval.
    StepStats step(PairSearch search = PairSearch::sweep_and_prune);

    [[nodiscard]] const std::vector<Body>& bodies() const noexcept;

    // AABB pairs after integration and wall projection. Empty after all-pairs search.
    [[nodiscard]] const std::vector<BodyPair>& last_candidates() const noexcept;

private:
    struct Bounds {
        std::uint32_t id;
        Vec2 min;
        Vec2 max;
    };

    struct Contact {
        BodyPair pair;
        Vec2 normal;
        double first_share;
        double second_share;
        double restitution_speed{};
        double accumulated_speed_change{};
        bool elastic{};
        double restitution{};
    };

    void find_candidate_pairs();
    void find_candidate_pairs(std::vector<BodyPair>& pairs, double padding_fraction);
    std::uint64_t find_contacts(PairSearch search);
    void add_contact(const Body& first, const Body& second);
    std::size_t solve_contacts_with_walls();

    Arena arena_;
    Vec2 gravity_;
    std::vector<Body> bodies_;
    std::vector<Bounds> bounds_;
    std::vector<BodyPair> candidates_;
    std::vector<Contact> contacts_;
    std::vector<BodyPair> projection_candidates_;
    std::vector<Vec2> projection_origins_;
};

} // namespace physics
