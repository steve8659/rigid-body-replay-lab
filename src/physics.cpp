#include "physics.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace physics {
namespace {

constexpr int velocity_iterations = 32;
constexpr int position_iterations = 32;
constexpr double velocity_convergence = 1e-8;
constexpr double position_convergence = 1e-8;
constexpr double minimum_bounce_speed = 0.1;
constexpr double penetration_slop = 1e-5;
constexpr double position_correction_fraction = 0.8;
constexpr double projection_padding_fraction = 0.125;

Vec2 operator+(Vec2 lhs, Vec2 rhs) {
    return {lhs.x + rhs.x, lhs.y + rhs.y};
}

Vec2 operator-(Vec2 lhs, Vec2 rhs) {
    return {lhs.x - rhs.x, lhs.y - rhs.y};
}

Vec2 operator*(Vec2 v, double scale) {
    return {v.x * scale, v.y * scale};
}

double dot(Vec2 lhs, Vec2 rhs) {
    return lhs.x * rhs.x + lhs.y * rhs.y;
}

bool finite(Vec2 v) {
    return std::isfinite(v.x) && std::isfinite(v.y);
}

double bounce_speed(double incoming, double restitution) {
    if (restitution == 1.0) {
        return std::max(0.0, incoming);
    }
    return incoming >= minimum_bounce_speed ? incoming * restitution : 0.0;
}

std::size_t resolve_wall_axis(double& position, double& velocity,
                              double min, double max, double restitution) {
    if (position <= min && (position < min || velocity < 0.0)) {
        position = min;
        if (velocity < 0.0) {
            velocity = bounce_speed(-velocity, restitution);
        }
        return 1;
    }
    if (position >= max && (position > max || velocity > 0.0)) {
        position = max;
        if (velocity > 0.0) {
            velocity = -bounce_speed(velocity, restitution);
        }
        return 1;
    }
    return 0;
}

std::size_t resolve_walls(Body& body, const Arena& arena, double restitution) {
    const double radius = body.radius;
    const auto vertical = resolve_wall_axis(
        body.position.x, body.velocity.x, arena.min.x + radius,
        arena.max.x - radius, restitution);
    const auto horizontal = resolve_wall_axis(
        body.position.y, body.velocity.y, arena.min.y + radius,
        arena.max.y - radius, restitution);
    return vertical + horizontal;
}

std::size_t project_into_arena(Body& body, const Arena& arena) {
    const Vec2 before = body.position;
    body.position.x = std::clamp(before.x, arena.min.x + body.radius, arena.max.x - body.radius);
    body.position.y = std::clamp(before.y, arena.min.y + body.radius, arena.max.y - body.radius);
    return static_cast<std::size_t>(body.position.x != before.x) +
           static_cast<std::size_t>(body.position.y != before.y);
}

Vec2 contact_normal(Vec2 delta, double distance) {
    // Coincident centers have no geometric normal. IDs fix the direction.
    return distance > 0.0 ? Vec2{delta.x / distance, delta.y / distance} : Vec2{1.0, 0.0};
}

bool outside_reach_squared(Vec2 delta, double reach) {
    const double squared_distance = dot(delta, delta);
    const double squared_reach = reach * reach;
    constexpr double rounding_margin = 1.0 + 4.0 * std::numeric_limits<double>::epsilon();
    // Defer to the scaled distance check at tangency and for subnormal squared radii.
    return squared_reach >= std::numeric_limits<double>::min() &&
           squared_distance > squared_reach * rounding_margin;
}

struct MassShares {
    double first;
    double second;
};

MassShares correction_shares(const Body& first, const Body& second) {
    // Scale first to avoid overflow. Compute both shares so a small share survives rounding.
    const double mass_scale = std::max(first.inverse_mass, second.inverse_mass);
    const double first_scaled = first.inverse_mass / mass_scale;
    const double second_scaled = second.inverse_mass / mass_scale;
    const double total = first_scaled + second_scaled;
    return {first_scaled / total, second_scaled / total};
}

bool left_projection_bounds(const Body& body, Vec2 origin) {
    const Vec2 offset = body.position - origin;
    const double padding = body.radius * projection_padding_fraction;
    return std::abs(offset.x) > padding || std::abs(offset.y) > padding;
}

} // namespace

World::World(Arena arena, Vec2 gravity) : arena_(arena), gravity_(gravity) {
    const Vec2 extent = arena_.max - arena_.min;
    if (!finite(extent) || extent.x <= 0.0 || extent.y <= 0.0 || !finite(gravity_)) {
        throw std::invalid_argument("world requires finite gravity and a finite, positive arena");
    }
}

std::uint32_t World::add_circle(Vec2 position, Vec2 velocity, double radius,
                                double mass, double restitution) {
    if (!finite(position) || !finite(velocity) || !std::isfinite(radius) || radius <= 0.0 ||
        !std::isfinite(mass) || mass <= 0.0 ||
        !std::isfinite(restitution) || restitution < 0.0 || restitution > 1.0) {
        throw std::invalid_argument("invalid circle position, velocity, radius, mass, or restitution");
    }
    const double inverse_mass = 1.0 / mass;
    if (!std::isfinite(inverse_mass)) {
        throw std::invalid_argument("circle mass is too small for a finite inverse mass");
    }

    const Vec2 inset{radius, radius};
    const Vec2 min = arena_.min + inset;
    const Vec2 max = arena_.max - inset;
    if (min.x >= max.x || min.y >= max.y || position.x < min.x || position.x > max.x ||
        position.y < min.y || position.y > max.y) {
        throw std::invalid_argument("circle must fit inside the arena");
    }
    if (bodies_.size() >= std::numeric_limits<std::uint32_t>::max()) {
        throw std::length_error("world has exhausted its circle IDs");
    }

    const auto id = static_cast<std::uint32_t>(bodies_.size() + 1);
    bodies_.push_back({id, position, velocity, radius, inverse_mass, restitution});
    return id;
}

void World::apply_impulse(std::uint32_t id, Vec2 impulse) {
    if (id == 0 || id > bodies_.size()) {
        throw std::out_of_range("unknown circle ID");
    }
    auto& body = bodies_[id - 1];
    const Vec2 velocity = body.velocity + impulse * body.inverse_mass;
    if (!finite(velocity)) {
        throw std::invalid_argument("impulse must yield finite velocity");
    }
    body.velocity = velocity;
}

StepStats World::step(PairSearch search) {
    StepStats stats;
    for (auto& body : bodies_) {
        const Vec2 velocity = body.velocity + gravity_ * fixed_dt;
        const Vec2 position = body.position + velocity * fixed_dt;
        if (!finite(velocity) || !finite(position)) {
            throw std::overflow_error("integration left the finite numeric range");
        }
        body.velocity = velocity;
        body.position = position;
        stats.wall_contacts += resolve_walls(body, arena_, body.restitution);
    }

    stats.candidate_pairs = find_contacts(search);
    stats.wall_contacts += solve_contacts_with_walls();
    stats.circle_contacts = contacts_.size();
    return stats;
}

const std::vector<Body>& World::bodies() const noexcept {
    return bodies_;
}

const std::vector<BodyPair>& World::last_candidates() const noexcept {
    return candidates_;
}

void World::find_candidate_pairs() {
    find_candidate_pairs(candidates_, 0.0);
}

void World::find_candidate_pairs(std::vector<BodyPair>& pairs, double padding_fraction) {
    bounds_.clear();
    for (const auto& body : bodies_) {
        const double limit = body.radius + body.radius * padding_fraction;
        const Vec2 extent{limit, limit};
        bounds_.push_back({body.id, body.position - extent, body.position + extent});
    }
    std::ranges::sort(bounds_, [](const Bounds& lhs, const Bounds& rhs) {
        if (lhs.min.x == rhs.min.x) {
            return lhs.id < rhs.id;
        }
        return lhs.min.x < rhs.min.x;
    });

    pairs.clear();
    for (auto first = bounds_.begin(); first != bounds_.end(); ++first) {
        for (auto second = first + 1;
             second != bounds_.end() && second->min.x <= first->max.x; ++second) {
            if (first->min.y <= second->max.y && second->min.y <= first->max.y) {
                pairs.emplace_back(std::min(first->id, second->id), std::max(first->id, second->id));
            }
        }
    }

    // Sweep order depends on position. Solve in stable ID order instead.
    std::ranges::sort(pairs);
}

std::uint64_t World::find_contacts(PairSearch search) {
    contacts_.clear();
    if (search == PairSearch::all_pairs) {
        candidates_.clear();
        for (std::size_t first = 0; first < bodies_.size(); ++first) {
            for (std::size_t second = first + 1; second < bodies_.size(); ++second) {
                add_contact(bodies_[first], bodies_[second]);
            }
        }
        const auto count = static_cast<std::uint64_t>(bodies_.size());
        return count == 0 ? 0 : count * (count - 1) / 2;
    }

    find_candidate_pairs();
    for (const auto& pair : candidates_) {
        add_contact(bodies_[pair.first - 1], bodies_[pair.second - 1]);
    }
    return candidates_.size();
}

void World::add_contact(const Body& first, const Body& second) {
    const Vec2 delta = second.position - first.position;
    const double reach = first.radius + second.radius;
    if (outside_reach_squared(delta, reach)) {
        return;
    }
    const double distance = std::hypot(delta.x, delta.y);
    if (distance > reach) {
        return;
    }

    const Vec2 normal = contact_normal(delta, distance);
    const double incoming = dot(first.velocity - second.velocity, normal);
    const double restitution = std::min(first.restitution, second.restitution);
    const MassShares shares = correction_shares(first, second);
    contacts_.push_back({{first.id, second.id}, normal, shares.first, shares.second,
                         bounce_speed(incoming, restitution), 0.0, restitution == 1.0});
}

std::size_t World::solve_contacts_with_walls() {
    if (contacts_.empty()) {
        return 0;
    }
    std::size_t wall_contacts = 0;
    for (int iteration = 0; iteration < velocity_iterations; ++iteration) {
        double max_change = 0.0;
        for (auto& contact : contacts_) {
            auto& first = bodies_[contact.pair.first - 1];
            auto& second = bodies_[contact.pair.second - 1];
            const double separation_speed = dot(second.velocity - first.velocity, contact.normal);
            double change;
            if (contact.elastic) {
                // Reflect the current approaching velocity instead of targeting a stale rebound.
                change = std::max(0.0, -2.0 * separation_speed);
            } else {
                const double requested_change = contact.restitution_speed - separation_speed;
                const double next_change = std::max(
                    0.0, contact.accumulated_speed_change + requested_change);
                change = next_change - contact.accumulated_speed_change;
                // The accumulated impulse may shrink but cannot pull bodies together.
                contact.accumulated_speed_change = next_change;
            }
            if (change == 0.0) {
                continue;
            }
            const Vec2 velocity_change = contact.normal * change;
            first.velocity = first.velocity - velocity_change * contact.first_share;
            second.velocity = second.velocity + velocity_change * contact.second_share;

            // The first wall pass handles impact bounce. During iteration, a wall
            // constrains motion as disk impulses reach it. An elastic wall reflects that impulse.
            wall_contacts += resolve_walls(first, arena_, first.restitution == 1.0 ? 1.0 : 0.0);
            wall_contacts += resolve_walls(second, arena_, second.restitution == 1.0 ? 1.0 : 0.0);
            max_change = std::max(max_change, std::abs(change));
        }
        if (max_change <= velocity_convergence) {
            break;
        }
    }

    bool refresh_neighbors = true;
    for (int iteration = 0; iteration < position_iterations; ++iteration) {
        // Use the same search for position corrections in both modes. Padded bounds
        // include new overlaps until a corrected disk moves beyond its padding.
        if (refresh_neighbors) {
            find_candidate_pairs(projection_candidates_, projection_padding_fraction);
            projection_origins_.clear();
            for (const auto& body : bodies_) {
                projection_origins_.push_back(body.position);
            }
            refresh_neighbors = false;
        }

        double max_correction = 0.0;
        for (const auto& pair : projection_candidates_) {
            const auto first_index = pair.first - 1;
            const auto second_index = pair.second - 1;
            auto& first = bodies_[first_index];
            auto& second = bodies_[second_index];
            const Vec2 delta = second.position - first.position;
            const double reach = first.radius + second.radius;
            if (outside_reach_squared(delta, reach)) {
                continue;
            }
            const double separation = std::hypot(delta.x, delta.y);
            const double overlap = reach - separation;
            if (overlap <= penetration_slop) {
                continue;
            }
            const double distance = position_correction_fraction * (overlap - penetration_slop);
            const Vec2 correction = contact_normal(delta, separation) * distance;
            const MassShares shares = correction_shares(first, second);
            first.position = first.position - correction * shares.first;
            second.position = second.position + correction * shares.second;

            // Clamping a disk to the floor can undo part of its separation from
            // a neighbor. The next pass revisits both constraints.
            wall_contacts += project_into_arena(first, arena_);
            wall_contacts += project_into_arena(second, arena_);
            refresh_neighbors = refresh_neighbors ||
                left_projection_bounds(first, projection_origins_[first_index]) ||
                left_projection_bounds(second, projection_origins_[second_index]);
            max_correction = std::max(max_correction, distance);
        }
        if (max_correction <= position_convergence) {
            break;
        }
    }
    return wall_contacts;
}

} // namespace physics
