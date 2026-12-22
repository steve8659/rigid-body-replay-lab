#include "physics.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>

namespace {

constexpr std::array heights{10, 20, 40};
constexpr int sample_ticks = 1200;
constexpr double radius = 0.5;

double largest_overlap(const physics::World& world) {
    const auto& bodies = world.bodies();
    double largest = 0.0;
    for (auto first = bodies.begin(); first != bodies.end(); ++first) {
        for (auto second = first + 1; second != bodies.end(); ++second) {
            const double distance = std::hypot(
                second->position.x - first->position.x,
                second->position.y - first->position.y);
            largest = std::max(largest, first->radius + second->radius - distance);
        }
    }
    return largest;
}

void report_stack(int count) {
    physics::World world({{-3.0, 0.0}, {3.0, 52.0}});
    for (int disk = 0; disk < count; ++disk) {
        world.add_circle({0.0, disk + radius}, {}, radius, 1.0, 0.0);
    }

    double peak_overlap = 0.0;
    double final_overlap = 0.0;
    for (int tick = 0; tick < sample_ticks; ++tick) {
        world.step();
        final_overlap = largest_overlap(world);
        peak_overlap = std::max(peak_overlap, final_overlap);
    }

    const auto& uppermost_at_start = world.bodies().back();
    std::cout << "    {\n"
              << "      \"disks\": " << count << ",\n"
              << "      \"ideal_top_center_m\": " << count - radius << ",\n"
              << "      \"top_center_m\": " << uppermost_at_start.position.y << ",\n"
              << "      \"top_vertical_speed_m_s\": " << uppermost_at_start.velocity.y << ",\n"
              << "      \"final_overlap_m\": " << final_overlap << ",\n"
              << "      \"peak_overlap_m\": " << peak_overlap << "\n"
              << "    }";
}

} // namespace

int main() {
    std::cout << std::fixed << std::setprecision(9)
              << "{\n  \"sample_ticks\": " << sample_ticks
              << ",\n  \"simulated_seconds\": " << sample_ticks * physics::fixed_dt
              << ",\n  \"stacks\": [\n";
    for (std::size_t index = 0; index < heights.size(); ++index) {
        if (index != 0) {
            std::cout << ",\n";
        }
        report_stack(heights[index]);
    }
    std::cout << "\n  ]\n}\n";
}
