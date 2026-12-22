#include "physics.hpp"

#include <iomanip>
#include <iostream>

int main() {
    const physics::Arena arena;
    physics::World world(arena, {0, 0});
    world.add_circle({0, -11.5}, {0, 0}, 0.5);
    world.add_circle({0, -10.8}, {0, 0}, 0.5);

    const auto print_sample = [&] {
        const auto& lower = world.bodies()[0];
        const auto& upper = world.bodies()[1];
        std::cout << arena.min.y << ' ' << lower.position.y << ' ' << lower.radius << ' '
                  << upper.position.y << ' ' << upper.radius << '\n';
    };

    std::cout << std::setprecision(17);
    print_sample();
    world.step();
    print_sample();
}
