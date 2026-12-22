#include "physics.hpp"

#include <bit>
#include <charconv>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>

namespace {

constexpr std::string_view trace_version = "rigid-replay 1";
constexpr std::size_t default_ticks = 720;
constexpr std::size_t max_ticks = 100'000;
constexpr std::size_t max_bodies = 512;

struct Scene {
    physics::Arena arena;
    physics::Vec2 gravity{0, -9.81};
};

class Fingerprint {
public:
    void add_bits(std::uint64_t bits) {
        // FNV-1a over explicit low-to-high bytes, independent of host byte order.
        for (unsigned int offset = 0; offset < 64; offset += 8) {
            value_ ^= (bits >> offset) & 0xffU;
            value_ *= 1099511628211ULL;
        }
    }

    void add_double(double value) {
        add_bits(std::bit_cast<std::uint64_t>(value));
    }

    void add_vector(physics::Vec2 value) {
        add_double(value.x);
        add_double(value.y);
    }

    [[nodiscard]] std::uint64_t value() const { return value_; }

private:
    std::uint64_t value_ = 14695981039346656037ULL;
};

std::uint64_t fingerprint(const Scene& scene, const physics::World& world,
                          std::size_t tick) {
    Fingerprint result;
    result.add_bits(tick);
    result.add_vector(scene.arena.min);
    result.add_vector(scene.arena.max);
    result.add_vector(scene.gravity);
    result.add_double(physics::fixed_dt);
    result.add_bits(world.bodies().size());
    for (const auto& body : world.bodies()) {
        result.add_bits(body.id);
        result.add_vector(body.position);
        result.add_vector(body.velocity);
        result.add_double(body.radius);
        result.add_double(body.inverse_mass);
        result.add_double(body.restitution);
    }
    return result.value();
}

void write_state(std::ostream& output, std::size_t tick, std::uint64_t state) {
    output << "tick " << tick << ' ' << std::hex << std::setw(16)
           << std::setfill('0') << state << std::dec << std::setfill(' ') << '\n';
}

std::string read_line(std::istream& input) {
    std::string line;
    for (char character; input.get(character);) {
        if (character == '\n') {
            if (line.ends_with('\r')) {
                line.pop_back();
            }
            return line;
        }
        if (line.size() >= 512) {
            throw std::runtime_error("Trace line exceeds 512 characters");
        }
        line += character;
    }
    throw std::runtime_error("Trace ended before the next complete line");
}

template <typename... Values>
void read_row(std::istream& input, std::string_view label, Values&... values) {
    std::istringstream row(read_line(input));
    row.imbue(std::locale::classic());
    std::string kind;
    if (!(row >> kind) || kind != label || !((row >> values) && ...)) {
        throw std::runtime_error("Invalid " + std::string(label) + " row");
    }
    row >> std::ws;
    if (!row.eof()) {
        throw std::runtime_error("Extra fields in " + std::string(label) + " row");
    }
}

std::size_t parse_ticks(std::string_view argument) {
    std::size_t ticks = 0;
    const auto end = argument.data() + argument.size();
    const auto result = std::from_chars(argument.data(), end, ticks);
    if (result.ec != std::errc{} || result.ptr != end || ticks == 0 || ticks > max_ticks) {
        throw std::invalid_argument("Ticks must be an integer from 1 to 100000");
    }
    return ticks;
}

void record(const std::filesystem::path& path, std::size_t ticks) {
    constexpr std::size_t columns = 8;
    constexpr std::size_t rows = 6;
    constexpr std::size_t body_count = rows * columns;
    const Scene scene;
    physics::World world(scene.arena, scene.gravity);
    std::ofstream output(path);
    if (!output) {
        throw std::runtime_error("Cannot open trace for recording: " + path.string());
    }
    output.exceptions(std::ios::badbit | std::ios::failbit);
    output.imbue(std::locale::classic());
    output << std::setprecision(std::numeric_limits<double>::max_digits10);
    output << trace_version << '\n'
           << "scene " << ticks << ' ' << body_count << ' '
           << scene.arena.min.x << ' ' << scene.arena.min.y << ' '
           << scene.arena.max.x << ' ' << scene.arena.max.y << ' '
           << scene.gravity.x << ' ' << scene.gravity.y << '\n';

    for (std::size_t index = 0; index < body_count; ++index) {
        const auto column = static_cast<double>(index % columns);
        const auto row = static_cast<double>(index / columns);
        const physics::Vec2 position{-9.1 + column * 2.6 + row * 0.15, -5.0 + row * 2.5};
        const double horizontal_speed = static_cast<double>((index * 17) % 23) - 11.0;
        const double vertical_speed = static_cast<double>((index * 11) % 13) - 6.0;
        const physics::Vec2 velocity{horizontal_speed * 0.28, vertical_speed * 0.16};
        const double radius = 0.51 + 0.07 * static_cast<double>(index % 4);
        const double mass = radius * radius;
        const double restitution = 0.62;

        world.add_circle(position, velocity, radius, mass, restitution);
        output << "body " << position.x << ' ' << position.y << ' '
               << velocity.x << ' ' << velocity.y << ' ' << radius << ' '
               << mass << ' ' << restitution << '\n';
    }

    physics::StepStats totals{};
    auto state = fingerprint(scene, world, 0);
    write_state(output, 0, state);
    for (std::size_t tick = 1; tick <= ticks; ++tick) {
        const auto stats = world.step();
        totals.candidate_pairs += stats.candidate_pairs;
        totals.circle_contacts += stats.circle_contacts;
        totals.wall_contacts += stats.wall_contacts;
        state = fingerprint(scene, world, tick);
        write_state(output, tick, state);
    }
    output.close();

    const std::size_t all_pairs = ticks * body_count * (body_count - 1) / 2;
    std::cout << "Recorded " << ticks << " fixed steps and tick 0, " << body_count
              << " bodies\nBroadphase candidates " << totals.candidate_pairs
              << " / " << all_pairs << " possible pair checks\nCircle contacts "
              << totals.circle_contacts << ", wall contacts " << totals.wall_contacts
              << "\nFinal fingerprint " << std::hex << state << std::dec
              << "\nTrace " << path.string() << '\n';
}

void verify(const std::filesystem::path& path) {
    std::ifstream input(path);
    if (!input) {
        throw std::runtime_error("Cannot open trace for verification: " + path.string());
    }
    if (read_line(input) != trace_version) {
        throw std::runtime_error("Unsupported trace format or version");
    }

    Scene scene;
    std::size_t ticks = 0;
    std::size_t body_count = 0;
    read_row(input, "scene", ticks, body_count, scene.arena.min.x, scene.arena.min.y,
             scene.arena.max.x, scene.arena.max.y, scene.gravity.x, scene.gravity.y);
    if (ticks == 0 || ticks > max_ticks || body_count == 0 || body_count > max_bodies) {
        throw std::runtime_error("Trace ticks or body count outside supported limits");
    }

    physics::World world(scene.arena, scene.gravity);
    for (std::size_t index = 0; index < body_count; ++index) {
        physics::Vec2 position;
        physics::Vec2 velocity;
        double radius = 0;
        double mass = 0;
        double restitution = 0;
        read_row(input, "body", position.x, position.y, velocity.x, velocity.y,
                 radius, mass, restitution);
        world.add_circle(position, velocity, radius, mass, restitution);
    }

    std::uint64_t state = 0;
    for (std::size_t tick = 0; tick <= ticks; ++tick) {
        std::size_t recorded_tick = 0;
        std::string hex;
        read_row(input, "tick", recorded_tick, hex);
        if (recorded_tick != tick) {
            throw std::runtime_error("Trace tick sequence invalid at tick " + std::to_string(tick));
        }
        std::uint64_t expected = 0;
        const auto end = hex.data() + hex.size();
        const auto result = std::from_chars(hex.data(), end, expected, 16);
        if (hex.size() != 16 || result.ec != std::errc{} || result.ptr != end) {
            throw std::runtime_error("Invalid fingerprint at tick " + std::to_string(tick));
        }
        if (tick != 0) {
            world.step();
        }
        state = fingerprint(scene, world, tick);
        if (state != expected) {
            std::ostringstream detail;
            detail << "Replay diverged at tick " << tick << ": expected " << hex
                   << ", computed " << std::hex << state;
            throw std::runtime_error(detail.str());
        }
    }
    if (input.peek() != std::char_traits<char>::eof() || input.bad()) {
        throw std::runtime_error("Unexpected data after the final trace tick");
    }
    std::cout << "Verified " << ticks << " fixed steps and tick 0, " << body_count
              << " bodies\nFinal fingerprint " << std::hex << state << std::dec << '\n';
}

constexpr std::string_view usage =
    "Usage:\n"
    "  rigid-replay record <trace-path> [--ticks <1..100000>]\n"
    "  rigid-replay verify <trace-path>\n"
    "  rigid-replay --help\n";

}  // namespace

int main(int argc, char* argv[]) {
    try {
        const std::string_view command = argc > 1 ? argv[1] : "";
        if (argc == 2 && (command == "--help" || command == "-h")) {
            std::cout << usage;
            return 0;
        }
        if (command == "record" && argc == 3) {
            record(argv[2], default_ticks);
            return 0;
        }
        if (command == "record" && argc == 5 && std::string_view(argv[3]) == "--ticks") {
            record(argv[2], parse_ticks(argv[4]));
            return 0;
        }
        if (command == "verify" && argc == 3) {
            verify(argv[2]);
            return 0;
        }
        std::cerr << usage;
        return 2;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
