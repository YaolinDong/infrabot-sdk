/* SPDX-License-Identifier: Apache-2.0 */
// Read the applied revision without registering for telemetry or enabling.
#include "example.hpp"

int main(int argc, char** argv) {
    try {
        infrabot::ToolParams p;
        std::string error;
        example::check(infrabot::Tool::read_active(argc > 1 ? argv[1] : "192.168.0.50", p, error,
            example::port("INFRABOT_EXAMPLE_COMMAND_PORT", INFRABOT_COMMAND_PORT),
            example::port("INFRABOT_EXAMPLE_TELEMETRY_PORT", INFRABOT_TELEMETRY_PORT)), error);
        std::cout << "Active: " << p.name << " (slot " << unsigned(p.id) << ", r" << p.revision << ")\n"
                  << "Mass [kg]: " << p.mass_kg << '\n';
        auto xyz = [](const char* label, const auto& v) {
            std::cout << label << ' ' << v[0] << ' ' << v[1] << ' ' << v[2] << '\n';
        };
        xyz("CoM [m]:", p.com_m);
        xyz("TCP [m]:", p.tcp_m);
        xyz("RPY [rad]:", p.rpy_rad);
        std::cout << "Flash: " << (p.flash_failed ? "write failed" : p.flash_pending ? "pending" : "saved") << '\n';
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
