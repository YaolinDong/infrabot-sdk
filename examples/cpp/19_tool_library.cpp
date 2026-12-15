/* SPDX-License-Identifier: Apache-2.0 */
// List tools by default. Writes require IP --write OP NAME [ARG].
#include "example.hpp"

int main(int argc, char** argv) {
    if (argc > 2 && (argc < 5 || std::string(argv[2]) != "--write")) {
        std::cerr << "Usage: 19_tool_library [IP [--write add|update|rename|switch|remove NAME [ARG]]]\n";
        return 2;
    }
    return example::connected(argc, argv, false, [&](infrabot::Robot& robot, std::string& error) {
        infrabot::Tool tool(robot);
        infrabot::ToolParams p, result;
        auto show = [](const infrabot::ToolParams& v) {
            std::cout << v.name << " r" << v.revision << "  mass=" << v.mass_kg << " kg  TCP (m)=" << v.tcp_m[0]
                      << ", " << v.tcp_m[1] << ", " << v.tcp_m[2]
                      << (v.flash_failed    ? "  flash failed"
                          : v.flash_pending ? "  flash pending"
                                            : "")
                      << '\n';
        };
        if (argc <= 2) {
            std::vector<std::string> names;
            example::check(tool.params(p, error), error);
            std::cout << "Active: ";
            show(p);
            example::check(tool.list(names, error), error);
            for (const auto& name : names) {
                example::check(tool.params(name, p, error), error);
                std::cout << "Saved: ";
                show(p);
            }
            return;
        }
        const std::string op = argv[3], name = argv[4];
        if ((op == "add" || op == "update") && argc == 6) {
            if (op == "update") example::check(tool.params(name, p, error), error);
            size_t consumed = 0;
            p.mass_kg = std::stof(argv[5], &consumed);
            if (consumed != std::string(argv[5]).size()) throw std::runtime_error("Expected mass in kg");
            if (op == "add")
                example::check(tool.add(name, p, result, error), error);
            else
                example::check(tool.update(name, p, result, error), error);
        } else if (op == "switch" && argc == 5)
            example::check(tool.switch_tool(name, result, error), error);
        else if (op == "rename" && argc == 6)
            example::check(tool.rename(name, argv[5], result, error), error);
        else if (op == "remove" && argc == 5)
            example::check(tool.remove(name, result, error), error);
        else
            throw std::runtime_error(
                "Expected add/update NAME KG, rename NAME NEW, switch NAME or remove NAME");
        show(result);
    });
}
