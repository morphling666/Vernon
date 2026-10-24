#include "editor.h"

#include <iostream>
#include <string_view>

int main(int argc, char **argv) {
    bool vsync = true;
    for (int arg = 1; arg < argc; ++arg) {
        if (std::string_view(argv[arg]) == "--no-vsync") {
            vsync = false;
        }
    }
    vernon::RobotSim simulator(vsync);
    if (auto ran = simulator.run(); ran.is_err()) {
        std::cerr << ran.unwrap_err() << '\n';
        return 1;
    }
    return 0;
}
