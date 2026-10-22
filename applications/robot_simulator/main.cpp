#include "editor.h"

#include <string_view>

int main(int argc, char **argv) {
    bool vsync = true;
    for (int arg = 1; arg < argc; ++arg) {
        if (std::string_view(argv[arg]) == "--no-vsync") {
            vsync = false;
        }
    }
    vernon::RobotSim simulator(vsync);
    simulator.run();
    return 0;
}
