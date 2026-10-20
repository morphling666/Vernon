#include "editor.h"
#include "env.h"

#include <string_view>

int main(int argc, char **argv) {
    bool vsync = true;
    for (int arg = 1; arg < argc; ++arg) {
        if (std::string_view(argv[arg]) == "--no-vsync") {
            vsync = false;
        }
    }
    vernon::World::createWorld("robot");
    vernon::RobotSim simulator(vsync);
    simulator.run();
    return 0;
}
