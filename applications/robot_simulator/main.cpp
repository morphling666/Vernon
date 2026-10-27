#include "editor.h"

#include "backends/backend.h"

#include <cstdlib>
#include <iostream>
#include <string>
#include <string_view>
#include <vector>

namespace {

constexpr std::string_view usage = "usage: Editor [--no-vsync] [--open <file>]... [--demo <dog|planet|bodies>] "
                                   "[--simulate] [--orbit <degrees per second>] [--labels] [--validation]";

} // namespace

int main(int argc, char **argv) {
    bool vsync = true;
    bool simulate = false;
    double orbit = 0.0;
    std::vector<std::string> opened;
    std::string demo;
    vernon::backend::DevicePreference device = vernon::backend::devicePreference();
    for (int arg = 1; arg < argc; ++arg) {
        const std::string_view option(argv[arg]);
        const bool has_value = arg + 1 < argc;
        if (option == "--no-vsync") {
            vsync = false;
        } else if (option == "--labels") {
            device.labels = true;
        } else if (option == "--validation") {
            device.validation = true;
        } else if (option == "--simulate") {
            simulate = true;
        } else if (option == "--open" && has_value) {
            opened.emplace_back(argv[++arg]);
        } else if (option == "--demo" && has_value) {
            demo = argv[++arg];
        } else if (option == "--orbit" && has_value) {
            orbit = std::strtod(argv[++arg], nullptr) * EIGEN_PI / 180.0;
        } else {
            std::cerr << usage << '\n';
            return 2;
        }
    }
    vernon::backend::setDevicePreference(device);
    vernon::RobotSim simulator(vsync);
    for (std::string &path : opened) {
        simulator.open(std::move(path));
    }
    if (demo == "dog") {
        simulator.world().publish(vernon::OpenDemo{vernon::DemoGround::Plane});
    } else if (demo == "planet") {
        simulator.world().publish(vernon::OpenDemo{vernon::DemoGround::Planet});
    } else if (demo == "bodies") {
        simulator.world().publish(vernon::OpenBodyDrop{});
    } else if (!demo.empty()) {
        std::cerr << usage << '\n';
        return 2;
    }
    simulator.simulate(simulate);
    simulator.orbit(orbit);

    if (auto ran = simulator.run(); ran.is_err()) {
        std::cerr << ran.unwrap_err() << '\n';
        return 1;
    }
    return 0;
}
