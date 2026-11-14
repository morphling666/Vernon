#include "editor.h"

#include "backends/backend.h"

#include <cstdlib>
#include <iostream>
#include <string>
#include <string_view>
#include <vector>

namespace {

constexpr std::string_view usage = "usage: Editor [--no-vsync] [--open <file>]... "
                                   "[--demo <dog|planet|bodies|hammock|curtain|jelly|cable>] "
                                   "[--simulate] [--orbit <degrees per second>] [--labels] [--validation] "
                                   "[--frames <count>] [--frame-stats] [--device <opengl|vulkan|directx|metal>]";

} // namespace

int main(int argc, char **argv) {
    bool vsync = true;
    bool simulate = false;
    double orbit = 0.0;
    // Zero runs until the window closes.
    long long frames = 0;
    bool frame_stats = false;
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
        } else if (option == "--frames" && has_value) {
            frames = std::strtoll(argv[++arg], nullptr, 10);
        } else if (option == "--frame-stats") {
            frame_stats = true;
        } else if (option == "--device" && has_value && std::string_view(argv[arg + 1]) == "opengl") {
            device.backend = vernon::backend::DeviceBackend::OpenGL;
            ++arg;
        } else if (option == "--device" && has_value && std::string_view(argv[arg + 1]) == "vulkan") {
            device.backend = vernon::backend::DeviceBackend::Vulkan;
            ++arg;
        } else if (option == "--device" && has_value && std::string_view(argv[arg + 1]) == "directx") {
            device.backend = vernon::backend::DeviceBackend::DirectX;
            ++arg;
        } else if (option == "--device" && has_value && std::string_view(argv[arg + 1]) == "metal") {
            device.backend = vernon::backend::DeviceBackend::Metal;
            ++arg;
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
    } else if (demo == "hammock") {
        simulator.world().publish(vernon::OpenDeformableDemo{vernon::DeformableDemo::Hammock});
    } else if (demo == "curtain") {
        simulator.world().publish(vernon::OpenDeformableDemo{vernon::DeformableDemo::StripCurtain});
    } else if (demo == "jelly") {
        simulator.world().publish(vernon::OpenDeformableDemo{vernon::DeformableDemo::JellyCube});
    } else if (demo == "cable") {
        simulator.world().publish(vernon::OpenDeformableDemo{vernon::DeformableDemo::Cable});
    } else if (!demo.empty()) {
        std::cerr << usage << '\n';
        return 2;
    }
    simulator.simulate(simulate);
    simulator.orbit(orbit);
    simulator.setFrameStats(frame_stats);

    for (long long frame = 0; (frames <= 0 || frame < frames) && !simulator.shouldClose(); ++frame) {
        if (auto updated = simulator.update(); updated.is_err()) {
            std::cerr << updated.unwrap_err() << '\n';
            return 1;
        }
    }
    return 0;
}
