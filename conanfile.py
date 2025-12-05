from typing_extensions import override
from conan import ConanFile
from conan.tools.cmake import cmake_layout

SYSTEM_OVERRIDES = [
    "libudev/system",
    "libdbus/system",
    "alsa-lib/system",
]


class VernonConan(ConanFile):
    name = "vernon"
    version = "0.1"
    # Declare settings to make self.settings.os available
    settings = "os", "arch", "compiler", "build_type"

    def configure(self):
        # Limit build parallelism to avoid OOM in CI
        # Equivalent to: -c tools.build:jobs=2
        if self.settings.os == "Linux":
            # self.options["opencv"].shared = True
            # self.options["assimp"].shared = True
            # self.options["sdl"].shared = True

            # Disable Linux optional backends
            self.options["sdl"].pulse = False
            self.options["sdl"].alsa = False
            self.options["sdl"].oss = False
            self.options["sdl"].pipewire = False
            self.options["sdl"].jack = False
            self.options["sdl"].wayland = False

            # OpenCV: disable heavy subsystems
            self.options["opencv"].with_gtk = False
            self.options["opencv"].with_gstreamer = False
            self.options["opencv"].with_ffmpeg = False
            self.options["opencv"].with_vtk = False

            if self.settings.arch not in ["x86", "x86_64"]:
                # Disable SIMD on jetson nano-like device
                self.options["openjph"].disable_simd = True

            self.conf_info.define("tools.build:jobs", "2")

    def requirements(self):
        print(f"os setting={self.settings.os}, arch={self.settings.arch}")
        self.requires("opencv/4.12.0")
        if self.settings.os == "Macos":
            self.requires("libjpeg/9f")
        elif self.settings.os == "Linux":
            for pkg in SYSTEM_OVERRIDES:
                self.requires(pkg, override=True)

        self.requires("nlohmann_json/3.12.0")
        self.requires("nlopt/2.10.0")
        self.requires("assimp/5.4.3")
        self.requires("symengine/0.14.0")
        # Only include SDL3 for non-iOS builds since iOS uses the framework
        if self.settings.os != "iOS":
            self.requires("sdl/3.2.20")
        self.requires("lua/5.4.6")
        self.requires("sol2/3.5.0")

    # Generators
    generators = "CMakeDeps", "CMakeToolchain"

    def layout(self):
        cmake_layout(self)
