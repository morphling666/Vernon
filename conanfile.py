from conan import ConanFile
from conan.tools.cmake import cmake_layout


class VernonConan(ConanFile):
    name = "vernon"
    version = "0.1"
    # Declare settings to make self.settings.os available
    settings = "os", "arch", "compiler", "build_type"

    def requirements(self):
        print(f"os setting={self.settings.os}")
        if self.settings.os == "Linux":
            self.requires("pulseaudio/17.0", override=True)
            self.requires("opencv/4.12.0")
            # self.requires("libjpeg/9f")
            self.requires("nlohmann_json/3.12.0")
            self.requires("nlopt/2.10.0")
            self.requires("assimp/5.4.3")
            self.requires("symengine/0.14.0")
            self.requires("sdl/3.2.20")
            self.requires("lua/5.4.6")
            self.requires("sol2/3.5.0")
        else:
            self.requires("opencv/4.12.0")
            self.requires("libjpeg/9f")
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
