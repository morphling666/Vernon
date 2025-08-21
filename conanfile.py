from conan import ConanFile
from conan.tools.cmake import cmake_layout


class VernonConan(ConanFile):
    name = "vernon"
    version = "0.1"
    # Declare settings to make self.settings.os available
    settings = "os", "arch", "compiler", "build_type"

    requires = (
        "opencv/4.12.0",
        "libjpeg/9f",
        "nlohmann_json/3.12.0",
        "nlopt/2.10.0",
        "assimp/5.4.3",
        "symengine/0.14.0",
        "lua/5.4.6",
        "sol2/3.5.0",
    )
    # Generators
    generators = "CMakeDeps", "CMakeToolchain"

    def layout(self):
        cmake_layout(self)

    def configure(self):
        # Conditionally add dependencies
        if self.settings.os == "Windows":
            self.requires.append("glew/2.2.0")  # Add GLEW only on Windows
