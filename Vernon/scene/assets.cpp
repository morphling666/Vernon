#include "assets.h"
#include "env.h"
#include <iostream>
#include <sol/sol.hpp>

// C++ function to expose to Lua
void cpp_print(const std::string &msg) { std::cout << "[C++] Lua says: " << msg << "\n"; }

namespace vernon {

void AssetsManager::init() {
    // init shaderlib first
    shader_lib_ = std::make_unique<render::ShaderLibrary>();
    // material lib depends on shader lib
    material_lib_ = std::make_unique<render::MaterialLibrary>();

    // sol::state lua;
    // lua.open_libraries(sol::lib::base);

    // // Bind C++ function to Lua
    // lua.set_function("cpp_print", cpp_print);

    // // Load Lua file
    // lua.script_file(vernon_base_dir + "../frontend/lua/editor.lua");

    // // Call Lua entry point
    // sol::function entry = lua["entryPoint"];
    // if (entry.valid()) {
    //     entry("Hello from C++ via Sol2");
    // } else {
    //     std::cerr << "entryPoint not found in Lua script\n";
    // }
}

void AssetsManager::destroy() {
    shader_lib_.reset();
    material_lib_.reset();
}

AssetsManager::AssetsManager() {}

} // namespace vernon