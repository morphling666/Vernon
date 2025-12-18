#include "assets.h"
#include "env.h"
#include "wrapper/script_runtime.h"
#include <iostream>

// C++ function to expose to Lua
void cpp_print(const std::string &msg) { std::cout << "[C++] Lua says: " << msg << "\n"; }

namespace vernon {

void AssetsManager::init() {
    // init shaderlib first
    shader_lib_ = std::make_unique<render::ShaderLibrary>();
    // material lib depends on shader lib
    material_lib_ = std::make_unique<render::MaterialLibrary>();

    // ScriptRuntime runtime;
    // runtime.setFuntion("cpp_print", cpp_print);
    // runtime.loadScript(vernon_base_dir + "../frontend/lua/editor.lua");
    // runtime.run("entryPoint", "Hello from C++ via Sol2");
}

void AssetsManager::destroy() {
    shader_lib_.reset();
    material_lib_.reset();
}

AssetsManager::AssetsManager() {}

} // namespace vernon