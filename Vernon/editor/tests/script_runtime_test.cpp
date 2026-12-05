#include "bindings/python/script_runtime.h"
#include "env.h"
#include <gtest/gtest.h>
using namespace vernon;

// C++ function to expose to Lua
void cpp_print(const std::string &msg) { std::cout << "[C++] Lua says: " << msg << "\n"; }

TEST(ScriptRuntimeTest, CppLua) {
    ScriptRuntime runtime;
    runtime.setFuntion("cpp_print", cpp_print);
    runtime.loadScript(vernon_base_dir + "frontend/lua/editor.lua");
    runtime.run("entryPoint", "Hello from C++ via Sol2");
}
