-- Lua script
function entryPoint(msg)
    print("Lua entryPoint called:", msg)
    cpp_print("Hello from Lua back to C++")
end