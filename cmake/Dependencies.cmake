# Unified C++ dependency management via CPM.cmake. Exact git commit SHAs are locked in cmake/package-lock.cmake.

if(NOT CPM_SOURCE_CACHE AND NOT DEFINED ENV{CPM_SOURCE_CACHE})
    set(_vernon_home "$ENV{HOME}")
    if(WIN32 AND (NOT _vernon_home OR _vernon_home STREQUAL ""))
        set(_vernon_home "$ENV{USERPROFILE}")
    endif()
    if(_vernon_home)
        file(TO_CMAKE_PATH "${_vernon_home}/.cache/cpm" _vernon_default_cpm_cache)
        set(CPM_SOURCE_CACHE
            "${_vernon_default_cpm_cache}"
            CACHE PATH "Directory to cache CPM dependency sources")
    endif()
endif()

# Keep nested FetchContent calls (such as osqp's internal qdldl) from hitting the network on every reconfigure.
set(FETCHCONTENT_UPDATES_DISCONNECTED
    ON
    CACHE BOOL "Do not run git fetch on already populated FetchContent dependencies")

include(${CMAKE_CURRENT_LIST_DIR}/CPM.cmake)
cpmusepackagelock(${CMAKE_CURRENT_LIST_DIR}/package-lock.cmake)

macro(vernon_load_dependencies)
    set(_vernon_deps_include_current_dir "${CMAKE_INCLUDE_CURRENT_DIR}")
    set(CMAKE_INCLUDE_CURRENT_DIR OFF)

    if(CMAKE_SYSTEM_NAME STREQUAL "iOS")
        set(EIGEN_NO_AUTOMATIC_TESTS
            TRUE
            CACHE INTERNAL "")
        set(EIGEN_TESTS
            OFF
            CACHE INTERNAL "")
        set(EIGEN_USE_SYSTEM_MATH
            TRUE
            CACHE INTERNAL "")
    endif()
    cpmgetpackage(Eigen)

    cpmgetpackage(tinyxml2)
    cpmgetpackage(osqp)

    cpmgetpackage(Clipper2)
    if(TARGET Clipper2)
        set_target_properties(Clipper2 PROPERTIES POSITION_INDEPENDENT_CODE ON)
    endif()

    cpmgetpackage(CDT)

    if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
        set(SDL_PULSEAUDIO
            OFF
            CACHE BOOL "" FORCE)
        set(SDL_ALSA
            OFF
            CACHE BOOL "" FORCE)
        set(SDL_OSS
            OFF
            CACHE BOOL "" FORCE)
        set(SDL_PIPEWIRE
            OFF
            CACHE BOOL "" FORCE)
        set(SDL_JACK
            OFF
            CACHE BOOL "" FORCE)
        set(SDL_WAYLAND
            OFF
            CACHE BOOL "" FORCE)
    endif()
    cpmgetpackage(SDL3)

    cpmgetpackage(imgui)
    cpmgetpackage(ImGuizmo)
    cpmgetpackage(stb)
    cpmgetpackage(tinyexr)
    cpmgetpackage(nlohmann_json)
    if(NOT TARGET nlohmann_json::nlohmann_json)
        add_library(nlohmann_json INTERFACE)
        add_library(nlohmann_json::nlohmann_json ALIAS nlohmann_json)
        target_include_directories(nlohmann_json INTERFACE "${nlohmann_json_SOURCE_DIR}/include")
    endif()

    cpmgetpackage(lua)
    if(NOT TARGET lua::lua)
        set(_vernon_lua_sources
            "${lua_SOURCE_DIR}/lapi.c"
            "${lua_SOURCE_DIR}/lcode.c"
            "${lua_SOURCE_DIR}/lctype.c"
            "${lua_SOURCE_DIR}/ldebug.c"
            "${lua_SOURCE_DIR}/ldo.c"
            "${lua_SOURCE_DIR}/ldump.c"
            "${lua_SOURCE_DIR}/lfunc.c"
            "${lua_SOURCE_DIR}/lgc.c"
            "${lua_SOURCE_DIR}/llex.c"
            "${lua_SOURCE_DIR}/lmem.c"
            "${lua_SOURCE_DIR}/lobject.c"
            "${lua_SOURCE_DIR}/lopcodes.c"
            "${lua_SOURCE_DIR}/lparser.c"
            "${lua_SOURCE_DIR}/lstate.c"
            "${lua_SOURCE_DIR}/lstring.c"
            "${lua_SOURCE_DIR}/ltable.c"
            "${lua_SOURCE_DIR}/ltm.c"
            "${lua_SOURCE_DIR}/lundump.c"
            "${lua_SOURCE_DIR}/lvm.c"
            "${lua_SOURCE_DIR}/lzio.c"
            "${lua_SOURCE_DIR}/lauxlib.c"
            "${lua_SOURCE_DIR}/lbaselib.c"
            "${lua_SOURCE_DIR}/lcorolib.c"
            "${lua_SOURCE_DIR}/ldblib.c"
            "${lua_SOURCE_DIR}/liolib.c"
            "${lua_SOURCE_DIR}/lmathlib.c"
            "${lua_SOURCE_DIR}/loadlib.c"
            "${lua_SOURCE_DIR}/loslib.c"
            "${lua_SOURCE_DIR}/lstrlib.c"
            "${lua_SOURCE_DIR}/ltablib.c"
            "${lua_SOURCE_DIR}/lutf8lib.c"
            "${lua_SOURCE_DIR}/linit.c")
        add_library(lua STATIC ${_vernon_lua_sources})
        add_library(lua::lua ALIAS lua)
        set_target_properties(lua PROPERTIES POSITION_INDEPENDENT_CODE ON)
        target_include_directories(lua PUBLIC "${lua_SOURCE_DIR}")
        if(NOT EXISTS "${lua_SOURCE_DIR}/lua.hpp")
            set(_vernon_lua_gen_dir "${CMAKE_BINARY_DIR}/generated/lua")
            file(
                WRITE "${_vernon_lua_gen_dir}/lua.hpp"
                "// Lua header files for C++\nextern \"C\" {\n#include \"lua.h\"\n#include \"lualib.h\"\n#include \"lauxlib.h\"\n}\n"
            )
            target_include_directories(lua PUBLIC "${_vernon_lua_gen_dir}")
        endif()
        if(CMAKE_SYSTEM_NAME STREQUAL "iOS")
            target_compile_definitions(lua PUBLIC LUA_USE_IOS)
        elseif(APPLE)
            target_compile_definitions(lua PUBLIC LUA_USE_MACOSX)
        elseif(EMSCRIPTEN)
            target_compile_definitions(lua PUBLIC LUA_USE_POSIX)
        elseif(UNIX)
            target_compile_definitions(lua PUBLIC LUA_USE_LINUX)
            target_link_libraries(lua PUBLIC ${CMAKE_DL_LIBS} m)
        endif()
    endif()

    cpmgetpackage(sol2)
    if(NOT TARGET sol2::sol2)
        add_library(sol2 INTERFACE)
        add_library(sol2::sol2 ALIAS sol2)
        target_include_directories(sol2 INTERFACE "${sol2_SOURCE_DIR}/include")
        target_link_libraries(sol2 INTERFACE lua::lua)
    endif()

    set(CMAKE_INCLUDE_CURRENT_DIR "${_vernon_deps_include_current_dir}")
endmacro()

macro(vernon_load_test_dependencies)
    set(_vernon_test_deps_include_current_dir "${CMAKE_INCLUDE_CURRENT_DIR}")
    set(CMAKE_INCLUDE_CURRENT_DIR OFF)

    if(MSVC)
        set(gtest_force_shared_crt
            ON
            CACHE BOOL "" FORCE)
    endif()
    cpmgetpackage(googletest)

    set(CMAKE_INCLUDE_CURRENT_DIR "${_vernon_test_deps_include_current_dir}")
endmacro()
