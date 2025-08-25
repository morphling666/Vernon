import argparse
from pathlib import Path

lib_base_dir = Path(__file__).resolve().parent / ".."
default_project_dir = lib_base_dir / "applications"
build_dir = lib_base_dir / "ios_build"


def generate_ios_app(app_name: str, bundle_id: str, sdk: str, arch: str,
                     project_dir: Path):
    project_root = project_dir / app_name
    project_root.mkdir(parents=True, exist_ok=True)

    # 1. Info.plist
    info_plist = f"""<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0">
<dict>
    <key>CFBundleName</key>
    <string>{app_name}</string>
    <key>CFBundleIdentifier</key>
    <string>{bundle_id}.{app_name}</string>
    <key>CFBundleExecutable</key>
    <string>{app_name}</string>
    <key>CFBundleVersion</key>
    <string>1.0</string>
    <key>CFBundleShortVersionString</key>
    <string>1.0</string>
    <key>CFBundlePackageType</key>
    <string>APPL</string>
    <key>LSRequiresIPhoneOS</key>
    <true/>
    <key>CFBundleInfoDictionaryVersion</key>
    <string>6.0</string>
    <key>UIRequiredDeviceCapabilities</key>
    <array>
        <string>{sdk}</string>
    </array>
    <key>UISupportedInterfaceOrientations</key>
    <array>
        <string>UIInterfaceOrientationPortrait</string>
        <string>UIInterfaceOrientationLandscapeLeft</string>
        <string>UIInterfaceOrientationLandscapeRight</string>
    </array>
</dict>
</plist>
"""
    (project_root / "Info.plist").write_text(info_plist)

    # 2. main.cpp
    main_cpp = r"""#define SDL_MAIN_USE_CALLBACKS 1
#include <SDL3/SDL.h>
#include <SDL3/SDL_main.h>
#define IMGUI_IMPL_OPENGL_ES3
#include "arch/ui_system/application.h"

/* This function runs once at startup. */
SDL_AppResult SDL_AppInit(void **appstate, int argc, char *argv[])
{
    *appstate = new vernon::Application("iOS app", 800, 600);
    return SDL_APP_CONTINUE;
}

/* This function runs when a new event (mouse input, keypresses, etc) occurs. */
SDL_AppResult SDL_AppEvent(void *appstate, SDL_Event *event)
{
    auto *app = static_cast<vernon::Application*>(appstate);
    if (app->getGUI()->processEvent(event)) {
        return SDL_APP_SUCCESS;
    }
    return SDL_APP_CONTINUE;
}

/* This function runs once per frame, and is the heart of the program. */
SDL_AppResult SDL_AppIterate(void *appstate)
{
    auto *app = static_cast<vernon::Application*>(appstate);
    app->update();
    return SDL_APP_CONTINUE;
}

/* This function runs once at shutdown. */
void SDL_AppQuit(void *appstate, SDL_AppResult result)
{
    delete static_cast<vernon::Application*>(appstate);
}
"""
    (project_root / "main.cpp").write_text(main_cpp)

    # 3. CMakeLists.txt
    cmakelists = f"""cmake_minimum_required(VERSION 3.25)
project({app_name} LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Set default build type if none is specified
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Release" CACHE STRING "Default to Release build type" FORCE)
endif()

execute_process(
    COMMAND xcrun --sdk {sdk} --show-sdk-path
    OUTPUT_VARIABLE CMAKE_OSX_SYSROOT
    OUTPUT_STRIP_TRAILING_WHITESPACE
)
set(CMAKE_SYSTEM_NAME iOS)
set(CMAKE_OSX_ARCHITECTURES {arch})

set(CMAKE_FIND_ROOT_PATH ${{CMAKE_OSX_SYSROOT}})
set(CMAKE_FRAMEWORK_PATH ${{CMAKE_OSX_SYSROOT}}/System/Library/Frameworks)

set(CMAKE_TOOLCHAIN_FILE "{build_dir}/build/${{CMAKE_BUILD_TYPE}}/generators/conan_toolchain.cmake")

# Ensure CMake can find Conan-generated packages
list(APPEND CMAKE_PREFIX_PATH "{build_dir}/build/${{CMAKE_BUILD_TYPE}}/generators")

# internal include
include_directories({lib_base_dir}/Vernon)
include_directories({lib_base_dir}/Vernon/external/imgui)
include_directories({lib_base_dir}/Vernon/external/imgui/backends)
include_directories({lib_base_dir}/Vernon/backends/OpenGL/gles3/include)

# external include
include_directories({build_dir}/_deps/eigen-src)
include_directories(/Users/yuanxinyu/.conan2/p/b/openc90b8013a2ba16/p/include/opencv4)


# Add framework search path
set(FRAMEWORK_SEARCH_PATH {build_dir}/Release-{sdk})
set(CMAKE_FRAMEWORK_PATH ${{FRAMEWORK_SEARCH_PATH}})

set(VCORE_FRAMEWORK_PATH "${{FRAMEWORK_SEARCH_PATH}}/VCore.framework")
set(SDL3_FRAMEWORK_PATH "${{FRAMEWORK_SEARCH_PATH}}/SDL3.framework")
set(APP_FRAMEWORKS_DIR "${{CMAKE_BINARY_DIR}}/${{CMAKE_BUILD_TYPE}}-{sdk}/{app_name}.app/Frameworks")

add_executable({app_name} MACOSX_BUNDLE main.cpp)

add_custom_command(TARGET {app_name} PRE_BUILD
    COMMAND cmake -E make_directory "${{APP_FRAMEWORKS_DIR}}"
    COMMAND cmake -E copy_directory "${{VCORE_FRAMEWORK_PATH}}" "${{APP_FRAMEWORKS_DIR}}/VCore.framework"
    COMMAND cmake -E copy_directory "${{SDL3_FRAMEWORK_PATH}}" "${{APP_FRAMEWORKS_DIR}}/SDL3.framework"
    COMMENT "Embedding and signing VCore.framework"
)


# iOS bundle settings
set_target_properties({app_name} PROPERTIES
    XCODE_ATTRIBUTE_IPHONEOS_DEPLOYMENT_TARGET "16.0"
    XCODE_ATTRIBUTE_TARGETED_DEVICE_FAMILY "1,2"
    XCODE_ATTRIBUTE_CODE_SIGN_IDENTITY "Automatic"
    XCODE_ATTRIBUTE_INFOPLIST_FILE ${{CMAKE_SOURCE_DIR}}/Info.plist
    XCODE_ATTRIBUTE_FRAMEWORK_SEARCH_PATHS "${{APP_FRAMEWORKS_DIR}}"
    INSTALL_RPATH "@executable_path/Frameworks"
    BUILD_WITH_INSTALL_RPATH TRUE
    XCODE_ATTRIBUTE_EMBED_FRAMEWORKS "${{APP_FRAMEWORKS_DIR}}/SDL3.framework"
    XCODE_ATTRIBUTE_EMBED_FRAMEWORKS "${{APP_FRAMEWORKS_DIR}}/VCore.framework"
)

target_include_directories({app_name} PUBLIC {lib_base_dir}/third_party/SDL/include)

target_link_libraries({app_name} PRIVATE
    "-F${{APP_FRAMEWORKS_DIR}}"
    "-framework VCore"
    "-framework SDL3"
    "-framework UIKit"
    "-framework Foundation"
    "-framework CoreGraphics"
    "-framework QuartzCore"
    "-framework OpenGLES"
)
"""
    (project_root / "CMakeLists.txt").write_text(cmakelists)

    # 3. README.md
    readme = f"""Follow the cmds to build and run on iphonesimulator
mkdir build && cd build
cmake -G Xcode ..
cmake --build --config Release
xcrun simctl install booted Release-iphonesimulator/{app_name}.app
xcrun simctl launch booted personal.{app_name}
"""
    (project_root / "README.md").write_text(readme)

    print(f"✅ iOS SDL3 app skeleton generated in {project_root.resolve()}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(
        description="Generate iOS SDL3 CMake project skeleton.")
    parser.add_argument("--app",
                        default="VernonIOS",
                        help="App name (default: VernonIOS)")
    parser.add_argument("--bundle",
                        default="personal",
                        help="Bundle ID (default: personal")
    parser.add_argument("--sdk",
                        default="iphonesimulator",
                        help="SDK expected to use")
    parser.add_argument(
        "--arch",
        default="x86_64",
        help="Arch expected to build (Intel Mac use x86_64, M series use arm64)"
    )
    parser.add_argument("--projectdir",
                        default=default_project_dir,
                        help="Project directory (default: current directory)")
    args = parser.parse_args()

    generate_ios_app(args.app, args.bundle, args.sdk, args.arch,
                     Path(args.projectdir))
