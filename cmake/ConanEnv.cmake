# ConanEnv.cmake - auto-run Conan from CMake (Conan 2.x style)

set(CONAN_BUILD_TYPE "${CMAKE_BUILD_TYPE}")

if(NOT CONAN_BUILD_TYPE)
    set(CONAN_BUILD_TYPE "Release")
endif()

message(STATUS "Running Conan install (build_type=${CONAN_BUILD_TYPE})")

# === Autodetect profile ===
if(NOT DEFINED BUILD_TARGET)
    message(STATUS "No BUILD_TARGET specified, using Conan autodetect profile")
	set(CONAN_PROFILE "default")
else()
    set(PROFILE_FILE "${CMAKE_SOURCE_DIR}/conan_profile/${BUILD_TARGET}.profile")
    if(EXISTS "${PROFILE_FILE}")
        set(CONAN_PROFILE "${PROFILE_FILE}")
        message(STATUS "Using Conan profile: ${CONAN_PROFILE}")
    else()
        message(FATAL_ERROR "BUILD_TARGET='${BUILD_TARGET}' but profile file not found: ${PROFILE_FILE}")
    endif()
    # TODO: support sdk more general which maybe iphoneos, iphonesimulator
    # execute_process(
    #     COMMAND xcrun --sdk iphones --show-sdk-path
    #     OUTPUT_VARIABLE CMAKE_OSX_SYSROOT
    #     OUTPUT_STRIP_TRAILING_WHITESPACE
    # )
endif()

# install release version
execute_process(
    COMMAND "${VENV_DIR}/bin/conan" install
            ${CMAKE_SOURCE_DIR}
            --output-folder=${CMAKE_BINARY_DIR}
            --build=missing
            --profile:host=${CONAN_PROFILE}
            -s build_type=Release
    RESULT_VARIABLE _conan_result
)
if(_conan_result)
    message(FATAL_ERROR "Conan install failed for Release (exit code: ${_conan_result})")
endif()
# install release version
execute_process(
    COMMAND "${VENV_DIR}/bin/conan" install
            ${CMAKE_SOURCE_DIR}
            --output-folder=${CMAKE_BINARY_DIR}
            --build=missing
            --profile:host=${CONAN_PROFILE}
            -s build_type=Debug
    RESULT_VARIABLE _conan_result
)
if(_conan_result)
    message(FATAL_ERROR "Conan install failed for Debug (exit code: ${_conan_result})")
endif()

set(CMAKE_TOOLCHAIN_FILE "${CMAKE_BINARY_DIR}/build/${CONAN_BUILD_TYPE}/generators/conan_toolchain.cmake")

# Ensure CMake can find Conan-generated packages
set(CMAKE_PREFIX_PATH "${CMAKE_BINARY_DIR}/build/${CONAN_BUILD_TYPE}/generators")

# Add this at the end of your top-level CMakeLists.txt
#if(APPLE)
#    execute_process(
#        COMMAND xcrun --show-sdk-path
#        OUTPUT_VARIABLE CMAKE_OSX_SYSROOT
#        OUTPUT_STRIP_TRAILING_WHITESPACE
#    )
#    message(STATUS "Detected sysroot: ${CMAKE_OSX_SYSROOT}")
#endif()
message(STATUS "Detected sysroot: ${CMAKE_OSX_SYSROOT}")

message(STATUS "Conan packages loaded successfully")


