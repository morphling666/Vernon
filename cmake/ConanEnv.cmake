# ConanEnv.cmake - auto-run Conan from CMake (Conan 2.x style)

set(CONAN_BUILD_TYPE "${CMAKE_BUILD_TYPE}")

if(NOT CONAN_BUILD_TYPE)
    set(CONAN_BUILD_TYPE "Release")
endif()

message(STATUS "Running Conan install (build_type=${CONAN_BUILD_TYPE})")

# === Autodetect profile ===
if(NOT DEFINED BUILD_TARGET)
    message(STATUS "No BUILD_TARGET specified, using Conan autodetect profile")
    execute_process(
	    COMMAND "${VENV_DIR}/bin/conan profile detect"
	    OUTPUT_VARIABLE PROFILE_FILE
	    OUTPUT_STRIP_TRAILING_WHITESPACE
	)
    message(STATUS "Using profile ${PROFILE_FILE}")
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
    # set(CMAKE_SYSTEM_NAME iOS)
	execute_process(
	    COMMAND xcrun --sdk iphonesimulator --show-sdk-path
	    OUTPUT_VARIABLE CMAKE_OSX_SYSROOT
	    OUTPUT_STRIP_TRAILING_WHITESPACE
	)
    set(CMAKE_SYSTEM_NAME iOS)
    # set(CMAKE_OSX_ARCHITECTURES x86_64;arm64)
    set(CMAKE_OSX_ARCHITECTURES x86_64)
    # Make sure CMake knows where to look for frameworks
    set(CMAKE_FIND_ROOT_PATH ${CMAKE_OSX_SYSROOT})
    set(CMAKE_FRAMEWORK_PATH ${CMAKE_OSX_SYSROOT}/System/Library/Frameworks)
    # Disable Eigen linking tests
    set(EIGEN_NO_AUTOMATIC_TESTS TRUE CACHE INTERNAL "")
    set(EIGEN_TESTS OFF CACHE INTERNAL "")
    set(EIGEN_USE_SYSTEM_MATH TRUE CACHE INTERNAL "")
endif()

# install release version
execute_process(
    COMMAND "${VENV_DIR}/bin/conan" install
            ${CMAKE_SOURCE_DIR}
            --output-folder=${CMAKE_BINARY_DIR}
            --build=missing
            --profile:host=${CONAN_PROFILE}
            -s build_type=Release
			-c tools.cmake.cmaketoolchain:user_presets=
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
		   -c tools.cmake.cmaketoolchain:user_presets=
   RESULT_VARIABLE _conan_result
)
if(_conan_result)
   message(FATAL_ERROR "Conan install failed for Debug (exit code: ${_conan_result})")
endif()

set(CMAKE_TOOLCHAIN_FILE "${CMAKE_BINARY_DIR}/build/${CONAN_BUILD_TYPE}/generators/conan_toolchain.cmake")

# Ensure CMake can find Conan-generated packages
list(APPEND CMAKE_PREFIX_PATH "${CMAKE_BINARY_DIR}/build/${CONAN_BUILD_TYPE}/generators")

message(STATUS "Detected sysroot: ${CMAKE_OSX_SYSROOT}")

message(STATUS "Conan packages loaded successfully")
