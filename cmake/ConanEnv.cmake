# ConanEnv.cmake - auto-run Conan from CMake (Conan 2.x style)

set(CONAN_BUILD_TYPE "${CMAKE_BUILD_TYPE}")

if(NOT CONAN_BUILD_TYPE)
    set(CONAN_BUILD_TYPE "Release")
endif()

message(STATUS "Running Conan install (build_type=${CONAN_BUILD_TYPE})")

# Pick conan path inside venv
if(WIN32)
    set(CONAN_BIN "${VENV_DIR}/Scripts/conan.exe")
else()
    set(CONAN_BIN "${VENV_DIR}/bin/conan")
endif()

# === Autodetect profile ===
if(NOT DEFINED BUILD_TARGET)
    message(STATUS "No BUILD_TARGET specified, using Conan autodetect profile")
    # Detect profile (creates default profile)
    execute_process(
        COMMAND ${CONAN_BIN} profile detect
    )

    # Cross-platform HOME detection
    set(_home "$ENV{HOME}")
    if(WIN32 AND (NOT _home OR _home STREQUAL ""))
        set(_home "$ENV{USERPROFILE}")
    endif()

    set(CONAN_PROFILE_PATH "${_home}/.conan2/profiles/default")

    message(STATUS "Patching Conan profile at: ${CONAN_PROFILE_PATH}")

    # Read file content
    file(READ "${CONAN_PROFILE_PATH}" PROFILE_TEXT)

    # Determine desired cppstd depending on OS
    if(WIN32)
        set(CPPSTD_VALUE "20")
    else()
        # Use GNU variant on Linux/macOS
        set(CPPSTD_VALUE "gnu17")
    endif()

    # Replace or append cppstd setting in profile
    if(PROFILE_TEXT MATCHES "compiler.cppstd")
        # Correct regex to replace only the cppstd line
        string(REGEX REPLACE
            "compiler.cppstd=*[0-9]+"
            "compiler.cppstd=${CPPSTD_VALUE}"
            PROFILE_TEXT
            "${PROFILE_TEXT}"
        )
    else()
        set(PROFILE_TEXT "${PROFILE_TEXT}\ncompiler.cppstd=${CPPSTD_VALUE}\n")
    endif()

    # Write back
    file(WRITE "${CONAN_PROFILE_PATH}" "${PROFILE_TEXT}")

    # Use default profile
    set(CONAN_PROFILE "default")
    message(STATUS "Using Conan profile: ${CONAN_PROFILE}")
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
    COMMAND "${CONAN_BIN}" install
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
   COMMAND "${CONAN_BIN}" install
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

# Is this a multi-config generator?
get_property(isMultiConfig GLOBAL PROPERTY GENERATOR_IS_MULTI_CONFIG)

if(isMultiConfig)
    # MSVC, VS, Ninja Multi-Config => no config-specific folders
    set(CONAN_GENERATORS_DIR "${CMAKE_BINARY_DIR}/build/generators")
else()
    if (WIN32)
        set(CONAN_GENERATORS_DIR "${CMAKE_BINARY_DIR}/build/generators")
    else()
        # Makefiles, Ninja single-config => config-specific folders
        set(CONAN_GENERATORS_DIR "${CMAKE_BINARY_DIR}/build/${CONAN_BUILD_TYPE}/generators")
    endif()
endif()

set(CMAKE_TOOLCHAIN_FILE "${CONAN_GENERATORS_DIR}/conan_toolchain.cmake")

# Ensure CMake can find Conan-generated packages
list(APPEND CMAKE_PREFIX_PATH "${CONAN_GENERATORS_DIR}")

message(STATUS "CMake prefix path: ${CMAKE_PREFIX_PATH}")

message(STATUS "Conan packages loaded successfully")
