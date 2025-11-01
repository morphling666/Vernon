# Define the virtual environment name and path
set(VCPKG_DIR "${CMAKE_SOURCE_DIR}/vcpkg" CACHE STRING "Setup vcpkg dir")
message(STATUS "${VCPKG_DIR}")

if (WIN32)
    if(NOT EXISTS "${VCPKG_DIR}/vcpkg.exe")
        execute_process(
            COMMAND "${VCPKG_DIR}/bootstrap-vcpkg.bat" 
            WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}"
            RESULT_VARIABLE VCPKG_INSTALL_RESULT
        )
    endif()
    execute_process(
        COMMAND "${VCPKG_DIR}/vcpkg" install opencv4 nlohmann-json glew nlopt assimp
        WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}"
        RESULT_VARIABLE VCPKG_INSTALL_RESULT
    )
else()
    if(NOT EXISTS "${VCPKG_DIR}/vcpkg")
        execute_process(
            COMMAND "bash" ${VCPKG_DIR}/bootstrap-vcpkg.sh 
            WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}"
            RESULT_VARIABLE VCPKG_INSTALL_RESULT
        )
    endif()
    execute_process(
        COMMAND "${VCPKG_DIR}/vcpkg" install opencv4 nlohmann-json nlopt assimp
        WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}"
        RESULT_VARIABLE VCPKG_INSTALL_RESULT
    )
endif()

# Check the result of the installation
if(VCPKG_INSTALL_RESULT)
    message(FATAL_ERROR "Failed to install packages with vcpkg.")
else()
    message(STATUS "Successfully installed packages with vcpkg.")
endif()

message(STATUS "CMAKE_SYSTEM_PROCESSOR: ${CMAKE_SYSTEM_PROCESSOR}")

# Convert CMAKE_SYSTEM_PROCESSOR to lower case
string(TOLOWER "${CMAKE_SYSTEM_PROCESSOR}" CMAKE_SYSTEM_PROCESSOR_LOWER)

if (CMAKE_SYSTEM_PROCESSOR_LOWER MATCHES "x86_64|amd64|x64|x86")
    set(ARCHITECTURE "x64")
elseif (CMAKE_SYSTEM_PROCESSOR_LOWER MATCHES "arm64|aarch64|arm")
    set(ARCHITECTURE "arm64")
else()
    message(FATAL_ERROR "Unsupported architecture: ${CMAKE_SYSTEM_PROCESSOR}")
endif()


set(CMAKE_TOOLCHAIN_FILE "${VCPKG_DIR}/scripts/buildsystems/vcpkg.cmake" CACHE STRING "Vcpkg toolchain file")

if (WIN32)
    set(CMAKE_PREFIX_PATH "${VCPKG_DIR}/installed/${ARCHITECTURE}-windows")
    # make assimp to find stb
    # list(APPEND CMAKE_MODULE_PATH "${VCPKG_DIR}/installed/${ARCHITECTURE}-windows/share/stb")
elseif(APPLE)
    set(CMAKE_PREFIX_PATH "${VCPKG_DIR}/installed/${ARCHITECTURE}-osx")
    # make assimp to find stb
    list(APPEND CMAKE_MODULE_PATH "${VCPKG_DIR}/installed/${ARCHITECTURE}-osx/share/stb")
elseif(UNIX)
    set(CMAKE_PREFIX_PATH "${VCPKG_DIR}/installed/${ARCHITECTURE}-linux")
    list(APPEND CMAKE_MODULE_PATH "${VCPKG_DIR}/installed/${ARCHITECTURE}-linux/share/stb")
endif()
