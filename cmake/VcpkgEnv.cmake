# Define the virtual environment name and path
set(VCPKG_DIR "${CMAKE_SOURCE_DIR}/vcpkg" CACHE STRING "Setup vcpkg dir")
message(STATUS "${VCPKG_DIR}")

if (WIN32)
    execute_process(
        COMMAND "${VCPKG_DIR}/bootstrap-vcpkg.bat" 
        WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}"
        RESULT_VARIABLE VCPKG_INSTALL_RESULT
    )
else()
    execute_process(
        COMMAND "bash" ${VCPKG_DIR}/bootstrap-vcpkg.sh 
        WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}"
        RESULT_VARIABLE VCPKG_INSTALL_RESULT
    )
endif()

execute_process(
    COMMAND "${VCPKG_DIR}/vcpkg" install opencv4 nlohmann-json
    WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}"
    RESULT_VARIABLE VCPKG_INSTALL_RESULT
)

# Check the result of the installation
if(VCPKG_INSTALL_RESULT)
    message(FATAL_ERROR "Failed to install packages with vcpkg.")
else()
    message(STATUS "Successfully installed packages with vcpkg.")
endif()

set(CMAKE_TOOLCHAIN_FILE "${VCPKG_DIR}/scripts/buildsystems/vcpkg.cmake" CACHE STRING "Vcpkg toolchain file")