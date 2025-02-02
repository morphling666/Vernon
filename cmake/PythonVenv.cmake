# Define the virtual environment name and path
set(VENV_DIR "${CMAKE_SOURCE_DIR}/venv" CACHE STRING "Setup Venv dir")

# Command to create the virtual environment
execute_process(
    COMMAND python -m venv "${VENV_DIR}"
    WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
)

# Command to install packages in the virtual environment
if (WIN32)
    execute_process(
        # COMMAND "${VENV_DIR}/Scripts/python.exe" -m pip install --upgrade pip
        COMMAND "${VENV_DIR}/Scripts/python.exe" -m pip install -r "${CMAKE_SOURCE_DIR}/requirements.txt"
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    )
    set(pybind11_DIR "${VENV_DIR}/Lib/site-packages/pybind11/share/cmake/pybind11")
else()
    execute_process(
        COMMAND "${VENV_DIR}/bin/python" -m pip install --upgrade pip
        COMMAND "${VENV_DIR}/bin/python" -m pip install -r "${CMAKE_SOURCE_DIR}/requirements.txt"
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    )
endif()

# Ensure that the packages installation runs after the virtual environment is created
# add_dependencies(InstallPackages "${VENV_DIR}/bin/python")