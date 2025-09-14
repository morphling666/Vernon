# Define MYPYTHON variable
set(MYPYTHON "" CACHE PATH "Path to Python executable")

# if user does not use MYPYTHON，defualt use python3
if(NOT MYPYTHON)
    find_program(DEFAULT_PYTHON python)
    if(DEFAULT_PYTHON)
        set(MYPYTHON ${DEFAULT_PYTHON})
    else()
        message(FATAL_ERROR "Python3 not found. Please specify MYPYTHON.")
    endif()
endif()

# print Python path which is in use
message(STATUS "Using Python: ${MYPYTHON}")

# Define the virtual environment name and path
set(VENV_DIR "${CMAKE_SOURCE_DIR}/venv" CACHE STRING "Setup Venv dir")

# Command to create the virtual environment
execute_process(
    COMMAND ${MYPYTHON} -m venv "${VENV_DIR}"
    WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
)

# Command to install packages in the virtual environment
if (WIN32)
    execute_process(
        COMMAND "${VENV_DIR}/Scripts/python.exe" -c "import sysconfig; print(sysconfig.get_paths()['purelib'])"
        OUTPUT_VARIABLE PYTHON_SITE_PACKAGES
        OUTPUT_STRIP_TRAILING_WHITESPACE
    )
    execute_process(
        COMMAND "${VENV_DIR}/Scripts/python.exe" -m pip install --upgrade pip setuptools wheel
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    )
    execute_process(
        COMMAND "${VENV_DIR}/Scripts/python.exe" -m pip install -r "${CMAKE_SOURCE_DIR}/requirements.txt"
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    )
    execute_process(
        COMMAND "${VENV_DIR}/Scripts/python.exe" -m pip install torch==2.7.0 torchvision==0.22.0 --index-url https://download.pytorch.org/whl/cu128
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    )
    execute_process(
        COMMAND "${VENV_DIR}/Scripts/python.exe" -m pip install isaaclab[isaacsim,all]==2.2.0 --extra-index-url https://pypi.nvidia.com
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    )
    execute_process(
        COMMAND "${VENV_DIR}/Scripts/python.exe" -m pip install -e "${CMAKE_SOURCE_DIR}/frontend/python"
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    )
else()
    execute_process(
        COMMAND "${VENV_DIR}/bin/python" -c "import site; print(site.getsitepackages()[0])"
        OUTPUT_VARIABLE PYTHON_SITE_PACKAGES
        OUTPUT_STRIP_TRAILING_WHITESPACE
    )
    execute_process(
        COMMAND "${VENV_DIR}/bin/python" -m pip install --upgrade pip setuptools wheel
        COMMAND "${VENV_DIR}/bin/python" -m pip install -r "${CMAKE_SOURCE_DIR}/requirements.txt"
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    )
    execute_process(
        COMMAND "${VENV_DIR}/bin/python" -m pip install -e "${CMAKE_SOURCE_DIR}/frontend/python"
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    )
endif()

add_compile_definitions(PYTHON_PACKAGE_DIR=${PYTHON_SITE_PACKAGES})
set(pybind11_DIR "${PYTHON_SITE_PACKAGES}/pybind11/share/cmake/pybind11")
# Ensure that the packages installation runs after the virtual environment is created
# add_dependencies(InstallPackages "${VENV_DIR}/bin/python")