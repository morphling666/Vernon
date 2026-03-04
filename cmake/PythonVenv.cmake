# Detect uv
find_program(UV_EXECUTABLE uv)

if(NOT UV_EXECUTABLE)
    message(STATUS "uv not found, installing...")

    if(APPLE OR UNIX)
        execute_process(
            COMMAND /bin/sh -c "curl -LsSf https://astral.sh/uv/install.sh | sh"
            WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
            RESULT_VARIABLE UV_INSTALL_RESULT
        )
    elseif(WIN32)
        message(FATAL_ERROR "Please install uv manually on windows: powershell -ExecutionPolicy ByPass -c \"irm https://astral.sh/uv/install.ps1 | iex\"")
    else()
        message(FATAL_ERROR "Unsupported OS: cannot install uv")
    endif()

    if(NOT UV_INSTALL_RESULT EQUAL 0)
        message(FATAL_ERROR "Failed to install uv automatically, please install it manually: https://github.com/astral-sh/uv")
    endif()

    # Re-detect uv after install
    find_program(UV_EXECUTABLE uv)

    if(NOT UV_EXECUTABLE)
        message(FATAL_ERROR "uv installation completed but uv still not found. You may need to restart terminal or adjust PATH.")
    endif()
endif()

message(STATUS "Using uv: ${UV_EXECUTABLE}")

# Venv directory
set(VENV_DIR "${CMAKE_SOURCE_DIR}/.venv" CACHE STRING "Virtual env location")

execute_process(
    COMMAND ${UV_EXECUTABLE} venv
    WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
)

# Pick Python path inside venv
if(WIN32)
    set(PYTHON_BIN "${VENV_DIR}/Scripts/python.exe")
else()
    set(PYTHON_BIN "${VENV_DIR}/bin/python")
endif()

if(EMBEDED_DEVICE)
    execute_process(
        COMMAND ${UV_EXECUTABLE} sync
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    )
else()
    if(ENABLE_ISAACLAB)
        # Create or update venv based on pyproject.toml Python version
        message(STATUS "Syncing venv with extra desktop and isaaclab")
        execute_process(
            COMMAND ${UV_EXECUTABLE} sync --extra desktop --extra isaaclab
            WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
        )
    else()
        message(STATUS "Syncing venv with extra desktop")
        execute_process(
            COMMAND ${UV_EXECUTABLE} sync --extra desktop
            WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
        )
    endif()
endif()

# (optional) also install project in editable mode
execute_process(
    COMMAND ${UV_EXECUTABLE} pip install -e "${CMAKE_SOURCE_DIR}/frontend/python"
    WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
)

# Get site-packages path
if(WIN32)
    execute_process(
        COMMAND ${PYTHON_BIN} -c "import sysconfig; print(sysconfig.get_paths()['purelib'])"
        OUTPUT_VARIABLE PYTHON_SITE_PACKAGES
        OUTPUT_STRIP_TRAILING_WHITESPACE
    )
else()
    execute_process(
        COMMAND ${PYTHON_BIN} -c "import site; print(site.getsitepackages()[0])"
        OUTPUT_VARIABLE PYTHON_SITE_PACKAGES
        OUTPUT_STRIP_TRAILING_WHITESPACE
    )
endif()

message(STATUS "Using PYTHON_SITE_PACKAGES: ${PYTHON_SITE_PACKAGES}")
add_compile_definitions(PYTHON_PACKAGE_DIR=${PYTHON_SITE_PACKAGES})
set(pybind11_DIR "${PYTHON_SITE_PACKAGES}/pybind11/share/cmake/pybind11")
# Force Python to use venv's Python
set(Python3_EXECUTABLE ${PYTHON_BIN} CACHE STRING "Python executable" FORCE)
set(Python_EXECUTABLE ${PYTHON_BIN} CACHE STRING "Python executable" FORCE)

# Set Python version policy explicitly (use FindPython)
set(PYBIND11_FINDPYTHON ON)
