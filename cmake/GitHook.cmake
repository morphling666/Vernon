execute_process(
    COMMAND git --version
    WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    OUTPUT_VARIABLE GIT_VERSION
    ERROR_VARIABLE GIT_VERSION_ERROR
    OUTPUT_STRIP_TRAILING_WHITESPACE
)

if (GIT_VERSION_ERROR)
    message(FATAL_ERROR "Error running 'git --version': ${GIT_VERSION_ERROR}")
endif()

# git version should 2.13 or newer
execute_process(
    COMMAND git rev-parse --git-common-dir
    WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    OUTPUT_VARIABLE GIT_DIR
    OUTPUT_STRIP_TRAILING_WHITESPACE
)

# Create the hooks directory if it doesn't exist
file(MAKE_DIRECTORY ${GIT_DIR}/hooks)
message(STATUS "git dir=${GIT_DIR}")
# pre-commit hook
if(WIN32)
    file(WRITE ${GIT_DIR}/hooks/pre-commit
    "#!/bin/bash\n\n"
        "${VENV_DIR}/Scripts/python.exe ${CMAKE_SOURCE_DIR}/scripts/fix_code_style.py\n"
        "result=$?\n"
        "if [ \"$result\" != \"0\" ]; then\n"
        "   exit 1\n"
        "fi\n"
        "exit 0\n")
else()
    file(WRITE ${GIT_DIR}/hooks/pre-commit
        "#!/bin/bash\n\n"
        "${VENV_DIR}/bin/python ${CMAKE_SOURCE_DIR}/scripts/fix_code_style.py\n"
        "result=$?\n"
        "if [ \"$result\" != \"0\" ]; then\n"
        "   exit 1\n"
        "fi\n"
        "exit 0\n")
endif()

execute_process(
    COMMAND chmod +x ${GIT_DIR}/hooks/pre-commit
    WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
)