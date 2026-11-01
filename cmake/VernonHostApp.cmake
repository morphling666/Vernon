include_guard(GLOBAL)

set(_VERNON_HOST_APP_ROOT "${CMAKE_CURRENT_LIST_DIR}/..")

# vernon_add_host_app(<name> SOURCE <file.py:declaration> ID <asset id> [PYTHON_PATH <dirs>...] [DEPENDS <files>...])
#
# The executable <name> of a Host app, the AOT form of `python <module>.py`: the Host module Program Asset that SOURCE
# declares, cooked for the cpu target and linked whole, whose `main() -> None` Vernon/api/host_app_main.cpp calls
# without Python, its arguments the command line the Engine API's option_* functions read. ID repeats the asset's id, by
# which the executable finds the module's table, so it fails at startup when they differ. The repository root is on the
# cook's Python path, as Host modules import the schema as Vernon.api.schema.vernon.
function(vernon_add_host_app name)
    cmake_parse_arguments(
        APP
        ""
        "SOURCE;ID"
        "PYTHON_PATH;DEPENDS"
        ${ARGN})
    if(APP_UNPARSED_ARGUMENTS
       OR NOT APP_SOURCE
       OR NOT APP_ID)
        message(FATAL_ERROR "vernon_add_host_app(${name}) requires SOURCE and ID")
    endif()
    get_filename_component(root "${_VERNON_HOST_APP_ROOT}" ABSOLUTE)
    vernon_add_program_asset(
        ${name}Module
        SOURCE
        "${APP_SOURCE}"
        TARGET
        cpu
        OUTPUT_DIRECTORY
        "${CMAKE_CURRENT_BINARY_DIR}/${name}_module"
        PYTHON_PATH
        "${root}"
        ${APP_PYTHON_PATH}
        DEPENDS
        "${root}/Vernon/api/schema/vernon.py"
        ${APP_DEPENDS})
    add_executable(${name} "${root}/Vernon/api/host_app_main.cpp")
    target_compile_definitions(${name} PRIVATE VERNON_HOST_APP_ID="${APP_ID}")
    target_link_libraries(${name} PRIVATE VernonApi Vernon::Runtime ${name}Module)
    if(WIN32)
        add_custom_command(
            TARGET ${name}
            POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy $<TARGET_FILE:osqp> $<TARGET_FILE_DIR:${name}>)
    endif()
endfunction()
