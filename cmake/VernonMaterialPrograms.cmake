include_guard(GLOBAL)

# vernon_add_material_programs(<name> MATERIALS <dirs>... TARGET <cooker target> OUTPUT_DIRECTORY <cooked asset root>
# [PROVIDED <dirs>...] [PROJECT_ROOTS <dirs>...] [COOK_OPTIONS <cooker arguments>...] [DEPENDS <files>...])
#
# Cooks every material Program the materials under MATERIALS need into OUTPUT_DIRECTORY/programs/materials, replacing
# the previous ones there, and creates the INTERFACE library <name>, which orders its consumers after the cook. The
# materials under PROVIDED are cooked by another call into another mount; their bundles are left out because a second
# copy of a Program for the same target would be shadowed by whichever root is mounted first. PROJECT_ROOTS are the
# projects declaring content surface types; list their sources in DEPENDS.

set(_vernon_material_cooker "${CMAKE_CURRENT_LIST_DIR}/../frontend/python/engine/assets/materials.py")
set(_vernon_shader_library "${CMAKE_CURRENT_LIST_DIR}/../frontend/python/engine/render/shader")

function(vernon_add_material_programs name)
    cmake_parse_arguments(
        COOK
        ""
        "TARGET;OUTPUT_DIRECTORY"
        "MATERIALS;PROVIDED;PROJECT_ROOTS;COOK_OPTIONS;DEPENDS"
        ${ARGN})
    if(COOK_UNPARSED_ARGUMENTS
       OR NOT COOK_MATERIALS
       OR NOT COOK_TARGET
       OR NOT COOK_OUTPUT_DIRECTORY)
        message(FATAL_ERROR "vernon_add_material_programs(${name}) requires MATERIALS, TARGET and OUTPUT_DIRECTORY")
    endif()
    get_property(python GLOBAL PROPERTY VERNON_PROGRAM_COOK_PYTHON)
    if(NOT python)
        message(FATAL_ERROR "Call vernon_configure_program_cooker before vernon_add_material_programs(${name})")
    endif()
    get_property(python_path GLOBAL PROPERTY VERNON_PROGRAM_COOK_PYTHON_PATH)
    get_property(cooker_dependencies GLOBAL PROPERTY VERNON_PROGRAM_COOK_DEPENDS)
    if(python_path)
        if(CMAKE_HOST_WIN32)
            list(
                JOIN
                python_path
                "$<SEMICOLON>"
                python_path)
        else()
            list(
                JOIN
                python_path
                ":"
                python_path)
        endif()
        set(environment "PYTHONPATH=${python_path}")
    else()
        set(environment "--unset=PYTHONPATH")
    endif()

    set(arguments)
    set(material_files)
    foreach(option IN ITEMS MATERIALS PROVIDED PROJECT_ROOTS)
        if(option STREQUAL "PROJECT_ROOTS")
            set(flag project-root)
        else()
            string(TOLOWER "${option}" flag)
        endif()
        foreach(directory IN LISTS COOK_${option})
            get_filename_component(directory "${directory}" ABSOLUTE)
            list(
                APPEND
                arguments
                "--${flag}"
                "${directory}")
            if(NOT
               option
               STREQUAL
               "PROJECT_ROOTS")
                file(
                    GLOB_RECURSE
                    files
                    CONFIGURE_DEPENDS
                    "${directory}/*.material.json")
                list(APPEND material_files ${files})
            endif()
        endforeach()
    endforeach()
    file(
        GLOB
        library_sources
        CONFIGURE_DEPENDS
        "${_vernon_shader_library}/*.py")
    get_filename_component(
        output_directory
        "${COOK_OUTPUT_DIRECTORY}"
        ABSOLUTE
        BASE_DIR
        "${CMAKE_CURRENT_BINARY_DIR}")
    set(stamp "${CMAKE_CURRENT_BINARY_DIR}/${name}.material_programs.stamp")

    add_custom_command(
        OUTPUT "${stamp}"
        COMMAND "${CMAKE_COMMAND}" -E env "${environment}" "${python}" "${_vernon_material_cooker}" --target
                "${COOK_TARGET}" ${COOK_COOK_OPTIONS} ${arguments} --output "${output_directory}" --stamp "${stamp}"
        DEPENDS "${_vernon_material_cooker}"
                ${library_sources}
                ${material_files}
                ${COOK_DEPENDS}
                ${cooker_dependencies}
        COMMENT "Cooking ${COOK_TARGET} material Programs for ${name}"
        VERBATIM)
    add_custom_target(${name}-cook DEPENDS "${stamp}")
    add_library(${name} INTERFACE)
    add_dependencies(${name} ${name}-cook)
endfunction()
