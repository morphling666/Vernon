include_guard(GLOBAL)

# vernon_add_model_assets(<name> SOURCE_ROOTS <authored asset roots>... OUTPUT_DIRECTORY <cooked asset root>
# MATERIAL_ROOTS <asset roots serving the built-in lit materials>...)
#
# Cooks every Layer 2 document under SOURCE_ROOTS (meshes, skeletons, animations, prefabs; with DOCUMENTS instead the
# materials, material instances, physics materials and motors a packaged build loads as cooked JSON) into
# OUTPUT_DIRECTORY, deleting the cooked files there that SOURCE_ROOTS no longer declare, and creates the INTERFACE
# library <name>, which orders its consumers after the cook. The cook prunes its output root, so OUTPUT_DIRECTORY may
# not overlap any texture or model cook output.
#
# The cooker links the engine's module libraries, so they cannot depend on a model cook; link <name> into what mounts
# its output. Cross-compiled builds cannot run the cooker they build, so they cook with VERNON_HOST_MODEL_COOKER.

set(VERNON_HOST_MODEL_COOKER
    ""
    CACHE FILEPATH "Host VernonModelCooker executable used when cross-compiling")

function(vernon_add_model_assets name)
    cmake_parse_arguments(
        COOK
        "DOCUMENTS"
        "OUTPUT_DIRECTORY"
        "SOURCE_ROOTS;MATERIAL_ROOTS"
        ${ARGN})
    if(COOK_UNPARSED_ARGUMENTS
       OR NOT COOK_SOURCE_ROOTS
       OR NOT COOK_OUTPUT_DIRECTORY
       OR NOT COOK_MATERIAL_ROOTS)
        message(
            FATAL_ERROR "vernon_add_model_assets(${name}) requires SOURCE_ROOTS, OUTPUT_DIRECTORY and MATERIAL_ROOTS")
    endif()
    if(CMAKE_CROSSCOMPILING)
        if(NOT VERNON_HOST_MODEL_COOKER)
            message(FATAL_ERROR "Cross-compiling vernon_add_model_assets(${name}) requires VERNON_HOST_MODEL_COOKER")
        endif()
        set(cooker "${VERNON_HOST_MODEL_COOKER}")
        set(cooker_dependency "${VERNON_HOST_MODEL_COOKER}")
    else()
        if(NOT TARGET VernonModelCooker)
            message(FATAL_ERROR "vernon_add_model_assets(${name}) requires the VernonModelCooker target")
        endif()
        set(cooker "$<TARGET_FILE:VernonModelCooker>")
        set(cooker_dependency VernonModelCooker)
    endif()

    get_filename_component(
        output_directory
        "${COOK_OUTPUT_DIRECTORY}"
        ABSOLUTE
        BASE_DIR
        "${CMAKE_CURRENT_BINARY_DIR}")
    get_property(claimed GLOBAL PROPERTY VERNON_TEXTURE_COOK_OUTPUTS)
    foreach(other IN LISTS claimed)
        string(FIND "${output_directory}/" "${other}/" output_under_other)
        string(FIND "${other}/" "${output_directory}/" other_under_output)
        if(output_under_other EQUAL 0 OR other_under_output EQUAL 0)
            message(FATAL_ERROR "vernon_add_model_assets(${name}) output ${output_directory} overlaps the cook output "
                                "${other}")
        endif()
    endforeach()
    set_property(GLOBAL APPEND PROPERTY VERNON_TEXTURE_COOK_OUTPUTS "${output_directory}")

    # A manifest's inputs are every file under its source's directory, so any file under a root may change a cook.
    set(source_arguments)
    set(sources)
    foreach(root IN LISTS COOK_SOURCE_ROOTS)
        get_filename_component(source_root "${root}" ABSOLUTE)
        list(
            APPEND
            source_arguments
            --source-root
            "${source_root}")
        file(
            GLOB_RECURSE
            root_sources
            CONFIGURE_DEPENDS
            "${source_root}/*")
        list(APPEND sources ${root_sources})
    endforeach()
    set(material_arguments)
    set(materials)
    foreach(root IN LISTS COOK_MATERIAL_ROOTS)
        get_filename_component(material_root "${root}" ABSOLUTE)
        list(
            APPEND
            material_arguments
            --material-root
            "${material_root}")
        file(
            GLOB_RECURSE
            root_materials
            CONFIGURE_DEPENDS
            "${material_root}/*.material.json"
            "${material_root}/*.material_instance.json")
        list(APPEND materials ${root_materials})
    endforeach()
    set(stamp "${CMAKE_CURRENT_BINARY_DIR}/${name}.models.stamp")
    set(document_argument)
    if(COOK_DOCUMENTS)
        set(document_argument --documents)
    endif()

    add_custom_command(
        OUTPUT "${stamp}"
        COMMAND "${cooker}" ${source_arguments} --output "${output_directory}" ${material_arguments}
                ${document_argument} --stamp "${stamp}"
        DEPENDS ${cooker_dependency} ${sources} ${materials}
        COMMENT "Cooking models and robots for ${name}"
        VERBATIM)
    add_custom_target(${name}-cook DEPENDS "${stamp}")
    add_library(${name} INTERFACE)
    add_dependencies(${name} ${name}-cook)
endfunction()
