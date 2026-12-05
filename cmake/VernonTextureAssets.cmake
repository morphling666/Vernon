include_guard(GLOBAL)

# vernon_add_texture_assets(<name> SOURCE_ROOT <authored asset root> OUTPUT_DIRECTORY <cooked asset root>)
#
# Cooks every *.texture.json under SOURCE_ROOT into the same relative directories under OUTPUT_DIRECTORY, deleting the
# cooked textures there that SOURCE_ROOT no longer declares, and creates the INTERFACE library <name>, which orders its
# consumers after the cook. OUTPUT_DIRECTORY may hold other cooked asset types, but no other texture cook may write into
# or under it because each cook prunes everything it did not produce.
#
# Cross-compiled builds cannot run the cooker they build, so they cook with VERNON_HOST_TEXTURE_COOKER.

set(VERNON_HOST_TEXTURE_COOKER
    ""
    CACHE FILEPATH "Host VernonTextureCooker executable used when cross-compiling")

function(vernon_add_texture_assets name)
    cmake_parse_arguments(
        COOK
        ""
        "SOURCE_ROOT;OUTPUT_DIRECTORY"
        ""
        ${ARGN})
    if(COOK_UNPARSED_ARGUMENTS
       OR NOT COOK_SOURCE_ROOT
       OR NOT COOK_OUTPUT_DIRECTORY)
        message(FATAL_ERROR "vernon_add_texture_assets(${name}) requires SOURCE_ROOT and OUTPUT_DIRECTORY")
    endif()
    if(CMAKE_CROSSCOMPILING)
        if(NOT VERNON_HOST_TEXTURE_COOKER)
            message(
                FATAL_ERROR "Cross-compiling vernon_add_texture_assets(${name}) requires VERNON_HOST_TEXTURE_COOKER")
        endif()
        set(cooker "${VERNON_HOST_TEXTURE_COOKER}")
        set(cooker_dependency "${VERNON_HOST_TEXTURE_COOKER}")
    else()
        if(NOT TARGET VernonTextureCooker)
            message(FATAL_ERROR "vernon_add_texture_assets(${name}) requires the VernonTextureCooker target")
        endif()
        set(cooker "$<TARGET_FILE:VernonTextureCooker>")
        set(cooker_dependency VernonTextureCooker)
    endif()

    get_filename_component(source_root "${COOK_SOURCE_ROOT}" ABSOLUTE)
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
            message(FATAL_ERROR "vernon_add_texture_assets(${name}) output ${output_directory} overlaps the texture "
                                "cook output ${other}")
        endif()
    endforeach()
    set_property(GLOBAL APPEND PROPERTY VERNON_TEXTURE_COOK_OUTPUTS "${output_directory}")

    file(
        GLOB_RECURSE
        manifests
        CONFIGURE_DEPENDS
        "${source_root}/*.texture.json")
    # Must list every extension textureImageSource and textureLutSource accept, in both cases for case-sensitive file
    # systems.
    set(source_patterns)
    foreach(
        extension IN
        ITEMS png
              jpg
              jpeg
              bmp
              hdr
              cube)
        string(TOUPPER "${extension}" upper)
        list(
            APPEND
            source_patterns
            "${source_root}/*.${extension}"
            "${source_root}/*.${upper}")
    endforeach()
    file(
        GLOB_RECURSE
        images
        CONFIGURE_DEPENDS
        ${source_patterns})
    list(REMOVE_DUPLICATES images)
    set(stamp "${CMAKE_CURRENT_BINARY_DIR}/${name}.textures.stamp")

    add_custom_command(
        OUTPUT "${stamp}"
        COMMAND "${cooker}" --source-root "${source_root}" --output "${output_directory}" --stamp "${stamp}"
        DEPENDS ${cooker_dependency} ${manifests} ${images}
        COMMENT "Cooking textures for ${name}"
        VERBATIM)
    add_custom_target(${name}-cook DEPENDS "${stamp}")
    add_library(${name} INTERFACE)
    add_dependencies(${name} ${name}-cook)
endfunction()
