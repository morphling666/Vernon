# The cooked variants of a built-in Program, one per device this build runs it on, as "<cooker target>|<root>", the root
# being the cooked-asset directory the variant goes under. VernonDSL's backend resolution (VernonBackends.cmake) chooses
# which devices those are; pass the kinds of device the Program runs on: CPU      the host, under builtin OPENGL OpenGL,
# under builtin beside the CPU's: the two never cook the same Program OWNED    each owned graphics device (Vulkan,
# DirectX 12, Metal), under <target>/builtin COMPUTE  the compute device (CUDA), under <target>/builtin, with the same
# Program ids as the graphics devices'
function(vernon_cook_variants out)
    cmake_parse_arguments(
        PARSE_ARGV
        1
        ARG
        "CPU;OPENGL;OWNED;COMPUTE"
        ""
        "")
    set(variants)
    if(ARG_CPU)
        list(APPEND variants "cpu|builtin")
    endif()
    foreach(target IN LISTS VERNON_GRAPHICS_TARGETS)
        if(target STREQUAL "opengles")
            message(FATAL_ERROR "Vernon has no OpenGL ES pipelines; choose another VERNON_GRAPHICS_BACKEND")
        elseif(target STREQUAL "opengl")
            if(ARG_OPENGL)
                list(APPEND variants "opengl|builtin")
            endif()
        elseif(ARG_OWNED)
            list(APPEND variants "${target}|${target}/builtin")
        endif()
    endforeach()
    if(ARG_COMPUTE AND VERNON_COMPUTE_TARGET)
        list(APPEND variants "${VERNON_COMPUTE_TARGET}|${VERNON_COMPUTE_TARGET}/builtin")
    endif()
    set(${out}
        "${variants}"
        PARENT_SCOPE)
endfunction()

# Splits a variant from vernon_cook_variants into <prefix>_target and <prefix>_root.
macro(vernon_cook_variant_parts variant prefix)
    string(
        REPLACE "|"
                ";"
                _vernon_variant_parts
                "${variant}")
    list(
        GET
        _vernon_variant_parts
        0
        ${prefix}_target)
    list(
        GET
        _vernon_variant_parts
        1
        ${prefix}_root)
endmacro()
