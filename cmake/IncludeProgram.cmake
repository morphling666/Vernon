set(VERNON_DSL_SOURCE_DIR
    ""
    CACHE PATH "Optional local VernonDSL checkout override")

if(NOT TARGET VCore)
    message(FATAL_ERROR "IncludeProgram.cmake must be included after creating VCore")
endif()

set(VERNON_ENABLE_CUDA_RUNTIME
    ON
    CACHE BOOL "Enable CUDA Program runtime")
set(VERNON_ENABLE_VULKAN_RUNTIME
    OFF
    CACHE BOOL "Enable Vulkan Program runtime")

if(VERNON_DSL_SOURCE_DIR)
    if(NOT EXISTS "${VERNON_DSL_SOURCE_DIR}/source/lib/runtime/CMakeLists.txt")
        message(FATAL_ERROR "VERNON_DSL_SOURCE_DIR must point to a VernonDSL checkout")
    endif()
    set(_vernon_runtime_source_dir "${VERNON_DSL_SOURCE_DIR}/source/lib/runtime")
    message(STATUS "Using local VernonDSL runtime: ${_vernon_runtime_source_dir}")
else()
    find_program(VERNON_UV_EXECUTABLE uv REQUIRED)
    execute_process(
        COMMAND "${VERNON_UV_EXECUTABLE}" run --no-sync python -m vernon_dsl.runtime_source --cmake-dir
        WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}"
        RESULT_VARIABLE vernon_runtime_discovery_result
        OUTPUT_VARIABLE _vernon_runtime_source_dir
        ERROR_VARIABLE vernon_runtime_discovery_error
        OUTPUT_STRIP_TRAILING_WHITESPACE)
    if(NOT
       vernon_runtime_discovery_result
       EQUAL
       0)
        message(
            FATAL_ERROR "Cannot locate VernonRuntime from vernon-lang. Run 'uv sync', or set VERNON_DSL_SOURCE_DIR.\n"
                        "${vernon_runtime_discovery_error}")
    endif()
    if(NOT EXISTS "${_vernon_runtime_source_dir}/CMakeLists.txt")
        message(FATAL_ERROR "vernon-lang returned an invalid runtime source directory")
    endif()
    message(STATUS "Using VernonRuntime from vernon-lang: ${_vernon_runtime_source_dir}")
endif()

# Static on every platform: mobile/web require it, and on desktop it removes the need to stage VernonRuntime/VernonRHI
# DLLs next to every executable and libvcore.
set(VERNON_RUNTIME_LIBRARY_TYPE
    STATIC
    CACHE STRING "Runtime library type: SHARED or STATIC")

set(_vernon_include_current_dir "${CMAKE_INCLUDE_CURRENT_DIR}")
set(CMAKE_INCLUDE_CURRENT_DIR OFF)
add_subdirectory("${_vernon_runtime_source_dir}" "${CMAKE_BINARY_DIR}/VernonRuntime")
set(CMAKE_INCLUDE_CURRENT_DIR "${_vernon_include_current_dir}")
target_link_libraries(VCore PUBLIC Vernon::Runtime Vernon::RHI)

# CPU Program cooking emits relocatable objects plus a generated registration function. Link both and call that function
# once before any Program bundle is loaded.
function(vernon_link_cpu_program_assets target)
    if(NOT TARGET "${target}")
        message(FATAL_ERROR "vernon_link_cpu_program_assets target does not exist: ${target}")
    endif()
    foreach(manifest IN LISTS ARGN)
        get_filename_component(manifest "${manifest}" ABSOLUTE)
        get_filename_component(asset_dir "${manifest}" DIRECTORY)
        file(READ "${manifest}" document)
        string(
            JSON
            target_kind
            ERROR_VARIABLE
            json_error
            GET
            "${document}"
            target
            kind)
        if(json_error
           OR NOT
              target_kind
              STREQUAL
              "cpu")
            message(FATAL_ERROR "Invalid CPU Program manifest: ${manifest}")
        endif()
        string(
            JSON
            target_triple
            ERROR_VARIABLE
            triple_error
            GET
            "${document}"
            target
            options
            triple)
        if(triple_error)
            message(FATAL_ERROR "CPU Program manifest has no target triple: ${manifest}")
        endif()
        if(WIN32
           AND NOT
               target_triple
               MATCHES
               "windows")
            message(FATAL_ERROR "Windows CPU Program has incompatible triple: ${target_triple}")
        elseif(
            APPLE
            AND NOT
                target_triple
                MATCHES
                "apple-macos")
            message(FATAL_ERROR "macOS CPU Program has incompatible triple: ${target_triple}")
        elseif(
            UNIX
            AND NOT APPLE
            AND NOT
                target_triple
                MATCHES
                "linux")
            message(FATAL_ERROR "Linux CPU Program has incompatible triple: ${target_triple}")
        endif()

        file(
            GLOB
            registration_sources
            CONFIGURE_DEPENDS
            "${asset_dir}/vernon_cpu_registration_*.c")
        file(
            GLOB
            registration_headers
            CONFIGURE_DEPENDS
            "${asset_dir}/vernon_cpu_registration_*.h")
        set(cpu_objects)
        string(
            JSON
            blob_count
            ERROR_VARIABLE
            blob_error
            LENGTH "${document}" blobs)
        if(blob_error OR blob_count EQUAL 0)
            message(FATAL_ERROR "CPU Program manifest has no blobs: ${manifest}")
        endif()
        math(EXPR last_blob_index "${blob_count} - 1")
        foreach(blob_index RANGE 0 ${last_blob_index})
            string(
                JSON
                blob_id
                MEMBER
                "${document}"
                blobs
                ${blob_index})
            string(
                JSON
                blob_uri
                ERROR_VARIABLE
                uri_error
                GET
                "${document}"
                blobs
                "${blob_id}"
                location
                uri)
            if(NOT uri_error AND blob_uri MATCHES "\\.(o|obj)$")
                set(object_path "${asset_dir}/${blob_uri}")
                if(NOT EXISTS "${object_path}")
                    message(FATAL_ERROR "CPU Program object is missing: ${object_path}")
                endif()
                list(APPEND cpu_objects "${object_path}")
            endif()
        endforeach()
        list(LENGTH registration_sources source_count)
        list(LENGTH registration_headers header_count)
        if(NOT
           source_count
           EQUAL
           1
           OR NOT
              header_count
              EQUAL
              1
           OR NOT cpu_objects)
            message(FATAL_ERROR "CPU Program requires one registration source/header and relocatable objects")
        endif()
        list(
            GET
            registration_sources
            0
            registration_source)
        list(
            GET
            registration_headers
            0
            registration_header)
        file(READ "${registration_header}" registration_declaration)
        string(
            REGEX MATCH
                  "VernonStatus[ \t\r\n]+(vernonRegisterCpuArtifacts_[0-9a-f]+)\\(void\\)"
                  registration_match
                  "${registration_declaration}")
        if(NOT CMAKE_MATCH_1)
            message(FATAL_ERROR "Cannot identify CPU Program registration function: ${registration_header}")
        endif()
        set(registration_function "${CMAKE_MATCH_1}")
        string(SHA256 manifest_hash "${manifest}")
        set(wrapper "${CMAKE_CURRENT_BINARY_DIR}/${target}_${manifest_hash}_program_registration.cpp")
        file(
            GENERATE
            OUTPUT "${wrapper}"
            CONTENT
                "#include <VernonRuntime.h>\nextern \"C\" VernonStatus ${registration_function}(void);\nnamespace { struct RegisterProgramArtifacts { RegisterProgramArtifacts() { (void)${registration_function}(); } } registerProgramArtifacts; }\n"
        )
        set_source_files_properties(${cpu_objects} PROPERTIES EXTERNAL_OBJECT TRUE GENERATED FALSE)
        target_sources("${target}" PRIVATE "${registration_source}" "${wrapper}" ${cpu_objects})
        target_include_directories("${target}" PRIVATE "${asset_dir}")
    endforeach()
endfunction()
