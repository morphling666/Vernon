set(VERNON_DSL_SOURCE_DIR
    ""
    CACHE PATH "Optional local VernonDSL checkout override")

if(NOT TARGET VCore)
    message(FATAL_ERROR "IncludePipeline.cmake must be included after creating VCore")
endif()

set(VERNON_ENABLE_CUDA_RUNTIME
    ON
    CACHE BOOL "Enable CUDA pipeline runtime")
set(VERNON_ENABLE_VULKAN_RUNTIME
    OFF
    CACHE BOOL "Enable Vulkan pipeline runtime")

if(VERNON_DSL_SOURCE_DIR)
    if(NOT EXISTS "${VERNON_DSL_SOURCE_DIR}/CMakeLists.txt")
        message(FATAL_ERROR "VERNON_DSL_SOURCE_DIR must point to a VernonDSL checkout")
    endif()
    set(VERNON_ENABLE_COMPILER
        OFF
        CACHE BOOL "" FORCE)
    set(VERNON_ENABLE_RUNTIME
        ON
        CACHE BOOL "" FORCE)
    set(_vernon_runtime_source_dir "${VERNON_DSL_SOURCE_DIR}")
    set(_vernon_runtime_from_package OFF)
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
            FATAL_ERROR
                "Cannot locate VernonRuntime from the vernon-lang dependency. "
                "Run 'uv sync', or set VERNON_DSL_SOURCE_DIR to a local checkout.\n"
                "${vernon_runtime_discovery_error}")
    endif()
    if(NOT EXISTS "${_vernon_runtime_source_dir}/CMakeLists.txt")
        message(FATAL_ERROR "vernon-lang returned an invalid runtime source directory")
    endif()
    set(_vernon_runtime_from_package ON)
    message(STATUS "Using VernonRuntime from vernon-lang: ${_vernon_runtime_source_dir}")
endif()

if(_vernon_runtime_from_package)
    # The wheel stores its version marker beside CMakeLists.txt. On case-insensitive filesystems it would shadow the C++
    # standard <version> header if the parent project automatically added the current source directory.
    set(_vernon_include_current_dir "${CMAKE_INCLUDE_CURRENT_DIR}")
    set(CMAKE_INCLUDE_CURRENT_DIR OFF)
    add_subdirectory("${_vernon_runtime_source_dir}" "${CMAKE_BINARY_DIR}/VernonRuntime")
    set(CMAKE_INCLUDE_CURRENT_DIR "${_vernon_include_current_dir}")
else()
    add_subdirectory("${_vernon_runtime_source_dir}" "${CMAKE_BINARY_DIR}/VernonRuntime")
endif()
target_link_libraries(VCore PUBLIC Vernon::Runtime)

# Statically links relocatable CPU pipeline artifacts into a game target. Runtime never parses or relocates these
# objects; the generated translation unit registers their stable C ABI symbols before pipeline assets are loaded.
function(vernon_link_cpu_pipeline_assets target)
    if(NOT TARGET "${target}")
        message(FATAL_ERROR "vernon_link_cpu_pipeline_assets target does not exist: ${target}")
    endif()
    set(manifests ${ARGN})
    if(NOT manifests)
        return()
    endif()

    set(registry_source "#include <VernonRuntime.h>\n\n")
    set(registrations "")
    foreach(manifest IN LISTS manifests)
        get_filename_component(manifest "${manifest}" ABSOLUTE)
        get_filename_component(asset_dir "${manifest}" DIRECTORY)
        file(READ "${manifest}" document)
        string(
            JSON
            target_name
            ERROR_VARIABLE
            json_error
            GET
            "${document}"
            target)
        if(json_error
           OR NOT
              target_name
              STREQUAL
              "cpu")
            message(FATAL_ERROR "Invalid CPU pipeline manifest: ${manifest}")
        endif()
        string(JSON stage_count LENGTH "${document}" stage_artifacts)
        if(stage_count EQUAL 0)
            message(FATAL_ERROR "CPU pipeline has no stages: ${manifest}")
        endif()
        math(EXPR last_stage "${stage_count} - 1")
        foreach(index RANGE 0 ${last_stage})
            string(
                JSON
                stage_id
                MEMBER
                "${document}"
                stage_artifacts
                ${index})
            string(
                JSON
                format
                GET
                "${document}"
                stage_artifacts
                "${stage_id}"
                format)
            if(NOT
               format
               STREQUAL
               "relocatable_object")
                continue()
            endif()
            string(
                JSON
                symbol
                GET
                "${document}"
                stage_artifacts
                "${stage_id}"
                symbol)
            string(
                JSON
                triple
                GET
                "${document}"
                stage_artifacts
                "${stage_id}"
                target_triple)
            string(
                JSON
                relative_object
                GET
                "${document}"
                stage_artifacts
                "${stage_id}"
                artifact
                path)
            if(CMAKE_SYSTEM_NAME STREQUAL "iOS")
                if(NOT
                   triple
                   MATCHES
                   "^arm64-apple-ios")
                    message(FATAL_ERROR "iOS pipeline object has incompatible triple: ${triple}")
                endif()
            elseif(
                WIN32
                AND NOT
                    triple
                    MATCHES
                    "windows")
                message(FATAL_ERROR "Windows pipeline object has incompatible triple: ${triple}")
            elseif(
                APPLE
                AND NOT
                    triple
                    MATCHES
                    "apple-macos")
                message(FATAL_ERROR "macOS pipeline object has incompatible triple: ${triple}")
            elseif(
                UNIX
                AND NOT APPLE
                AND NOT
                    triple
                    MATCHES
                    "linux")
                message(FATAL_ERROR "Linux pipeline object has incompatible triple: ${triple}")
            endif()
            get_filename_component(object_path "${asset_dir}/${relative_object}" ABSOLUTE)
            if(NOT EXISTS "${object_path}")
                message(FATAL_ERROR "CPU pipeline object does not exist: ${object_path}")
            endif()
            set_source_files_properties("${object_path}" PROPERTIES EXTERNAL_OBJECT TRUE GENERATED FALSE)
            target_sources("${target}" PRIVATE "${object_path}")
            string(
                APPEND
                registry_source
                "extern \"C\" VernonStatus ${symbol}("
                "const VernonCpuInvocation *);\n")
            string(LENGTH "${symbol}" symbol_size)
            string(
                APPEND
                registrations
                "    vernonRuntimeRegisterStaticCpuEntry("
                "{\"${symbol}\", ${symbol_size}}, &${symbol});\n")
        endforeach()
    endforeach()
    string(
        APPEND
        registry_source
        "\nnamespace {\nstruct VernonCpuPipelineRegistration {\n"
        "  VernonCpuPipelineRegistration() {\n"
        "${registrations}"
        "  }\n};\n"
        "VernonCpuPipelineRegistration vernonCpuPipelineRegistration;\n"
        "} // namespace\n")
    set(registry_path "${CMAKE_CURRENT_BINARY_DIR}/${target}_vernon_cpu_registry.cpp")
    file(
        GENERATE
        OUTPUT "${registry_path}"
        CONTENT "${registry_source}")
    target_sources("${target}" PRIVATE "${registry_path}")
endfunction()
