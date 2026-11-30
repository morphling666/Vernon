# The physics world's step and scene query Programs (frontend/python/engine/physics/world_step.py), per capacity tier of
# assets/builtin/physics/world_tiers.json: f64 for the CPU and f32 for each owned graphics device and the compute
# device, under builtin/physics/world. The physics System reads its copy of the tier file beside them and allocates each
# tier's storages itself. OpenGL runs no physics Programs.
set(_physics_tier_file "${CMAKE_SOURCE_DIR}/assets/builtin/physics/world_tiers.json")
configure_file("${_physics_tier_file}" "${VERNON_COOKED_ASSET_DIR}/builtin/physics/world_tiers.json" COPYONLY)
file(READ "${_physics_tier_file}" _physics_tiers_json)
string(JSON _physics_tier_count LENGTH "${_physics_tiers_json}" tiers)
set(_physics_tier_bodies)
math(EXPR _physics_last_tier "${_physics_tier_count} - 1")
foreach(_index RANGE ${_physics_last_tier})
    string(
        JSON
        _bodies
        GET
        "${_physics_tiers_json}"
        tiers
        ${_index}
        bodies)
    list(APPEND _physics_tier_bodies ${_bodies})
endforeach()

set(_physics_python "${CMAKE_SOURCE_DIR}/frontend/python")
file(
    GLOB
    _physics_sources
    CONFIGURE_DEPENDS
    "${_physics_python}/engine/physics/*.py")
get_property(_physics_cook_python GLOBAL PROPERTY VERNON_PROGRAM_COOK_PYTHON)
get_property(_physics_cook_path GLOBAL PROPERTY VERNON_PROGRAM_COOK_PYTHON_PATH)
set(_physics_world_path "${_physics_python}" ${_physics_cook_path})
if(CMAKE_HOST_WIN32)
    list(
        JOIN
        _physics_world_path
        "$<SEMICOLON>"
        _physics_world_path)
else()
    list(
        JOIN
        _physics_world_path
        ":"
        _physics_world_path)
endif()
vernon_cook_variants(
    _physics_variants
    CPU
    OWNED
    COMPUTE)

# Cooks the Programs <name>_f64 (CPU) and <name>_f32 (every other device) declared in <module>.py under
# <root>/physics/<directory>/. The remaining arguments are the data files the declarations read; a cook's Python sources
# come from its depfile. The f32 cooks after the first wait for it, so they load its frontend results from the compile
# cache.
function(
    _vernon_cook_physics_programs
    kind
    name
    module
    directory)
    set(first_f32)
    foreach(variant IN LISTS _physics_variants)
        vernon_cook_variant_parts("${variant}" _cook)
        set(asset "${name}_f32")
        if(_cook_target STREQUAL "cpu")
            set(asset "${name}_f64")
        endif()
        set(cook VernonPhysics${kind}_${asset}_${_cook_target})
        set(after)
        if(NOT
           _cook_target
           STREQUAL
           "cpu")
            if(first_f32)
                set(after AFTER ${first_f32})
            else()
                set(first_f32 ${cook})
            endif()
        endif()
        vernon_add_program_asset(
            ${cook}
            SOURCE
            "${_physics_python}/engine/physics/${module}.py:${asset}"
            TARGET
            ${_cook_target}
            OUTPUT_DIRECTORY
            "${VERNON_COOKED_ASSET_DIR}/${_cook_root}/physics/${directory}/${asset}"
            PYTHON_PATH
            "${_physics_python}"
            DEPENDS
            ${ARGN}
            ${after})
        target_link_libraries(VernonBuiltinAssets INTERFACE ${cook})
    endforeach()
endfunction()

foreach(_tier IN LISTS _physics_tier_bodies)
    foreach(_program IN ITEMS tier${_tier} tier${_tier}_queries)
        _vernon_cook_physics_programs(
            World
            ${_program}
            world_step
            world
            "${_physics_tier_file}")
    endforeach()
endforeach()
# The pooled deformables' Programs (deformable_tiers.py): per capacity tier of
# assets/builtin/physics/deformable_tiers.json its substep, spawn, clear and reactions Programs, its coupling's open,
# surfaces, close and respond Programs (deformable_coupling.py) and the world file of its empty pool, whose storages
# they share, under builtin/physics/deformables.
set(_deformable_tier_file "${CMAKE_SOURCE_DIR}/assets/builtin/physics/deformable_tiers.json")
file(READ "${_deformable_tier_file}" _deformable_tiers_json)
string(JSON _deformable_tier_count LENGTH "${_deformable_tiers_json}" tiers)
math(EXPR _deformable_last_tier "${_deformable_tier_count} - 1")
set(_deformable_worlds "${VERNON_COOKED_ASSET_DIR}/builtin/physics/deformables")
foreach(_index RANGE ${_deformable_last_tier})
    foreach(
        _program IN
        ITEMS substep
              spawn
              clear
              reactions
              open
              surfaces
              close
              respond)
        _vernon_cook_physics_programs(
            Deformable
            tier${_index}_${_program}
            deformable_tiers
            deformables
            "${_deformable_tier_file}")
    endforeach()
    foreach(_real IN ITEMS f64 f32)
        set(_world "${_deformable_worlds}/tier${_index}_${_real}")
        add_custom_command(
            OUTPUT "${_world}.world.json" "${_world}.world.bin"
            COMMAND "${CMAKE_COMMAND}" -E env "PYTHONPATH=${_physics_world_path}" "${_physics_cook_python}" -m
                    engine.physics.deformable_tiers tier${_index}_${_real} -o "${_deformable_worlds}"
            DEPENDS ${_physics_sources} "${_deformable_tier_file}"
            COMMENT "Writing the physics deformables tier${_index}_${_real}"
            VERBATIM)
        set_property(GLOBAL APPEND PROPERTY VERNON_PHYSICS_WORLD_FILES "${_world}.world.json")
    endforeach()
endforeach()
# The pooled continua's Programs (continuum_tiers.py): per capacity tier of assets/builtin/physics/continuum_tiers.json
# its step (opening, sweeps and results), spawn, clear and bed-following Programs, its coupling's open, close and
# respond Programs and the world file of its empty pool, whose storages they share, under builtin/physics/continuum.
set(_continuum_tier_file "${CMAKE_SOURCE_DIR}/assets/builtin/physics/continuum_tiers.json")
file(READ "${_continuum_tier_file}" _continuum_tiers_json)
string(JSON _continuum_tier_count LENGTH "${_continuum_tiers_json}" tiers)
math(EXPR _continuum_last_tier "${_continuum_tier_count} - 1")
set(_continuum_worlds "${VERNON_COOKED_ASSET_DIR}/builtin/physics/continuum")
foreach(_index RANGE ${_continuum_last_tier})
    foreach(
        _program IN
        ITEMS step
              sweeps
              results
              spawn
              clear
              follow
              open
              close
              respond)
        _vernon_cook_physics_programs(
            Continuum
            tier${_index}_${_program}
            continuum_tiers
            continuum
            "${_continuum_tier_file}")
    endforeach()
    foreach(_real IN ITEMS f64 f32)
        set(_world "${_continuum_worlds}/tier${_index}_${_real}")
        add_custom_command(
            OUTPUT "${_world}.world.json" "${_world}.world.bin"
            COMMAND "${CMAKE_COMMAND}" -E env "PYTHONPATH=${_physics_world_path}" "${_physics_cook_python}" -m
                    engine.physics.continuum_tiers tier${_index}_${_real} -o "${_continuum_worlds}"
            DEPENDS ${_physics_sources} "${_continuum_tier_file}"
            COMMENT "Writing the physics continuum tier${_index}_${_real}"
            VERBATIM)
        set_property(GLOBAL APPEND PROPERTY VERNON_PHYSICS_WORLD_FILES "${_world}.world.json")
    endforeach()
endforeach()
get_property(_physics_world_files GLOBAL PROPERTY VERNON_PHYSICS_WORLD_FILES)
add_custom_target(VernonPhysicsWorlds DEPENDS ${_physics_world_files})
add_dependencies(VernonBuiltinAssets VernonPhysicsWorlds)
