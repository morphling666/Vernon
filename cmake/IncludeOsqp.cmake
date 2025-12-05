set(
    QSQP_REPOSITORY
    "https://github.com/osqp/osqp.git"
    CACHE STRING "Osqp to fetch"
)

set(
    QSQP_REVISION
    "v1.0.0"
    CACHE STRING "Osqp Dependency Revision"
)

macro(include_osqp)
    # FetchContent allows us to download dependencies at configure time
    include(FetchContent)

    message(STATUS "Fetching Osqp at revision ${QSQP_REVISION}")
    # Download and configure osqp
    FetchContent_Declare(
        osqp
        GIT_REPOSITORY ${QSQP_REPOSITORY}
        GIT_TAG        ${QSQP_REVISION}  # Specify a version or tag
    )
    set(OSQP_ENABLE_INTERRUPT OFF CACHE INTERNAL "Disable OSQP interrupt support for iOS")
    # set(OSQP_BUILD_SHARED_LIB OFF CACHE BOOL "Build shared library" FORCE)
    # set(OSQP_BUILD_STATIC_LIB ON CACHE BOOL "Skip static library for iOS" FORCE)
    FetchContent_MakeAvailable(osqp)
    # FetchContent_GetProperties(osqp)
    # if(NOT osqp_POPULATED)
    #   FetchContent_Populate(osqp)
    #   add_subdirectory(${osqp_SOURCE_DIR} ${osqp_BINARY_DIR} EXCLUDE_FROM_ALL)
    #   message(STATUS "Fetching Osqp binary_dir ${osqp_BINARY_DIR}")
    # endif()
endmacro()