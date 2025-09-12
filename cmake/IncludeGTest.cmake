set(
    GTEST_REPOSITORY
    "https://github.com/google/googletest.git"
    CACHE STRING "GTest to fetch"
)

set(
    GTEST_REVISION
    "v1.17.0"
    CACHE STRING "GTest Dependency Revision"
)

macro(include_gtest)
    # FetchContent allows us to download dependencies at configure time
    include(FetchContent)

    message(STATUS "Fetching GoogleTest at revision ${GTEST_REVISION}")
    if (MSVC)
        set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
    endif()
    # Download and configure GoogleTest
    FetchContent_Declare(
        googletest
        GIT_REPOSITORY ${GTEST_REPOSITORY}
        GIT_TAG        ${GTEST_REVISION}  # Specify a version or tag
    )
    set(BUILD_GMOCK OFF CACHE BOOL "Skip static library for iOS" FORCE)
    FetchContent_MakeAvailable(googletest)
    # FetchContent_GetProperties(googletest)
    # if(NOT googletest_POPULATED)
    #   FetchContent_Populate(googletest)
    #   add_subdirectory(${googletest_SOURCE_DIR} ${googletest_BINARY_DIR} EXCLUDE_FROM_ALL)
    # endif()
endmacro()