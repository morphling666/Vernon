set(CLIPPER2_REPOSITORY
    "https://github.com/AngusJohnson/Clipper2.git"
    CACHE STRING "Clipper2 to fetch")

set(CLIPPER2_REVISION
    "Clipper2_1.5.4"
    CACHE STRING "Clipper2 Dependency Revision")

# Polygon clipping and offsetting (BSL-1.0); the library's CMake project lives in its CPP/ folder.
macro(include_clipper2)
    include(FetchContent)

    message(STATUS "Fetching Clipper2 at revision ${CLIPPER2_REVISION}")
    set(CLIPPER2_UTILS
        OFF
        CACHE BOOL "" FORCE)
    set(CLIPPER2_EXAMPLES
        OFF
        CACHE BOOL "" FORCE)
    set(CLIPPER2_TESTS
        OFF
        CACHE BOOL "" FORCE)
    set(CLIPPER2_USINGZ
        "OFF"
        CACHE STRING "" FORCE)
    FetchContent_Declare(
        clipper2
        GIT_REPOSITORY ${CLIPPER2_REPOSITORY}
        GIT_TAG ${CLIPPER2_REVISION}
        SOURCE_SUBDIR CPP)
    FetchContent_MakeAvailable(clipper2)
    set_target_properties(Clipper2 PROPERTIES POSITION_INDEPENDENT_CODE ON)
endmacro()
