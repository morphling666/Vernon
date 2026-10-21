set(CDT_REPOSITORY
    "https://github.com/artem-ogre/CDT.git"
    CACHE STRING "CDT to fetch")

set(CDT_REVISION
    "2.0.1"
    CACHE STRING "CDT Dependency Revision")

# Header-only constrained Delaunay triangulation (MPL-2.0); the library's CMake project lives in its CDT/ folder.
macro(include_cdt)
    include(FetchContent)

    message(STATUS "Fetching CDT at revision ${CDT_REVISION}")
    FetchContent_Declare(
        cdt
        GIT_REPOSITORY ${CDT_REPOSITORY}
        GIT_TAG ${CDT_REVISION}
        SOURCE_SUBDIR CDT)
    FetchContent_MakeAvailable(cdt)
endmacro()
