set(
    GLFW_REPOSITORY
    "https://github.com:glfw/glfw.git"
    CACHE STRING "GLFW to fetch"
)

set(
    GLFW_REVISION
    "3.4"
    CACHE STRING "GLFW Dependency Revision"
)

macro(include_glfw)
    # FetchContent allows us to download dependencies at configure time
    include(FetchContent)

    message(STATUS "Fetching GLFW at revision ${GLFW_REVISION}")
    # Download and configure GLFW
    FetchContent_Declare(
        glfw
        GIT_REPOSITORY ${GLFW_REPOSITORY}
        GIT_TAG        ${GLFW_REVISION}  # Specify a version or tag
    )
    FetchContent_MakeAvailable(glfw)
    # FetchContent_GetProperties(glfw)
    # if(NOT glfw_POPULATED)
    #   FetchContent_Populate(glfw)
    #   add_subdirectory(${glfw_SOURCE_DIR} ${glfw_BINARY_DIR} EXCLUDE_FROM_ALL)
    # endif()
endmacro()