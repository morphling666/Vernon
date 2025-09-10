set(
    GLEW_REPOSITORY
    "https://github.com:nigels-com/glew.git"
    CACHE STRING "GLEW to fetch"
)

set(
    GLEW_REVISION
    "glew-2.2.0"
    CACHE STRING "GLEW Dependency Revision"
)

macro(include_glew)
    # FetchContent allows us to download dependencies at configure time
    include(FetchContent)

    message(STATUS "Fetching GLEW at revision ${GLEW_REVISION}")
    # Download and configure GLEW
    FetchContent_Declare(
        glew
        GIT_REPOSITORY ${GLEW_REPOSITORY}
        GIT_TAG        ${GLEW_REVISION}  # Specify a version or tag
    )
    FetchContent_MakeAvailable(glew)
    # FetchContent_GetProperties(glew)
    # if(NOT glew_POPULATED)
    #   FetchContent_Populate(glew)
    #   add_subdirectory(${glew_SOURCE_DIR} ${glew_BINARY_DIR} EXCLUDE_FROM_ALL)
    # endif()
endmacro()