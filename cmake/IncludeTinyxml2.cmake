set(
    TINYXML2_REPOSITORY
    "https://github.com/leethomason/tinyxml2.git"
    CACHE STRING "Tinyxml2 to fetch"
)

set(
    TINYXML2_REVISION
    "10.0.0"
    CACHE STRING "Tinyxml2 Dependency Revision"
)

macro(include_tinyxml2)
    # FetchContent allows us to download dependencies at configure time
    include(FetchContent)

    message(STATUS "Fetching Tinyxml2 at revision ${TINYXML2_REVISION}")
    # Download and configure TinyXML2
    FetchContent_Declare(
        tinyxml2
        GIT_REPOSITORY ${TINYXML2_REPOSITORY}
        GIT_TAG        ${TINYXML2_REVISION}  # Specify a version or tag
    )
    FetchContent_MakeAvailable(tinyxml2)
    # FetchContent_GetProperties(tinyxml2)
    # if(NOT tinyxml2_POPULATED)
    #   FetchContent_Populate(tinyxml2)
    #   add_subdirectory(${tinyxml2_SOURCE_DIR} ${tinyxml2_BINARY_DIR} EXCLUDE_FROM_ALL)
    # endif()
endmacro()
