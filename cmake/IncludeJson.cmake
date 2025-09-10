set(
    JSON_REPOSITORY
    "https://github.com:nlohmann/json.git"
    CACHE STRING "Json to fetch"
)

set(
    JSON_REVISION
    "v3.11.3"
    CACHE STRING "Json Dependency Revision"
)

macro(include_json)
    # FetchContent allows us to download dependencies at configure time
    include(FetchContent)

    message(STATUS "Fetching Json at revision ${JSON_REVISION}")
    # Download and configure JSON
    FetchContent_Declare(
        json
        GIT_REPOSITORY ${JSON_REPOSITORY}
        GIT_TAG        ${JSON_REVISION}  # Specify a version or tag
    )
    FetchContent_MakeAvailable(json)
    # FetchContent_GetProperties(json)
    # if(NOT json_POPULATED)
    #   FetchContent_Populate(json)
    #   add_subdirectory(${json_SOURCE_DIR} ${json_BINARY_DIR} EXCLUDE_FROM_ALL)
    # endif()
endmacro()