set(
    JSONCPP_REPOSITORY
    "git@github.com:open-source-parsers/jsoncpp.git"
    CACHE STRING "Jsoncpp to fetch"
)

set(
    JSONCPP_REVISION
    "1.9.6"
    CACHE STRING "Jsoncpp Dependency Revision"
)

macro(include_jsoncpp)
    # FetchContent allows us to download dependencies at configure time
    include(FetchContent)

    message(STATUS "Fetching Jsoncpp at revision ${JSONCPP_REVISION}")
    # Download and configure JSONCpp
    FetchContent_Declare(
        jsoncpp
        GIT_REPOSITORY ${JSONCPP_REPOSITORY}
        GIT_TAG        ${JSONCPP_REVISION}  # Specify a version or tag
    )
    FetchContent_MakeAvailable(jsoncpp)
    # FetchContent_GetProperties(jsoncpp)
    # if(NOT jsoncpp_POPULATED)
    #   FetchContent_Populate(jsoncpp)
    #   add_subdirectory(${jsoncpp_SOURCE_DIR} ${jsoncpp_BINARY_DIR} EXCLUDE_FROM_ALL)
    #   message(STATUS "Fetching Jsoncpp binary_dir ${jsoncpp_BINARY_DIR}")
    # endif()
endmacro()