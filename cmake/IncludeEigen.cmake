set(
    EIGEN_REPOSITORY
    "https://gitlab.com/libeigen/eigen.git"
    CACHE STRING "Eigen to fetch"
)

set(
    EIEGN_REVISION
    "3.4.0"
    CACHE STRING "Eigen Dependency Revision"
)

macro(include_eigen)
    # FetchContent allows us to download dependencies at configure time
    include(FetchContent)

    message(STATUS "Fetching Eigen at revision ${EIEGN_REVISION}")
    # Download and configure Eigen
    FetchContent_Declare(
        eigen
        GIT_REPOSITORY ${EIGEN_REPOSITORY}
        GIT_TAG        ${EIEGN_REVISION}  # Specify a version or tag
    )

    FetchContent_MakeAvailable(eigen)
    # FetchContent_GetProperties(eigen)
    # if(NOT eigen_POPULATED)
    #   FetchContent_Populate(eigen)
    #   add_subdirectory(${eigen_SOURCE_DIR} ${eigen_BINARY_DIR} EXCLUDE_FROM_ALL)
    # endif()
endmacro()