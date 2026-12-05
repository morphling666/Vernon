# CPM Package Lock All C++ dependencies are pinned by immutable git release tag (with verified commit SHA) or exact
# 40-character git commit SHA via GIT_REPOSITORY + GIT_TAG. Kept with the .cmake suffix because .gitignore ignores
# *.lock.

# Eigen 3.4.0 (commit 3147391d946bb4b6c68edd901f2add6ac1f31f8c)
cpmdeclarepackage(
    Eigen
    NAME
    Eigen
    VERSION
    3.4.0
    GIT_REPOSITORY
    https://gitlab.com/libeigen/eigen.git
    GIT_TAG
    3.4.0
    OPTIONS
    "BUILD_TESTING OFF"
    "EIGEN_BUILD_TESTING OFF"
    "EIGEN_BUILD_DOC OFF"
    "EIGEN_BUILD_PKGCONFIG OFF")

# TinyXML2 10.0.0 (commit 321ea883b7190d4e85cae5512a12e5eaa8f8731f)
cpmdeclarepackage(
    tinyxml2
    NAME
    tinyxml2
    VERSION
    10.0.0
    GIT_REPOSITORY
    https://github.com/leethomason/tinyxml2.git
    GIT_TAG
    10.0.0
    OPTIONS
    "tinyxml2_BUILD_TESTING OFF"
    "tinyxml2_SHARED_LIBS OFF")

# OSQP v1.0.0 (commit 236713ce9a56c182ac3230d52108f952afce1523)
cpmdeclarepackage(
    osqp
    NAME
    osqp
    VERSION
    1.0.0
    GIT_REPOSITORY
    https://github.com/osqp/osqp.git
    GIT_TAG
    v1.0.0
    OPTIONS
    "OSQP_ENABLE_INTERRUPT OFF"
    "OSQP_BUILD_UNITTESTS OFF"
    "OSQP_BUILD_DEMO_EXE OFF")

# Clipper2 1.5.4 (commit ef88ee97c0e759792e43a2b2d8072def6c9244e8)
cpmdeclarepackage(
    Clipper2
    NAME
    Clipper2
    VERSION
    1.5.4
    GIT_REPOSITORY
    https://github.com/AngusJohnson/Clipper2.git
    GIT_TAG
    Clipper2_1.5.4
    SOURCE_SUBDIR
    CPP
    OPTIONS
    "CLIPPER2_UTILS OFF"
    "CLIPPER2_EXAMPLES OFF"
    "CLIPPER2_TESTS OFF"
    "CLIPPER2_USINGZ OFF")

# CDT 2.0.1 (commit 53eff288a4e77ad1c0afe1a10f60bd2b57f877b8)
cpmdeclarepackage(
    CDT
    NAME
    CDT
    VERSION
    2.0.1
    GIT_REPOSITORY
    https://github.com/artem-ogre/CDT.git
    GIT_TAG
    2.0.1
    SOURCE_SUBDIR
    CDT)

# SDL3 release-3.2.20 (commit 96292a5b464258a2b926e0a3d72f8b98c2a81aa6)
cpmdeclarepackage(
    SDL3
    NAME
    SDL3
    VERSION
    3.2.20
    GIT_REPOSITORY
    https://github.com/libsdl-org/SDL.git
    GIT_TAG
    release-3.2.20
    OPTIONS
    "SDL_SHARED OFF"
    "SDL_STATIC ON"
    "SDL_TEST_LIBRARY OFF"
    "SDL_TESTS OFF"
    "SDL_EXAMPLES OFF"
    "SDL_INSTALL OFF")

# Dear ImGui (docking branch, v1.92.1-docking-47-geda70b4e1)
cpmdeclarepackage(
    imgui
    NAME
    imgui
    VERSION
    1.92.1
    GIT_REPOSITORY
    https://github.com/ocornut/imgui.git
    GIT_TAG
    eda70b4e1a681c8fef983dc81f7e0225322a8fcb
    DOWNLOAD_ONLY
    YES)

# ImGuizmo (commit 105e4fde45e4e74aae8973d98750820ef7aca7e2)
cpmdeclarepackage(
    ImGuizmo
    NAME
    ImGuizmo
    VERSION
    1.83
    GIT_REPOSITORY
    https://github.com/CedricGuillemet/ImGuizmo.git
    GIT_TAG
    105e4fde45e4e74aae8973d98750820ef7aca7e2
    DOWNLOAD_ONLY
    YES)

# stb (commit 6b5799bae8a1fe3792691ef4b72ae26434c3e799)
cpmdeclarepackage(
    stb
    NAME
    stb
    VERSION
    0.0.1
    GIT_REPOSITORY
    https://github.com/nothings/stb.git
    GIT_TAG
    6b5799bae8a1fe3792691ef4b72ae26434c3e799
    DOWNLOAD_ONLY
    YES)

# tinyexr v1.0.9 (commit 5fcb4dcb6e3abf96214b67e5c54db1ceec6a455c)
cpmdeclarepackage(
    tinyexr
    NAME
    tinyexr
    VERSION
    1.0.9
    GIT_REPOSITORY
    https://github.com/syoyo/tinyexr.git
    GIT_TAG
    v1.0.9
    DOWNLOAD_ONLY
    YES)

# nlohmann/json v3.12.0 (official release archive; avoids cloning ~300 MB test history)
cpmdeclarepackage(
    nlohmann_json
    NAME
    nlohmann_json
    VERSION
    3.12.0
    URL
    https://github.com/nlohmann/json/releases/download/v3.12.0/json.tar.xz
    URL_HASH
    SHA256=42f6e95cad6ec532fd372391373363b62a14af6d771056dbfc86160e6dfff7aa
    OPTIONS
    "JSON_BuildTests OFF"
    "JSON_Install OFF")

# Lua v5.4.6 (commit 6443185167c77adcc8552a3fee7edab7895db1a9)
cpmdeclarepackage(
    lua
    NAME
    lua
    VERSION
    5.4.6
    GIT_REPOSITORY
    https://github.com/lua/lua.git
    GIT_TAG
    v5.4.6
    GIT_SHALLOW
    TRUE
    DOWNLOAD_ONLY
    YES)

# sol2 v3.5.0 (commit e24392e9718f0616cfbba86005622a419d2f0c5d)
cpmdeclarepackage(
    sol2
    NAME
    sol2
    VERSION
    3.5.0
    GIT_REPOSITORY
    https://github.com/ThePhD/sol2.git
    GIT_TAG
    v3.5.0
    GIT_SHALLOW
    TRUE
    DOWNLOAD_ONLY
    YES)

# GoogleTest v1.17.0 (commit 52eb8108c5bdec04579160ae17225d66034bd723)
cpmdeclarepackage(
    googletest
    NAME
    googletest
    VERSION
    1.17.0
    GIT_REPOSITORY
    https://github.com/google/googletest.git
    GIT_TAG
    v1.17.0
    OPTIONS
    "BUILD_GMOCK OFF"
    "INSTALL_GTEST OFF")
