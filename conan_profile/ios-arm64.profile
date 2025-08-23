# ios-arm64.profile
[settings]
os=iOS
arch=x86_64
build_type=Release
os.version=16.0
compiler=apple-clang
compiler.version=17.0
compiler.libcxx=libc++
compiler.cppstd=17
os.sdk=iphonesimulator
os.sdk_version=18.5

[options]
sdl/*:opengl=False

[conf]
tools.cmake.cmaketoolchain:extra_variables={"CMAKE_C_FLAGS":"-DLUA_USE_IOS","CMAKE_CXX_FLAGS":"-DLUA_USE_IOS"}

