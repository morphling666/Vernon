if(IS_DESKTOP)
    set(VERNON_OPENGL_LOADER_SOURCE OpenGL/gl3/src/gl.c)
    set(VERNON_OPENGL_LOADER_INCLUDE OpenGL/gl3/include)
else()
    set(VERNON_OPENGL_LOADER_SOURCE OpenGL/gles3/src/gles2.c)
    set(VERNON_OPENGL_LOADER_INCLUDE OpenGL/gles3/include)
endif()

add_library(VernonBackendOpenGL STATIC ${VERNON_OPENGL_LOADER_SOURCE} OpenGL/opengl_bootstrap.cpp)

target_include_directories(VernonBackendOpenGL PUBLIC ${CMAKE_SOURCE_DIR}/Vernon
                                                      ${CMAKE_CURRENT_SOURCE_DIR}/${VERNON_OPENGL_LOADER_INCLUDE})

target_link_libraries(VernonBackendOpenGL PUBLIC Vernon::Runtime VernonSystemLibraries)

# The process's devices. Programs sit above it (VernonProgramCore), so it includes no Program header.
add_library(VernonBackendRuntime STATIC device_buffer.cpp device_runtime.cpp runtime.cpp)

target_include_directories(VernonBackendRuntime PUBLIC ${CMAKE_SOURCE_DIR}/Vernon)

target_link_libraries(VernonBackendRuntime PUBLIC Vernon::Runtime)

# Creates and destroys the graphics device, an OpenGL one on an SDL window's context.
add_library(VernonBackendGraphics STATIC runtime_graphics.cpp)

# SDL3 is public because a static library's private dependency reaches its executables without the link options, and SDL
# needs those (macOS: its weak CoreHaptics framework).
target_link_libraries(VernonBackendGraphics PUBLIC VernonBackendRuntime VernonBackendOpenGL SDL3::SDL3)
