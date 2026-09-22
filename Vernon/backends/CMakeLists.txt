if(IS_DESKTOP)
    set(VERNON_OPENGL_LOADER_SOURCE OpenGL/gl3/src/gl.c)
    set(VERNON_OPENGL_LOADER_INCLUDE OpenGL/gl3/include)
else()
    set(VERNON_OPENGL_LOADER_SOURCE OpenGL/gles3/src/gles2.c)
    set(VERNON_OPENGL_LOADER_INCLUDE OpenGL/gles3/include)
endif()

add_library(VernonBackendOpenGL STATIC ${VERNON_OPENGL_LOADER_SOURCE} OpenGL/opengl_bootstrap.cpp
                                       OpenGL/opengl_immediate.cpp)

target_include_directories(VernonBackendOpenGL PUBLIC ${CMAKE_SOURCE_DIR}/Vernon
                                                      ${CMAKE_CURRENT_SOURCE_DIR}/${VERNON_OPENGL_LOADER_INCLUDE})

target_link_libraries(VernonBackendOpenGL PUBLIC Vernon::RHI)

add_library(VernonBackendRuntime STATIC runtime.cpp)

target_include_directories(VernonBackendRuntime PUBLIC ${CMAKE_SOURCE_DIR}/Vernon)

target_link_libraries(
    VernonBackendRuntime
    PUBLIC VernonBackendOpenGL VernonProgramCore
    PRIVATE SDL3::SDL3)
