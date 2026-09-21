cmake_minimum_required(VERSION 3.11)

project(
    Editor
    VERSION 0.1
    LANGUAGES CXX)

file(
    GLOB
    BASE_SOURCES
    editor.cpp
    main.cpp)
file(GLOB QUADRUPED_SOURCES quadruped/*.cpp)

add_executable(Editor ${BASE_SOURCES} ${QUADRUPED_SOURCES})

target_link_libraries(Editor PRIVATE VCore)

if(WIN32)
    add_custom_command(
        TARGET Editor
        POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different $<TARGET_FILE:osqp> $<TARGET_FILE_DIR:Editor>
        COMMAND ${CMAKE_COMMAND} -E copy_if_different $<TARGET_FILE:VernonRuntime> $<TARGET_FILE_DIR:Editor>
        COMMAND ${CMAKE_COMMAND} -E copy_if_different $<TARGET_FILE:VernonRHI> $<TARGET_FILE_DIR:Editor>)
endif()
