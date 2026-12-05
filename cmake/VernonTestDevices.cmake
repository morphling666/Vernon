# The devices GPU test binaries run on, by the names Vernon/testing/test_device.cpp maps to the device each asks for.
# "opengl" takes the newest core context the driver offers; "opengl33" caps it at 3.3, the compatibility tier's floor,
# so the frame runs that tier on a real GL 3.3 context. macOS creates a 4.1 core context whatever version is asked for,
# so it has no "opengl33" row; its "opengl" row already lacks compute and runs the compatibility tier. "vulkan",
# "directx" and "metal" are owned devices. Each runs in the builds that cook its Programs (VERNON_GRAPHICS_TARGETS).
set(VERNON_TEST_DEVICES)
foreach(_target IN LISTS VERNON_GRAPHICS_TARGETS)
    if(_target STREQUAL "opengl")
        list(APPEND VERNON_TEST_DEVICES opengl)
        if(NOT APPLE)
            list(APPEND VERNON_TEST_DEVICES opengl33)
        endif()
    else()
        list(APPEND VERNON_TEST_DEVICES ${_target})
    endif()
endforeach()

include(GoogleTest)

# Registers the tests of `target` once per test device, as <test>@<device>, each run with `--vernon-device=<device>`.
# FILTER_<device> <gtest filter> narrows what a device runs; a filter for a device the build has no row for is unused.
# The target's main is the GPU test main, which selects the device before any test creates it. The tests carry the label
# `gpu`, so a machine without a graphics device (a CI runner) skips them with `ctest -LE gpu`.
function(vernon_add_gpu_tests target)
    set(filter_keywords)
    foreach(
        device IN
        ITEMS opengl
              opengl33
              vulkan
              directx
              metal)
        list(APPEND filter_keywords FILTER_${device})
    endforeach()
    cmake_parse_arguments(
        PARSE_ARGV
        1
        ARG
        ""
        "${filter_keywords}"
        "")
    target_link_libraries(${target} PRIVATE VernonGpuTestMain)
    foreach(device IN LISTS VERNON_TEST_DEVICES)
        set(filter "*")
        if(DEFINED ARG_FILTER_${device})
            set(filter "${ARG_FILTER_${device}}")
        endif()
        gtest_discover_tests(
            ${target}
            TEST_SUFFIX "@${device}" TEST_FILTER "${filter}"
            EXTRA_ARGS "--vernon-device=${device}" DISCOVERY_TIMEOUT 60
            PROPERTIES LABELS gpu)
    endforeach()
endfunction()
