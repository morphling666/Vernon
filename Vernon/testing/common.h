#ifndef VERNON_TESTS_COMMON_H
#define VERNON_TESTS_COMMON_H

#include "app/ui/application.h"
#include "render/image.h"
#include "render/readback.h"
#include "utils/format.hpp"
#include <algorithm>
#include <cstdlib>
#include <filesystem>
#include <gtest/gtest.h>

namespace vernon {

class AppTestEnvironment : public testing::Test {
protected:
    /// Headless by default so tests that only need the graphics device and asset service run without a display server;
    /// tests that present to a window pass a `GUIConfig`.
    explicit AppTestEnvironment(Option<GUIConfig> window = none) : test_app(testConfig(std::move(window))) {}
    Application test_app;

private:
    static ApplicationConfig testConfig(Option<GUIConfig> window) {
        ApplicationConfig config;
        config.window = std::move(window);
        config.fixed_frame_step = Duration{1.0 / 60.0};
        return config;
    }
};

/// Runs the application for N frames and captures the last frame of `viewport`'s window, by default the main window.
inline render::Image runAndCapture(Application &app, int num_frames = 5,
                                   ImGuiID viewport = ImGui::GetMainViewport()->ID) {
    for (int i = 1; i < num_frames; ++i) {
        app.update().expect("the application's systems run");
    }
    Option<Result<render::Image, std::string>> captured;
    app.getGUI()->captureNextFrame(
        viewport, [&captured](const render::Texture2D &image) { captured = render::captureTexture(image); });
    app.update().expect("the application's systems run");
    if (!captured) {
        VERNON_PANIC("Viewport {} drew no frame to capture", viewport);
    }
    if (!*captured) {
        VERNON_PANIC("Failed to capture viewport {}: {}", viewport, captured->unwrap_err());
    }
    return std::move(*captured).unwrap();
}

/// Returns true if the UPDATE_GOLDEN environment variable is set (e.g. UPDATE_GOLDEN=1).
inline bool shouldUpdateGolden() {
    static const bool value = (std::getenv("UPDATE_GOLDEN") != nullptr);
    return value;
}

/// A pixel mismatches when any channel differs by more than `channel_tolerance`; the comparison fails when the
/// mismatching pixels exceed `mismatch_fraction` of the image. The fraction absorbs rasterization differences along
/// edges between drivers, while a shading or texture regression changes a contiguous region and exceeds it.
struct GoldenTolerance {
    int channel_tolerance{24};
    double mismatch_fraction{0.002};
};

/// Compares a captured image against a golden reference file. A missing golden fails, and a failing image is written
/// beside the golden as <name>_actual.png for review; only UPDATE_GOLDEN=1 writes goldens, so none appears unreviewed.
inline void goldenImageTest(const render::Image &actual, const std::string &golden_path,
                            GoldenTolerance tolerance = {}) {
    const std::string actual_path = golden_path.substr(0, golden_path.rfind('.')) + "_actual.png";
    if (shouldUpdateGolden()) {
        std::filesystem::create_directories(std::filesystem::path(golden_path).parent_path());
        auto written = render::writePng(golden_path, actual);
        ASSERT_TRUE(written) << written.unwrap_err();
        GTEST_LOG_(INFO) << "Golden reference written: " << golden_path;
        return;
    }
    if (!std::filesystem::exists(golden_path)) {
        std::filesystem::create_directories(std::filesystem::path(golden_path).parent_path());
        static_cast<void>(render::writePng(actual_path, actual));
        ADD_FAILURE() << "No golden " << golden_path << "; the image is at " << actual_path;
        return;
    }
    auto loaded = render::readImageU8(golden_path);
    ASSERT_TRUE(loaded) << "Failed to load golden: " << golden_path << ": " << loaded.unwrap_err();
    const render::Image golden = std::move(loaded).unwrap();
    render::Image compare = actual;
    if (actual.width() != golden.width() || actual.height() != golden.height()) {
        auto resized = render::resizeImage(actual, golden.width(), golden.height());
        ASSERT_TRUE(resized) << resized.unwrap_err();
        compare = std::move(resized).unwrap();
    }
    ASSERT_TRUE(compare.isU8()) << "Expected 8-bit image for golden comparison: " << golden_path;
    ASSERT_EQ(compare.channels(), golden.channels()) << "Channel count differs from golden: " << golden_path;

    int max_val = 0;
    usize mismatched = 0;
    const u8 *lhs = compare.dataU8();
    const u8 *rhs = golden.dataU8();
    const usize pixels = compare.pixelCount();
    const u32 ch = compare.channels();
    for (usize i = 0; i < pixels; ++i) {
        int pixel_diff = 0;
        for (u32 c = 0; c < ch; ++c) {
            pixel_diff = std::max(pixel_diff,
                                  std::abs(static_cast<int>(lhs[(i * ch) + c]) - static_cast<int>(rhs[(i * ch) + c])));
        }
        max_val = std::max(max_val, pixel_diff);
        if (pixel_diff > tolerance.channel_tolerance) {
            ++mismatched;
        }
    }
    const double mismatch = static_cast<double>(mismatched) / static_cast<double>(pixels);
    if (mismatch > tolerance.mismatch_fraction) {
        static_cast<void>(render::writePng(actual_path, compare));
    }
    EXPECT_LE(mismatch, tolerance.mismatch_fraction)
        << "Pixels differing by more than " << tolerance.channel_tolerance << " (max " << max_val
        << "): " << mismatch * 100.0 << "% of " << golden_path;
}

} // namespace vernon

#endif
