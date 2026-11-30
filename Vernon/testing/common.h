#ifndef VERNON_TESTS_COMMON_H
#define VERNON_TESTS_COMMON_H

#include "app/ui/application.h"
#include "render/readback.h"
#include "utils/format.hpp"
#include <filesystem>
#include <gtest/gtest.h>
#include <opencv2/opencv.hpp>

namespace vernon {

class AppTestEnvironment : public testing::Test {
protected:
    AppTestEnvironment(int width = 1024, int height = 768) : test_app(testConfig(width, height)) {}
    Application test_app;

private:
    static ApplicationConfig testConfig(int width, int height) {
        ApplicationConfig config;
        config.window = GUIConfig{"TestApp", width, height};
        config.fixed_frame_step = Duration{1.0 / 60.0};
        return config;
    }
};

/// Runs the application for N frames and captures the last frame of `viewport`'s window, by default the main window.
inline cv::Mat runAndCapture(Application &app, int num_frames = 5, ImGuiID viewport = ImGui::GetMainViewport()->ID) {
    for (int i = 1; i < num_frames; ++i) {
        app.update().expect("the application's systems run");
    }
    Option<Result<cv::Mat, std::string>> captured;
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
inline void goldenImageTest(const cv::Mat &actual, const std::string &golden_path, GoldenTolerance tolerance = {}) {
    const std::string actual_path = golden_path.substr(0, golden_path.rfind('.')) + "_actual.png";
    if (shouldUpdateGolden()) {
        std::filesystem::create_directories(std::filesystem::path(golden_path).parent_path());
        cv::imwrite(golden_path, actual);
        GTEST_LOG_(INFO) << "Golden reference written: " << golden_path;
        return;
    }
    if (!std::filesystem::exists(golden_path)) {
        std::filesystem::create_directories(std::filesystem::path(golden_path).parent_path());
        cv::imwrite(actual_path, actual);
        ADD_FAILURE() << "No golden " << golden_path << "; the image is at " << actual_path;
        return;
    }
    cv::Mat golden = cv::imread(golden_path, cv::IMREAD_UNCHANGED);
    ASSERT_FALSE(golden.empty()) << "Failed to load golden: " << golden_path;
    cv::Mat compare = actual;
    if (actual.size() != golden.size()) {
        cv::resize(actual, compare, golden.size(), 0, 0, cv::INTER_AREA);
    }
    ASSERT_EQ(compare.channels(), golden.channels()) << "Channel count differs from golden: " << golden_path;
    cv::Mat diff;
    cv::absdiff(compare, golden, diff);
    std::vector<cv::Mat> channels;
    cv::split(diff, channels);
    cv::Mat pixel_diff = channels.front();
    for (const cv::Mat &channel : channels) {
        pixel_diff = cv::max(pixel_diff, channel);
    }
    double max_val = 0.0;
    cv::minMaxLoc(pixel_diff, nullptr, &max_val);
    const double mismatch =
        static_cast<double>(cv::countNonZero(pixel_diff > tolerance.channel_tolerance)) / pixel_diff.total();
    if (mismatch > tolerance.mismatch_fraction) {
        cv::imwrite(actual_path, compare);
    }
    EXPECT_LE(mismatch, tolerance.mismatch_fraction)
        << "Pixels differing by more than " << tolerance.channel_tolerance << " (max " << max_val
        << "): " << mismatch * 100.0 << "% of " << golden_path;
}

} // namespace vernon

#endif
