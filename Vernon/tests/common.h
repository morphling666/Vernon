#ifndef VERNON_TESTS_COMMON_H
#define VERNON_TESTS_COMMON_H

#include "arch/ui_system/application.h"
#include "render/readback.h"
#include "scene/scene.h"
#include "utils/format.hpp"
#include <filesystem>
#include <gtest/gtest.h>

namespace vernon {

class AppTestEnvironment : public testing::Test {
protected:
    AppTestEnvironment(int width = 1024, int height = 768) : test_app("TestApp", width, height) {
        test_app.setFixedFrameStep(Duration{1.0 / 60.0});
    }
    Application test_app;
};

/// Sets up a GUI window that displays the Scene render target with auto-resize
/// and FPS overlay. Returns the Window pointer for further customization.
inline Window *setupSceneViewer(Application &app, Scene &scene, const std::string &title = "Viewer") {
    GUI *gui = app.getGUI();
    auto *dock = gui->buildDockSpace();
    auto *window = gui->buildElement<Window>(title);
    dock->dockWindow(title);
    window->hideTabBar() = true;
    window->subscribe<ResizeEvent>([gui, &scene](const ResizeEvent &event) {
        float width = event.new_size.x();
        float height = event.new_size.y();
        auto camera = std::dynamic_pointer_cast<PerspectiveCamera>(scene.getActiveCamera());
        camera->setPerspective(M_PI / 4, width, height, camera->zNear(), camera->zFar());
        Eigen::Vector2f resolution = event.new_size.cwiseProduct(gui->dpi());
        scene.resize(resolution.x(), resolution.y());
    });
    window->visual().addVisualCallback([gui, &scene](const Painter &painter) {
        Rectangle rect;
        rect.uv_min = Eigen::Vector2f(0, 1);
        rect.uv_max = Eigen::Vector2f(1, 0);
        painter.fillRectImage(rect, scene.displayTarget().color(0));
        Rectangle text_rect(Eigen::Vector2f(90_pct, 2_pct), Eigen::Vector2f(100_pct, 8_pct));
        painter.fillRectText(text_rect, utils::format("fps: {}", gui->fps()));
    });
    return window;
}

inline cv::Mat runAndCapture(Application &app, const render::RenderTarget &target, int num_frames = 5) {
    for (int i = 0; i < num_frames; ++i) {
        app.update();
    }
    auto captured = render::captureRenderTarget(target);
    if (!captured) {
        VERNON_PANIC("Failed to capture RenderTarget: {}", captured.unwrap_err());
    }
    return std::move(captured).unwrap();
}

/// Runs the application for N frames and captures a texture the legacy OpenGL passes rendered.
inline cv::Mat runAndCapture(Application &app, const render::Texture2D &tex, int num_frames = 5) {
    for (int i = 0; i < num_frames; ++i) {
        app.update();
    }
    auto captured = render::captureLegacyTexture(tex);
    if (!captured) {
        VERNON_PANIC("Failed to capture texture: {}", captured.unwrap_err());
    }
    return std::move(captured).unwrap();
}

/// Runs the application for N frames and captures the last frame of `viewport`'s window, by default the main window.
inline cv::Mat runAndCapture(Application &app, int num_frames = 5, ImGuiID viewport = ImGui::GetMainViewport()->ID) {
    for (int i = 1; i < num_frames; ++i) {
        app.update();
    }
    Option<Result<cv::Mat, std::string>> captured;
    app.getGUI()->captureNextFrame(
        viewport, [&captured](const render::Texture2D &image) { captured = render::captureTexture(image); });
    app.update();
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

/// Compares a captured image against a golden reference file.
/// Creates the golden if missing; set UPDATE_GOLDEN=1 to overwrite existing goldens.
inline void goldenImageTest(const cv::Mat &actual, const std::string &golden_path, GoldenTolerance tolerance = {}) {
    if (!std::filesystem::exists(golden_path) || shouldUpdateGolden()) {
        std::filesystem::create_directories(std::filesystem::path(golden_path).parent_path());
        cv::imwrite(golden_path, actual);
        GTEST_LOG_(INFO) << "Golden reference " << (shouldUpdateGolden() ? "updated" : "created") << ": "
                         << golden_path;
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
        std::string actual_path = golden_path.substr(0, golden_path.rfind('.')) + "_actual.png";
        cv::imwrite(actual_path, compare);
    }
    EXPECT_LE(mismatch, tolerance.mismatch_fraction)
        << "Pixels differing by more than " << tolerance.channel_tolerance << " (max " << max_val
        << "): " << mismatch * 100.0 << "% of " << golden_path;
}

} // namespace vernon

#endif
