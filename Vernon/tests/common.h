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
    AppTestEnvironment(int width = 1024, int height = 768) : test_app("TestApp", width, height) {}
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
        painter.fillRectImage(rect, scene.renderTarget().color(0));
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

/// Runs the application for N frames and captures the given texture as a cv::Mat.
inline cv::Mat runAndCapture(Application &app, const render::Texture2D &tex, int num_frames = 5) {
    for (int i = 0; i < num_frames; ++i) {
        app.update();
    }
    auto captured = render::captureTexture(tex);
    if (!captured) {
        VERNON_PANIC("Failed to capture texture: {}", captured.unwrap_err());
    }
    return std::move(captured).unwrap();
}

/// Runs the application for N frames and captures the default window surface.
inline cv::Mat runAndCapture(Application &app, int num_frames = 5) {
    for (int i = 0; i < num_frames; ++i) {
        app.update();
    }
    GUI *gui = app.getGUI();
    const auto &dpi = gui->dpi();
    auto captured = render::captureDefaultRenderSurface(static_cast<u32>(gui->width() * dpi.x()),
                                                        static_cast<u32>(gui->height() * dpi.y()));
    if (!captured) {
        VERNON_PANIC("Failed to capture default render surface: {}", captured.unwrap_err());
    }
    return std::move(captured).unwrap();
}

/// Returns true if the UPDATE_GOLDEN environment variable is set (e.g. UPDATE_GOLDEN=1).
inline bool shouldUpdateGolden() {
    static const bool value = (std::getenv("UPDATE_GOLDEN") != nullptr);
    return value;
}

/// Compares a captured image against a golden reference file.
/// Creates the golden if missing. Pass force_update=true or run with
/// --update-golden to overwrite existing goldens.
inline void goldenImageTest(const cv::Mat &actual, const std::string &golden_path, int max_diff = 180,
                            bool force_update = false) {
    bool need_create = !std::filesystem::exists(golden_path) || force_update || shouldUpdateGolden();
    if (need_create) {
        std::filesystem::create_directories(std::filesystem::path(golden_path).parent_path());
        cv::imwrite(golden_path, actual);
        GTEST_LOG_(INFO) << "Golden reference " << (force_update || shouldUpdateGolden() ? "updated" : "created")
                         << ": " << golden_path;
        return;
    }
    cv::Mat golden = cv::imread(golden_path, cv::IMREAD_UNCHANGED);
    ASSERT_FALSE(golden.empty()) << "Failed to load golden: " << golden_path;
    cv::Mat compare = actual;
    if (actual.size() != golden.size()) {
        cv::resize(actual, compare, golden.size(), 0, 0, cv::INTER_AREA);
    }
    cv::Mat diff;
    cv::absdiff(compare, golden, diff);
    double max_val;
    cv::minMaxLoc(diff.reshape(1), nullptr, &max_val);
    if (max_val > max_diff) {
        std::string actual_path = golden_path.substr(0, golden_path.rfind('.')) + "_actual.png";
        cv::imwrite(actual_path, compare);
    }
    EXPECT_LE(max_val, max_diff) << "Pixel diff exceeds threshold";
}

} // namespace vernon

#endif
