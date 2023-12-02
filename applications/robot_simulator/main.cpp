#include "imgui.h"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl3.h"
#include "imgui_internal.h"
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdio.h>
#define GL_SILENCE_DEPRECATION
#if defined(IMGUI_IMPL_OPENGL_ES2)
#include <GLES2/gl2.h>
#endif
#define GLFW_INCLUDE_GLCOREARB
#include "arch/ui_system/application.h"
#include "geometry/sphere.h"
#include "scene.h"
#include <GLFW/glfw3.h> // Will drag system OpenGL headers

void exampleWindow() {
    // ImGui::Begin("Hello, world!");
    // ImGui::ColorEdit3("clear color", (float*)&clear_color);
    // ImGui::PushStyleColor(0, clear_color);
    // if (ImGui::Button("Button")) {
    //     // Buttons return true when clicked (most widgets return true when edited/activated)
    //     counter++;
    // }
    // ImGui::PopStyleColor();
    // ImGui::SameLine();
    // ImGui::Text("counter = %d", counter);
    // ImGui::Text("Application average %.3f ms/frame (%.1f FPS)", 1000.0f / io.Framerate, io.Framerate);
    // ImGui::End();
}

int main() {
    Vernon::Application app;
    Vernon::WindowHandle glw = app.buildWindow<Vernon::OpenGLWindow>(-1, "Robot Simulator", 1280, 720);
    Vernon::WindowHandle dock = app.buildWindow<Vernon::DockWindow>(glw);
    // first window
    Vernon::WindowHandle wd = app.buildWindow<Vernon::Window>(dock, "Hello World");
    Vernon::WindowHandle btn = app.buildWindow<Vernon::Button>(wd, "Test Button");
    // second window
    Vernon::WindowHandle wd2 = app.buildWindow<Vernon::Window>(dock, "Window2");
    Vernon::WindowHandle text2 = app.buildWindow<Vernon::Text>(wd2, "Window2 content");
    // third window
    Vernon::WindowHandle wd3 = app.buildWindow<Vernon::Window>(dock, "Window3");
    Vernon::WindowHandle text3 = app.buildWindow<Vernon::Text>(wd3, "Window3 content");
    // fourth window
    Vernon::WindowHandle wd4 = app.buildWindow<Vernon::Window>(dock, "Window4");
    Vernon::WindowHandle text4 = app.buildWindow<Vernon::Text>(wd4, "Window4 content");
    app.finalize(glw);
    // init material lib
    Vernon::Render::MaterialLibrary::instance().initMaterialLibrary();
    // init scene
    std::shared_ptr<Vernon::OpenGLWindow> gl_win = std::dynamic_pointer_cast<Vernon::OpenGLWindow>(app.getWindow(glw));
    std::unique_ptr<Vernon::Scene> scene = std::make_unique<Vernon::Scene>(gl_win.get());
    scene->initScene();
    std::unique_ptr<Vernon::PointLight> default_light(
        new Vernon::PointLight(Eigen::Vector3f(10000, 10000, 10000), Eigen::Vector3f(0, -300, 300)));
    scene->AddLight(std::move(default_light));

    float z_near = 0.1f;
    float z_far = 1000.0f;
    // default camera
    std::unique_ptr<Vernon::PerspectiveCamera> default_camera = std::make_unique<Vernon::PerspectiveCamera>(
        Eigen::Vector3f(0.0f, -2.0f, 0.2f), Eigen::Vector3f::Zero(), Eigen::Vector3f(0, 0, 1));
    default_camera->setPerspective(45.0, scene->width(), scene->height(), z_near, z_far);
    scene->addCamera(std::move(default_camera), "Default Viewer");

    scene->setActiveCamera("Default Viewer");
    // setup render pass
    // std::vector<std::string> faces{
    //     Vernon::vernon_base_dir + "models/cubemap/Skybox/posx.jpg",
    //     Vernon::vernon_base_dir + "models/cubemap/Skybox/negx.jpg",
    //     Vernon::vernon_base_dir + "models/cubemap/Skybox/posy.jpg",
    //     Vernon::vernon_base_dir + "models/cubemap/Skybox/negy.jpg",
    //     Vernon::vernon_base_dir + "models/cubemap/Skybox/posz.jpg",
    //     Vernon::vernon_base_dir + "models/cubemap/Skybox/negz.jpg",
    // };
    std::vector<std::string> faces{
        Vernon::vernon_base_dir + "models/cubemap/Skybox/skybox/right.jpg",
        Vernon::vernon_base_dir + "models/cubemap/Skybox/skybox/left.jpg",
        Vernon::vernon_base_dir + "models/cubemap/Skybox/skybox/top.jpg",
        Vernon::vernon_base_dir + "models/cubemap/Skybox/skybox/bottom.jpg",
        Vernon::vernon_base_dir + "models/cubemap/Skybox/skybox/front.jpg",
        Vernon::vernon_base_dir + "models/cubemap/Skybox/skybox/back.jpg",
    };
    Vernon::Render::RenderPassHandle cubemap_pass =
        scene->render_graph.buildPass<Vernon::Render::CubeMapEnvironmentPass>("cubemap_pass", faces);
    Vernon::Render::RenderPassHandle forward_pass =
        scene->render_graph.buildPass<Vernon::Render::ForwardRenderPass, const std::string_view &>("forward_pass");
    scene->render_graph.addDependency(cubemap_pass, forward_pass);
    scene->render_graph.finalize();
    // add model to scene
    // std::shared_ptr<Vernon::Geometry::PolygonMesh> sphere =
    //     std::make_shared<Vernon::Geometry::PolygonMesh>(Vernon::vernon_base_dir + "models/capsule/capsule.obj");
    // sphere->moveCentroid(Eigen::Vector3f(0, 0, 0));
    // sphere->scaleFromCentroid(Eigen::Vector3f(0.4, 0.4, 0.4));
    // std::shared_ptr<Vernon::Geometry::Sphere> sphere = std::make_shared<Vernon::Geometry::Sphere>();
    // scene->AddObject(sphere);

    ImVec4 clear_color = ImVec4(0.45f, 0.55f, 0.60f, 1.00f);
    gl_win->render_pass = [&]() {
        ImVec2 currentCurPos = ImGui::GetMousePos();
        std::dynamic_pointer_cast<Vernon::Text>(app.getWindow(text2))->content() =
            "pos x=" + std::to_string(currentCurPos.x) + ",pos y=" + std::to_string(currentCurPos.y);
        int display_w, display_h;
        glfwGetFramebufferSize(gl_win->window(), &display_w, &display_h);
        std::shared_ptr<Vernon::DockWindow> dock_win =
            std::dynamic_pointer_cast<Vernon::DockWindow>(app.getWindow(dock));
        ImVec2 size = ImGui::GetMainViewport()->Size;
        ImVec2 pos = ImGui::GetMainViewport()->Pos;
        ImGuiDockNode *node = dock_win->getCentralNode();
        // opengl setup
        VernonOpenGLBackend.glEnable(GL_DEPTH_TEST);
        VernonOpenGLBackend.glEnable(GL_BLEND);
        VernonOpenGLBackend.glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        VernonOpenGLBackend.glEnable(GL_LINE_SMOOTH);
        VernonOpenGLBackend.glEnable(GL_CULL_FACE);
        // scale for mac, framebuffer size is two times window size
        VernonOpenGLBackend.glViewport(2 * node->Pos.x - 2 * pos.x,
                                       display_h - 2 * node->Pos.y + 2 * pos.y - 2 * node->Size.y, 2 * node->Size.x,
                                       2 * node->Size.y);
        VernonOpenGLBackend.glClearColor(clear_color.x * clear_color.w, clear_color.y * clear_color.w,
                                         clear_color.z * clear_color.w, clear_color.w);
        VernonOpenGLBackend.glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
        // render scene
        Vernon::Camera *default_camera = scene->getCamera("Default Viewer");
        dynamic_cast<Vernon::PerspectiveCamera *>(default_camera)
            ->setPerspective(45.0f, 2 * node->Size.x, 2 * node->Size.y, z_near, z_far);
        scene->render();
    };
    gl_win->mouse_callback = [](int button, int action, int mods) {
        std::cout << "mouse button=" << button << ",action=" << action << ",mods=" << mods << std::endl;
    };
    gl_win->key_callback = [](int key, int scancode, int action, int mode) {
        std::cout << "key=" << key << ",scancode=" << scancode << ",action=" << action << "mode=" << mode << std::endl;
    };
    gl_win->scroll_callback = [](double xoffset, double yoffset) {
        // std::cout<<""<<std::endl;
    };
    // gl_win->cursor_callback = [](double xpos, double ypos) {
    //     //std::cout<<""<<std::endl;
    // };
    app.run();
    // clear material lib
    Vernon::Render::MaterialLibrary::instance().clearMaterialLibrary();
    return 0;
}