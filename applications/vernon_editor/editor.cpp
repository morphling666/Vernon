#include "editor.h"
#include "logger/logger.h"
#include "imgui.h"
#include "imgui_internal.h"

namespace Vernon {


Editor::Editor(const std::string &name): Application(name, 1280, 640) {
    UIElementHandle dock_handle = buildElement(std::make_shared<DockWindow>());

    UIElementHandle display_handle = buildElement(std::make_shared<OpenGLWindow>("display"), dock_handle);
    UIElementHandle asserts_handle = buildElement(std::make_shared<Window>("asserts"), dock_handle);
    UIElementHandle property_handle = buildElement(std::make_shared<Window>("property"), dock_handle);
    UIElementHandle hierarchy_handle = buildElement(std::make_shared<Window>("hierarchy"), dock_handle);
    UIElementHandle node_handle = buildElement(std::make_shared<Window>("node"), dock_handle);
    // enable menu bar and hide tab bar
    std::shared_ptr<Window> tool_bar = std::make_shared<Window>("tool");
    tool_bar->flags() = ImGuiWindowFlags_MenuBar;
    tool_bar->hideTabBar() = true;
    UIElementHandle tool_handle = buildElement(tool_bar, dock_handle);
    UIElementHandle menu_handle = buildElement(std::make_shared<MenuBar>(), tool_handle);

    std::shared_ptr<OpenGLWindow> design_window = getElement<OpenGLWindow>(display_handle);
    UIElementHandle run_handle = buildElement(std::make_shared<Button>("run"), display_handle);
    UIElementHandle stop_handle = buildElement(std::make_shared<Button>("stop"), display_handle);
    std::shared_ptr<Button> run_button = getElement<Button>(run_handle);
    //getElement<Window>(asserts_handle)->loadImage("/Users/yuanxinyu/Vernon/applications/vernon_editor/butterfly.png");
    run_button->loadImage("/Users/yuanxinyu/Vernon/applications/vernon_editor/butterfly.png");
    // design_window->loadImage("/Users/yuanxinyu/Vernon/applications/vernon_editor/crate_1.jpg");
    design_window->hideTabBar() = true;
    design_window->addEventHandler<MouseDropEvent>([design_window, this](const MouseDropEvent &event) {
        if (event.recievePayload(Utils::format("create_Window")))
            Utils::println("window {} recieve payload", design_window->name());
    });
    sceneSetup(design_window.get());
    initNodeWindow(node_handle);
}

void Editor::sceneSetup(OpenGLWindow *window) {
    // init scene
    scene = std::make_unique<Scene>(window);
    scene->initScene();
    std::unique_ptr<Vernon::PointLight> default_light(
        new Vernon::PointLight(Eigen::Vector3f(10000, 10000, 10000), Eigen::Vector3f(0, -300, 300)));
    scene->AddLight(std::move(default_light));

    // default camera
    std::unique_ptr<OrthographicCamera> default_camera = std::make_unique<OrthographicCamera>(
        Eigen::Vector3f(0.0f, 0.0f, 10.0f), Eigen::Vector3f::Zero());
    // default_camera->setOrth(45.0, scene->width(), scene->height(), z_near, z_far);
    scene->addCamera(std::move(default_camera), "Default Viewer");

    scene->setActiveCamera("Default Viewer");
    window->render_callback = [this]() {
        float z_near = 0.1f;
        float z_far = 1000.0f;
        float aspect = static_cast<float>(scene->width()) / scene->height();
        OrthographicCamera *camera = dynamic_cast<OrthographicCamera *>(scene->getCamera());
        camera->setOrth(-2.0 * aspect, 2.0 * aspect, -2.0, 2.0, z_near, z_far);
        VernonOpenGLBackend.glEnable(GL_DEPTH_TEST);
        VernonOpenGLBackend.glEnable(GL_BLEND);
        VernonOpenGLBackend.glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        VernonOpenGLBackend.glEnable(GL_LINE_SMOOTH);
        VernonOpenGLBackend.glEnable(GL_CULL_FACE);
        VernonOpenGLBackend.glClearColor(0.3, 0.3, 0.3, 1.0);
        VernonOpenGLBackend.glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    };
}

void Editor::initNodeWindow(UIElementHandle node_handle) {
    UIElementLibraray lib;
      // Create the root element
    doc.InsertFirstChild(doc.NewDeclaration());
    tinyxml2::XMLElement *root = doc.NewElement("root");
    doc.InsertEndChild(root);
    std::shared_ptr<TreeView> tree_view = std::make_shared<TreeView>("UI Elements");
    UIElementHandle tree_handle = buildElement(tree_view, node_handle);

    lib.forEach([tree_handle, node_handle, root, &lib, tree_view, this](const std::string &name) {
        tree_view->addTreeNode(tree_handle, name);
        std::shared_ptr<Button> button = std::make_shared<Button>(name);
        UIElementHandle elem_handle = buildElement(button, node_handle);
        button->addEventHandler<MouseEvent>([name, this](const MouseEvent &event) {
            if (event.buttons() == LeftButton) {
                //Utils::println("{} create", name);
            } else if (event.action() == MouseMove) {
                //Utils::println("move on {}", name);
            }
        });
        button->addEventHandler<MouseDragEvent>([button, name, this](const MouseDragEvent &event) {
            event.sendPayload(Utils::format("create_{}", name), &button->handle(), sizeof(UIElementHandle));
        });
    });
    buildElement(std::make_shared<SliderFloat>("slider", 1.0, 0.0, 5.0), node_handle);
}

void Editor::compile() {
    doc.SaveFile("mydocument.xml");
}

}