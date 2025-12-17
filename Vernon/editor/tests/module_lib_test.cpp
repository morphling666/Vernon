#include "arch/ui_system/ui_element.h"
#include "arch/ui_system/window.h"
#include "editor/module_lib.h"
#include "editor/node/robot.h"
#include "env.h"
#include "physics_engine/kinematics/joint.h"
#include "physics_engine/kinematics/link.h"
#include "render/material/material.h"
#include "scene/importer.h"
#include "tests/common.h"

using namespace vernon;
using namespace vernon::physics;

class EditorModuleTest : public AppTestEnvironment {};

TEST_F(EditorModuleTest, AutoGen) {
    ModuleLib &lib = ModuleLib::instance();
    lib.addFile({vernon_base_dir + "editor/object.xml"});
    lib.addFile({vernon_base_dir + "editor/material.xml"});

    GUI *gui = test_app.getGUI();
    gui->buildDockSpace();
    auto *wd = gui->buildElement<Window>("test_main");

    LinkInspector link_insp("Link");
    kinematics::Link link("base_link");
    link_insp.createUIElement(&link, *gui, wd);
    link_insp.setField<std::string>(&link, "name", "new_link");

    RevoluteJointInspector joint_insp("RevoluteJoint");
    kinematics::RevoluteJoint joint("joint", Eigen::Vector3f(1, 0, 0));
    joint_insp.createUIElement(&joint, *gui, wd);

    ObjectInspector obj_insp("Object");
    Importer importer(vernon_base_dir + "assets/models/mary/Marry.obj");
    std::vector<std::shared_ptr<Object>> objects;
    importer >> objects;
    for (auto &obj : objects) {
        obj_insp.createUIElement(obj.get(), *gui, wd);
    }

    // test_app.run();
}