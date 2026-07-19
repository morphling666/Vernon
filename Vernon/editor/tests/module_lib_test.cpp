#include "arch/ui_system/tree_view.h"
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

    GUI *gui = test_app.getGUI();
    auto *dock = gui->buildDockSpace();
    auto *wd = gui->buildElement<Window>("test_main");
    dock->dockWindow(wd->name());

    Inspector insp;
    kinematics::Link link("base_link");
    auto *lnode = gui->buildElement<TreeNode>(link.name(), TreeNode::DefaultOpen | TreeNode::Framed);
    wd->addChild(lnode);
    insp.createUIElement(&link, *gui, lnode);

    kinematics::RevoluteJoint joint("joint", Eigen::Vector3f(1, 0, 0));
    auto *jnode = gui->buildElement<TreeNode>(joint.name(), TreeNode::DefaultOpen | TreeNode::Framed);
    wd->addChild(jnode);
    insp.createUIElement(&joint, *gui, jnode);

    Importer importer(vernon_base_dir + "assets/builtin/models/obj/marry/Marry.obj");
    std::vector<std::shared_ptr<Object>> objects;
    importer >> objects;
    for (auto &obj : objects) {
        auto *onode = gui->buildElement<TreeNode>(obj->name(), TreeNode::DefaultOpen | TreeNode::Framed);
        wd->addChild(onode);
        insp.createUIElement(obj.get(), *gui, onode);
    }
    auto captured = runAndCapture(test_app);
    goldenImageTest(captured, vernon_base_dir + "Vernon/editor/tests/golden/autogen.png");
}