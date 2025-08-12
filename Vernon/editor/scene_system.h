#ifndef VERNON_SCENE_SYSTEM_H
#define VERNON_SCENE_SYSTEM_H

#include "arch/ui_system/gui.h"
#include "scene/scene.h"

namespace vernon {

class SceneSystem : public SystemBase {
public:
    SceneSystem(std::string name = "");
    void fixedUpdate() override;
    void update() override;
    Scene &getScene();

private:
    void createUI(GUI &gui);
    void setupScene();
    Scene scene_;
};

} // namespace vernon

#endif