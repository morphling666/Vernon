#include "skeleton.h"
#include "scene/component/mesh_component.h"
#include "scene/scene.h"

namespace vernon {

void Skeleton::addJoint(const std::string &name, const std::string &parent_name) {
    hierarchy_.addJoint(name, parent_name);
}

int Skeleton::jointCount() const { return hierarchy_.jointCount(); }

int Skeleton::findJoint(const std::string &name) const { return hierarchy_.findJoint(name); }

const std::string &Skeleton::jointName(int index) const { return hierarchy_.jointName(index); }

void Skeleton::bindToScene(Scene *scene) {
    int count = hierarchy_.jointCount();
    bound_joints_.clear();
    bound_joints_.resize(count, nullptr);
    bound_skins_.clear();
    bound_skins_.resize(count);

    std::unordered_map<std::string, Object *> obj_by_name;
    for (const auto &obj : scene->getObjects()) {
        if (!obj->name().empty()) {
            obj_by_name[obj->name()] = obj.get();
        }
    }

    for (int idx = 0; idx < count; ++idx) {
        auto iter = obj_by_name.find(hierarchy_.jointName(idx));
        if (iter != obj_by_name.end()) {
            bound_joints_[idx] = iter->second;
        }
    }

    std::unordered_map<utils::Transform3f *, std::unordered_set<SkinComponent *>> joint_to_skins;
    for (const auto &obj : scene->getObjects()) {
        obj->geometries().visit([&](auto *comp) {
            auto *skin = comp->getSkin();
            if (!skin) {
                return;
            }
            for (auto *joint : skin->joints()) {
                joint_to_skins[joint].insert(skin);
            }
        });
    }

    for (int idx = 0; idx < count; ++idx) {
        if (bound_joints_[idx] != nullptr) {
            auto iter = joint_to_skins.find(bound_joints_[idx]);
            if (iter != joint_to_skins.end()) {
                bound_skins_[idx] = iter->second;
            }
        }
    }
}

utils::Transform3f *Skeleton::getJoint(int joint_index) const {
    if (joint_index < 0 || joint_index >= static_cast<int>(bound_joints_.size())) {
        return nullptr;
    }
    return bound_joints_[joint_index];
}

const std::unordered_set<SkinComponent *> &Skeleton::skinsForJoint(int joint_index) const {
    static const std::unordered_set<SkinComponent *> empty;
    if (joint_index < 0 || joint_index >= static_cast<int>(bound_skins_.size())) {
        return empty;
    }
    return bound_skins_[joint_index];
}

} // namespace vernon
