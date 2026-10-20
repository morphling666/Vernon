#include "scene/scene.h"
#include "logger/logger.h"

namespace vernon {

Scene::Scene(std::string name) : name_(std::move(name)) {
    if (!name_.length()) {
        name_ = "Scene";
    }
    active_camera = nullptr;
}

geometry::AxisAlignedBound3f Scene::getBoundBox() const { return bvh_.getRootBoundBox(); }

utils::BVHPrimitive getBVHPrimitive(Primitive3f *comp) {
    utils::BVHPrimitive prim;
    prim.handle = comp;
    prim.aabb = comp->getAxisAlignedBound();
    prim.centroid = comp->center();
    prim.ray_intersection = [comp](const geometry::Ray3f &ray, geometry::RayIntersectionf &intersection) {
        if (auto *mcomp = dynamic_cast<NonDeformableMeshComponent *>(comp)) {
            mcomp->rayIntersection(ray, intersection);
        } else if (auto *mcomp = dynamic_cast<DeformableMeshComponent *>(comp)) {
            mcomp->rayIntersection(ray, intersection);
        } else if (auto *mcomp = dynamic_cast<EditableMeshComponent *>(comp)) {
            mcomp->rayIntersection(ray, intersection);
        }
    };
    prim.region_selection = [comp](const geometry::Frustum3f &region, geometry::ShapeRelationResult &relation,
                                   std::function<bool(geometry::ShapeRelation)> filter) {
        if (auto *mcomp = dynamic_cast<NonDeformableMeshComponent *>(comp)) {
            mcomp->regionSelection(region, relation, std::move(filter));
        } else if (auto *mcomp = dynamic_cast<DeformableMeshComponent *>(comp)) {
            mcomp->regionSelection(region, relation, std::move(filter));
        } else if (auto *mcomp = dynamic_cast<EditableMeshComponent *>(comp)) {
            mcomp->regionSelection(region, relation, std::move(filter));
        }
    };
    return prim;
}

void Scene::bvhRebuild() {
    int max_prim_size = std::min<int>(128, std::max<int>(1, flatten_components_.size() / 10));
    // Build bvh of scene
    bvh_.buildBVHTree(
        flatten_components_.begin(), flatten_components_.end(),
        [](auto iter) {
            utils::BVHPrimitive prim;
            Primitive3f *comp = iter->first;
            return getBVHPrimitive(comp);
        },
        utils::BVHTree::HLBVH, max_prim_size);
}

void Scene::autoTune() {
    bvhRebuild();
    // auto-tune camera when scene change
    geometry::AxisAlignedBound3f aabb_orig = bvh_.getRootBoundBox();
    geometry::AxisAlignedBound3f default_box(Eigen::Vector3f(-2.0, -2.0, -2.0), Eigen::Vector3f(2.0, 2.0, 2.0));
    aabb_orig.Union(default_box);
    utils::println("aabb min={}, max={}", aabb_orig.minVertex(), aabb_orig.maxVertex());
    for (auto &camera : cameras) {
        camera->scaleViewRegion(aabb_orig.minVertex(), aabb_orig.maxVertex());
    }
}

void Scene::addObject(const std::shared_ptr<Object> &obj, bool auto_tune) {
    if (object_to_index_.count(obj.get())) {
        // promise no duplicate
        return;
    }
    ObjectId id = object_id_manager_.allocateID();
    object_to_index_[obj.get()] = Index{objects_.size(), id};
    objects_.emplace_back(obj);
    // if object has no name, use default name
    if (!obj->name().size())
        obj->name() = utils::format("Object {}", id);

    utils::println("object id={}", id);
    addFlattenComponents(obj.get());
    // scene update handler
    if (auto_tune) {
        autoTune();
    }
    // broadcast event
    publish(AddObject{obj.get()});
}

std::optional<ObjectId> Scene::getObjectId(const Object *object) const {
    if (object_to_index_.count(object)) {
        return object_to_index_.at(object).id;
    }
    return std::nullopt;
}

void Scene::removeObject(Object *object, bool auto_tune) {
    // broadcast event
    publish(RemoveObject{object});
    // release resource
    auto &index = object_to_index_[object];
    if (index.offset != objects_.size()) {
        // swap with last object
        object_to_index_[objects_.back().get()].offset = index.offset;
        std::swap(objects_[index.offset], objects_.back());
    }

    removeFlattenComponents(object);

    object_to_index_.erase(object);
    objects_.pop_back();
    object_id_manager_.deallocateID(index.id);
    // scene update handler
    if (auto_tune) {
        autoTune();
    }
}

const std::vector<std::shared_ptr<Object>> &Scene::getObjects() const { return objects_; }

std::vector<std::shared_ptr<Object>> Scene::getRootObjects() const {
    std::vector<std::shared_ptr<Object>> roots;
    for (auto &obj : objects_) {
        if (!obj->parent()) {
            roots.emplace_back(obj);
        }
    }
    return roots;
}

void Scene::addFlattenComponents(Object *obj) {
    obj->geometries().visit([&](auto &&comp) {
        flatten_components_[comp] = obj;
        // refit when transform happen
        utils::EventBundle::connect<Primitive3f::TransformUpdate>(
            comp, this, [this, comp](const Primitive3f::TransformUpdate &event) {
                // refit bvh
                bvh_.refitOne(getBVHPrimitive(comp));
            });
    });
    // recursive build
    for (auto *sub_obj : obj->objects()) {
        addFlattenComponents(sub_obj);
    }
}

void Scene::removeFlattenComponents(Object *obj) {
    obj->geometries().visit([&](auto &&comp) {
        utils::EventBundle::disconnect<Primitive3f::TransformUpdate>(comp, this);
        flatten_components_.erase(comp);
    });
    // recursive build
    for (auto *sub_obj : obj->objects()) {
        removeFlattenComponents(sub_obj);
    }
}

LightId Scene::addLight(const std::shared_ptr<Light> &light) {
    LightId id = lights.addItem(light);
    if (!light->name().size()) {
        light->name() = utils::format("Light {}", id);
    }
    light_name_to_id[light->name()] = id;
    return id;
}

void Scene::removeLightById(LightId id) { lights.deleteItem(id); }

void Scene::removeLightByName(const std::string &name) { removeLightById(light_name_to_id[name]); }

CameraId Scene::addCamera(const std::shared_ptr<Camera> &camera) {
    CameraId id = cameras.addItem(camera);
    if (!camera->name().size()) {
        camera->name() = utils::format("Camera {}", id);
    }
    if (!active_camera)
        active_camera = camera;
    camera_name_to_id[camera->name()] = id;
    return id;
}

void Scene::activeCameraById(CameraId id) { active_camera = cameras.getItem(id); }

void Scene::activeCameraByName(const std::string &name) { activeCameraById(camera_name_to_id[name]); }

void Scene::removeCamerById(CameraId id) {
    cameras.deleteItem(id);
    // if remove active camera, set active camera to the first cameras.
    if (camera_name_to_id[active_camera->name()] == id) {
        active_camera = nullptr;
        if (cameras.size()) {
            active_camera = *cameras.begin();
        }
    }
}

void Scene::removeCamerByName(const std::string &name) { removeCamerById(camera_name_to_id[name]); }

} // namespace vernon
