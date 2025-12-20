#ifndef VERNON_SCENE_H
#define VERNON_SCENE_H

#include "geometry/common/common.hpp"
#include "geometry/voronoi/delaunay3D.h"
#include "procedual_generator/terrain.h"
#include "render/camera.h"
#include "render/light/light.h"
#include "render/pass/render_group.h"
#include "render/render_graph.h"
#include "scene/coordinator.h"
#include "utils/container.h"

#include "reflection/serialization.h"

namespace vernon {

enum Direction { FORWARD, BACKWARD, LEFT, RIGHT, UP, DOWN };

using ObjectId = size_t;
using LightId = size_t;
using CameraId = size_t;

class Scene : public utils::EventBundle {
public:
    // event list
    struct AddObject {
        Object *obj{nullptr};
    };
    struct RemoveObject {
        Object *obj{nullptr};
    };

    Scene(std::string name = "");
    const std::string &name() const { return name_; }
    int width() const;
    int height() const;
    const render::FrameBuffer &framebuffer() const { return framebuffer_; }
    void resize(int width, int height);
    // save scene
    void serialize(BinarySerializer &s);
    // restore scene
    void deserialize(BinaryDeserializer &s);
    /// \brief add object which will be auto managed and rendered
    void addObject(const std::shared_ptr<Object> &object, bool auto_tune = true);
    /// \brief get object id
    std::optional<ObjectId> getObjectId(const Object *object) const;
    /// \brief remove object
    void removeObject(Object *object, bool auto_tune = true);
    /// \brief get all the objects in the scene
    const std::vector<std::shared_ptr<Object>> &getObjects() const;
    /// \brief get root objects which do not have parent in the scene
    std::vector<std::shared_ptr<Object>> getRootObjects() const;

    render::RenderContext *renderContext() { return &render_context_; }

    const utils::BVHTree &bvh() const { return bvh_; }
    // void loadGLTFAnimation(std::unique_ptr<SkinAnimation> &anim) { animation = std::move(anim); }
    // void animationStart() { animation_init = true; }
    // void animationPlay(float ts);

    geometry::AxisAlignedBound3f getBoundBox() const;
    // light related functions
    /// \brief add light to scene, if name is not set, name will be set to Light {id}
    /// \param light: light to add which can be directinal, point, spot light
    /// \return allocated light id
    LightId addLight(const std::shared_ptr<Light> &light);
    std::shared_ptr<Light> &getLight(LightId id) { return lights.getItem(id); }
    utils::Container<std::shared_ptr<Light>> &getLights() { return lights; }
    void removeLightById(LightId id);
    void removeLightByName(const std::string &name);
    void removeAllLight() {
        lights.clear();
        light_name_to_id.clear();
    }

    // camera related functions
    /// \brief add camera to scene, if name is not set, name will be set to Camera {id}
    /// \param camera: camera to add which can be perspective, orth camera
    /// \return allocated camera id
    CameraId addCamera(const std::shared_ptr<Camera> &camera);
    std::shared_ptr<Camera> &getCamera(CameraId id) { return cameras.getItem(id); }
    utils::Container<std::shared_ptr<Camera>> &getCameras() { return cameras; }
    /// \brief active camera for rendering which used id
    void activeCameraById(CameraId id);
    /// \brief active camera for rendering which used name
    void activeCameraByName(const std::string &name);
    /// \brief return active camera
    std::shared_ptr<Camera> &getActiveCamera() { return active_camera; }

    void removeCamerById(CameraId id);
    void removeCamerByName(const std::string &name);
    void removeAllCamera() {
        cameras.clear();
        camera_name_to_id.clear();
        active_camera = nullptr;
    }

    void render();
    /// \brief setup scene resources
    void initScene();

    Eigen::Vector3f NDCSpaceToWorldSpace(const Eigen::Vector3f &proj_vec) {
        return active_camera->NDCSpaceToWorldSpace(proj_vec);
    }
    Eigen::Vector3f worldSpaceToNDCSpace(const Eigen::Vector3f &world_vec) {
        return active_camera->worldSpaceToNDCSpace(world_vec);
    }

    Eigen::Vector3f getCurrentCursorPos() { return Eigen::Vector3f::Zero(); }
    std::unordered_map<int, std::vector<float>> &getLightTransportCoeff(Object *obj) {
        return light_transport_coeff[obj];
    }
    std::vector<float> &getLightCoeff() { return light_coeff; }
    /// \brief generate LOD for current scene
    void genLOD(int level);
    template <typename IntersectionType> void rayIntersect(const geometry::Ray3f &ray, IntersectionType &intersection) {
        static_assert(std::is_base_of_v<geometry::RayIntersectionf, IntersectionType>,
                      "IntersectionType should be derived from Intersection");
        bvh_.rayIntersect(ray, intersection);
        if constexpr (std::is_base_of_v<ObjRayIntersection, IntersectionType>) {
            if (intersection.is_hit) {
                intersection.obj = flatten_components_[intersection.comp];
            }
        }
    }
    template <typename RelationType>
    void regionSelect(const geometry::Frustum3f &region, geometry::ShapeRelationResult &relations,
                      std::function<bool(geometry::ShapeRelation)> filter) {
        static_assert(std::is_base_of_v<geometry::ShapeRelationResult, RelationType>,
                      "RelationType should be derived from SurfaceRelation");
        bvh_.regionSelect(region, relations, filter);
    }
    void faceCulling(const geometry::Frustum3f &region);

    /// \brief rebuild bvh when object update
    void bvhRebuild();

    void getRegionSelectFaces(const geometry::Frustum3f &region,
                              std::unordered_map<int, std::unordered_set<int>> &faces);
    void dumpScreenPixels(int width, int height, GLenum format, void *pixels);

    const std::unordered_map<std::string, std::unordered_set<int>> &queryCullingFaces() const { return culling_faces; }

    /// \brief build render pass into render graph
    template <typename RenderPassType, typename... Args> RenderPassType *buildRenderPass(Args &&...args) {
        return render_graph_.buildPass<RenderPassType>(std::forward<Args>(args)...);
    }
    /// \brief build dependency of render pass to determine sequence
    void addDependency(render::RenderPass *depender, render::RenderPass *dependee) {
        render_graph_.addDependency(depender, dependee);
    }
    render::SurfaceMeshPass *getMeshPass() { return mesh_pass_.get(); }

    Coordinator *getCoordinator() { return &coordinator_; }
    ~Scene();
    // std::unique_ptr<SkinAnimation> animation;

private:
    /// \brief rebuild bvh and adjust camera parameter
    void autoTune();

    void addFlattenComponents(Object *obj);
    void removeFlattenComponents(Object *obj);

    struct Index {
        size_t offset;
        size_t id;
    };
    std::string name_;

    render::FrameBuffer framebuffer_;
    render::RenderGraph render_graph_;
    render::RenderContext render_context_;
    std::shared_ptr<render::SurfaceMeshPass> mesh_pass_;
    Coordinator coordinator_;
    // objects
    std::vector<std::shared_ptr<Object>> objects_;
    std::unordered_map<const Object *, Index> object_to_index_;
    // flatten recursive objects
    std::unordered_map<Primitive3f *, Object *> flatten_components_;
    IDManager object_id_manager_;

    // tetra
    std::unique_ptr<geometry::Delaunay::Delaunay3D> tetra;
    // <id, camera>
    utils::Container<std::shared_ptr<Camera>> cameras;
    // <name, id>
    std::unordered_map<std::string, CameraId> camera_name_to_id;

    std::shared_ptr<Camera> active_camera;
    // <id, light>
    utils::Container<std::shared_ptr<Light>> lights;
    // std::unordered_map<int, std::unique_ptr<Light>> lights;
    // <name, id>
    std::unordered_map<std::string, LightId> light_name_to_id;

    utils::BVHTree bvh_;

    std::vector<float> light_coeff;
    std::unordered_map<Object *, std::unordered_map<int, std::vector<float>>> light_transport_coeff;
    std::unordered_map<std::string, std::unordered_set<int>> culling_faces;
};

struct BRDF {
    void setScene(Scene *s);
    float computeDiffuse(Eigen::Vector3f &normal, geometry::Ray3f &ray);
    float computeSpecular(Eigen::Vector3f &normal, Eigen::Vector3f &middle, geometry::Ray3f &ray);
    Scene *scene;
};

} // namespace vernon

#endif
